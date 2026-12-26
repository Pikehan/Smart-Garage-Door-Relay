#include "web_portal.h"
#include "door_logic.h"
#include "config.h"
#include "event_logger.h"
#include <WiFi.h>
#include <Update.h>
#if ENABLE_ARDUINO_OTA
#include <ArduinoOTA.h>
#endif
#include <esp_ota_ops.h>
#include <Preferences.h>
#include <ESPmDNS.h>
#include <esp_wifi.h>

AsyncWebServer server(80);
AsyncEventSource events("/events");
DNSServer dnsServer;
const byte DNS_PORT = 53;
static int currentNetwork = 1;
static unsigned long lastWifiAttempt = 0;
static unsigned long wifiReconnectDelayMs = RECONNECT_INTERVAL_MS;
static uint8_t primaryFailStreak = 0;
static volatile bool wifiConnected = false;
static volatile unsigned long wifiConnectedSince = 0;
bool apModeActive = false;
static volatile bool webOtaSuspended = false;
static volatile bool arduinoOtaActive = false;
static volatile bool rebootPending = false;
static volatile unsigned long rebootRequestMs = 0;
static void closeSseClient();
static void scheduleReboot() {
  rebootRequestMs = millis();
  rebootPending = true;
}

static String activeSsidPrimary;
static String activePassPrimary;
static String activeSsidBackup;
static String activePassBackup;

static Preferences wifiPrefs;

static portMUX_TYPE wifiDiagMux = portMUX_INITIALIZER_UNLOCKED;
static bool lastUseDhcp = false;
static uint32_t wifiDisconnectCount = 0;
static uint32_t wifiReconnectAttempts = 0;
static uint32_t wifiApFallbackCount = 0;
static uint32_t wifiConnectFailCount = 0;
static uint8_t wifiCurrentChannel = 0;
static char wifiCurrentBssid[18] = "00:00:00:00:00:00";
static uint8_t wifiCurrentBssidRaw[6] = {0};
static uint8_t wifiLastGoodChannel = 0;
static uint8_t wifiLastGoodBssidRaw[6] = {0};
static bool wifiHasLastGoodAp = false;
static uint8_t targetedRetryStreak = 0;
static uint8_t wifiLastReasonCode = 0;
static uint8_t wifiLastDropReasonCode = 0;
static int16_t lastSampledWifiRssi = 0;
static int16_t wifiLastDropRssi = 0;
static uint32_t wifiLastSessionSec = 0;
static uint32_t wifiLastDisconnectUptimeSec = 0;
static uint32_t wifiLastDowntimeSec = 0;
static char wifiLastDropBssid[18] = "00:00:00:00:00:00";
static uint8_t wifiLastDropChannel = 0;
static bool wifiDisconnectLogPending = false;
static bool wifiLostIpLogPending = false;
static bool wifiRecoveredLogPending = false;
static uint32_t wifiRecoveredDowntimeSec = 0;
static uint32_t wifiRecoveredTries = 0;
static uint32_t wifiOutageAttemptCount = 0;
static bool wifiEverConnected = false;
static bool wifiOfflineActive = false;
static unsigned long wifiOfflineStartTime = 0;
static unsigned long lastWifiRssiPollMs = 0;

static const char* wifiReasonToString(uint8_t reason) {
  switch (reason) {
    case 0:   return "NONE";
    case 1:   return "UNSPECIFIED";
    case 2:   return "AUTH_EXPIRE";
    case 3:   return "AUTH_LEAVE";
    case 4:   return "ASSOC_EXPIRE";
    case 5:   return "ASSOC_TOOMANY";
    case 6:   return "NOT_AUTHED";
    case 7:   return "NOT_ASSOCED";
    case 8:   return "ASSOC_LEAVE";
    case 9:   return "ASSOC_NOT_AUTHED";
    case 13:  return "INVALID_IE";
    case 14:  return "MIC_FAILURE";
    case 15:  return "4WAY_HANDSHAKE_TIMEOUT";
    case 16:  return "GROUP_KEY_UPDATE_TIMEOUT";
    case 23:  return "802_1X_AUTH_FAILED";
    case 24:  return "CIPHER_SUITE_REJECTED";
    case 34:  return "DISASSOC_LOW_ACK";
    case 39:  return "TIMEOUT";
    case 200: return "BEACON_TIMEOUT";
    case 201: return "NO_AP_FOUND";
    case 202: return "AUTH_FAIL";
    case 203: return "ASSOC_FAIL";
    case 204: return "HANDSHAKE_TIMEOUT";
    case 205: return "CONNECTION_FAIL";
    case 206: return "AP_TSF_RESET";
    case 207: return "ROAMING";
    case 208: return "ASSOC_COMEBACK_TOO_LONG";
    case 209: return "SA_QUERY_TIMEOUT";
    default:  return "OTHER";
  }
}

static void formatBssid(const uint8_t bssid[6], char out[18]) {
  snprintf(out, 18, "%02X:%02X:%02X:%02X:%02X:%02X",
    bssid[0], bssid[1], bssid[2], bssid[3], bssid[4], bssid[5]);
}

void addReadOnlyCORSHeaders(AsyncWebServerResponse* response) {
  if (!response) return;
  response->addHeader("Access-Control-Allow-Origin", "*");
  response->addHeader("Access-Control-Allow-Methods", "GET, OPTIONS");
  response->addHeader("Access-Control-Allow-Headers", "Content-Type");
  response->addHeader("Access-Control-Allow-Private-Network", "true");
}

void addNoCacheHeaders(AsyncWebServerResponse* response) {
  if (!response) return;
  response->addHeader("Cache-Control", "no-cache, no-store, must-revalidate");
}

static void sendReadOnlyResponse(AsyncWebServerRequest* request, int code, const char* contentType, const String& body, bool noCache = true) {
  AsyncWebServerResponse* response = request->beginResponse(code, contentType, body);
  addReadOnlyCORSHeaders(response);
  if (noCache) addNoCacheHeaders(response);
  request->send(response);
}

void handleOptions(AsyncWebServerRequest* request) {
  AsyncWebServerResponse* response = request->beginResponse(204, "text/plain", "");
  addReadOnlyCORSHeaders(response);
  request->send(response);
}

bool isSameOriginRequest(AsyncWebServerRequest* request) {
  if (!request) return false;
  const AsyncWebHeader* originHdr = request->hasHeader("Origin") ? request->getHeader("Origin") : nullptr;
  const AsyncWebHeader* refererHdr = request->hasHeader("Referer") ? request->getHeader("Referer") : nullptr;
  String target = (originHdr && originHdr->value().length() > 0)
    ? originHdr->value()
    : ((refererHdr && refererHdr->value().length() > 0) ? refererHdr->value() : "");
  if (target.length() == 0) return true;

  int start = 0;
  if (target.startsWith("http://")) start = 7;
  else if (target.startsWith("https://")) start = 8;
  int end = target.indexOf('/', start);
  String host = (end != -1) ? target.substring(start, end) : target.substring(start);
  int portIdx = host.indexOf(':');
  if (portIdx != -1) {
    String port = host.substring(portIdx + 1);
    if (port != "80") {
      Serial.printf("[Security] Blocked non-standard port origin: %s\n", target.c_str());
      logSystemEvent(LOG_WARN, "SEC_ORIGIN_PORT", "Blocked request from non-standard origin port");
      return false;
    }
    host = host.substring(0, portIdx);
  }

  // Strict identity checks to prevent DNS rebinding attacks
  if (host.equalsIgnoreCase(DEVICE_HOSTNAME) ||
      host.equalsIgnoreCase(String(DEVICE_HOSTNAME) + ".local") ||
      (wifiConnected && host == WiFi.localIP().toString()) ||
      (apModeActive && host == WiFi.softAPIP().toString()) ||
      host == "localhost" || host == "127.0.0.1") {
    return true;
  }
  Serial.printf("[Security] Blocked cross-origin request from: %s (Parsed Host: %s)\n", target.c_str(), host.c_str());
  logSystemEvent(LOG_WARN, "SEC_ORIGIN_BLOCK", "Blocked cross-origin POST request");
  return false;
}

static bool constantTimeEquals(const String& a, const char* b) {
  size_t lenB = strlen(b);
  size_t lenA = a.length();
  uint8_t diff = (lenA == lenB) ? 0 : 1;
  size_t maxLen = (lenA > lenB) ? lenA : lenB;
  for (size_t i = 0; i < maxLen; ++i) {
    uint8_t ca = (i < lenA) ? static_cast<uint8_t>(a[i]) : 0;
    uint8_t cb = (i < lenB) ? static_cast<uint8_t>(b[i]) : 0;
    diff |= static_cast<uint8_t>(ca ^ cb);
  }
  return diff == 0;
}

bool isAuthorizedRequest(AsyncWebServerRequest* request) {
  if (API_AUTH_TOKEN[0] == '\0') return true;
  if (!request) return false;
  String supplied = "";
  if (request->hasHeader("X-Garage-Token")) {
    const AsyncWebHeader* h = request->getHeader("X-Garage-Token");
    if (h) supplied = h->value();
  } else if (request->hasHeader("Authorization")) {
    const AsyncWebHeader* h = request->getHeader("Authorization");
    if (h && h->value().startsWith("Bearer ")) {
      supplied = h->value().substring(7);
    }
  } else if (request->hasParam("token")) {
    const AsyncWebParameter* p = request->getParam("token");
    if (p) supplied = p->value();
  } else if (request->hasParam("token", true)) {
    const AsyncWebParameter* p = request->getParam("token", true);
    if (p) supplied = p->value();
  }
  if (supplied.length() > 0 && constantTimeEquals(supplied, API_AUTH_TOKEN)) {
    return true;
  }
  logSystemEvent(LOG_WARN, "SEC_AUTH_FAIL", "Rejected unauthorized POST request");
  return false;
}

bool loadWiFiCredentials(String& ssidPri, String& passPri, String& ssidBak, String& passBak) {
  wifiPrefs.begin("wifi_cfg", true);
  ssidPri = wifiPrefs.getString("ssid_pri", "");
  passPri = wifiPrefs.getString("pass_pri", "");
  ssidBak = wifiPrefs.getString("ssid_bak", "");
  passBak = wifiPrefs.getString("pass_bak", "");
  wifiPrefs.end();
  return (ssidPri.length() > 0);
}

void saveWiFiCredentials(const char* ssidPri, const char* passPri, const char* ssidBak, const char* passBak, bool useDhcp) {
  wifiPrefs.begin("wifi_cfg", false);
  if (ssidPri && strlen(ssidPri) > 0) {
    wifiPrefs.putString("ssid_pri", ssidPri);
    activeSsidPrimary = String(ssidPri);
  }
  if (passPri) {
    wifiPrefs.putString("pass_pri", passPri);
    activePassPrimary = String(passPri);
  }
  if (ssidBak && strlen(ssidBak) > 0) {
    wifiPrefs.putString("ssid_bak", ssidBak);
    activeSsidBackup = String(ssidBak);
  } else {
    wifiPrefs.remove("ssid_bak");
    activeSsidBackup = "";
  }
  if (passBak && strlen(passBak) > 0) {
    wifiPrefs.putString("pass_bak", passBak);
    activePassBackup = String(passBak);
  } else {
    wifiPrefs.remove("pass_bak");
    activePassBackup = "";
  }
  wifiPrefs.putBool("dhcp", useDhcp);
  wifiPrefs.end();
  Serial.println("[WiFi] Credentials committed to NVS Flash.");
}

// Apply non-sleep, 20 MHz STA bandwidth, extended beacon timeout, and max TX power RF tuning.
static void applyWifiRfTuning() {
  WiFi.setSleep(ENABLE_WIFI_SLEEP ? true : false);
  WiFi.setTxPower(WIFI_TX_POWER);
#if WIFI_STA_HT20
  WiFi.STA.bandwidth(WIFI_BW20);
#endif
  esp_wifi_set_inactive_time(WIFI_IF_STA, WIFI_STA_INACTIVE_TIME_SEC);
}

static void startSoftAPPortal() {
  if (apModeActive) return;
  apModeActive = true;
  WiFi.mode(WIFI_AP_STA);
  applyWifiRfTuning();
  uint8_t apCh = 1;
  portENTER_CRITICAL(&wifiDiagMux);
  if (wifiCurrentChannel >= 1 && wifiCurrentChannel <= 11) {
    apCh = wifiCurrentChannel;
  }
  portEXIT_CRITICAL(&wifiDiagMux);
  WiFi.softAP("Garage-Door-Setup", DEFAULT_AP_PASS, apCh);
  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());
  Serial.print("[WiFi] SoftAP started with DNS captive portal! Connect to 'Garage-Door-Setup' at IP: ");
  Serial.println(WiFi.softAPIP());
}

static volatile bool mdnsPending = false;
static volatile bool apDisablePending = false;

void onWiFiEvent(WiFiEvent_t event, WiFiEventInfo_t info) {
  unsigned long nowMs = millis();
  switch (event) {
    case ARDUINO_EVENT_WIFI_STA_CONNECTED: {
      portENTER_CRITICAL(&wifiDiagMux);
      wifiCurrentChannel = info.wifi_sta_connected.channel;
      memcpy(wifiCurrentBssidRaw, info.wifi_sta_connected.bssid, 6);
      formatBssid(info.wifi_sta_connected.bssid, wifiCurrentBssid);
      portEXIT_CRITICAL(&wifiDiagMux);
      break;
    }
    case ARDUINO_EVENT_WIFI_STA_GOT_IP: {
      bool wasOffline = false;
      uint32_t downtimeSec = 0;
      portENTER_CRITICAL(&wifiDiagMux);
      if (wifiEverConnected && wifiOfflineActive) {
        wasOffline = true;
        downtimeSec = (nowMs - wifiOfflineStartTime) / 1000UL;
        wifiLastDowntimeSec = downtimeSec;
        wifiRecoveredDowntimeSec = downtimeSec;
        wifiRecoveredTries = wifiOutageAttemptCount;
        wifiRecoveredLogPending = true;
      }
      if (currentNetwork == 1 && wifiCurrentChannel >= 1 && wifiCurrentChannel <= 13) {
        wifiLastGoodChannel = wifiCurrentChannel;
        memcpy(wifiLastGoodBssidRaw, wifiCurrentBssidRaw, 6);
        wifiHasLastGoodAp = true;
      }
      targetedRetryStreak = 0;
      wifiEverConnected = true;
      wifiOfflineActive = false;
      wifiOutageAttemptCount = 0;
      primaryFailStreak = 0;
      wifiConnected = true;
      wifiConnectedSince = nowMs;
      mdnsPending = true;
      if (apModeActive) {
        apDisablePending = true;
      }
      portEXIT_CRITICAL(&wifiDiagMux);
      Serial.printf("\n[WiFi] Connected! IP: %s | Ch: %u | BSSID: %s%s\n",
        WiFi.localIP().toString().c_str(),
        static_cast<unsigned int>(wifiCurrentChannel),
        wifiCurrentBssid,
        wasOffline ? " (Recovered)" : "");
      break;
    }
    case ARDUINO_EVENT_WIFI_STA_LOST_IP: {
      bool wasConnected = false;
      portENTER_CRITICAL(&wifiDiagMux);
      if (wifiConnected) {
        wasConnected = true;
        wifiLostIpLogPending = true;
        wifiConnected = false;
        wifiConnectedSince = 0;
        mdnsPending = false;
        apDisablePending = false;
        wifiOfflineActive = true;
        wifiOfflineStartTime = nowMs;
        wifiOutageAttemptCount = 0;
        lastWifiAttempt = nowMs;
        wifiReconnectDelayMs = 2000UL;
      }
      portEXIT_CRITICAL(&wifiDiagMux);
      if (wasConnected) {
        Serial.println("\n[WiFi] Station IP lost while associated.");
      }
      break;
    }
    case ARDUINO_EVENT_WIFI_STA_DISCONNECTED: {
      uint8_t reason = info.wifi_sta_disconnected.reason;
      portENTER_CRITICAL(&wifiDiagMux);
      wifiLastReasonCode = reason;
      if (wifiConnected) {
        wifiDisconnectCount++;
        wifiLastDropReasonCode = reason;
        wifiLastDropRssi = lastSampledWifiRssi;
        wifiLastDropChannel = wifiCurrentChannel;
        formatBssid(info.wifi_sta_disconnected.bssid, wifiLastDropBssid);
        wifiLastSessionSec = (wifiConnectedSince > 0) ? ((nowMs - wifiConnectedSince) / 1000UL) : 0;
        wifiLastDisconnectUptimeSec = nowMs / 1000UL;
        wifiDisconnectLogPending = true;
        wifiOfflineActive = true;
        wifiOfflineStartTime = nowMs;
        wifiOutageAttemptCount = 0;
        lastWifiAttempt = nowMs;
        wifiReconnectDelayMs = 2000UL;
      } else {
        wifiConnectFailCount++;
      }
      wifiConnected = false;
      wifiConnectedSince = 0;
      mdnsPending = false;
      apDisablePending = false;
      portEXIT_CRITICAL(&wifiDiagMux);
      Serial.printf("\n[WiFi] Disconnected (reason=%u: %s).\n",
        static_cast<unsigned int>(reason), wifiReasonToString(reason));
      break;
    }
    default:
      break;
  }
}

static void triggerWiFiConnect() {
  if (WiFi.status() == WL_CONNECTED) {
    WiFi.disconnect(false);
    delay(10);
  }
  applyWifiRfTuning();

  if (currentNetwork == 1) {
    if (activeSsidPrimary.length() == 0) {
      if (activeSsidBackup.length() > 0) {
        currentNetwork = 2;
      } else {
        return;
      }
    }
    if (currentNetwork == 1) {
#if ENABLE_STATIC_IP
      wifiPrefs.begin("wifi_cfg", true);
      bool useDhcp = wifiPrefs.getBool("dhcp", false);
      wifiPrefs.end();
      lastUseDhcp = useDhcp;
      if (!useDhcp) {
        if (!WiFi.config(LOCAL_IP, GATEWAY, SUBNET, PRIMARY_DNS, SECONDARY_DNS)) {
          Serial.println("[WiFi] Failed to configure Static IP");
          logSystemEvent(LOG_WARN, "WIFI_STATIC_FAIL", "Failed to configure static IP address");
        }
      } else {
        WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
      }
#else
      lastUseDhcp = true;
      WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
#endif
      bool useTargeted = false;
      uint8_t cachedCh = 0;
      uint8_t cachedBssid[6] = {0};
      portENTER_CRITICAL(&wifiDiagMux);
      if (wifiHasLastGoodAp && targetedRetryStreak < WIFI_FAST_RECONNECT_RETRIES) {
        useTargeted = true;
        cachedCh = wifiLastGoodChannel;
        memcpy(cachedBssid, wifiLastGoodBssidRaw, 6);
        targetedRetryStreak++;
      } else {
        targetedRetryStreak = 0;
      }
      portEXIT_CRITICAL(&wifiDiagMux);
      if (useTargeted) {
        Serial.printf("[WiFi] Fast-reconnecting Primary Wi-Fi (Ch %u): %s\n",
          static_cast<unsigned int>(cachedCh), activeSsidPrimary.c_str());
        WiFi.begin(activeSsidPrimary.c_str(), activePassPrimary.c_str(), cachedCh, cachedBssid, true);
      } else {
        Serial.print("[WiFi] Connecting to Primary Wi-Fi (full scan): ");
        Serial.println(activeSsidPrimary);
        WiFi.begin(activeSsidPrimary.c_str(), activePassPrimary.c_str());
      }
    }
  }

  if (currentNetwork == 2) {
    if (activeSsidBackup.length() == 0) {
      currentNetwork = 1;
      return;
    }
    lastUseDhcp = true;
    WiFi.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
    Serial.print("[WiFi] Connecting to Backup Wi-Fi: ");
    Serial.println(activeSsidBackup);
    WiFi.begin(activeSsidBackup.c_str(), activePassBackup.c_str());
  }

  portENTER_CRITICAL(&wifiDiagMux);
  wifiReconnectAttempts++;
  wifiOutageAttemptCount++;
  lastWifiAttempt = millis();
  portEXIT_CRITICAL(&wifiDiagMux);
}

void initWiFi() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  WiFi.mode(WIFI_STA);
  applyWifiRfTuning();
  WiFi.onEvent(onWiFiEvent);

  bool hasCredentials = loadWiFiCredentials(activeSsidPrimary, activePassPrimary, activeSsidBackup, activePassBackup);

  // Overwrite NVS credentials only if compile-time credentials are provided and either no credentials exist or FORCE_WIFI_PROVISION is enabled
  if (strlen(WIFI_SSID_PRIMARY) > 0 && (!hasCredentials || FORCE_WIFI_PROVISION)) {
    saveWiFiCredentials(WIFI_SSID_PRIMARY, WIFI_PASS_PRIMARY, WIFI_SSID_BACKUP, WIFI_PASS_BACKUP, false);
    hasCredentials = loadWiFiCredentials(activeSsidPrimary, activePassPrimary, activeSsidBackup, activePassBackup);
  }

  if (!hasCredentials) {
    Serial.println("[WiFi] No Wi-Fi credentials in NVS. Starting emergency setup AP...");
    startSoftAPPortal();
    return;
  }

  wifiOfflineActive = true;
  wifiOfflineStartTime = millis();
  wifiReconnectDelayMs = RECONNECT_INTERVAL_MS;
  Serial.println("\n[WiFi] Initializing Wi-Fi Station Mode from NVS...");
  triggerWiFiConnect();
}

void handleWiFiReconnection() {
  if (webOtaSuspended || isFirmwareUpdating() || arduinoOtaActive) {
    return;
  }

  unsigned long nowMs = millis();

  // Sample RSSI on Core 1 every 2s while connected to record pre-disconnect signal strength
  if (wifiConnected && (nowMs - lastWifiRssiPollMs >= 2000UL)) {
    lastWifiRssiPollMs = nowMs;
    int16_t rssi = static_cast<int16_t>(WiFi.RSSI());
    uint8_t ch = static_cast<uint8_t>(WiFi.channel());
    portENTER_CRITICAL(&wifiDiagMux);
    lastSampledWifiRssi = rssi;
    if (ch > 0) wifiCurrentChannel = ch;
    portEXIT_CRITICAL(&wifiDiagMux);
    setLoggerWifiRssi(rssi);
  }

  // Flush deferred Wi-Fi diagnostic log events safely on Core 1 (never from sys_evt task)
  bool logDrop = false;
  bool logLostIp = false;
  bool logRecovered = false;
  uint8_t dropReason = 0;
  int16_t dropRssi = 0;
  uint8_t dropCh = 0;
  uint32_t dropSession = 0;
  char dropBssid[18] = {0};
  uint32_t recDown = 0;
  uint32_t recTries = 0;
  uint8_t recDropReason = 0;
  uint8_t curCh = 0;
  char curBssid[18] = {0};

  portENTER_CRITICAL(&wifiDiagMux);
  if (wifiDisconnectLogPending) {
    wifiDisconnectLogPending = false;
    logDrop = true;
    dropReason = wifiLastDropReasonCode;
    dropRssi = wifiLastDropRssi;
    dropCh = wifiLastDropChannel;
    dropSession = wifiLastSessionSec;
    memcpy(dropBssid, wifiLastDropBssid, sizeof(dropBssid));
  }
  if (wifiLostIpLogPending) {
    wifiLostIpLogPending = false;
    logLostIp = true;
    curCh = wifiCurrentChannel;
    memcpy(curBssid, wifiCurrentBssid, sizeof(curBssid));
  }
  if (wifiRecoveredLogPending) {
    wifiRecoveredLogPending = false;
    logRecovered = true;
    recDown = wifiRecoveredDowntimeSec;
    recTries = wifiRecoveredTries;
    recDropReason = wifiLastDropReasonCode;
    dropCh = wifiLastDropChannel;
    memcpy(dropBssid, wifiLastDropBssid, sizeof(dropBssid));
    curCh = wifiCurrentChannel;
    memcpy(curBssid, wifiCurrentBssid, sizeof(curBssid));
  }
  portEXIT_CRITICAL(&wifiDiagMux);

  if (logDrop) {
    setLoggerWifiRssi(dropRssi);
    recordTraceEvent(TRACE_WIFI, "WIFI_DROP", static_cast<int32_t>(dropReason), static_cast<int32_t>(dropRssi));
    char msg[176];
    snprintf(msg, sizeof(msg),
      "reason=%u(%s) rssi=%d ch=%u bssid=%s slot=%s ip=%s sess=%lus heap=%lu",
      static_cast<unsigned int>(dropReason),
      wifiReasonToString(dropReason),
      static_cast<int>(dropRssi),
      static_cast<unsigned int>(dropCh),
      dropBssid,
      (currentNetwork == 1) ? "pri" : "bak",
      lastUseDhcp ? "dhcp" : "static",
      static_cast<unsigned long>(dropSession),
      static_cast<unsigned long>(ESP.getFreeHeap()));
    logSystemEvent(LOG_WARN, "WIFI_DISCONNECTED", msg);
    if (!wifiConnected) {
      setLoggerWifiRssi(0);
    }
  }

  if (logLostIp) {
    setLoggerWifiRssi(lastSampledWifiRssi);
    recordTraceEvent(TRACE_WIFI, "LOST_IP", static_cast<int32_t>(curCh), static_cast<int32_t>(lastSampledWifiRssi));
    char msg[160];
    snprintf(msg, sizeof(msg),
      "ip_lost rssi=%d ch=%u bssid=%s slot=%s ip=%s heap=%lu",
      static_cast<int>(lastSampledWifiRssi),
      static_cast<unsigned int>(curCh),
      curBssid,
      (currentNetwork == 1) ? "pri" : "bak",
      lastUseDhcp ? "dhcp" : "static",
      static_cast<unsigned long>(ESP.getFreeHeap()));
    logSystemEvent(LOG_WARN, "WIFI_LOST_IP", msg);
    if (!wifiConnected) {
      setLoggerWifiRssi(0);
    }
  }

  // Tear down SoftAP BEFORE logging WIFI_RECOVERED so heap= reflects steady-state STA memory
  bool apWasActive = false;
  if (apDisablePending && wifiConnected) {
    apDisablePending = false;
    apWasActive = true;
    dnsServer.stop();
    WiFi.softAPdisconnect(true);
    WiFi.mode(WIFI_STA);
    applyWifiRfTuning();
    apModeActive = false;
    recordTraceEvent(TRACE_WIFI, "AP_OFF", 0, static_cast<int32_t>(ESP.getFreeHeap()));
    Serial.println("[WiFi] Station connected; SoftAP disabled and STA mode restored.");
  }

  if (logRecovered) {
    int16_t recRssi = wifiConnected ? static_cast<int16_t>(WiFi.RSSI()) : 0;
    portENTER_CRITICAL(&wifiDiagMux);
    lastSampledWifiRssi = recRssi;
    portEXIT_CRITICAL(&wifiDiagMux);
    setLoggerWifiRssi(recRssi);
    recordTraceEvent(TRACE_WIFI, "WIFI_REC", static_cast<int32_t>(recDown), static_cast<int32_t>(recRssi));
    bool bssidChanged = (dropBssid[0] != '\0' && strcmp(dropBssid, curBssid) != 0);
    char msg[176];
    snprintf(msg, sizeof(msg),
      "down=%lus tries=%lu drop=%u(%s) rssi=%d ch=%u<-%u ap=%u bchg=%u slot=%s ip=%s heap=%lu",
      static_cast<unsigned long>(recDown),
      static_cast<unsigned long>(recTries),
      static_cast<unsigned int>(recDropReason),
      wifiReasonToString(recDropReason),
      static_cast<int>(recRssi),
      static_cast<unsigned int>(curCh),
      static_cast<unsigned int>(dropCh),
      apWasActive ? 1U : 0U,
      bssidChanged ? 1U : 0U,
      (currentNetwork == 1) ? "pri" : "bak",
      WiFi.localIP().toString().c_str(),
      static_cast<unsigned long>(ESP.getFreeHeap()));
    logSystemEvent(LOG_WARN, "WIFI_RECOVERED", msg);
  }

  if (mdnsPending && wifiConnected) {
    mdnsPending = false;
    applyWifiRfTuning();
    MDNS.end();
    if (MDNS.begin(DEVICE_HOSTNAME)) {
      MDNS.addService("http", "tcp", 80);
      Serial.printf("[mDNS] Responder active: http://%s.local\n", DEVICE_HOSTNAME);
    }
  }

  if (wifiConnected) {
    wifiOfflineActive = false;
    wifiReconnectDelayMs = RECONNECT_INTERVAL_MS;
  } else {
    if (!wifiOfflineActive) {
      wifiOfflineActive = true;
      wifiOfflineStartTime = nowMs;
    }
    // Wait WIFI_AP_FALLBACK_TIMEOUT_MS (3 min) before launching setup SoftAP when credentials exist
    // so nightly router reboots / channel scans recover cleanly without interrupting STA retries.
    if (!apModeActive && (nowMs - wifiOfflineStartTime >= WIFI_AP_FALLBACK_TIMEOUT_MS)) {
      uint8_t lastDropRsn = 0;
      uint8_t lastRetryRsn = 0;
      int16_t lastRssi = 0;
      uint32_t tries = 0;
      portENTER_CRITICAL(&wifiDiagMux);
      wifiApFallbackCount++;
      lastDropRsn = wifiLastDropReasonCode;
      lastRetryRsn = wifiLastReasonCode;
      lastRssi = wifiLastDropRssi;
      tries = wifiOutageAttemptCount;
      portEXIT_CRITICAL(&wifiDiagMux);

      setLoggerWifiRssi(lastRssi);
      recordTraceEvent(TRACE_WIFI, "AP_ON", static_cast<int32_t>(lastDropRsn), static_cast<int32_t>(tries));
      char msg[176];
      snprintf(msg, sizeof(msg),
        "offline=%lus tries=%lu drop=%u(%s) retry=%u(%s) last_rssi=%d slot=%s heap=%lu",
        static_cast<unsigned long>((nowMs - wifiOfflineStartTime) / 1000UL),
        static_cast<unsigned long>(tries),
        static_cast<unsigned int>(lastDropRsn),
        wifiReasonToString(lastDropRsn),
        static_cast<unsigned int>(lastRetryRsn),
        wifiReasonToString(lastRetryRsn),
        static_cast<int>(lastRssi),
        (currentNetwork == 1) ? "pri" : "bak",
        static_cast<unsigned long>(ESP.getFreeHeap()));
      Serial.printf("[WiFi] Reconnection failed for >%lus (%s). Starting emergency SoftAP portal...\n",
        static_cast<unsigned long>(WIFI_AP_FALLBACK_TIMEOUT_MS / 1000UL), msg);
      logSystemEvent(LOG_WARN, "WIFI_AP_FALLBACK", msg);
      setLoggerWifiRssi(0);
      startSoftAPPortal();
    }
  }

  if (activeSsidPrimary.length() == 0 && activeSsidBackup.length() == 0) {
    if (!apModeActive) {
      startSoftAPPortal();
    }
    return;
  }

  unsigned long reconnectInterval = apModeActive ? WIFI_AP_RETRY_INTERVAL_MS : wifiReconnectDelayMs;
  if (!wifiConnected && (!apModeActive || WiFi.softAPgetStationNum() == 0) && (nowMs - lastWifiAttempt >= reconnectInterval)) {
    wifiReconnectDelayMs = RECONNECT_INTERVAL_MS;
    Serial.println("[WiFi] Connection down. Triggering non-blocking reconnect...");
    if (activeSsidBackup.length() > 0) {
      if (currentNetwork == 1) {
        primaryFailStreak++;
        if (primaryFailStreak >= 3) {
          currentNetwork = 2;
          primaryFailStreak = 0;
        }
      } else {
        currentNetwork = 1;
        primaryFailStreak = 0;
        portENTER_CRITICAL(&wifiDiagMux);
        targetedRetryStreak = WIFI_FAST_RECONNECT_RETRIES;
        portEXIT_CRITICAL(&wifiDiagMux);
      }
    } else {
      currentNetwork = 1;
    }
    triggerWiFiConnect();
  }
}

extern "C" bool verifyRollbackLater(void) {
  return true;
}

// Confirm partition health to cancel rollback after stability window
void validateAppRollback() {
  static bool validated = false;
  if (validated) return;

  const esp_partition_t *running = esp_ota_get_running_partition();
  esp_ota_img_states_t ota_state;
  if (esp_ota_get_state_partition(running, &ota_state) == ESP_OK) {
    if (ota_state == ESP_OTA_IMG_PENDING_VERIFY) {
      bool hasCredentials = (activeSsidPrimary.length() > 0 || activeSsidBackup.length() > 0);
      if (hasCredentials) {
        if (!wifiConnected && millis() > 180000UL) {
          bool busy = false;
          {
            DoorStateLock lock(pdMS_TO_TICKS(50));
            if (lock.acquired) {
              busy = (currentState == STATE_OPENING || currentState == STATE_CLOSING || relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0));
            }
          }
          if (busy && millis() < 240000UL) {
            return;
          }
          logSystemEvent(LOG_ERROR, "OTA_ROLLBACK", "Wi-Fi unreachable >180s; rolling back firmware");
          persistLoggerClock();
          closeSseClient();
          suspendSafetyTask();
          Serial.println("[OTA] Critical: Wi-Fi unreachable after 3 minutes. Rolling back firmware!");
          esp_ota_mark_app_invalid_rollback_and_reboot();
          return;
        }
        if (!wifiConnected || (millis() - wifiConnectedSince < 30000UL)) return;
      } else {
        if (millis() < 30000UL) return;
      }

      esp_ota_mark_app_valid_cancel_rollback();
      Serial.println("[OTA] Firmware self-check passed: 30s runtime & network stable. Rollback cancelled.");
      validated = true;
    } else {
      validated = true;
    }
  }
}

struct SseSnapshot {
  DoorState state;
  uint8_t posPct;
  bool openSensor;
  bool closedSensor;
  uint8_t faultMask;
  unsigned long openDur;
  unsigned long closeDur;
  bool isCal;
};

static bool buildStateJson(char* outBuf, size_t outSize, SseSnapshot* outSnap = nullptr) {
  unsigned long uptimeSec = millis() / 1000;
  uint8_t posPct;
  DoorState curr;
  bool openSens, closedSens, obsWarn, sensFault, sensTimeout, failedMove, midStall, isCal, unseated;
  DoorState lastDir;
  unsigned long openDur, closeDur;
  uint32_t freeHeap = ESP.getFreeHeap();
  int wifiRssi = 0;

  uint8_t wifiCh = 0;
  char wifiBssid[18] = {0};
  uint32_t wifiDisc = 0;
  uint32_t wifiApFb = 0;
  uint32_t wifiAttempts = 0;
  uint8_t wifiLastRsn = 0;
  int16_t wifiLastRssi = 0;
  uint32_t wifiLastSess = 0;
  uint32_t wifiLastDown = 0;
  unsigned long wifiConnSec = 0;

  portENTER_CRITICAL(&wifiDiagMux);
  wifiCh = wifiCurrentChannel;
  memcpy(wifiBssid, wifiCurrentBssid, sizeof(wifiBssid));
  wifiDisc = wifiDisconnectCount;
  wifiApFb = wifiApFallbackCount;
  wifiAttempts = wifiReconnectAttempts;
  wifiLastRsn = (wifiLastDropReasonCode != 0) ? wifiLastDropReasonCode : wifiLastReasonCode;
  wifiLastRssi = wifiLastDropRssi;
  wifiLastSess = wifiLastSessionSec;
  wifiLastDown = wifiLastDowntimeSec;
  wifiRssi = wifiConnected ? lastSampledWifiRssi : 0;
  wifiConnSec = (wifiConnected && wifiConnectedSince > 0) ? ((millis() - wifiConnectedSince) / 1000UL) : 0;
  portEXIT_CRITICAL(&wifiDiagMux);
  if (wifiConnected && wifiRssi == 0) {
    wifiRssi = WiFi.RSSI();
  }

  {
    DoorStateLock lock;
    if (!lock.acquired) {
      return false;
    }
    posPct = calculateCurrentPosition();
    curr = currentState;
    openSens = realOpenSensor;
    closedSens = realClosedSensor;
    obsWarn = obstacleWarning;
    sensFault = sensorFault;
    sensTimeout = sensorTimeoutError;
    failedMove = failedToMove;
    midStall = midTrackStall;
    lastDir = lastCommandedDirection;
    openDur = openDurationMs;
    closeDur = closeDurationMs;
    isCal = isCalibrated;
    unseated = switchUnseated;
  }

  if (outSnap != nullptr) {
    outSnap->state = curr;
    outSnap->posPct = posPct;
    outSnap->openSensor = openSens;
    outSnap->closedSensor = closedSens;
    outSnap->faultMask = (obsWarn ? 0x01 : 0) |
                         (sensFault ? 0x02 : 0) |
                         (sensTimeout ? 0x04 : 0) |
                         (failedMove ? 0x08 : 0) |
                         (midStall ? 0x10 : 0) |
                         (unseated ? 0x20 : 0);
    outSnap->openDur = openDur;
    outSnap->closeDur = closeDur;
    outSnap->isCal = isCal;
  }

  snprintf(outBuf, outSize,
    "{"
      "\"version\":\"%s\","
      "\"state\":\"%s\","
      "\"open_sensor\":%s,"
      "\"close_sensor\":%s,"
      "\"obstacle_warning\":%s,"
      "\"sensor_fault\":%s,"
      "\"sensor_timeout_error\":%s,"
      "\"failed_to_move\":%s,"
      "\"mid_track_stall\":%s,"
      "\"last_commanded_direction\":\"%s\","
      "\"uptime_seconds\":%lu,"
      "\"position_pct\":%u,"
      "\"open_duration_ms\":%lu,"
      "\"close_duration_ms\":%lu,"
      "\"is_calibrated\":%s,"
      "\"switch_unseated\":%s,"
      "\"free_heap\":%lu,"
      "\"wifi_rssi\":%d,"
      "\"wifi_channel\":%u,"
      "\"wifi_bssid\":\"%s\","
      "\"wifi_ip_mode\":\"%s\","
      "\"wifi_net_slot\":\"%s\","
      "\"wifi_connected_seconds\":%lu,"
      "\"wifi_disconnects\":%lu,"
      "\"wifi_ap_fallbacks\":%lu,"
      "\"wifi_reconnect_attempts\":%lu,"
      "\"wifi_last_reason_code\":%u,"
      "\"wifi_last_reason\":\"%s\","
      "\"wifi_last_rssi\":%d,"
      "\"wifi_last_session_seconds\":%lu,"
      "\"wifi_last_downtime_seconds\":%lu"
    "}",
    FIRMWARE_VERSION,
    getDebugString(curr),
    openSens ? "true" : "false",
    closedSens ? "true" : "false",
    obsWarn ? "true" : "false",
    sensFault ? "true" : "false",
    sensTimeout ? "true" : "false",
    failedMove ? "true" : "false",
    midStall ? "true" : "false",
    getDebugString(lastDir),
    uptimeSec,
    posPct,
    openDur,
    closeDur,
    isCal ? "true" : "false",
    unseated ? "true" : "false",
    static_cast<unsigned long>(freeHeap),
    wifiRssi,
    static_cast<unsigned int>(wifiCh),
    wifiBssid,
    lastUseDhcp ? "dhcp" : "static",
    (currentNetwork == 1) ? "primary" : "backup",
    wifiConnSec,
    static_cast<unsigned long>(wifiDisc),
    static_cast<unsigned long>(wifiApFb),
    static_cast<unsigned long>(wifiAttempts),
    static_cast<unsigned int>(wifiLastRsn),
    wifiReasonToString(wifiLastRsn),
    static_cast<int>(wifiLastRssi),
    static_cast<unsigned long>(wifiLastSess),
    static_cast<unsigned long>(wifiLastDown)
  );
  return true;
}

void handleGetState(AsyncWebServerRequest* request) {
  char json[1024];
  if (!buildStateJson(json, sizeof(json))) {
    logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on GET /state");
    sendReadOnlyResponse(request, 503, "application/json", "{\"status\":\"error\",\"message\":\"Door controller busy\"}");
    return;
  }
  sendReadOnlyResponse(request, 200, "application/json", json);
}

static String escapeJsonString(const String& raw) {
  String out;
  out.reserve(raw.length() + 8);
  for (size_t i = 0; i < raw.length(); ++i) {
    unsigned char c = static_cast<unsigned char>(raw[i]);
    switch (c) {
      case '"':  out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\b': out += "\\b"; break;
      case '\f': out += "\\f"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char hex[7];
          snprintf(hex, sizeof(hex), "\\u%04x", c);
          out += hex;
        } else {
          out += static_cast<char>(c);
        }
        break;
    }
  }
  return out;
}

void handleScanNetworks(AsyncWebServerRequest* request) {
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    sendReadOnlyResponse(request, 409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress.\"}");
    return;
  }
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_FAILED) {
    WiFi.scanNetworks(true, false);
    sendReadOnlyResponse(request, 202, "application/json", "[]");
    return;
  }
  if (n == WIFI_SCAN_RUNNING) {
    sendReadOnlyResponse(request, 202, "application/json", "[]");
    return;
  }
  String json = "[";
  for (int i = 0; i < n; ++i) {
    if (i > 0) json += ",";
    json += "{\"ssid\":\"" + escapeJsonString(WiFi.SSID(i)) + "\",\"rssi\":" + String(WiFi.RSSI(i)) + ",\"sec\":" + (WiFi.encryptionType(i) != WIFI_AUTH_OPEN ? "true" : "false") + "}";
  }
  json += "]";
  WiFi.scanDelete();
  sendReadOnlyResponse(request, 200, "application/json", json);
}

static SseSnapshot lastSseSnap;
static bool lastSseSnapValid = false;
static unsigned long lastSseHeartbeat = 0;
static unsigned long lastSsePosPush = 0;

static void closeSseClient() {
  // Pause SSE delivery safely without calling ESPAsyncWebServer 3.12.1's AsyncEventSource::close(),
  // which erases from std::list _clients inside a range-for loop (use-after-free panic).
  lastSseSnapValid = false;
}

static void onEventSourceConnect(AsyncEventSourceClient* client) {
  if (!client || isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    return;
  }
  char initialJson[1024];
  if (buildStateJson(initialJson, sizeof(initialJson))) {
    client->send(initialJson, "state", millis(), 3000);
  }
}

void broadcastSseState(const String& stateJson) {
  if (events.count() > 0 && !isFirmwareUpdating() && !webOtaSuspended && !arduinoOtaActive) {
    events.send(stateJson.c_str(), "state", millis());
  }
}

static void handleSseKeepAlive() {
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    closeSseClient();
    return;
  }
  if (events.count() == 0) {
    lastSseSnapValid = false;
    return;
  }

  SseSnapshot snap;
  {
    DoorStateLock lock(pdMS_TO_TICKS(10));
    if (!lock.acquired) {
      return;
    }
    snap.state = currentState;
    snap.posPct = calculateCurrentPosition();
    snap.openSensor = realOpenSensor;
    snap.closedSensor = realClosedSensor;
    snap.faultMask = (obstacleWarning ? 0x01 : 0) |
                     (sensorFault ? 0x02 : 0) |
                     (sensorTimeoutError ? 0x04 : 0) |
                     (failedToMove ? 0x08 : 0) |
                     (midTrackStall ? 0x10 : 0) |
                     (switchUnseated ? 0x20 : 0);
    snap.openDur = openDurationMs;
    snap.closeDur = closeDurationMs;
    snap.isCal = isCalibrated;
  }

  unsigned long now = millis();
  bool criticalChanged = !lastSseSnapValid ||
                         snap.state != lastSseSnap.state ||
                         snap.openSensor != lastSseSnap.openSensor ||
                         snap.closedSensor != lastSseSnap.closedSensor ||
                         snap.faultMask != lastSseSnap.faultMask ||
                         snap.openDur != lastSseSnap.openDur ||
                         snap.closeDur != lastSseSnap.closeDur ||
                         snap.isCal != lastSseSnap.isCal;
  bool posChanged = !lastSseSnapValid ||
                    (snap.posPct != lastSseSnap.posPct && (now - lastSsePosPush >= 1000UL));

  if (criticalChanged) {
    char stateJson[1024];
    SseSnapshot pushedSnap;
    if (buildStateJson(stateJson, sizeof(stateJson), &pushedSnap)) {
      events.send(stateJson, "state", now);
      lastSseSnap = pushedSnap;
      lastSseSnapValid = true;
      lastSseHeartbeat = now;
      lastSsePosPush = now;
    }
  } else if (posChanged) {
    char posJson[48];
    snprintf(posJson, sizeof(posJson), "{\"s\":\"%s\",\"p\":%u}",
      getDebugString(snap.state), static_cast<unsigned int>(snap.posPct));
    events.send(posJson, "pos", now);
    lastSseSnap.posPct = snap.posPct;
    lastSseHeartbeat = now;
    lastSsePosPush = now;
  } else if (now - lastSseHeartbeat >= 15000UL) {
    lastSseHeartbeat = now;
    events.send("ping", "ping", now);
  }
}

#include "root_page_gz.h"
#include "apple_touch_icon.h"

void handleRoot(AsyncWebServerRequest* request) {
  if (apModeActive && !wifiConnected && activeSsidPrimary.length() == 0 && activeSsidBackup.length() == 0) {
    handleSetupForm(request);
    return;
  }
  if (request->hasHeader("If-None-Match")) {
    const AsyncWebHeader* inm = request->getHeader("If-None-Match");
    if (inm && inm->value() == ROOT_PAGE_ETAG) {
      AsyncWebServerResponse* notMod = request->beginResponse(304, "text/html", "");
      notMod->addHeader("ETag", ROOT_PAGE_ETAG);
      notMod->addHeader("Cache-Control", "no-cache");
      request->send(notMod);
      return;
    }
  }
  AsyncWebServerResponse* response = request->beginResponse(200, "text/html", ROOT_PAGE_HTML_GZ, ROOT_PAGE_HTML_GZ_LEN);
  response->addHeader("Content-Encoding", "gzip");
  response->addHeader("ETag", ROOT_PAGE_ETAG);
  response->addHeader("Cache-Control", "no-cache");
  request->send(response);
}

void handleReboot(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\",\"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\",\"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating()) {
    request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress. Reboot locked.\"}");
    return;
  }
  {
    DoorStateLock lock;
    if (!lock.acquired) {
      logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on POST /reboot");
      request->send(503, "application/json", "{\"status\":\"error\",\"message\":\"Door controller busy\"}");
      return;
    }
    if (currentState == STATE_OPENING || currentState == STATE_CLOSING || relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0)) {
      logSystemEvent(LOG_WARN, "REBOOT_LOCKED", "Reboot rejected while door in motion");
      request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Door is in motion. Reboot locked for safety.\"}");
      return;
    }
    persistLoggerClock();
    closeSseClient();
    suspendSafetyTask();
  }
  request->send(200, "application/json", "{\"status\":\"success\",\"message\":\"Rebooting ESP32 controller...\"}");
  scheduleReboot();
}

void handleNotFound(AsyncWebServerRequest* request) {
  if (apModeActive && !wifiConnected) {
    request->redirect(String("http://") + WiFi.softAPIP().toString() + "/setup");
    return;
  }
  sendReadOnlyResponse(request, 404, "application/json", "{\"error\":\"Endpoint or Method not found. Available: GET /, /state, /events, /scan, /logs/status, /logs/report, /logs/events, /logs/sensors, /logs/trace, /update, /setup | POST /toggle, /on, /off, /reboot, /update, /setup, /calibrate/reset, /logs/reset, /logs/sync.\"}");
}

static const char SETUP_PAGE_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>Wi-Fi Setup - ESP32 Garage</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,Helvetica,Arial,sans-serif;background:#111316;color:#d7dce2;display:flex;align-items:center;justify-content:center;min-height:100vh;padding:18px;font-size:14px;line-height:1.45}
:focus-visible{outline:2px solid #9ec5ec;outline-offset:2px}
.panel{background:#181b20;border:1px solid #2a2f37;border-radius:14px;width:100%;max-width:420px;overflow:hidden}
.head{display:flex;justify-content:space-between;align-items:center;gap:12px;padding:14px 18px;border-bottom:1px solid #2a2f37}
h1{font-size:1rem;font-weight:700;letter-spacing:-0.02em;color:#f2f5f8}
.ver{font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-variant-numeric:tabular-nums;font-size:0.72rem;font-weight:600;color:#9ec5ec;background:#1e3044;border:1px solid #3b82c4;padding:2px 7px;border-radius:6px}
.body{padding:18px}
p{font-size:0.84rem;color:#8f97a3;margin-bottom:14px}
label{display:block;margin-top:12px;font-size:0.78rem;font-weight:600;color:#d7dce2}
input,select{width:100%;background:#0e1013;border:1px solid #3a414c;border-radius:8px;padding:10px 12px;color:#f2f5f8;font-size:0.9rem;margin-top:6px;transition:border-color 140ms ease}
select{font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-size:0.8rem}
input:hover,select:hover{border-color:#535d6b}
input:focus,select:focus{border-color:#3b82c4}
button{width:100%;margin-top:20px;min-height:46px;padding:10px 14px;border:1px solid #3b82c4;border-radius:10px;background:#1e3044;color:#f2f5f8;font-size:0.9rem;font-weight:600;cursor:pointer;transition:background-color 140ms ease,border-color 140ms ease}
button:hover{background:#253b54;border-color:#9ec5ec}
.foot{padding:12px 18px;border-top:1px solid #2a2f37;background:#0e1013;display:flex;justify-content:space-between;align-items:center;font-size:0.8rem}
.back{color:#9ec5ec;text-decoration:none;font-weight:600}
.back:hover{color:#f2f5f8;text-decoration:underline}
.hint{color:#646c77;font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-size:0.72rem}
</style></head><body>
<div class='panel'>
<div class='head'><h1>Wi-Fi Setup</h1><span class='ver'>)rawliteral" FIRMWARE_VERSION R"rawliteral(</span></div>
<div class='body'>
<p>Configure 2.4 GHz station credentials. Settings are saved to NVS Flash and applied after reboot.</p>
<label for='net_scan'>Nearby Networks</label>
<select id='net_scan' onchange='if(this.value){document.getElementById("ssid_inp").value=this.value;}'>
<option value=''>Scanning 2.4 GHz networks...</option>
</select>
<form method='POST' action='/setup'>
<label for='ssid_inp'>Primary SSID</label><input type='text' id='ssid_inp' name='ssid' autocomplete='off' required>
<label for='pass_inp'>Primary Password</label><input type='password' id='pass_inp' name='pass' autocomplete='off'>
<label for='bak_ssid'>Backup SSID (Optional)</label><input type='text' id='bak_ssid' name='bak_ssid' autocomplete='off'>
<label for='bak_pass'>Backup Password (Optional)</label><input type='password' id='bak_pass' name='bak_pass' autocomplete='off'>
<button type='submit'>Save &amp; Reboot</button>
</form>
</div>
<div class='foot'><a href='/' class='back'>&larr; Dashboard</a><span class='hint'>NVS: wifi_cfg</span></div>
</div>
<script>
(function(){
  var f=document.querySelector('form[action="/setup"]');
  if(f){
    f.addEventListener('submit',function(){
      var t='';try{t=localStorage.getItem('garage_api_token')||'';}catch(_){}
      if(t&&!f.querySelector('input[name="token"]')){
        var i=document.createElement('input');i.type='hidden';i.name='token';i.value=t;f.appendChild(i);
      }
    });
  }
})();
(function scanLoop(tries){
  var sel=document.getElementById('net_scan');
  fetch('/scan').then(function(r){
    if(r.status===202&&tries<8){
      setTimeout(function(){scanLoop(tries+1);},1200);
      return null;
    }
    return r.json();
  }).then(function(nets){
    if(nets===null)return;
    if(!Array.isArray(nets)||nets.length===0){
      sel.innerHTML='<option value="">No networks found (enter manually)</option>';
      return;
    }
    sel.innerHTML='<option value="">Select a scanned network...</option>';
    for(var i=0;i<nets.length;i++){
      var o=document.createElement('option');
      o.value=nets[i].ssid;
      o.textContent=nets[i].ssid+'  ['+nets[i].rssi+' dBm'+(nets[i].sec?' / WPA':' / OPEN')+']';
      sel.appendChild(o);
    }
  }).catch(function(){
    if(sel) sel.innerHTML='<option value="">Scan unavailable (enter manually)</option>';
  });
})(0);
</script>
</body></html>)rawliteral";

static String getPostParam(AsyncWebServerRequest* request, const char* name) {
  if (request && request->hasParam(name, true)) {
    const AsyncWebParameter* p = request->getParam(name, true);
    if (p) return p->value();
  }
  return String("");
}

void handleSetupForm(AsyncWebServerRequest* request) {
  AsyncWebServerResponse* response = request->beginResponse(200, "text/html", SETUP_PAGE_HTML);
  addNoCacheHeaders(response);
  request->send(response);
}

void handleSetupSave(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\",\"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\",\"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating()) {
    request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress. Setup locked.\"}");
    return;
  }

  String newSsid = getPostParam(request, "ssid");
  String newPass = getPostParam(request, "pass");
  String newBakSsid = getPostParam(request, "bak_ssid");
  String newBakPass = getPostParam(request, "bak_pass");

  if (newSsid.length() == 0) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"SSID cannot be empty\"}");
    return;
  }

  {
    DoorStateLock lock;
    if (!lock.acquired) {
      logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on POST /setup");
      request->send(503, "application/json", "{\"status\":\"error\",\"message\":\"Door controller busy\"}");
      return;
    }
    if (currentState == STATE_OPENING || currentState == STATE_CLOSING || relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0)) {
      logSystemEvent(LOG_WARN, "SETUP_LOCKED", "Wi-Fi setup rejected while door in motion");
      request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Door is in motion. Setup locked for safety.\"}");
      return;
    }
    persistLoggerClock();
    closeSseClient();
    suspendSafetyTask();
  }

  saveWiFiCredentials(newSsid.c_str(), newPass.c_str(), newBakSsid.c_str(), newBakPass.c_str(), true);

  static const char SAVED_HTML[] PROGMEM = "<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Credentials Saved - ESP32 Garage</title>"
    "<style>*{box-sizing:border-box;margin:0;padding:0}"
    "body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,Helvetica,Arial,sans-serif;background:#111316;color:#d7dce2;display:flex;align-items:center;justify-content:center;min-height:100vh;padding:18px;font-size:14px}"
    ".panel{background:#181b20;border:1px solid #2c5e46;border-radius:14px;max-width:420px;width:100%;overflow:hidden}"
    ".head{padding:14px 18px;border-bottom:1px solid #2a2f37;font-size:0.95rem;font-weight:700;color:#ccebd9;background:#14261e}"
    ".body{padding:18px;color:#8f97a3;line-height:1.5}"
    ".foot{padding:12px 18px;border-top:1px solid #2a2f37;background:#0e1013;font-size:0.8rem}"
    "a{color:#9ec5ec;text-decoration:none;font-weight:600}a:hover{color:#f2f5f8;text-decoration:underline}"
    "</style></head><body><div class='panel'><div class='head'>Credentials Saved</div>"
    "<div class='body'>Wi-Fi settings committed to NVS Flash. The controller is restarting and will attempt to join the configured network.</div>"
    "<div class='foot'><a href='/'>&larr; Return to Dashboard</a></div></div></body></html>";
  request->send(200, "text/html", SAVED_HTML);
  scheduleReboot();
}

void handleUpdateForm(AsyncWebServerRequest* request) {
  if (isFirmwareUpdating()) {
    request->send(409, "text/plain", "409 Conflict: Firmware update already in progress.");
    return;
  }
  {
    DoorStateLock lock;
    if (!lock.acquired) {
      request->send(503, "text/plain", "503 Busy: State lock acquisition timeout.");
      return;
    }
    if (currentState == STATE_OPENING || currentState == STATE_CLOSING || relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0)) {
      request->send(409, "text/plain", "409 Conflict: Door is moving. Firmware update is locked for physical safety.");
      return;
    }
  }

  static const char UPDATE_PAGE_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html><html lang='en'><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>
<title>OTA Update - ESP32 Garage</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,Helvetica,Arial,sans-serif;background:#111316;color:#d7dce2;display:flex;align-items:center;justify-content:center;min-height:100vh;padding:18px;font-size:14px;line-height:1.45}
:focus-visible{outline:2px solid #9ec5ec;outline-offset:2px}
.panel{background:#181b20;border:1px solid #2a2f37;border-radius:14px;width:100%;max-width:440px;overflow:hidden}
.head{display:flex;justify-content:space-between;align-items:center;gap:12px;padding:14px 18px;border-bottom:1px solid #2a2f37}
h1{font-size:1rem;font-weight:700;letter-spacing:-0.02em;color:#f2f5f8}
.ver{font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-variant-numeric:tabular-nums;font-size:0.72rem;font-weight:600;color:#9ec5ec;background:#1e3044;border:1px solid #3b82c4;padding:2px 7px;border-radius:6px}
.body{padding:18px}
p{font-size:0.84rem;color:#8f97a3;margin-bottom:14px}
code{font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-size:0.8rem;color:#f2f5f8;background:#0e1013;border:1px solid #2a2f37;padding:1px 5px;border-radius:5px}
label{display:block;font-size:0.78rem;font-weight:600;color:#d7dce2;margin-bottom:6px}
input[type=file]{display:block;width:100%;padding:10px 12px;background:#0e1013;border:1px solid #3a414c;border-radius:8px;color:#d7dce2;font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-size:0.78rem}
input[type=file]:hover{border-color:#535d6b}
button{width:100%;margin-top:16px;min-height:46px;padding:10px 14px;background:#1e3044;color:#f2f5f8;border:1px solid #3b82c4;border-radius:10px;font-size:0.9rem;font-weight:600;cursor:pointer;transition:background-color 140ms ease,border-color 140ms ease}
button:hover:not(:disabled){background:#253b54;border-color:#9ec5ec}
button:disabled{opacity:0.45;cursor:not-allowed}
#status{margin-top:12px;padding:9px 12px;border-radius:8px;font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-variant-numeric:tabular-nums;font-size:0.78rem;display:none;border:1px solid #2a2f37;background:#0e1013;overflow-wrap:anywhere}
#status.pending{display:block;color:#f1dfb8;border-color:#6e5225;background:#2a2112}
#status.ok{display:block;color:#ccebd9;border-color:#2c5e46;background:#14261e}
#status.err{display:block;color:#f5cece;border-color:#6f3335;background:#2b1718}
.foot{padding:12px 18px;border-top:1px solid #2a2f37;background:#0e1013;display:flex;justify-content:space-between;align-items:center;font-size:0.8rem}
.back{color:#9ec5ec;text-decoration:none;font-weight:600}
.back:hover{color:#f2f5f8;text-decoration:underline}
.hint{color:#646c77;font-family:ui-monospace,SFMono-Regular,Menlo,Monaco,Consolas,monospace;font-size:0.72rem}
</style></head><body>
<div class='panel'>
<div class='head'><h1>Firmware OTA Update</h1><span class='ver'>)rawliteral" FIRMWARE_VERSION R"rawliteral(</span></div>
<div class='body'>
<p>Upload a compiled ESP32 image (<code>firmware.bin</code>). The door must remain idle while flashing.</p>
<form method='POST' action='/update' enctype='multipart/form-data' id='upload_form'>
<label for='fw_file'>Firmware Binary (.bin)</label>
<input id='fw_file' type='file' name='update' accept='.bin' required>
<button id='upload_btn' type='submit'>Upload &amp; Flash</button>
</form>
<div id='status' role='status' aria-live='polite'></div>
</div>
<div class='foot'><a href='/' class='back'>&larr; Dashboard</a><span class='hint'>Magic byte 0xE9 checked</span></div>
</div>
<script>
function sendUpload(fd,retried){
  var btn=document.getElementById('upload_btn');
  var st=document.getElementById('status');
  btn.disabled=true;
  st.className='pending';
  st.textContent='Uploading firmware... Do not cut power.';
  var x=new XMLHttpRequest();
  x.open('POST','/update',true);
  var tok='';try{tok=localStorage.getItem('garage_api_token')||'';}catch(_){}
  if(tok)x.setRequestHeader('X-Garage-Token',tok);
  x.upload.onprogress=function(ev){
    if(ev.lengthComputable){
      st.textContent='Uploading '+Math.round((ev.loaded/ev.total)*100)+'%... Do not cut power.';
    }
  };
  x.onload=function(){
    if(x.status===401&&!retried){
      var nt=window.prompt('Enter Garage Door API Token:');
      if(nt){try{localStorage.setItem('garage_api_token',nt.trim());}catch(_){}sendUpload(fd,true);return;}
    }
    if(x.status===200){
      st.className='ok';
      st.textContent='Update verified. Rebooting controller...';
      setTimeout(function(){window.location.href='/';},5000);
    }else{
      btn.disabled=false;
      st.className='err';
      var msg=x.responseText||'Upload rejected';
      try{var j=JSON.parse(msg);if(j&&j.message)msg=j.message;}catch(_){}
      st.textContent='Failed (HTTP '+x.status+'): '+msg;
    }
  };
  x.onerror=function(){
    btn.disabled=false;
    st.className='err';
    st.textContent='Network error during upload.';
  };
  x.send(fd);
}
document.getElementById('upload_form').onsubmit=function(e){
  e.preventDefault();
  sendUpload(new FormData(this),false);
};
</script>
</body></html>)rawliteral";

  AsyncWebServerResponse* response = request->beginResponse(200, "text/html", UPDATE_PAGE_HTML);
  addNoCacheHeaders(response);
  request->send(response);
}

static AsyncWebServerRequest* activeOtaRequest = nullptr;
static const char* webOtaError = nullptr;
static int webOtaHttpCode = 200;
static bool webOtaDone = false;
static bool firstChunkVerified = false;

static void resetWebOtaState() {
  webOtaError = nullptr;
  webOtaHttpCode = 200;
  webOtaDone = false;
  firstChunkVerified = false;
  activeOtaRequest = nullptr;
}

void handleUpdateUpload(AsyncWebServerRequest* request, const String& filename, size_t index, uint8_t* data, size_t len, bool final) {
  if (index == 0) {
    if (activeOtaRequest != nullptr && activeOtaRequest != request) {
      return;
    }

    activeOtaRequest = request;
    webOtaError = nullptr;
    webOtaHttpCode = 200;
    webOtaDone = false;
    firstChunkVerified = false;

    request->onDisconnect([request]() {
      if (activeOtaRequest != request) {
        return;
      }
      if (webOtaDone) {
        resetWebOtaState();
        scheduleReboot();
        return;
      }
      if (webOtaSuspended) {
        Update.abort();
        resumeSafetyTask();
        webOtaSuspended = false;
        Serial.println("\n[WebOTA] Update aborted by client disconnect!");
        logSystemEvent(LOG_WARN, "OTA_ABORTED", "WebOTA upload aborted by client disconnect");
      }
      resetWebOtaState();
    });

    if (!isSameOriginRequest(request)) {
      webOtaError = "Cross-origin request forbidden";
      webOtaHttpCode = 403;
      return;
    }

    if (!isAuthorizedRequest(request)) {
      webOtaError = "Unauthorized: invalid or missing API token";
      webOtaHttpCode = 401;
      return;
    }

    if (isFirmwareUpdating() || arduinoOtaActive || webOtaSuspended) {
      webOtaError = "Firmware update already in progress";
      webOtaHttpCode = 409;
      return;
    }

    {
      DoorStateLock lock;
      if (!lock.acquired) {
        logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on WebOTA start");
        webOtaError = "State lock acquisition timeout";
        webOtaHttpCode = 503;
        return;
      }
      if (currentState == STATE_OPENING || currentState == STATE_CLOSING || relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0)) {
        logSystemEvent(LOG_WARN, "OTA_MOTION_LOCK", "WebOTA rejected while door in motion");
        webOtaError = "Door in motion. Update aborted.";
        webOtaHttpCode = 409;
        return;
      }
    }

    closeSseClient();

    if (ESP.getMaxAllocHeap() < 20000) {
      logSystemEvent(LOG_ERROR, "OTA_LOW_HEAP", "WebOTA rejected: max alloc heap below 20000 bytes");
      webOtaError = "Low Memory: Reboot before update.";
      webOtaHttpCode = 503;
      return;
    }

    Serial.printf("\n[WebOTA] Update file receiving: %s\n", filename.c_str());
    persistLoggerClock();
    suspendSafetyTask();
    webOtaSuspended = true;

    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
      webOtaError = "Update.begin failed";
      webOtaHttpCode = 500;
      resumeSafetyTask();
      webOtaSuspended = false;
      logSystemEvent(LOG_ERROR, "OTA_BEGIN_FAIL", webOtaError);
      return;
    }
    if (request->hasHeader("x-MD5")) {
      const AsyncWebHeader* md5Hdr = request->getHeader("x-MD5");
      String expectedMD5 = md5Hdr ? md5Hdr->value() : "";
      expectedMD5.trim();
      if (expectedMD5.length() == 32) {
        bool isHex = true;
        for (size_t i = 0; i < 32; i++) {
          if (!isxdigit(static_cast<unsigned char>(expectedMD5[i]))) {
            isHex = false;
            break;
          }
        }
        if (isHex) {
          Update.setMD5(expectedMD5.c_str());
          Serial.printf("[WebOTA] Enforcing MD5 checksum verification: %s\n", expectedMD5.c_str());
        }
      }
    }
  }

  if (request != activeOtaRequest || webOtaError != nullptr || !webOtaSuspended) {
    return;
  }

  if (len > 0) {
    if (!firstChunkVerified) {
      if (data[0] != 0xE9) {
        Serial.println("\n[WebOTA] Rejected: Invalid firmware binary (missing ESP32 magic byte 0xE9)!");
        webOtaError = "Invalid firmware: missing ESP32 magic byte (0xE9)";
        webOtaHttpCode = 400;
        Update.abort();
        resumeSafetyTask();
        webOtaSuspended = false;
        logSystemEvent(LOG_ERROR, "OTA_BAD_MAGIC", webOtaError);
        return;
      }
      firstChunkVerified = true;
    }
    if (Update.write(data, len) != len) {
      Update.printError(Serial);
      webOtaError = "Flash write failed";
      webOtaHttpCode = 500;
      Update.abort();
      resumeSafetyTask();
      webOtaSuspended = false;
      logSystemEvent(LOG_ERROR, "OTA_WRITE_FAIL", webOtaError);
      return;
    }
  }

  if (final) {
    if (!firstChunkVerified) {
      webOtaError = "Empty or invalid firmware stream";
      webOtaHttpCode = 400;
      Update.abort();
      resumeSafetyTask();
      webOtaSuspended = false;
      logSystemEvent(LOG_ERROR, "OTA_EMPTY", webOtaError);
      return;
    }
    if (Update.end(true)) {
      webOtaDone = true;
      Serial.printf("[WebOTA] Update successfully completed! Total bytes: %u\n", static_cast<unsigned int>(index + len));
    } else {
      Update.printError(Serial);
      webOtaError = "Update.end verification failed";
      webOtaHttpCode = 500;
      resumeSafetyTask();
      webOtaSuspended = false;
      logSystemEvent(LOG_ERROR, "OTA_VERIFY_FAIL", webOtaError);
    }
  }
}

static void handleUpdateComplete(AsyncWebServerRequest* request) {
  if (request != activeOtaRequest) {
    if (!isSameOriginRequest(request)) {
      request->send(403, "application/json", "{\"status\":\"error\",\"message\":\"Cross-origin request forbidden\"}");
    } else if (!isAuthorizedRequest(request)) {
      request->send(401, "application/json", "{\"status\":\"error\",\"message\":\"Unauthorized: invalid or missing API token\"}");
    } else if (activeOtaRequest != nullptr || isFirmwareUpdating() || arduinoOtaActive || webOtaSuspended) {
      request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update already in progress\"}");
    } else {
      request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"No firmware data received or upload aborted\"}");
    }
    return;
  }

  if (!isSameOriginRequest(request)) {
    if (webOtaSuspended) {
      Update.abort();
      resumeSafetyTask();
      webOtaSuspended = false;
    }
    resetWebOtaState();
    request->send(403, "application/json", "{\"status\":\"error\",\"message\":\"Cross-origin request forbidden\"}");
    return;
  }

  bool hasError = !webOtaDone || (webOtaSuspended && Update.hasError()) || (webOtaError != nullptr);
  if (hasError) {
    if (webOtaSuspended) {
      Update.abort();
      resumeSafetyTask();
      webOtaSuspended = false;
    }
    int statusCode = (webOtaHttpCode != 200) ? webOtaHttpCode : 500;
    String errMsg = webOtaError ? String(webOtaError) : (!webOtaDone ? "No firmware data received or upload aborted" : "Firmware update failed!");
    resetWebOtaState();
    request->send(statusCode, "application/json", String("{\"status\":\"error\",\"message\":\"") + errMsg + "\"}");
  } else {
    resetWebOtaState();
    request->send(200, "application/json", "{\"status\":\"success\",\"message\":\"Firmware updated successfully! Rebooting ESP32...\"}");
    scheduleReboot();
  }
}

#if ENABLE_ARDUINO_OTA
void setupOTA() {
  ArduinoOTA.setHostname(DEVICE_HOSTNAME);
  ArduinoOTA.onStart([]() {
    arduinoOtaActive = true;
    closeSseClient();
    persistLoggerClock();
    suspendSafetyTask();
    Serial.println("\n[ArduinoOTA] Wireless firmware update starting...");
  });
  ArduinoOTA.onEnd([]() {
    arduinoOtaActive = false;
    Serial.println("\n[ArduinoOTA] Wireless firmware update complete!");
  });
  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    if (total > 0) {
      Serial.printf("[ArduinoOTA] Progress: %u%%\r", (progress * 100) / total);
    }
  });
  ArduinoOTA.onError([](ota_error_t error) {
    if (arduinoOtaActive) {
      Update.abort();
      arduinoOtaActive = false;
      resumeSafetyTask();
      logSystemEvent(LOG_ERROR, "ARDUINO_OTA_ERR", "ArduinoOTA wireless firmware update failed");
    }
    Serial.printf("[ArduinoOTA] Error[%u]: ", error);
    if (error == OTA_AUTH_ERROR) Serial.println("Auth Failed");
    else if (error == OTA_BEGIN_ERROR) Serial.println("Begin Failed");
    else if (error == OTA_CONNECT_ERROR) Serial.println("Connect Failed");
    else if (error == OTA_RECEIVE_ERROR) Serial.println("Receive Failed");
    else if (error == OTA_END_ERROR) Serial.println("End Failed");
  });
  ArduinoOTA.begin();
  Serial.println("ArduinoOTA Wireless Flashing Service started successfully.");
}
#endif

static void writeAsyncStreamChunk(const char* chunk, size_t len, void* ctx) {
  if (!chunk || !ctx) return;
  size_t writeLen = (len > 0) ? len : strlen(chunk);
  if (writeLen > 0) {
    static_cast<AsyncResponseStream*>(ctx)->write(reinterpret_cast<const uint8_t*>(chunk), writeLen);
  }
}

void handleLogsStatus(AsyncWebServerRequest* request) {
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    sendReadOnlyResponse(request, 409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress.\"}");
    return;
  }

  LogStatusInfo info = getEventLogStatus();
  char json[960];
  snprintf(json, sizeof(json),
    "{"
      "\"fs_ready\":%s,"
      "\"boot_count\":%lu,"
      "\"reset_reason_code\":%u,"
      "\"reset_reason\":\"%s\","
      "\"event_count\":%lu,"
      "\"error_count\":%lu,"
      "\"warning_count\":%lu,"
      "\"dropped_count\":%lu,"
      "\"dedup_suppressed\":%lu,"
      "\"invariant_faults\":%lu,"
      "\"open_pin_bounces\":%lu,"
      "\"closed_pin_bounces\":%lu,"
      "\"min_free_heap\":%lu,"
      "\"trace_count\":%u,"
      "\"core0_max_gap_ms\":%lu,"
      "\"core1_max_gap_ms\":%lu,"
      "\"core0_stall_age_ms\":%lu,"
      "\"core1_stall_age_ms\":%lu,"
      "\"safety_stack_min\":%lu,"
      "\"core0_stage\":\"%s\","
      "\"core1_stage\":\"%s\","
      "\"prev_crash_valid\":%s,"
      "\"events_bytes\":%lu,"
      "\"sensors_bytes\":%lu,"
      "\"fs_used_bytes\":%lu,"
      "\"fs_total_bytes\":%lu,"
      "\"age_seconds\":%lu,"
      "\"reset_interval_seconds\":%lu,"
      "\"seconds_until_reset\":%lu,"
      "\"last_reset_epoch\":%lu,"
      "\"current_epoch\":%lu"
    "}",
    info.fsReady ? "true" : "false",
    static_cast<unsigned long>(info.bootCount),
    static_cast<unsigned int>(info.resetReasonCode),
    getResetReasonString(info.resetReasonCode),
    static_cast<unsigned long>(info.eventCount),
    static_cast<unsigned long>(info.errorCount),
    static_cast<unsigned long>(info.warningCount),
    static_cast<unsigned long>(info.droppedCount),
    static_cast<unsigned long>(info.dedupSuppressed),
    static_cast<unsigned long>(info.invariantFaultCount),
    static_cast<unsigned long>(info.openPinBounces),
    static_cast<unsigned long>(info.closedPinBounces),
    static_cast<unsigned long>(info.minFreeHeap),
    static_cast<unsigned int>(info.traceCount),
    static_cast<unsigned long>(info.core0MaxGapMs),
    static_cast<unsigned long>(info.core1MaxGapMs),
    static_cast<unsigned long>(info.core0StallAgeMs),
    static_cast<unsigned long>(info.core1StallAgeMs),
    static_cast<unsigned long>(info.safetyStackMinBytes),
    getBreadcrumbStageString(info.core0Stage),
    getBreadcrumbStageString(info.core1Stage),
    info.prevCrashValid ? "true" : "false",
    static_cast<unsigned long>(info.eventsBytes),
    static_cast<unsigned long>(info.sensorsBytes),
    static_cast<unsigned long>(info.fsUsedBytes),
    static_cast<unsigned long>(info.fsTotalBytes),
    static_cast<unsigned long>(info.ageSeconds),
    static_cast<unsigned long>(info.resetIntervalSeconds),
    static_cast<unsigned long>(info.secondsUntilReset),
    static_cast<unsigned long>(info.lastResetEpoch),
    static_cast<unsigned long>(info.currentEpoch)
  );
  sendReadOnlyResponse(request, 200, "application/json", json);
}

void handleDownloadReport(AsyncWebServerRequest* request) {
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    sendReadOnlyResponse(request, 409, "text/plain", "Firmware update in progress.");
    return;
  }
  AsyncResponseStream* response = request->beginResponseStream("text/plain; charset=utf-8");
  addReadOnlyCORSHeaders(response);
  addNoCacheHeaders(response);
  if (!request->hasParam("inline")) {
    response->addHeader("Content-Disposition", "attachment; filename=\"garage-diagnostic-report.txt\"");
  }
  streamDiagnosticReport(writeAsyncStreamChunk, response);
  request->send(response);
}

void handleDownloadTrace(AsyncWebServerRequest* request) {
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    sendReadOnlyResponse(request, 409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress.\"}");
    return;
  }
  AsyncResponseStream* response = request->beginResponseStream("application/json");
  addReadOnlyCORSHeaders(response);
  addNoCacheHeaders(response);
  streamTraceBuffer(writeAsyncStreamChunk, response);
  request->send(response);
}

void handleDownloadEventsLog(AsyncWebServerRequest* request) {
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    sendReadOnlyResponse(request, 409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress.\"}");
    return;
  }
  if (getEventsLogTotalBytes() == 0) {
    AsyncWebServerResponse* response = request->beginResponse(200, "application/x-ndjson", "");
    addReadOnlyCORSHeaders(response);
    addNoCacheHeaders(response);
    response->addHeader("Content-Disposition", "attachment; filename=\"garage-error-warning-logs.jsonl\"");
    request->send(response);
    return;
  }

  uint8_t retries = 0;
  AsyncWebServerResponse* response = request->beginChunkedResponse(
    "application/x-ndjson",
    [retries](uint8_t* buffer, size_t maxLen, size_t index) mutable -> size_t {
      size_t n = 0;
      if (!readEventsLogChunk(index, buffer, maxLen, &n)) {
        if (retries < 10) {
          retries++;
          return RESPONSE_TRY_AGAIN;
        }
        return 0;
      }
      retries = 0;
      return n;
    }
  );
  addReadOnlyCORSHeaders(response);
  addNoCacheHeaders(response);
  response->addHeader("Content-Disposition", "attachment; filename=\"garage-error-warning-logs.jsonl\"");
  request->send(response);
}

void handleDownloadSensorsLog(AsyncWebServerRequest* request) {
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    sendReadOnlyResponse(request, 409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress.\"}");
    return;
  }
  if (getSensorsLogTotalBytes() == 0) {
    AsyncWebServerResponse* response = request->beginResponse(200, "application/x-ndjson", "");
    addReadOnlyCORSHeaders(response);
    addNoCacheHeaders(response);
    response->addHeader("Content-Disposition", "attachment; filename=\"garage-raw-sensor-logs.jsonl\"");
    request->send(response);
    return;
  }

  uint8_t retries = 0;
  AsyncWebServerResponse* response = request->beginChunkedResponse(
    "application/x-ndjson",
    [retries](uint8_t* buffer, size_t maxLen, size_t index) mutable -> size_t {
      size_t n = 0;
      if (!readSensorsLogChunk(index, buffer, maxLen, &n)) {
        if (retries < 10) {
          retries++;
          return RESPONSE_TRY_AGAIN;
        }
        return 0;
      }
      retries = 0;
      return n;
    }
  );
  addReadOnlyCORSHeaders(response);
  addNoCacheHeaders(response);
  response->addHeader("Content-Disposition", "attachment; filename=\"garage-raw-sensor-logs.jsonl\"");
  request->send(response);
}

void handleLogsReset(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\",\"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\",\"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress.\"}");
    return;
  }
  if (!resetEventLogs(false)) {
    request->send(503, "application/json", "{\"status\":\"error\",\"message\":\"Log storage busy\"}");
    return;
  }
  request->send(200, "application/json", "{\"status\":\"success\",\"message\":\"Error, warning, and raw sensor logs cleared.\"}");
}

void handleLogsSync(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\",\"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\",\"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating() || webOtaSuspended || arduinoOtaActive) {
    request->send(409, "application/json", "{\"status\":\"error\",\"message\":\"Firmware update in progress.\"}");
    return;
  }
  String epochArg = "";
  if (request->hasParam("epoch")) {
    const AsyncWebParameter* p = request->getParam("epoch");
    if (p) epochArg = p->value();
  }
  epochArg.trim();
  if (epochArg.length() == 0) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Missing epoch parameter\"}");
    return;
  }
  char* endPtr = nullptr;
  unsigned long parsed = strtoul(epochArg.c_str(), &endPtr, 10);
  if (endPtr == epochArg.c_str() || *endPtr != '\0' || parsed < 1700000000UL) {
    request->send(400, "application/json", "{\"status\":\"error\",\"message\":\"Invalid epoch timestamp\"}");
    return;
  }
  syncLoggerEpoch(static_cast<uint32_t>(parsed));
  request->send(200, "application/json", "{\"status\":\"success\",\"message\":\"Logger clock synchronized.\"}");
}

void initWebPortal() {
  events.onConnect(onEventSourceConnect);
  server.addHandler(&events);

  auto sendAppIcon = [](AsyncWebServerRequest* request) {
    AsyncWebServerResponse* response = request->beginResponse(200, "image/png", APPLE_TOUCH_ICON_PNG, APPLE_TOUCH_ICON_PNG_LEN);
    response->addHeader("Cache-Control", "public, max-age=604800");
    request->send(response);
  };
  server.on("/favicon.ico", HTTP_GET, sendAppIcon);
  server.on("/apple-touch-icon.png", HTTP_GET, sendAppIcon);
  server.on("/apple-touch-icon-precomposed.png", HTTP_GET, sendAppIcon);

  server.on("/", HTTP_GET, handleRoot);
  server.on("/index.html", HTTP_GET, handleRoot);
  server.on("/", HTTP_OPTIONS, handleOptions);
  server.on("/index.html", HTTP_OPTIONS, handleOptions);

  server.on("/state", HTTP_GET, handleGetState);
  server.on("/state", HTTP_OPTIONS, handleOptions);

  server.on("/toggle", HTTP_POST, handleToggle);
  server.on("/on", HTTP_POST, handleOn);
  server.on("/off", HTTP_POST, handleOff);

  server.on("/update", HTTP_GET, handleUpdateForm);
  server.on("/update", HTTP_POST, handleUpdateComplete, handleUpdateUpload);

  server.on("/setup", HTTP_GET, handleSetupForm);
  server.on("/setup", HTTP_POST, handleSetupSave);

  server.on("/reboot", HTTP_POST, handleReboot);
  server.on("/calibrate/reset", HTTP_POST, handleCalibrateReset);

  server.on("/scan", HTTP_GET, handleScanNetworks);
  server.on("/logs/status", HTTP_GET, handleLogsStatus);
  server.on("/logs/status", HTTP_OPTIONS, handleOptions);
  server.on("/logs/report", HTTP_GET, handleDownloadReport);
  server.on("/logs/report", HTTP_OPTIONS, handleOptions);
  server.on("/logs/events", HTTP_GET, handleDownloadEventsLog);
  server.on("/logs/sensors", HTTP_GET, handleDownloadSensorsLog);
  server.on("/logs/trace", HTTP_GET, handleDownloadTrace);
  server.on("/logs/trace", HTTP_OPTIONS, handleOptions);
  server.on("/logs/reset", HTTP_POST, handleLogsReset);
  server.on("/logs/sync", HTTP_POST, handleLogsSync);

  server.onNotFound(handleNotFound);
  server.begin();
  Serial.println("Async HTTP Web Server + SSE started successfully.");

#if ENABLE_ARDUINO_OTA
  setupOTA();
#endif
}

void handleWebClients() {
  if (apModeActive) {
    dnsServer.processNextRequest();
  }
  if (rebootPending && (millis() - rebootRequestMs >= 600UL)) {
    rebootPending = false;
    ESP.restart();
    return;
  }
  setLoggerStage(1, STAGE_SSE);
  handleSseKeepAlive();
  setLoggerStage(1, STAGE_IDLE);
}

void handleOTA() {
#if ENABLE_ARDUINO_OTA
  // Never service ArduinoOTA while WebOTA is flashing, or if another update is running and ArduinoOTA isn't active
  if (webOtaSuspended || (!arduinoOtaActive && isFirmwareUpdating())) {
    return;
  }
  bool canHandle = false;
  if (arduinoOtaActive) {
    canHandle = true;
  } else {
    DoorStateLock lock;
    if (lock.acquired && currentState != STATE_OPENING && currentState != STATE_CLOSING && !relayActive && (pendingState == STATE_UNKNOWN || pendingPulsesCount == 0)) {
      canHandle = true;
    }
  }
  if (canHandle) {
    ArduinoOTA.handle();
  }
#endif
}
