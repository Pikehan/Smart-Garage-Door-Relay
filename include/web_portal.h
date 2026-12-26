#pragma once
#include <Arduino.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include "config.h"

#include <DNSServer.h>

extern AsyncWebServer server;
extern AsyncEventSource events;
extern DNSServer dnsServer;

void initWiFi();
void handleWiFiReconnection();
void initWebPortal();
void handleWebClients();
void handleOTA();
void validateAppRollback();

// Web endpoints and helpers
bool isSameOriginRequest(AsyncWebServerRequest* request);
bool isAuthorizedRequest(AsyncWebServerRequest* request);
void addReadOnlyCORSHeaders(AsyncWebServerResponse* response);
void addNoCacheHeaders(AsyncWebServerResponse* response);
void handleOptions(AsyncWebServerRequest* request);
void handleGetState(AsyncWebServerRequest* request);
void handleScanNetworks(AsyncWebServerRequest* request);
void broadcastSseState(const String& stateJson);
void handleRoot(AsyncWebServerRequest* request);
void handleNotFound(AsyncWebServerRequest* request);
void handleUpdateForm(AsyncWebServerRequest* request);
void handleUpdateUpload(AsyncWebServerRequest* request, const String& filename, size_t index, uint8_t* data, size_t len, bool final);
void handleSetupForm(AsyncWebServerRequest* request);
void handleSetupSave(AsyncWebServerRequest* request);
void handleReboot(AsyncWebServerRequest* request);
void handleCalibrateReset(AsyncWebServerRequest* request);
void handleLogsStatus(AsyncWebServerRequest* request);
void handleDownloadReport(AsyncWebServerRequest* request);
void handleDownloadTrace(AsyncWebServerRequest* request);
void handleDownloadEventsLog(AsyncWebServerRequest* request);
void handleDownloadSensorsLog(AsyncWebServerRequest* request);
void handleLogsReset(AsyncWebServerRequest* request);
void handleLogsSync(AsyncWebServerRequest* request);
#if ENABLE_ARDUINO_OTA
void setupOTA();
#endif

// NVS Wi-Fi credentials
bool loadWiFiCredentials(String& ssidPri, String& passPri, String& ssidBak, String& passBak);
void saveWiFiCredentials(const char* ssidPri, const char* passPri, const char* ssidBak = "", const char* passBak = "", bool useDhcp = false);
extern bool apModeActive;
