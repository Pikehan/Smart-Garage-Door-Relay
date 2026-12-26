#include "event_logger.h"
#include "config.h"
#include "door_logic.h"
#include "door_types.h"
#include <LittleFS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_timer.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>

static const char* LOG_DIR = "/logs";
static const char* EVENTS_ACTIVE_PATH = "/logs/events.jsonl";
static const char* EVENTS_PREV_PATH = "/logs/events.prev.jsonl";
static const char* SENSORS_ACTIVE_PATH = "/logs/raw_sensors.jsonl";
static const char* SENSORS_PREV_PATH = "/logs/raw_sensors.prev.jsonl";
static const char* LOG_NVS_NAMESPACE = "log_meta";

static const size_t LOG_QUEUE_CAPACITY = 4;
static const size_t SENSOR_HISTORY_CAPACITY = 128;
static const size_t TRACE_RING_CAPACITY = 48;
static const size_t TRACE_EMBED_MAX = 16;
static const size_t DEDUP_SLOT_COUNT = 4;
static const uint32_t MIN_VALID_EPOCH = 1700000000UL;
static const uint32_t WIFI_IDLE_HEARTBEAT_KEEP_MS = 30000UL;
static const uint32_t HEAP_LOW_WARN_BYTES = 32768UL;
static const uint32_t STACK_LOW_WARN_BYTES = 768UL;
static const uint32_t CORE0_SOFT_STALL_MS = 300UL;
static const uint32_t CORE1_SOFT_STALL_MS = 1200UL;
static const uint32_t CORE0_HANG_MS = 2500UL;
static const uint32_t CORE1_HANG_MS = 4000UL;
static const uint32_t STALL_WARN_COOLDOWN_MS = 30000UL;
static const uint32_t BREADCRUMB_MAGIC = 0x47444F52UL;

struct CrashBreadcrumb {
  uint32_t magic;
  uint32_t bootNum;
  uint32_t uptimeMs;
  uint32_t core0BeatMs;
  uint32_t core1BeatMs;
  uint32_t core0MaxGapMs;
  uint32_t core1MaxGapMs;
  uint8_t core0Stage;
  uint8_t core1Stage;
  uint8_t state;
  uint8_t posPct;
  uint8_t faultMask;
  uint8_t pinBits;
  int8_t wifiRssi;
  uint8_t pendingState;
  uint32_t checksum;
};

RTC_NOINIT_ATTR static CrashBreadcrumb rtcBreadcrumb;
static CrashBreadcrumb prevCrashBreadcrumb;
static bool prevCrashValid = false;

enum HistoryReason : uint8_t {
  HIST_HEARTBEAT = 0,
  HIST_RAW_PIN_EDGE = 1,
  HIST_DEBOUNCE_EDGE = 2,
  HIST_STATE_OR_RELAY = 3
};

struct SensorHistorySample {
  uint32_t uptimeMs;
  uint8_t pinBits;       // bit0=rawOpen, bit1=rawClosed, bit2=rawRelay, bit3=debOpen, bit4=debClosed, bit5=lastOpen, bit6=lastClosed, bit7=relayActive
  uint8_t statePacked;   // bits0..2=state, bits3..5=prevState, bits6..7=cycleIdx
  uint8_t pendingPacked; // bits0..2=pendingState, bits3..5=pendingPulses(0..7), bit6=unseated
  uint8_t posPct;
  uint8_t faultMask;
  uint8_t reason;
  int16_t wifiRssi;
};

struct TraceEntry {
  uint32_t uptimeMs;
  uint8_t kind;
  char tag[12];
  int32_t detailA;
  int32_t detailB;
};

struct DedupSlot {
  uint8_t level;
  char code[28];
  uint32_t lastMs;
  uint32_t suppressed;
};

struct QueuedLogRecord {
  uint8_t level;
  uint32_t uptimeMs;
  uint32_t uptimeSec;
  uint32_t epochSec;
  uint32_t suppressed;
  char code[28];
  char message[180];
  RawSensorSnapshot snap;
  uint16_t preCount;
  SensorHistorySample preHistory[LOG_PRETRIGGER_MAX_SAMPLES];
  uint8_t traceCount;
  TraceEntry traceEntries[TRACE_EMBED_MAX];
};

static SensorHistorySample historyRing[SENSOR_HISTORY_CAPACITY];
static size_t histTail = 0;
static size_t histCount = 0;
static SensorHistorySample lastHistSample;
static bool hasLastHistSample = false;
static uint32_t lastRawPinEdgeMs = 0;

static TraceEntry traceRing[TRACE_RING_CAPACITY];
static size_t traceTail = 0;
static size_t traceCount = 0;

static QueuedLogRecord logQueue[LOG_QUEUE_CAPACITY];
static QueuedLogRecord flushScratchRec;
static size_t queueHead = 0;
static size_t queueTail = 0;
static size_t queueCount = 0;

static DedupSlot dedupSlots[DEDUP_SLOT_COUNT];
static volatile uint32_t pendingDrops = 0;
static volatile uint32_t dedupSuppressedTotal = 0;
static volatile uint32_t invariantFaultCount = 0;
static uint32_t openPinBounceCount = 0;
static uint32_t closedPinBounceCount = 0;
static uint32_t openPinChatterCount = 0;
static uint32_t closedPinChatterCount = 0;
static uint32_t lastRawOpenEdgeMs = 0;
static uint32_t lastRawClosedEdgeMs = 0;
static uint8_t prevRawOpenPin = 1;
static uint8_t prevRawClosedPin = 1;
static bool hasPrevRawPins = false;
static const uint32_t PIN_CHATTER_WINDOW_MS = 200UL;
static uint16_t invariantActiveMask = 0;

static volatile uint32_t core0BeatMs = 0;
static volatile uint32_t core1BeatMs = 0;
static volatile uint32_t core0MaxGapMs = 0;
static volatile uint32_t core1MaxGapMs = 0;
static volatile uint8_t core0Stage = STAGE_IDLE;
static volatile uint8_t core1Stage = STAGE_IDLE;
static volatile uint32_t safetyStackMinBytes = 0;
static bool core0StallLatched = false;
static bool core1StallLatched = false;
static bool stackLowLatched = false;
static bool wasUpdatingForWatchdog = false;
static uint32_t lastCore0SoftWarnMs = 0;
static uint32_t lastCore1SoftWarnMs = 0;

static portMUX_TYPE logDataMux = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t logFsMutex = NULL;

static bool fsReady = false;
static uint32_t bootCount = 0;
static uint32_t nextEventId = 1;
static uint32_t errorCount = 0;
static uint32_t warningCount = 0;
static uint32_t droppedCount = 0;
static uint32_t persistedAgeSec = 0;
static uint32_t lastClockCheckpointSec = 0;
static uint32_t lastResetEpoch = 0;
static uint8_t bootResetReasonCode = 0;
static bool epochSynced = false;
static uint32_t bootEpochBase = 0;
static volatile int16_t cachedWifiRssi = 0;
static unsigned long lastRssiSampleMs = 0;
static unsigned long lastMaintenanceMs = 0;

const char* getResetReasonString(uint8_t code) {
  switch (static_cast<esp_reset_reason_t>(code)) {
    case ESP_RST_UNKNOWN:    return "UNKNOWN";
    case ESP_RST_POWERON:    return "POWERON";
    case ESP_RST_EXT:        return "EXT_PIN";
    case ESP_RST_SW:         return "SW_RESET";
    case ESP_RST_PANIC:      return "PANIC";
    case ESP_RST_INT_WDT:    return "INT_WDT";
    case ESP_RST_TASK_WDT:   return "TASK_WDT";
    case ESP_RST_WDT:        return "WDT";
    case ESP_RST_DEEPSLEEP:  return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:   return "BROWNOUT";
    case ESP_RST_SDIO:       return "SDIO";
#ifdef ESP_RST_USB
    case ESP_RST_USB:        return "USB";
#endif
#ifdef ESP_RST_JTAG
    case ESP_RST_JTAG:       return "JTAG";
#endif
#ifdef ESP_RST_EFUSE
    case ESP_RST_EFUSE:      return "EFUSE";
#endif
#ifdef ESP_RST_PWR_GLITCH
    case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
#endif
#ifdef ESP_RST_CPU_LOCKUP
    case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
#endif
    default:                 return "OTHER";
  }
}

static bool isAbnormalReset(uint8_t code) {
  esp_reset_reason_t r = static_cast<esp_reset_reason_t>(code);
  if (r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT ||
      r == ESP_RST_WDT || r == ESP_RST_BROWNOUT) {
    return true;
  }
#ifdef ESP_RST_PWR_GLITCH
  if (r == ESP_RST_PWR_GLITCH) return true;
#endif
#ifdef ESP_RST_CPU_LOCKUP
  if (r == ESP_RST_CPU_LOCKUP) return true;
#endif
  return false;
}

static inline uint32_t elapsedSinceMs(uint32_t nowMs, uint32_t thenMs) {
  int32_t diff = static_cast<int32_t>(nowMs - thenMs);
  return (diff > 0) ? static_cast<uint32_t>(diff) : 0;
}

static uint32_t getUptimeSec() {
  return static_cast<uint32_t>(esp_timer_get_time() / 1000000ULL);
}

static uint32_t getCurrentEpochSec() {
  if (!epochSynced) return 0;
  return bootEpochBase + getUptimeSec();
}

static uint32_t computeCurrentAgeSec() {
  uint32_t up = getUptimeSec();
  uint32_t delta = (up >= lastClockCheckpointSec) ? (up - lastClockCheckpointSec) : 0;
  uint32_t uptimeAge = persistedAgeSec + delta;
  if (epochSynced && lastResetEpoch > 0) {
    uint32_t nowEp = bootEpochBase + up;
    if (nowEp > lastResetEpoch) {
      uint32_t wallAge = nowEp - lastResetEpoch;
      if (wallAge > uptimeAge) {
        return wallAge;
      }
    }
  }
  return uptimeAge;
}

static const char* traceKindToString(uint8_t kind) {
  switch (static_cast<TraceKind>(kind)) {
    case TRACE_CMD:       return "CMD";
    case TRACE_STATE:     return "STATE";
    case TRACE_RELAY:     return "RELAY";
    case TRACE_CAL:       return "CAL";
    case TRACE_WIFI:      return "WIFI";
    case TRACE_INVARIANT: return "INV";
    default:              return "UNK";
  }
}

void setLoggerWifiRssi(int16_t rssi) {
  cachedWifiRssi = rssi;
}

const char* getBreadcrumbStageString(uint8_t stage) {
  switch (static_cast<BreadcrumbStage>(stage)) {
    case STAGE_IDLE:        return "IDLE";
    case STAGE_RELAY:       return "RELAY";
    case STAGE_DEBOUNCE:    return "DEBOUNCE";
    case STAGE_LOGIC:       return "LOGIC";
    case STAGE_LOGGER_TICK: return "LOG_TICK";
    case STAGE_WIFI_RECONN: return "WIFI";
    case STAGE_SSE:         return "SSE";
    case STAGE_LOG_FLUSH:   return "LOG_FLUSH";
    case STAGE_OTA:         return "OTA";
    default:                return "UNK";
  }
}

static uint32_t computeBreadcrumbChecksum(const CrashBreadcrumb& b) {
  const uint8_t* p = reinterpret_cast<const uint8_t*>(&b);
  size_t len = offsetof(CrashBreadcrumb, checksum);
  uint32_t h = 2166136261UL;
  for (size_t i = 0; i < len; ++i) {
    h ^= p[i];
    h *= 16777619UL;
  }
  return h;
}

static void refreshBreadcrumbSnapshotLocked(uint32_t nowMs) {
  rtcBreadcrumb.magic = BREADCRUMB_MAGIC;
  rtcBreadcrumb.bootNum = bootCount;
  rtcBreadcrumb.uptimeMs = nowMs;
  rtcBreadcrumb.core0BeatMs = core0BeatMs;
  rtcBreadcrumb.core1BeatMs = core1BeatMs;
  rtcBreadcrumb.core0MaxGapMs = core0MaxGapMs;
  rtcBreadcrumb.core1MaxGapMs = core1MaxGapMs;
  rtcBreadcrumb.core0Stage = core0Stage;
  rtcBreadcrumb.core1Stage = core1Stage;
  rtcBreadcrumb.state = static_cast<uint8_t>(currentState);
  rtcBreadcrumb.posPct = currentPositionPct;
  rtcBreadcrumb.faultMask = static_cast<uint8_t>(
    (obstacleWarning ? 0x01 : 0) |
    (sensorFault ? 0x02 : 0) |
    (sensorTimeoutError ? 0x04 : 0) |
    (failedToMove ? 0x08 : 0) |
    (midTrackStall ? 0x10 : 0) |
    (switchUnseated ? 0x20 : 0)
  );
  rtcBreadcrumb.pinBits = static_cast<uint8_t>(
    (digitalRead(OPEN_SENSOR_PIN) ? 0x01 : 0) |
    (digitalRead(CLOSED_SENSOR_PIN) ? 0x02 : 0) |
    (digitalRead(RELAY_PIN) ? 0x04 : 0) |
    (relayActive ? 0x08 : 0)
  );
  int16_t rssi = cachedWifiRssi;
  if (rssi < -127) rssi = -127;
  if (rssi > 127) rssi = 127;
  rtcBreadcrumb.wifiRssi = static_cast<int8_t>(rssi);
  rtcBreadcrumb.pendingState = static_cast<uint8_t>(pendingState);
  rtcBreadcrumb.checksum = computeBreadcrumbChecksum(rtcBreadcrumb);
}

void setLoggerStage(uint8_t coreId, BreadcrumbStage stage) {
  uint8_t s = static_cast<uint8_t>(stage);
  portENTER_CRITICAL(&logDataMux);
  if (coreId == 0) {
    core0Stage = s;
    rtcBreadcrumb.core0Stage = s;
  } else {
    core1Stage = s;
    rtcBreadcrumb.core1Stage = s;
  }
  if (rtcBreadcrumb.magic == BREADCRUMB_MAGIC) {
    rtcBreadcrumb.checksum = computeBreadcrumbChecksum(rtcBreadcrumb);
  }
  portEXIT_CRITICAL(&logDataMux);
}

void setLoggerSafetyStackFree(uint32_t freeBytes) {
  if (freeBytes == 0) return;
  uint32_t cur = safetyStackMinBytes;
  if (cur == 0 || freeBytes < cur) {
    safetyStackMinBytes = freeBytes;
  }
  if (!stackLowLatched && freeBytes < STACK_LOW_WARN_BYTES) {
    stackLowLatched = true;
    char msg[96];
    snprintf(msg, sizeof(msg), "doorSafetyTask stack_min=%lu B (<%lu B)",
      static_cast<unsigned long>(freeBytes),
      static_cast<unsigned long>(STACK_LOW_WARN_BYTES));
    recordTraceEvent(TRACE_INVARIANT, "STK_LOW", static_cast<int32_t>(freeBytes), 0);
    logSystemEvent(LOG_WARN, "STACK_LOW", msg);
  }
}

void recordTraceEvent(TraceKind kind, const char* tag, int32_t detailA, int32_t detailB) {
  uint32_t nowMs = millis();
  const char* safeTag = (tag != nullptr && tag[0] != '\0') ? tag : "EV";

  portENTER_CRITICAL(&logDataMux);
  TraceEntry& slot = traceRing[traceTail];
  slot.uptimeMs = nowMs;
  slot.kind = static_cast<uint8_t>(kind);
  strncpy(slot.tag, safeTag, sizeof(slot.tag) - 1);
  slot.tag[sizeof(slot.tag) - 1] = '\0';
  slot.detailA = detailA;
  slot.detailB = detailB;
  traceTail = (traceTail + 1) % TRACE_RING_CAPACITY;
  if (traceCount < TRACE_RING_CAPACITY) {
    traceCount++;
  }
  portEXIT_CRITICAL(&logDataMux);
}

static void saveMetaToNVS() {
  Preferences prefs;
  if (!prefs.begin(LOG_NVS_NAMESPACE, false)) {
    return;
  }
  if (prefs.getUInt("boot_cnt", 0) != bootCount) prefs.putUInt("boot_cnt", bootCount);
  if (prefs.getUInt("next_id", 0) != nextEventId) prefs.putUInt("next_id", nextEventId);
  if (prefs.getUInt("err_cnt", 0) != errorCount) prefs.putUInt("err_cnt", errorCount);
  if (prefs.getUInt("warn_cnt", 0) != warningCount) prefs.putUInt("warn_cnt", warningCount);
  if (prefs.getUInt("drop_cnt", 0) != droppedCount) prefs.putUInt("drop_cnt", droppedCount);
  if (prefs.getUInt("age_s", 0) != persistedAgeSec) prefs.putUInt("age_s", persistedAgeSec);
  if (prefs.getUInt("reset_ep", 0) != lastResetEpoch) prefs.putUInt("reset_ep", lastResetEpoch);
  prefs.end();
}

static void ensureLogDirectory() {
  if (fsReady && !LittleFS.exists(LOG_DIR)) {
    LittleFS.mkdir(LOG_DIR);
  }
}

static size_t getFileSizeSafe(const char* path) {
  if (!fsReady || !LittleFS.exists(path)) return 0;
  File f = LittleFS.open(path, "r");
  if (!f) return 0;
  size_t sz = f.size();
  f.close();
  return sz;
}

static void rotateIfNeeded(const char* activePath, const char* prevPath, size_t maxBytes) {
  if (!fsReady) return;
  size_t totalBytes = LittleFS.totalBytes();
  size_t usedBytes = LittleFS.usedBytes();
  if (totalBytes > 0 && usedBytes < totalBytes && (totalBytes - usedBytes) < 8192 && LittleFS.exists(prevPath)) {
    LittleFS.remove(prevPath);
  }
  if (getFileSizeSafe(activePath) < maxBytes) return;
  if (LittleFS.exists(prevPath)) {
    LittleFS.remove(prevPath);
  }
  LittleFS.rename(activePath, prevPath);
}

static void escapeJsonInto(char* dst, size_t dstSize, const char* src) {
  if (dstSize == 0) return;
  if (!src) {
    dst[0] = '\0';
    return;
  }
  size_t out = 0;
  for (size_t i = 0; src[i] != '\0' && out + 1 < dstSize; ++i) {
    unsigned char c = static_cast<unsigned char>(src[i]);
    const char* esc = nullptr;
    if (c == '"') esc = "\\\"";
    else if (c == '\\') esc = "\\\\";
    else if (c == '\n') esc = "\\n";
    else if (c == '\r') esc = "\\r";
    else if (c == '\t') esc = "\\t";

    if (esc != nullptr) {
      if (out + 2 >= dstSize) break;
      dst[out++] = esc[0];
      dst[out++] = esc[1];
    } else if (c < 0x20) {
      if (out + 6 >= dstSize) break;
      int written = snprintf(dst + out, dstSize - out, "\\u%04x", c);
      if (written > 0) out += static_cast<size_t>(written);
    } else {
      dst[out++] = static_cast<char>(c);
    }
  }
  dst[out] = '\0';
}

static bool isWifiEventCode(const char* code) {
  return (code != nullptr && strncmp(code, "WIFI_", 5) == 0);
}

static RawSensorSnapshot captureRawSensorSnapshot() {
  RawSensorSnapshot snap;
  memset(&snap, 0, sizeof(snap));

  // Always sample raw hardware pins directly before any lock wait
  snap.rawOpenPin = static_cast<uint8_t>(digitalRead(OPEN_SENSOR_PIN) ? 1 : 0);
  snap.rawClosedPin = static_cast<uint8_t>(digitalRead(CLOSED_SENSOR_PIN) ? 1 : 0);
  snap.rawRelayPin = static_cast<uint8_t>(digitalRead(RELAY_PIN) ? 1 : 0);
  snap.freeHeap = ESP.getFreeHeap();
  snap.minFreeHeap = ESP.getMinFreeHeap();
  snap.wifiRssi = cachedWifiRssi;

  DoorStateLock lock(pdMS_TO_TICKS(5));
  snap.lockAcquired = lock.acquired;
  if (lock.acquired) {
    snap.debouncedOpen = realOpenSensor;
    snap.debouncedClosed = realClosedSensor;
    snap.lastReadOpen = lastReadingOpen;
    snap.lastReadClosed = lastReadingClosed;
    snap.state = static_cast<uint8_t>(currentState);
    snap.prevState = static_cast<uint8_t>(previousState);
    snap.lastDir = static_cast<uint8_t>(lastCommandedDirection);
    snap.posPct = calculateCurrentPosition();
    snap.cycleIdx = openerCycleIndex;
    snap.relayActive = relayActive;
    snap.pendingState = static_cast<uint8_t>(pendingState);
    snap.pendingPulses = static_cast<int8_t>(pendingPulsesCount);
    snap.unseated = switchUnseated;
    snap.faultMask = (obstacleWarning ? 0x01 : 0) |
                     (sensorFault ? 0x02 : 0) |
                     (sensorTimeoutError ? 0x04 : 0) |
                     (failedToMove ? 0x08 : 0) |
                     (midTrackStall ? 0x10 : 0) |
                     (switchUnseated ? 0x20 : 0);
    snap.openDurationMs = static_cast<uint32_t>(openDurationMs);
    snap.closeDurationMs = static_cast<uint32_t>(closeDurationMs);
  } else {
    snap.state = static_cast<uint8_t>(currentState);
    snap.prevState = static_cast<uint8_t>(previousState);
    snap.relayActive = relayActive;
    snap.cycleIdx = openerCycleIndex;
  }

  return snap;
}

static bool appendLine(const char* path, const char* line) {
  File f = LittleFS.open(path, "a");
  if (!f) return false;
  size_t len = strlen(line);
  size_t written = f.write(reinterpret_cast<const uint8_t*>(line), len);
  f.close();
  return (written == len);
}

static bool preHistoryHasDoorActivity(const QueuedLogRecord& rec) {
  if (rec.preCount <= 1) return false;
  const SensorHistorySample& base = rec.preHistory[0];
  for (uint16_t i = 1; i < rec.preCount; ++i) {
    const SensorHistorySample& s = rec.preHistory[i];
    if (s.pinBits != base.pinBits ||
        s.statePacked != base.statePacked ||
        s.pendingPacked != base.pendingPacked ||
        s.posPct != base.posPct ||
        s.faultMask != base.faultMask ||
        s.reason != HIST_HEARTBEAT) {
      return true;
    }
  }
  return false;
}

static bool appendSensorRecord(uint32_t eventId, const QueuedLogRecord& rec) {
  File f = LittleFS.open(SENSORS_ACTIVE_PATH, "a");
  if (!f) return false;

  // Compact unchanged idle heartbeats ONLY for routine WIFI_* warnings with zero door activity
  // so Wi-Fi blips do not rotate out real door/sensor/logic diagnostic records.
  bool compactIdle = isWifiEventCode(rec.code) && rec.level == LOG_WARN && !preHistoryHasDoorActivity(rec);
  uint16_t emittedCount = 0;
  uint16_t keepMaskIdx[LOG_PRETRIGGER_MAX_SAMPLES];
  if (compactIdle && rec.preCount > 0) {
    size_t lastKept = 0;
    for (uint16_t i = 0; i < rec.preCount; ++i) {
      const SensorHistorySample& s = rec.preHistory[i];
      bool keep = (i == 0 || i + 1 == rec.preCount);
      if (!keep) {
        const SensorHistorySample& prev = rec.preHistory[lastKept];
        int rssiDelta = abs(static_cast<int>(s.wifiRssi) - static_cast<int>(prev.wifiRssi));
        bool rssiEdge = ((s.wifiRssi == 0) != (prev.wifiRssi == 0)) || (rssiDelta >= 3);
        uint32_t gapMs = static_cast<uint32_t>(s.uptimeMs - prev.uptimeMs);
        if (s.pinBits != prev.pinBits ||
            s.statePacked != prev.statePacked ||
            s.pendingPacked != prev.pendingPacked ||
            s.posPct != prev.posPct ||
            s.faultMask != prev.faultMask ||
            s.reason != HIST_HEARTBEAT ||
            rssiEdge ||
            gapMs >= WIFI_IDLE_HEARTBEAT_KEEP_MS) {
          keep = true;
        }
      }
      if (keep) {
        keepMaskIdx[emittedCount++] = i;
        lastKept = i;
      }
    }
  } else {
    for (uint16_t i = 0; i < rec.preCount; ++i) {
      keepMaskIdx[emittedCount++] = i;
    }
  }

  static char escHdrCode[64];
  escapeJsonInto(escHdrCode, sizeof(escHdrCode), rec.code);
  static char headerBuf[1280];
  int hdrLen = snprintf(headerBuf, sizeof(headerBuf),
    "{\"event_id\":%lu,\"boot\":%lu,\"uptime_s\":%lu,\"epoch_s\":%lu,\"code\":\"%s\","
    "\"raw_open_pin\":%u,\"raw_closed_pin\":%u,\"raw_relay_pin\":%u,"
    "\"debounced_open\":%s,\"debounced_closed\":%s,"
    "\"last_read_open\":%s,\"last_read_closed\":%s,\"lock_ok\":%s,"
    "\"state\":\"%s\",\"prev_state\":\"%s\",\"last_dir\":\"%s\","
    "\"pos_pct\":%u,\"cycle_idx\":%u,\"relay_active\":%s,"
    "\"pending_state\":\"%s\",\"pending_pulses\":%d,\"unseated\":%s,"
    "\"fault_mask\":%u,\"open_ms\":%lu,\"close_ms\":%lu,"
    "\"free_heap\":%lu,\"min_heap\":%lu,\"wifi_rssi\":%d,"
    "\"pre_window_s\":%lu,\"pre_raw_count\":%u,\"pre_sample_count\":%u,"
    "\"pre_schema\":[\"dt_ms\",\"raw_o\",\"raw_c\",\"raw_r\",\"deb_o\",\"deb_c\",\"last_o\",\"last_c\",\"rly\",\"st\",\"prev\",\"pend\",\"pcnt\",\"pos\",\"flts\",\"rsn\",\"rssi\"],"
    "\"pre_samples\":[",
    static_cast<unsigned long>(eventId),
    static_cast<unsigned long>(bootCount),
    static_cast<unsigned long>(rec.uptimeSec),
    static_cast<unsigned long>(rec.epochSec),
    escHdrCode,
    static_cast<unsigned int>(rec.snap.rawOpenPin),
    static_cast<unsigned int>(rec.snap.rawClosedPin),
    static_cast<unsigned int>(rec.snap.rawRelayPin),
    rec.snap.debouncedOpen ? "true" : "false",
    rec.snap.debouncedClosed ? "true" : "false",
    rec.snap.lastReadOpen ? "true" : "false",
    rec.snap.lastReadClosed ? "true" : "false",
    rec.snap.lockAcquired ? "true" : "false",
    getDebugString(static_cast<DoorState>(rec.snap.state)),
    getDebugString(static_cast<DoorState>(rec.snap.prevState)),
    getDebugString(static_cast<DoorState>(rec.snap.lastDir)),
    static_cast<unsigned int>(rec.snap.posPct),
    static_cast<unsigned int>(rec.snap.cycleIdx),
    rec.snap.relayActive ? "true" : "false",
    getDebugString(static_cast<DoorState>(rec.snap.pendingState)),
    static_cast<int>(rec.snap.pendingPulses),
    rec.snap.unseated ? "true" : "false",
    static_cast<unsigned int>(rec.snap.faultMask),
    static_cast<unsigned long>(rec.snap.openDurationMs),
    static_cast<unsigned long>(rec.snap.closeDurationMs),
    static_cast<unsigned long>(rec.snap.freeHeap),
    static_cast<unsigned long>(rec.snap.minFreeHeap),
    static_cast<int>(rec.snap.wifiRssi),
    LOG_PRETRIGGER_WINDOW_SEC,
    static_cast<unsigned int>(rec.preCount),
    static_cast<unsigned int>(emittedCount)
  );

  bool ok = (hdrLen > 0 && static_cast<size_t>(hdrLen) < sizeof(headerBuf));
  if (ok) {
    ok = (f.write(reinterpret_cast<const uint8_t*>(headerBuf), static_cast<size_t>(hdrLen)) == static_cast<size_t>(hdrLen));
  }

  char tupleBuf[96];
  for (uint16_t k = 0; ok && k < emittedCount; ++k) {
    const SensorHistorySample& s = rec.preHistory[keepMaskIdx[k]];
    uint32_t ageMs = elapsedSinceMs(rec.uptimeMs, s.uptimeMs);
    int tLen = snprintf(tupleBuf, sizeof(tupleBuf),
      "%s[-%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%d]",
      (k > 0) ? "," : "",
      static_cast<unsigned long>(ageMs),
      static_cast<unsigned int>(s.pinBits & 0x01),
      static_cast<unsigned int>((s.pinBits >> 1) & 0x01),
      static_cast<unsigned int>((s.pinBits >> 2) & 0x01),
      static_cast<unsigned int>((s.pinBits >> 3) & 0x01),
      static_cast<unsigned int>((s.pinBits >> 4) & 0x01),
      static_cast<unsigned int>((s.pinBits >> 5) & 0x01),
      static_cast<unsigned int>((s.pinBits >> 6) & 0x01),
      static_cast<unsigned int>((s.pinBits >> 7) & 0x01),
      static_cast<unsigned int>(s.statePacked & 0x07),
      static_cast<unsigned int>((s.statePacked >> 3) & 0x07),
      static_cast<unsigned int>(s.pendingPacked & 0x07),
      static_cast<unsigned int>((s.pendingPacked >> 3) & 0x07),
      static_cast<unsigned int>(s.posPct),
      static_cast<unsigned int>(s.faultMask),
      static_cast<unsigned int>(s.reason),
      static_cast<int>(s.wifiRssi)
    );
    if (tLen <= 0 || static_cast<size_t>(tLen) >= sizeof(tupleBuf) ||
        f.write(reinterpret_cast<const uint8_t*>(tupleBuf), static_cast<size_t>(tLen)) != static_cast<size_t>(tLen)) {
      ok = false;
    }
  }

  // Embed recent RAM flight-recorder trace on non-Wi-Fi events and all errors
  bool embedTrace = (rec.traceCount > 0) && (!isWifiEventCode(rec.code) || rec.level == LOG_ERROR);
  if (ok && embedTrace) {
    static const char traceHdr[] = "],\"trace_schema\":[\"dt_ms\",\"kind\",\"tag\",\"a\",\"b\"],\"trace\":[";
    ok = (f.write(reinterpret_cast<const uint8_t*>(traceHdr), sizeof(traceHdr) - 1) == (sizeof(traceHdr) - 1));
    char trBuf[96];
    for (uint8_t i = 0; ok && i < rec.traceCount; ++i) {
      const TraceEntry& te = rec.traceEntries[i];
      uint32_t ageMs = elapsedSinceMs(rec.uptimeMs, te.uptimeMs);
      char escTag[28];
      escapeJsonInto(escTag, sizeof(escTag), te.tag);
      int n = snprintf(trBuf, sizeof(trBuf),
        "%s[-%lu,\"%s\",\"%s\",%ld,%ld]",
        (i > 0) ? "," : "",
        static_cast<unsigned long>(ageMs),
        traceKindToString(te.kind),
        escTag,
        static_cast<long>(te.detailA),
        static_cast<long>(te.detailB)
      );
      if (n <= 0 || static_cast<size_t>(n) >= sizeof(trBuf) ||
          f.write(reinterpret_cast<const uint8_t*>(trBuf), static_cast<size_t>(n)) != static_cast<size_t>(n)) {
        ok = false;
      }
    }
  }

  if (ok) {
    static const char trailer[] = "]}\n";
    ok = (f.write(reinterpret_cast<const uint8_t*>(trailer), sizeof(trailer) - 1) == (sizeof(trailer) - 1));
  }

  f.close();
  return ok;
}

static bool popQueuedRecord(QueuedLogRecord& outRec, uint32_t& outDrops) {
  bool popped = false;
  portENTER_CRITICAL(&logDataMux);
  if (queueCount > 0) {
    outRec = logQueue[queueHead];
    queueHead = (queueHead + 1) % LOG_QUEUE_CAPACITY;
    queueCount--;
    popped = true;
  }
  outDrops = pendingDrops;
  pendingDrops = 0;
  portEXIT_CRITICAL(&logDataMux);
  return popped;
}

static void flushRecordsLocked(size_t maxRecords) {
  if (!fsReady || isFirmwareUpdating()) return;
  ensureLogDirectory();

  bool metaDirty = false;
  size_t processed = 0;
  uint32_t newDrops = 0;

  while (processed < maxRecords && popQueuedRecord(flushScratchRec, newDrops)) {
    if (newDrops > 0) {
      droppedCount += newDrops;
      newDrops = 0;
      metaDirty = true;
    }

    uint32_t eventId = nextEventId++;
    const char* levelStr = (flushScratchRec.level == LOG_ERROR) ? "ERROR" : "WARN";
    static char escCode[64];
    static char escMsg[360];
    escapeJsonInto(escCode, sizeof(escCode), flushScratchRec.code);
    escapeJsonInto(escMsg, sizeof(escMsg), flushScratchRec.message);

    static char eventLine[672];
    int evLen = snprintf(eventLine, sizeof(eventLine),
      "{\"id\":%lu,\"boot\":%lu,\"uptime_s\":%lu,\"epoch_s\":%lu,"
      "\"level\":\"%s\",\"code\":\"%s\",\"msg\":\"%s\","
      "\"state\":\"%s\",\"pos_pct\":%u,\"suppressed\":%lu,\"pre_samples\":%u}\n",
      static_cast<unsigned long>(eventId),
      static_cast<unsigned long>(bootCount),
      static_cast<unsigned long>(flushScratchRec.uptimeSec),
      static_cast<unsigned long>(flushScratchRec.epochSec),
      levelStr,
      escCode,
      escMsg,
      getDebugString(static_cast<DoorState>(flushScratchRec.snap.state)),
      static_cast<unsigned int>(flushScratchRec.snap.posPct),
      static_cast<unsigned long>(flushScratchRec.suppressed),
      static_cast<unsigned int>(flushScratchRec.preCount)
    );

    rotateIfNeeded(EVENTS_ACTIVE_PATH, EVENTS_PREV_PATH, LOG_EVENTS_MAX_BYTES);
    rotateIfNeeded(SENSORS_ACTIVE_PATH, SENSORS_PREV_PATH, LOG_SENSORS_MAX_BYTES);

    bool evOk = (evLen > 0 && static_cast<size_t>(evLen) < sizeof(eventLine)) &&
                appendLine(EVENTS_ACTIVE_PATH, eventLine);
    bool snOk = appendSensorRecord(eventId, flushScratchRec);
    if (evOk) {
      if (flushScratchRec.level == LOG_ERROR) errorCount++;
      else warningCount++;
    }
    if (!evOk || !snOk) {
      droppedCount++;
    }
    metaDirty = true;
    processed++;
  }

  uint32_t remainingDrops = 0;
  portENTER_CRITICAL(&logDataMux);
  remainingDrops = pendingDrops;
  pendingDrops = 0;
  portEXIT_CRITICAL(&logDataMux);
  if (remainingDrops > 0) {
    droppedCount += remainingDrops;
    metaDirty = true;
  }

  if (metaDirty) {
    uint32_t up = getUptimeSec();
    if (up >= lastClockCheckpointSec) {
      persistedAgeSec += (up - lastClockCheckpointSec);
      lastClockCheckpointSec = up;
    }
    saveMetaToNVS();
  }
}

void initEventLogger() {
  if (logFsMutex == NULL) {
    logFsMutex = xSemaphoreCreateMutex();
  }

  bootResetReasonCode = static_cast<uint8_t>(esp_reset_reason());
  memset(dedupSlots, 0, sizeof(dedupSlots));

  // Preserve previous boot's RTC crash breadcrumb before overwriting it for this boot
  if (rtcBreadcrumb.magic == BREADCRUMB_MAGIC &&
      rtcBreadcrumb.checksum == computeBreadcrumbChecksum(rtcBreadcrumb)) {
    prevCrashBreadcrumb = rtcBreadcrumb;
    prevCrashValid = isAbnormalReset(bootResetReasonCode);
  } else {
    memset(&prevCrashBreadcrumb, 0, sizeof(prevCrashBreadcrumb));
    prevCrashValid = false;
  }

  Preferences prefs;
  if (prefs.begin(LOG_NVS_NAMESPACE, true)) {
    bootCount = prefs.getUInt("boot_cnt", 0) + 1;
    nextEventId = prefs.getUInt("next_id", 1);
    if (nextEventId == 0) nextEventId = 1;
    errorCount = prefs.getUInt("err_cnt", 0);
    warningCount = prefs.getUInt("warn_cnt", 0);
    droppedCount = prefs.getUInt("drop_cnt", 0);
    persistedAgeSec = prefs.getUInt("age_s", 0);
    lastResetEpoch = prefs.getUInt("reset_ep", 0);
    prefs.end();
  } else {
    bootCount = 1;
  }

  lastClockCheckpointSec = getUptimeSec();
  fsReady = LittleFS.begin(true);
  if (fsReady) {
    ensureLogDirectory();
    Serial.printf("[Logger] LittleFS ready (%u / %u bytes used). Boot #%lu (reset=%u:%s).\n",
      static_cast<unsigned int>(LittleFS.usedBytes()),
      static_cast<unsigned int>(LittleFS.totalBytes()),
      static_cast<unsigned long>(bootCount),
      static_cast<unsigned int>(bootResetReasonCode),
      getResetReasonString(bootResetReasonCode));
  } else {
    Serial.println("[Logger] ERROR: LittleFS mount failed. Persistent logging disabled.");
  }

  saveMetaToNVS();

  uint32_t initNowMs = millis();
  portENTER_CRITICAL(&logDataMux);
  core0BeatMs = 0;
  core1BeatMs = initNowMs;
  core0MaxGapMs = 0;
  core1MaxGapMs = 0;
  core0Stage = STAGE_IDLE;
  core1Stage = STAGE_IDLE;
  refreshBreadcrumbSnapshotLocked(initNowMs);
  portEXIT_CRITICAL(&logDataMux);

  if (persistedAgeSec >= LOG_RESET_INTERVAL_SEC) {
    resetEventLogs(true);
  }

  recordTraceEvent(TRACE_STATE, "BOOT", static_cast<int32_t>(bootResetReasonCode), static_cast<int32_t>(currentState));
  if (isAbnormalReset(bootResetReasonCode)) {
    char msg[176];
    if (prevCrashValid) {
      snprintf(msg, sizeof(msg),
        "reason=%u(%s) boot=%lu prev_up=%lums c0=%s(gap=%lu) c1=%s(gap=%lu) st=%u pos=%u%% flt=0x%02X pin=0x%02X rssi=%d",
        static_cast<unsigned int>(bootResetReasonCode),
        getResetReasonString(bootResetReasonCode),
        static_cast<unsigned long>(bootCount),
        static_cast<unsigned long>(prevCrashBreadcrumb.uptimeMs),
        getBreadcrumbStageString(prevCrashBreadcrumb.core0Stage),
        static_cast<unsigned long>(prevCrashBreadcrumb.core0MaxGapMs),
        getBreadcrumbStageString(prevCrashBreadcrumb.core1Stage),
        static_cast<unsigned long>(prevCrashBreadcrumb.core1MaxGapMs),
        static_cast<unsigned int>(prevCrashBreadcrumb.state),
        static_cast<unsigned int>(prevCrashBreadcrumb.posPct),
        static_cast<unsigned int>(prevCrashBreadcrumb.faultMask),
        static_cast<unsigned int>(prevCrashBreadcrumb.pinBits),
        static_cast<int>(prevCrashBreadcrumb.wifiRssi));
    } else {
      snprintf(msg, sizeof(msg), "reason=%u(%s) boot=%lu heap=%lu min_heap=%lu",
        static_cast<unsigned int>(bootResetReasonCode),
        getResetReasonString(bootResetReasonCode),
        static_cast<unsigned long>(bootCount),
        static_cast<unsigned long>(ESP.getFreeHeap()),
        static_cast<unsigned long>(ESP.getMinFreeHeap()));
    }
    logSystemEvent(LOG_ERROR, "BOOT_ABNORMAL", msg);
  }
}

static void checkLogicInvariants(uint32_t nowMs) {
  uint16_t nextMask = 0;
  uint16_t triggerBit = 0;
  LogLevel triggerLevel = LOG_ERROR;
  const char* triggerCode = "LOGIC_INVARIANT";
  char triggerMsg[144] = {0};

  if (static_cast<uint8_t>(currentState) > STATE_STOPPED || static_cast<uint8_t>(previousState) > STATE_STOPPED) {
    nextMask |= 0x0001;
    if (!(invariantActiveMask & 0x0001)) {
      triggerBit = 0x0001;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_STATE_RANGE curr=%u prev=%u",
        static_cast<unsigned int>(currentState), static_cast<unsigned int>(previousState));
    }
  }
  if (pendingPulsesCount < 0 || pendingPulsesCount > 2 || (pendingState == STATE_UNKNOWN && pendingPulsesCount > 0)) {
    nextMask |= 0x0002;
    if (!triggerBit && !(invariantActiveMask & 0x0002)) {
      triggerBit = 0x0002;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_PENDING_RANGE pend=%u cnt=%d",
        static_cast<unsigned int>(pendingState), pendingPulsesCount);
    }
  }
  if (relayActive && (static_cast<uint32_t>(nowMs - relayTriggerTime) > RELAY_PRESS_TIME + 500UL)) {
    nextMask |= 0x0004;
    if (!triggerBit && !(invariantActiveMask & 0x0004)) {
      triggerBit = 0x0004;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_RELAY_STUCK held=%lums",
        static_cast<unsigned long>(static_cast<uint32_t>(nowMs - relayTriggerTime)));
    }
  }
  if (currentPositionPct > 100 || startPositionPct > 100) {
    nextMask |= 0x0008;
    if (!triggerBit && !(invariantActiveMask & 0x0008)) {
      triggerBit = 0x0008;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_POS_RANGE pos=%u start=%u",
        static_cast<unsigned int>(currentPositionPct), static_cast<unsigned int>(startPositionPct));
    }
  }
  if (realClosedSensor && realOpenSensor && (currentState == STATE_OPENING || currentState == STATE_CLOSING)) {
    nextMask |= 0x0010;
    if (!triggerBit && !(invariantActiveMask & 0x0010)) {
      triggerBit = 0x0010;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_DUAL_SENSOR_MOVING st=%u",
        static_cast<unsigned int>(currentState));
    }
  }
  if ((currentState == STATE_OPENING || currentState == STATE_CLOSING) &&
      (static_cast<uint32_t>(nowMs - lastStateChangeTime) > MOVEMENT_TIMEOUT + 2000UL)) {
    nextMask |= 0x0020;
    if (!triggerBit && !(invariantActiveMask & 0x0020)) {
      triggerBit = 0x0020;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_TIMEOUT_LEAK st=%u elapsed=%lums",
        static_cast<unsigned int>(currentState),
        static_cast<unsigned long>(static_cast<uint32_t>(nowMs - lastStateChangeTime)));
    }
  }
  if (((currentState == STATE_CLOSED && !realClosedSensor) ||
       (currentState == STATE_OPEN && !realOpenSensor)) &&
      (static_cast<uint32_t>(nowMs - lastStateChangeTime) > 1000UL)) {
    nextMask |= 0x0040;
    if (!triggerBit && !(invariantActiveMask & 0x0040)) {
      triggerBit = 0x0040;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_ENDPOINT_DRIFT st=%u o=%u c=%u",
        static_cast<unsigned int>(currentState),
        realOpenSensor ? 1U : 0U,
        realClosedSensor ? 1U : 0U);
    }
  }
  uint32_t minHeap = ESP.getMinFreeHeap();
  if (minHeap > 0 && minHeap < HEAP_LOW_WARN_BYTES) {
    nextMask |= 0x0080;
    if (!triggerBit && !(invariantActiveMask & 0x0080)) {
      triggerBit = 0x0080;
      triggerLevel = LOG_WARN;
      triggerCode = "HEAP_LOW";
      snprintf(triggerMsg, sizeof(triggerMsg), "min_heap=%lu free_heap=%lu",
        static_cast<unsigned long>(minHeap),
        static_cast<unsigned long>(ESP.getFreeHeap()));
    }
  }
  if (((currentState == STATE_STOPPED || currentState == STATE_UNKNOWN) &&
       (realClosedSensor != realOpenSensor)) &&
      (static_cast<uint32_t>(nowMs - lastStateChangeTime) > 3000UL)) {
    nextMask |= 0x0100;
    if (!triggerBit && !(invariantActiveMask & 0x0100)) {
      triggerBit = 0x0100;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_SWITCH_UNRESOLVED st=%u o=%u c=%u",
        static_cast<unsigned int>(currentState),
        realOpenSensor ? 1U : 0U,
        realClosedSensor ? 1U : 0U);
    }
  }
  if ((currentState == STATE_OPENING || currentState == STATE_CLOSING) &&
      activeFlightStartTime == 0 &&
      (static_cast<uint32_t>(nowMs - lastStateChangeTime) > 1000UL)) {
    nextMask |= 0x0200;
    if (!triggerBit && !(invariantActiveMask & 0x0200)) {
      triggerBit = 0x0200;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_FLIGHT_START_ZERO st=%u",
        static_cast<unsigned int>(currentState));
    }
  }
  if (openDurationMs < MIN_TRAVEL_TIME_MS || openDurationMs > MAX_TRAVEL_TIME_MS ||
      closeDurationMs < MIN_TRAVEL_TIME_MS || closeDurationMs > MAX_TRAVEL_TIME_MS) {
    nextMask |= 0x0400;
    if (!triggerBit && !(invariantActiveMask & 0x0400)) {
      triggerBit = 0x0400;
      snprintf(triggerMsg, sizeof(triggerMsg), "INV_CAL_BOUNDS open=%lu close=%lu",
        static_cast<unsigned long>(openDurationMs),
        static_cast<unsigned long>(closeDurationMs));
    }
  }

  // Only latch bits that were already latched OR actually fired this tick so simultaneous faults are never swallowed
  invariantActiveMask = static_cast<uint16_t>((invariantActiveMask & nextMask) | triggerBit);
  if (triggerBit != 0) {
    if (triggerLevel == LOG_ERROR) {
      invariantFaultCount = invariantFaultCount + 1;
      recordTraceEvent(TRACE_INVARIANT, "INV_FAIL", static_cast<int32_t>(triggerBit), static_cast<int32_t>(currentState));
    }
    logSystemEvent(triggerLevel, triggerCode, triggerMsg);
  }
}

void recordSensorHistoryTick() {
  uint32_t nowMs = millis();

  uint8_t rawOpenNow = (digitalRead(OPEN_SENSOR_PIN) ? 1 : 0);
  uint8_t rawClosedNow = (digitalRead(CLOSED_SENSOR_PIN) ? 1 : 0);

  SensorHistorySample sample;
  sample.uptimeMs = nowMs;
  sample.pinBits = static_cast<uint8_t>(
    rawOpenNow |
    (rawClosedNow << 1) |
    (digitalRead(RELAY_PIN) ? 0x04 : 0) |
    (realOpenSensor ? 0x08 : 0) |
    (realClosedSensor ? 0x10 : 0) |
    (lastReadingOpen ? 0x20 : 0) |
    (lastReadingClosed ? 0x40 : 0) |
    (relayActive ? 0x80 : 0)
  );
  sample.statePacked = static_cast<uint8_t>(
    (static_cast<uint8_t>(currentState) & 0x07) |
    ((static_cast<uint8_t>(previousState) & 0x07) << 3) |
    ((openerCycleIndex & 0x03) << 6)
  );
  uint8_t clampedPulses = (pendingPulsesCount < 0) ? 0 : (pendingPulsesCount > 7 ? 7 : static_cast<uint8_t>(pendingPulsesCount));
  sample.pendingPacked = static_cast<uint8_t>(
    (static_cast<uint8_t>(pendingState) & 0x07) |
    ((clampedPulses & 0x07) << 3) |
    (switchUnseated ? 0x40 : 0)
  );
  sample.posPct = calculateCurrentPosition();
  sample.faultMask = static_cast<uint8_t>(
    (obstacleWarning ? 0x01 : 0) |
    (sensorFault ? 0x02 : 0) |
    (sensorTimeoutError ? 0x04 : 0) |
    (failedToMove ? 0x08 : 0) |
    (midTrackStall ? 0x10 : 0) |
    (switchUnseated ? 0x20 : 0)
  );
  sample.reason = HIST_HEARTBEAT;
  sample.wifiRssi = cachedWifiRssi;

  bool isMoving = (currentState == STATE_OPENING || currentState == STATE_CLOSING);
  uint32_t heartbeatMs = isMoving ? LOG_HIST_MOVING_HEARTBEAT_MS : LOG_HIST_IDLE_HEARTBEAT_MS;

  portENTER_CRITICAL(&logDataMux);
  if (hasPrevRawPins) {
    if (rawOpenNow != prevRawOpenPin) {
      openPinBounceCount++;
      if (lastRawOpenEdgeMs != 0 && static_cast<uint32_t>(nowMs - lastRawOpenEdgeMs) < PIN_CHATTER_WINDOW_MS) {
        openPinChatterCount++;
      }
      lastRawOpenEdgeMs = nowMs;
    }
    if (rawClosedNow != prevRawClosedPin) {
      closedPinBounceCount++;
      if (lastRawClosedEdgeMs != 0 && static_cast<uint32_t>(nowMs - lastRawClosedEdgeMs) < PIN_CHATTER_WINDOW_MS) {
        closedPinChatterCount++;
      }
      lastRawClosedEdgeMs = nowMs;
    }
  } else {
    hasPrevRawPins = true;
  }
  prevRawOpenPin = rawOpenNow;
  prevRawClosedPin = rawClosedNow;

  bool shouldRecord = false;
  if (!hasLastHistSample) {
    sample.reason = HIST_HEARTBEAT;
    shouldRecord = true;
  } else {
    bool stateOrRelayChanged = (sample.statePacked != lastHistSample.statePacked) ||
                               (sample.pendingPacked != lastHistSample.pendingPacked) ||
                               (sample.faultMask != lastHistSample.faultMask) ||
                               ((sample.pinBits & 0x80) != (lastHistSample.pinBits & 0x80));
    bool debounceChanged = ((sample.pinBits & 0x18) != (lastHistSample.pinBits & 0x18));
    bool rawPinChanged = ((sample.pinBits & 0x07) != (lastHistSample.pinBits & 0x07));
    uint32_t sinceLastMs = static_cast<uint32_t>(nowMs - lastHistSample.uptimeMs);

    if (stateOrRelayChanged) {
      sample.reason = HIST_STATE_OR_RELAY;
      shouldRecord = true;
    } else if (debounceChanged) {
      sample.reason = HIST_DEBOUNCE_EDGE;
      shouldRecord = true;
    } else if (rawPinChanged && static_cast<uint32_t>(nowMs - lastRawPinEdgeMs) >= LOG_HIST_RAW_PIN_MIN_MS) {
      sample.reason = HIST_RAW_PIN_EDGE;
      lastRawPinEdgeMs = nowMs;
      shouldRecord = true;
    } else if (sinceLastMs >= heartbeatMs) {
      sample.reason = HIST_HEARTBEAT;
      shouldRecord = true;
    }
  }

  if (shouldRecord) {
    historyRing[histTail] = sample;
    histTail = (histTail + 1) % SENSOR_HISTORY_CAPACITY;
    if (histCount < SENSOR_HISTORY_CAPACITY) {
      histCount++;
    }
    lastHistSample = sample;
    hasLastHistSample = true;
  }

  // Update Core 0 heartbeat, max jitter gap, and watch for Core 1 hangs
  uint32_t prevC0 = core0BeatMs;
  uint32_t c0Gap = 0;
  uint32_t c1Age = 0;
  uint8_t c1StgSnap = core1Stage;
  core0BeatMs = nowMs;
  if (prevC0 != 0) {
    c0Gap = elapsedSinceMs(nowMs, prevC0);
    if (nowMs > 5000UL && c0Gap > core0MaxGapMs) {
      core0MaxGapMs = c0Gap;
    }
  }
  uint32_t c1Snap = core1BeatMs;
  if (c1Snap != 0) {
    c1Age = elapsedSinceMs(nowMs, c1Snap);
  }
  refreshBreadcrumbSnapshotLocked(nowMs);
  portEXIT_CRITICAL(&logDataMux);

  if (!isFirmwareUpdating() && nowMs > 5000UL) {
    if (c0Gap >= CORE0_SOFT_STALL_MS &&
        (lastCore0SoftWarnMs == 0 || static_cast<uint32_t>(nowMs - lastCore0SoftWarnMs) >= STALL_WARN_COOLDOWN_MS)) {
      lastCore0SoftWarnMs = nowMs;
      char msg[96];
      snprintf(msg, sizeof(msg), "core=0 gap=%lums st=%u", static_cast<unsigned long>(c0Gap), static_cast<unsigned int>(currentState));
      recordTraceEvent(TRACE_INVARIANT, "C0_GAP", static_cast<int32_t>(c0Gap), static_cast<int32_t>(currentState));
      logSystemEvent(LOG_WARN, "LOOP_STALL", msg);
    }
    if (c1Snap != 0 && c1Age >= CORE1_HANG_MS) {
      if (!core1StallLatched) {
        core1StallLatched = true;
        char msg[128];
        snprintf(msg, sizeof(msg), "core=1 silent=%lums stage=%s st=%u",
          static_cast<unsigned long>(c1Age),
          getBreadcrumbStageString(c1StgSnap),
          static_cast<unsigned int>(currentState));
        recordTraceEvent(TRACE_INVARIANT, "C1_STALL", static_cast<int32_t>(c1Age), static_cast<int32_t>(c1StgSnap));
        logSystemEvent(LOG_ERROR, "CORE1_STALL", msg);
      }
    } else if (c1Age < 1000UL) {
      core1StallLatched = false;
    }
  }

  // Evaluate firmware logic/safety invariants outside logDataMux
  checkLogicInvariants(nowMs);
}

static void copyPreTriggerHistoryLocked(uint32_t triggerMs, SensorHistorySample* outSamples, uint16_t* outCount) {
  const uint32_t windowMs = static_cast<uint32_t>(LOG_PRETRIGGER_WINDOW_SEC * 1000UL);
  size_t matched = 0;
  for (size_t back = 0; back < histCount && matched < LOG_PRETRIGGER_MAX_SAMPLES; ++back) {
    size_t idx = (histTail + SENSOR_HISTORY_CAPACITY - 1 - back) % SENSOR_HISTORY_CAPACITY;
    uint32_t ageMs = elapsedSinceMs(triggerMs, historyRing[idx].uptimeMs);
    if (ageMs > windowMs) {
      break;
    }
    matched++;
  }

  for (size_t i = 0; i < matched; ++i) {
    size_t back = matched - 1 - i;
    size_t idx = (histTail + SENSOR_HISTORY_CAPACITY - 1 - back) % SENSOR_HISTORY_CAPACITY;
    outSamples[i] = historyRing[idx];
  }
  *outCount = static_cast<uint16_t>(matched);
}

static void copyRecentTraceLocked(TraceEntry* outTrace, uint8_t* outCount) {
  size_t take = (traceCount < TRACE_EMBED_MAX) ? traceCount : TRACE_EMBED_MAX;
  for (size_t i = 0; i < take; ++i) {
    size_t back = take - 1 - i;
    size_t idx = (traceTail + TRACE_RING_CAPACITY - 1 - back) % TRACE_RING_CAPACITY;
    outTrace[i] = traceRing[idx];
  }
  *outCount = static_cast<uint8_t>(take);
}

void logSystemEvent(LogLevel level, const char* code, const char* message) {
  const char* safeCode = (code != nullptr && code[0] != '\0') ? code : "EVENT";
  const char* safeMsg = (message != nullptr) ? message : "";

  uint32_t triggerMs = millis();
  uint32_t upSec = getUptimeSec();
  uint32_t epSec = getCurrentEpochSec();
  RawSensorSnapshot snap = captureRawSensorSnapshot();

  portENTER_CRITICAL(&logDataMux);
  int slotIdx = -1;
  int oldestIdx = 0;
  uint32_t oldestAge = 0;
  for (size_t i = 0; i < DEDUP_SLOT_COUNT; ++i) {
    if (dedupSlots[i].level == static_cast<uint8_t>(level) &&
        strncmp(dedupSlots[i].code, safeCode, sizeof(dedupSlots[i].code)) == 0) {
      slotIdx = static_cast<int>(i);
      break;
    }
    uint32_t age = (dedupSlots[i].code[0] == '\0') ? 0xFFFFFFFFUL : static_cast<uint32_t>(triggerMs - dedupSlots[i].lastMs);
    if (age >= oldestAge) {
      oldestAge = age;
      oldestIdx = static_cast<int>(i);
    }
  }

  bool isDuplicate = false;
  uint32_t prevSuppressed = 0;
  if (slotIdx >= 0 && static_cast<uint32_t>(triggerMs - dedupSlots[slotIdx].lastMs) < LOG_DEDUP_WINDOW_MS) {
    isDuplicate = true;
    dedupSlots[slotIdx].suppressed++;
    dedupSuppressedTotal = dedupSuppressedTotal + 1;
  } else {
    if (slotIdx < 0) {
      slotIdx = oldestIdx;
      dedupSlots[slotIdx].suppressed = 0;
    } else {
      prevSuppressed = dedupSlots[slotIdx].suppressed;
      dedupSlots[slotIdx].suppressed = 0;
    }
    dedupSlots[slotIdx].level = static_cast<uint8_t>(level);
    strncpy(dedupSlots[slotIdx].code, safeCode, sizeof(dedupSlots[slotIdx].code) - 1);
    dedupSlots[slotIdx].code[sizeof(dedupSlots[slotIdx].code) - 1] = '\0';
    dedupSlots[slotIdx].lastMs = triggerMs;
  }

  if (!isDuplicate) {
    if (queueCount < LOG_QUEUE_CAPACITY) {
      QueuedLogRecord& slot = logQueue[queueTail];
      slot.level = static_cast<uint8_t>(level);
      slot.uptimeMs = triggerMs;
      slot.uptimeSec = upSec;
      slot.epochSec = epSec;
      slot.suppressed = prevSuppressed;
      strncpy(slot.code, safeCode, sizeof(slot.code) - 1);
      slot.code[sizeof(slot.code) - 1] = '\0';
      strncpy(slot.message, safeMsg, sizeof(slot.message) - 1);
      slot.message[sizeof(slot.message) - 1] = '\0';
      slot.snap = snap;
      copyPreTriggerHistoryLocked(triggerMs, slot.preHistory, &slot.preCount);
      copyRecentTraceLocked(slot.traceEntries, &slot.traceCount);

      queueTail = (queueTail + 1) % LOG_QUEUE_CAPACITY;
      queueCount++;
    } else {
      pendingDrops = pendingDrops + 1;
    }
  }
  portEXIT_CRITICAL(&logDataMux);
}

void flushPendingLogs() {
  if (!fsReady || isFirmwareUpdating() || logFsMutex == NULL) return;
  if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    flushRecordsLocked(LOG_QUEUE_CAPACITY);
    xSemaphoreGive(logFsMutex);
  }
}

bool resetEventLogs(bool automatic) {
  if (isFirmwareUpdating()) return false;
  if (logFsMutex == NULL) {
    logFsMutex = xSemaphoreCreateMutex();
  }
  if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(500)) != pdTRUE) {
    return false;
  }

  if (!automatic) {
    portENTER_CRITICAL(&logDataMux);
    queueHead = 0;
    queueTail = 0;
    queueCount = 0;
    pendingDrops = 0;
    dedupSuppressedTotal = 0;
    invariantFaultCount = 0;
    invariantActiveMask = 0;
    openPinBounceCount = 0;
    closedPinBounceCount = 0;
    openPinChatterCount = 0;
    closedPinChatterCount = 0;
    lastRawOpenEdgeMs = 0;
    lastRawClosedEdgeMs = 0;
    memset(dedupSlots, 0, sizeof(dedupSlots));
    portEXIT_CRITICAL(&logDataMux);
  }

  if (fsReady) {
    const char* paths[] = {
      EVENTS_ACTIVE_PATH,
      EVENTS_PREV_PATH,
      SENSORS_ACTIVE_PATH,
      SENSORS_PREV_PATH
    };
    for (size_t i = 0; i < 4; ++i) {
      if (LittleFS.exists(paths[i])) {
        LittleFS.remove(paths[i]);
      }
    }
    ensureLogDirectory();
  }

  nextEventId = 1;
  errorCount = 0;
  warningCount = 0;
  droppedCount = 0;
  persistedAgeSec = 0;
  lastClockCheckpointSec = getUptimeSec();
  lastResetEpoch = getCurrentEpochSec();
  saveMetaToNVS();

  xSemaphoreGive(logFsMutex);
  Serial.printf("[Logger] %s log reset completed.\n", automatic ? "Monthly automatic" : "Manual");
  return true;
}

void syncLoggerEpoch(uint32_t epochSec) {
  if (epochSec < MIN_VALID_EPOCH) return;
  uint32_t up = getUptimeSec();
  if (epochSec < up) return;

  bootEpochBase = epochSec - up;
  epochSynced = true;

  if (lastResetEpoch == 0 && !isFirmwareUpdating() && logFsMutex != NULL) {
    if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
      uint32_t age = computeCurrentAgeSec();
      lastResetEpoch = (epochSec > age) ? (epochSec - age) : epochSec;
      saveMetaToNVS();
      xSemaphoreGive(logFsMutex);
    }
  }

  if (computeCurrentAgeSec() >= LOG_RESET_INTERVAL_SEC) {
    resetEventLogs(true);
  }
}

void persistLoggerClock() {
  if (isFirmwareUpdating() || logFsMutex == NULL) return;
  if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    flushRecordsLocked(LOG_QUEUE_CAPACITY);
    uint32_t up = getUptimeSec();
    if (up >= lastClockCheckpointSec) {
      persistedAgeSec += (up - lastClockCheckpointSec);
      lastClockCheckpointSec = up;
    }
    saveMetaToNVS();
    xSemaphoreGive(logFsMutex);
  }
}

void handleEventLogger() {
  uint32_t nowMs = millis();
  if (isFirmwareUpdating()) {
    wasUpdatingForWatchdog = true;
    setLoggerStage(1, STAGE_OTA);
    return;
  }
  if (wasUpdatingForWatchdog) {
    wasUpdatingForWatchdog = false;
    portENTER_CRITICAL(&logDataMux);
    core0BeatMs = nowMs;
    core1BeatMs = nowMs;
    core0StallLatched = false;
    core1StallLatched = false;
    portEXIT_CRITICAL(&logDataMux);
  }

  // Update Core 1 heartbeat, max gap, and detect Core 0 hangs
  uint32_t c1Gap = 0;
  uint32_t c0Age = 0;
  uint8_t c0StgSnap = core0Stage;
  uint32_t c0Snap = 0;
  portENTER_CRITICAL(&logDataMux);
  uint32_t prevC1 = core1BeatMs;
  core1BeatMs = nowMs;
  if (prevC1 != 0) {
    c1Gap = elapsedSinceMs(nowMs, prevC1);
    if (nowMs > 5000UL && c1Gap > core1MaxGapMs) {
      core1MaxGapMs = c1Gap;
    }
  }
  c0Snap = core0BeatMs;
  if (c0Snap != 0) {
    c0Age = elapsedSinceMs(nowMs, c0Snap);
  }
  refreshBreadcrumbSnapshotLocked(nowMs);
  portEXIT_CRITICAL(&logDataMux);

  if (nowMs > 5000UL) {
    if (c1Gap >= CORE1_SOFT_STALL_MS &&
        (lastCore1SoftWarnMs == 0 || static_cast<uint32_t>(nowMs - lastCore1SoftWarnMs) >= STALL_WARN_COOLDOWN_MS)) {
      lastCore1SoftWarnMs = nowMs;
      char msg[112];
      snprintf(msg, sizeof(msg), "core=1 gap=%lums stage=%s", static_cast<unsigned long>(c1Gap), getBreadcrumbStageString(core1Stage));
      recordTraceEvent(TRACE_INVARIANT, "C1_GAP", static_cast<int32_t>(c1Gap), static_cast<int32_t>(core1Stage));
      logSystemEvent(LOG_WARN, "LOOP_STALL", msg);
    }
    if (c0Snap != 0 && c0Age >= CORE0_HANG_MS) {
      if (!core0StallLatched) {
        core0StallLatched = true;
        char msg[128];
        snprintf(msg, sizeof(msg), "core=0 silent=%lums stage=%s st=%u",
          static_cast<unsigned long>(c0Age),
          getBreadcrumbStageString(c0StgSnap),
          static_cast<unsigned int>(currentState));
        recordTraceEvent(TRACE_INVARIANT, "C0_STALL", static_cast<int32_t>(c0Age), static_cast<int32_t>(c0StgSnap));
        logSystemEvent(LOG_ERROR, "CORE0_STALL", msg);
      }
    } else if (c0Age < 1000UL) {
      core0StallLatched = false;
    }
  }

  if (nowMs - lastRssiSampleMs >= 2000UL) {
    lastRssiSampleMs = nowMs;
    cachedWifiRssi = (WiFi.status() == WL_CONNECTED) ? static_cast<int16_t>(WiFi.RSSI()) : 0;
  }

  if (nowMs - lastMaintenanceMs >= 10000UL) {
    lastMaintenanceMs = nowMs;
    uint32_t age = computeCurrentAgeSec();
    if (age >= LOG_RESET_INTERVAL_SEC) {
      resetEventLogs(true);
    } else {
      uint32_t up = getUptimeSec();
      if (up >= lastClockCheckpointSec && (up - lastClockCheckpointSec) >= LOG_AGE_PERSIST_INTERVAL_SEC) {
        persistLoggerClock();
      }
    }
  }

  if (fsReady && logFsMutex != NULL) {
    bool hasWork = false;
    portENTER_CRITICAL(&logDataMux);
    hasWork = (queueCount > 0 || pendingDrops > 0);
    portEXIT_CRITICAL(&logDataMux);

    if (hasWork && xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
      setLoggerStage(1, STAGE_LOG_FLUSH);
      flushRecordsLocked(4);
      setLoggerStage(1, STAGE_IDLE);
      xSemaphoreGive(logFsMutex);
    }
  }
}

LogStatusInfo getEventLogStatus() {
  flushPendingLogs();
  LogStatusInfo info;
  memset(&info, 0, sizeof(info));
  info.fsReady = fsReady;
  info.resetIntervalSeconds = LOG_RESET_INTERVAL_SEC;
  info.resetReasonCode = bootResetReasonCode;
  info.minFreeHeap = ESP.getMinFreeHeap();
  portENTER_CRITICAL(&logDataMux);
  uint32_t nowMsSnap = millis();
  info.traceCount = static_cast<uint16_t>(traceCount);
  info.openPinBounces = openPinBounceCount;
  info.closedPinBounces = closedPinBounceCount;
  info.dedupSuppressed = dedupSuppressedTotal;
  info.invariantFaultCount = invariantFaultCount;
  info.core0MaxGapMs = core0MaxGapMs;
  info.core1MaxGapMs = core1MaxGapMs;
  info.core0StallAgeMs = (core0BeatMs != 0) ? elapsedSinceMs(nowMsSnap, core0BeatMs) : 0;
  info.core1StallAgeMs = (core1BeatMs != 0) ? elapsedSinceMs(nowMsSnap, core1BeatMs) : 0;
  info.safetyStackMinBytes = safetyStackMinBytes;
  info.core0Stage = core0Stage;
  info.core1Stage = core1Stage;
  info.prevCrashValid = prevCrashValid;
  portEXIT_CRITICAL(&logDataMux);

  if (logFsMutex != NULL && xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    info.bootCount = bootCount;
    info.errorCount = errorCount;
    info.warningCount = warningCount;
    info.eventCount = errorCount + warningCount;
    info.droppedCount = droppedCount;
    info.eventsBytes = static_cast<uint32_t>(getFileSizeSafe(EVENTS_PREV_PATH) + getFileSizeSafe(EVENTS_ACTIVE_PATH));
    info.sensorsBytes = static_cast<uint32_t>(getFileSizeSafe(SENSORS_PREV_PATH) + getFileSizeSafe(SENSORS_ACTIVE_PATH));
    if (fsReady) {
      info.fsUsedBytes = static_cast<uint32_t>(LittleFS.usedBytes());
      info.fsTotalBytes = static_cast<uint32_t>(LittleFS.totalBytes());
    }
    info.ageSeconds = computeCurrentAgeSec();
    info.secondsUntilReset = (info.ageSeconds >= LOG_RESET_INTERVAL_SEC) ? 0 : (LOG_RESET_INTERVAL_SEC - info.ageSeconds);
    info.lastResetEpoch = lastResetEpoch;
    info.currentEpoch = getCurrentEpochSec();
    xSemaphoreGive(logFsMutex);
  }
  return info;
}

size_t getEventsLogTotalBytes() {
  flushPendingLogs();
  if (!fsReady || logFsMutex == NULL) return 0;
  size_t total = 0;
  if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    total = getFileSizeSafe(EVENTS_PREV_PATH) + getFileSizeSafe(EVENTS_ACTIVE_PATH);
    xSemaphoreGive(logFsMutex);
  }
  return total;
}

size_t getSensorsLogTotalBytes() {
  flushPendingLogs();
  if (!fsReady || logFsMutex == NULL) return 0;
  size_t total = 0;
  if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(200)) == pdTRUE) {
    total = getFileSizeSafe(SENSORS_PREV_PATH) + getFileSizeSafe(SENSORS_ACTIVE_PATH);
    xSemaphoreGive(logFsMutex);
  }
  return total;
}

static bool streamFilePair(const char* prevPath, const char* activePath, LogChunkWriter writer, void* ctx) {
  if (!fsReady || writer == nullptr || logFsMutex == NULL) return false;
  flushPendingLogs();
  if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(500)) != pdTRUE) return false;

  const char* paths[2] = { prevPath, activePath };
  char buf[513];
  for (size_t i = 0; i < 2; ++i) {
    if (!LittleFS.exists(paths[i])) continue;
    File f = LittleFS.open(paths[i], "r");
    if (!f) continue;
    while (f.available()) {
      size_t n = f.readBytes(buf, 512);
      if (n == 0) break;
      buf[n] = '\0';
      writer(buf, n, ctx);
    }
    f.close();
  }

  xSemaphoreGive(logFsMutex);
  return true;
}

bool streamEventsLog(LogChunkWriter writer, void* ctx) {
  return streamFilePair(EVENTS_PREV_PATH, EVENTS_ACTIVE_PATH, writer, ctx);
}

bool streamSensorsLog(LogChunkWriter writer, void* ctx) {
  return streamFilePair(SENSORS_PREV_PATH, SENSORS_ACTIVE_PATH, writer, ctx);
}

static bool readFilePairChunk(const char* prevPath, const char* activePath, size_t offset, uint8_t* outBuf, size_t maxLen, size_t* bytesRead) {
  if (bytesRead != nullptr) *bytesRead = 0;
  if (!fsReady || outBuf == nullptr || maxLen == 0 || logFsMutex == NULL) return true;
  if (xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(25)) != pdTRUE) return false;

  size_t totalCopied = 0;
  size_t prevSize = getFileSizeSafe(prevPath);
  if (offset < prevSize) {
    File f = LittleFS.open(prevPath, "r");
    if (f) {
      if (f.seek(offset)) {
        totalCopied += f.read(outBuf, maxLen);
      }
      f.close();
    }
  }
  if (totalCopied < maxLen) {
    size_t activeOffset = (offset >= prevSize) ? (offset - prevSize) : 0;
    size_t activeSize = getFileSizeSafe(activePath);
    if (activeOffset < activeSize) {
      File f = LittleFS.open(activePath, "r");
      if (f) {
        if (f.seek(activeOffset)) {
          totalCopied += f.read(outBuf + totalCopied, maxLen - totalCopied);
        }
        f.close();
      }
    }
  }

  xSemaphoreGive(logFsMutex);
  if (bytesRead != nullptr) *bytesRead = totalCopied;
  return true;
}

bool readEventsLogChunk(size_t offset, uint8_t* outBuf, size_t maxLen, size_t* bytesRead) {
  return readFilePairChunk(EVENTS_PREV_PATH, EVENTS_ACTIVE_PATH, offset, outBuf, maxLen, bytesRead);
}

bool readSensorsLogChunk(size_t offset, uint8_t* outBuf, size_t maxLen, size_t* bytesRead) {
  return readFilePairChunk(SENSORS_PREV_PATH, SENSORS_ACTIVE_PATH, offset, outBuf, maxLen, bytesRead);
}

bool streamTraceBuffer(LogChunkWriter writer, void* ctx) {
  if (writer == nullptr) return false;

  static TraceEntry snapshot[TRACE_RING_CAPACITY];
  size_t count = 0;
  uint32_t nowMs = millis();

  portENTER_CRITICAL(&logDataMux);
  count = traceCount;
  for (size_t i = 0; i < count; ++i) {
    size_t back = count - 1 - i;
    size_t idx = (traceTail + TRACE_RING_CAPACITY - 1 - back) % TRACE_RING_CAPACITY;
    snapshot[i] = traceRing[idx];
  }
  portEXIT_CRITICAL(&logDataMux);

  char hdr[320];
  int hLen = snprintf(hdr, sizeof(hdr),
    "{\"boot\":%lu,\"uptime_s\":%lu,\"reset_reason_code\":%u,\"reset_reason\":\"%s\","
    "\"free_heap\":%lu,\"min_free_heap\":%lu,\"invariant_faults\":%lu,"
    "\"dedup_suppressed\":%lu,\"count\":%u,"
    "\"schema\":[\"dt_ms\",\"kind\",\"tag\",\"a\",\"b\"],\"entries\":[",
    static_cast<unsigned long>(bootCount),
    static_cast<unsigned long>(getUptimeSec()),
    static_cast<unsigned int>(bootResetReasonCode),
    getResetReasonString(bootResetReasonCode),
    static_cast<unsigned long>(ESP.getFreeHeap()),
    static_cast<unsigned long>(ESP.getMinFreeHeap()),
    static_cast<unsigned long>(invariantFaultCount),
    static_cast<unsigned long>(dedupSuppressedTotal),
    static_cast<unsigned int>(count)
  );
  if (hLen > 0) writer(hdr, static_cast<size_t>(hLen), ctx);

  char entryBuf[96];
  for (size_t i = 0; i < count; ++i) {
    const TraceEntry& te = snapshot[i];
    uint32_t ageMs = elapsedSinceMs(nowMs, te.uptimeMs);
    char escTag[28];
    escapeJsonInto(escTag, sizeof(escTag), te.tag);
    int n = snprintf(entryBuf, sizeof(entryBuf),
      "%s[-%lu,\"%s\",\"%s\",%ld,%ld]",
      (i > 0) ? "," : "",
      static_cast<unsigned long>(ageMs),
      traceKindToString(te.kind),
      escTag,
      static_cast<long>(te.detailA),
      static_cast<long>(te.detailB)
    );
    if (n > 0) writer(entryBuf, static_cast<size_t>(n), ctx);
  }

  static const char tail[] = "]}\n";
  writer(tail, sizeof(tail) - 1, ctx);
  return true;
}

static void writeReportLine(LogChunkWriter writer, void* ctx, const char* fmt, ...) {
  static char line[320];
  va_list args;
  va_start(args, fmt);
  int n = vsnprintf(line, sizeof(line), fmt, args);
  va_end(args);
  if (n > 0) {
    size_t len = (static_cast<size_t>(n) >= sizeof(line)) ? (sizeof(line) - 1) : static_cast<size_t>(n);
    writer(line, len, ctx);
  }
}

static bool extractJsonString(const char* line, const char* key, char* out, size_t outSize) {
  if (!line || !key || !out || outSize == 0) return false;
  out[0] = '\0';
  char pattern[40];
  snprintf(pattern, sizeof(pattern), "\"%s\":\"", key);
  const char* p = strstr(line, pattern);
  if (!p) return false;
  p += strlen(pattern);
  size_t i = 0;
  while (*p && i + 1 < outSize) {
    if (*p == '\\' && *(p + 1) != '\0') {
      p++;
      out[i++] = *p++;
      continue;
    }
    if (*p == '"') break;
    out[i++] = *p++;
  }
  out[i] = '\0';
  return true;
}

static uint32_t extractJsonUInt(const char* line, const char* key) {
  if (!line || !key) return 0;
  char pattern[40];
  snprintf(pattern, sizeof(pattern), "\"%s\":", key);
  const char* p = strstr(line, pattern);
  if (!p) return 0;
  p += strlen(pattern);
  return static_cast<uint32_t>(strtoul(p, nullptr, 10));
}

static bool isHardwareOrLogicCode(const char* code) {
  if (!code) return false;
  return (strcmp(code, "SENSOR_FAULT") == 0 ||
          strcmp(code, "BOOT_SENSOR_FAULT") == 0 ||
          strcmp(code, "FAILED_TO_MOVE") == 0 ||
          strcmp(code, "MOVEMENT_TIMEOUT") == 0 ||
          strcmp(code, "OBSTACLE_OPENING") == 0 ||
          strcmp(code, "OBSTACLE_CLOSING") == 0 ||
          strcmp(code, "LOGIC_INVARIANT") == 0 ||
          strcmp(code, "BOOT_ABNORMAL") == 0 ||
          strcmp(code, "CORE0_STALL") == 0 ||
          strcmp(code, "CORE1_STALL") == 0 ||
          strcmp(code, "LOOP_STALL") == 0 ||
          strcmp(code, "STACK_LOW") == 0 ||
          strcmp(code, "LOCK_TIMEOUT") == 0 ||
          strcmp(code, "HEAP_LOW") == 0 ||
          strcmp(code, "NVS_CAL_CLAMPED") == 0 ||
          strcmp(code, "CAL_OPEN_OUTLIER") == 0 ||
          strcmp(code, "CAL_CLOSE_OUTLIER") == 0 ||
          strcmp(code, "ARDUINO_OTA_ERR") == 0 ||
          strcmp(code, "OTA_ROLLBACK") == 0 ||
          strncmp(code, "OTA_", 4) == 0);
}

bool streamDiagnosticReport(LogChunkWriter writer, void* ctx) {
  if (writer == nullptr) return false;
  flushPendingLogs();

  RawSensorSnapshot snap = captureRawSensorSnapshot();
  uint32_t upSec = getUptimeSec();
  uint32_t fsUsed = fsReady ? static_cast<uint32_t>(LittleFS.usedBytes()) : 0;
  uint32_t fsTotal = fsReady ? static_cast<uint32_t>(LittleFS.totalBytes()) : 0;

  writeReportLine(writer, ctx, "=== ESP32 GARAGE DOOR DIAGNOSTIC REPORT ===\n");
  writeReportLine(writer, ctx, "Firmware : %s | Boot #%lu | Reset: %s (%u) | Uptime: %lus\n",
    FIRMWARE_VERSION,
    static_cast<unsigned long>(bootCount),
    getResetReasonString(bootResetReasonCode),
    static_cast<unsigned int>(bootResetReasonCode),
    static_cast<unsigned long>(upSec));
  writeReportLine(writer, ctx, "Memory   : free=%lu B | min_free=%lu B | LittleFS=%lu/%lu B\n",
    static_cast<unsigned long>(snap.freeHeap),
    static_cast<unsigned long>(snap.minFreeHeap),
    static_cast<unsigned long>(fsUsed),
    static_cast<unsigned long>(fsTotal));
  writeReportLine(writer, ctx, "Door     : state=%s | prev=%s | pos=%u%% | cal=%lu/%lu ms | lock_ok=%s\n",
    getDebugString(static_cast<DoorState>(snap.state)),
    getDebugString(static_cast<DoorState>(snap.prevState)),
    static_cast<unsigned int>(snap.posPct),
    static_cast<unsigned long>(snap.openDurationMs),
    static_cast<unsigned long>(snap.closeDurationMs),
    snap.lockAcquired ? "yes" : "NO");
  writeReportLine(writer, ctx, "Pins     : open(GPIO%d)=raw:%u deb:%u | closed(GPIO%d)=raw:%u deb:%u | relay(GPIO%d)=raw:%u act:%u\n",
    OPEN_SENSOR_PIN, snap.rawOpenPin, snap.debouncedOpen ? 1U : 0U,
    CLOSED_SENSOR_PIN, snap.rawClosedPin, snap.debouncedClosed ? 1U : 0U,
    RELAY_PIN, snap.rawRelayPin, snap.relayActive ? 1U : 0U);
  writeReportLine(writer, ctx, "Pending  : state=%s | pulses=%d | unseated=%s | fault_mask=0x%02X | rssi=%d dBm\n",
    getDebugString(static_cast<DoorState>(snap.pendingState)),
    static_cast<int>(snap.pendingPulses),
    snap.unseated ? "yes" : "no",
    static_cast<unsigned int>(snap.faultMask),
    static_cast<int>(snap.wifiRssi));
  uint32_t snapOpenEdges = 0;
  uint32_t snapClosedEdges = 0;
  uint32_t snapOpenChatter = 0;
  uint32_t snapClosedChatter = 0;
  uint32_t snapInv = 0;
  uint32_t snapDedup = 0;
  uint32_t snapC0Beat = 0;
  uint32_t snapC1Beat = 0;
  uint32_t snapC0MaxGap = 0;
  uint32_t snapC1MaxGap = 0;
  uint8_t snapC0Stage = 0;
  uint8_t snapC1Stage = 0;
  uint32_t rNowMs = 0;
  portENTER_CRITICAL(&logDataMux);
  rNowMs = millis();
  snapOpenEdges = openPinBounceCount;
  snapClosedEdges = closedPinBounceCount;
  snapOpenChatter = openPinChatterCount;
  snapClosedChatter = closedPinChatterCount;
  snapInv = invariantFaultCount;
  snapDedup = dedupSuppressedTotal;
  snapC0Beat = core0BeatMs;
  snapC1Beat = core1BeatMs;
  snapC0MaxGap = core0MaxGapMs;
  snapC1MaxGap = core1MaxGapMs;
  snapC0Stage = core0Stage;
  snapC1Stage = core1Stage;
  portEXIT_CRITICAL(&logDataMux);

  writeReportLine(writer, ctx, "Counters : errors=%lu | warns=%lu | inv=%lu | dedup=%lu | dropped=%lu | edges(O/C)=%lu/%lu | chatter(O/C)=%lu/%lu\n",
    static_cast<unsigned long>(errorCount),
    static_cast<unsigned long>(warningCount),
    static_cast<unsigned long>(snapInv),
    static_cast<unsigned long>(snapDedup),
    static_cast<unsigned long>(droppedCount),
    static_cast<unsigned long>(snapOpenEdges),
    static_cast<unsigned long>(snapClosedEdges),
    static_cast<unsigned long>(snapOpenChatter),
    static_cast<unsigned long>(snapClosedChatter));
  uint32_t c0AgeR = (snapC0Beat != 0) ? elapsedSinceMs(rNowMs, snapC0Beat) : 0;
  uint32_t c1AgeR = (snapC1Beat != 0) ? elapsedSinceMs(rNowMs, snapC1Beat) : 0;
  writeReportLine(writer, ctx, "Runtime  : c0_stage=%s c0_age=%lums c0_max_gap=%lums | c1_stage=%s c1_age=%lums c1_max_gap=%lums | stack_min=%lu B\n",
    getBreadcrumbStageString(snapC0Stage),
    static_cast<unsigned long>(c0AgeR),
    static_cast<unsigned long>(snapC0MaxGap),
    getBreadcrumbStageString(snapC1Stage),
    static_cast<unsigned long>(c1AgeR),
    static_cast<unsigned long>(snapC1MaxGap),
    static_cast<unsigned long>(safetyStackMinBytes));
  if (prevCrashValid) {
    writeReportLine(writer, ctx, "LastCrash: boot#%lu up=%lums c0=%s(gap=%lu) c1=%s(gap=%lu) st=%s pos=%u%% flt=0x%02X pin=0x%02X rssi=%d\n",
      static_cast<unsigned long>(prevCrashBreadcrumb.bootNum),
      static_cast<unsigned long>(prevCrashBreadcrumb.uptimeMs),
      getBreadcrumbStageString(prevCrashBreadcrumb.core0Stage),
      static_cast<unsigned long>(prevCrashBreadcrumb.core0MaxGapMs),
      getBreadcrumbStageString(prevCrashBreadcrumb.core1Stage),
      static_cast<unsigned long>(prevCrashBreadcrumb.core1MaxGapMs),
      getDebugString(static_cast<DoorState>(prevCrashBreadcrumb.state)),
      static_cast<unsigned int>(prevCrashBreadcrumb.posPct),
      static_cast<unsigned int>(prevCrashBreadcrumb.faultMask),
      static_cast<unsigned int>(prevCrashBreadcrumb.pinBits),
      static_cast<int>(prevCrashBreadcrumb.wifiRssi));
  }

  // Scan events.prev.jsonl + events.jsonl to build code breakdown and recent event tail
  struct CodeStat {
    char code[28];
    char level[8];
    uint32_t count;
    char lastMsg[96];
  };
  struct RecentEv {
    uint32_t id;
    uint32_t up;
    uint8_t pos;
    char level[8];
    char code[28];
    char state[12];
    char msg[112];
  };
  static CodeStat stats[16];
  static RecentEv recent[12];
  size_t statCount = 0;
  size_t recHead = 0;
  size_t recCount = 0;
  uint32_t hwEvents = 0;
  uint32_t wifiDrops = 0;
  uint32_t apFallbacks = 0;
  uint32_t beaconDrops = 0;
  uint32_t saQueryDrops = 0;
  uint32_t lockTimeouts = 0;

  if (fsReady && logFsMutex != NULL && xSemaphoreTake(logFsMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
    const char* paths[2] = { EVENTS_PREV_PATH, EVENTS_ACTIVE_PATH };
    static char fileLine[672];
    for (size_t p = 0; p < 2; ++p) {
      if (!LittleFS.exists(paths[p])) continue;
      File f = LittleFS.open(paths[p], "r");
      if (!f) continue;
      while (f.available()) {
        size_t n = f.readBytesUntil('\n', fileLine, sizeof(fileLine) - 1);
        if (n == 0) continue;
        fileLine[n] = '\0';

        char code[28];
        char level[8];
        char state[12];
        char msg[112];
        if (!extractJsonString(fileLine, "code", code, sizeof(code))) continue;
        extractJsonString(fileLine, "level", level, sizeof(level));
        extractJsonString(fileLine, "state", state, sizeof(state));
        extractJsonString(fileLine, "msg", msg, sizeof(msg));

        if (isHardwareOrLogicCode(code)) hwEvents++;
        if (strcmp(code, "WIFI_DISCONNECTED") == 0) {
          wifiDrops++;
          if (strstr(msg, "BEACON_TIMEOUT") != nullptr) beaconDrops++;
          if (strstr(msg, "SA_QUERY_TIMEOUT") != nullptr) saQueryDrops++;
        } else if (strcmp(code, "WIFI_AP_FALLBACK") == 0) {
          apFallbacks++;
        } else if (strcmp(code, "LOCK_TIMEOUT") == 0) {
          lockTimeouts++;
        }

        size_t idx = 0;
        for (; idx < statCount; ++idx) {
          if (strcmp(stats[idx].code, code) == 0) break;
        }
        if (idx == statCount && statCount < 16) {
          strncpy(stats[idx].code, code, sizeof(stats[idx].code) - 1);
          stats[idx].code[sizeof(stats[idx].code) - 1] = '\0';
          strncpy(stats[idx].level, level, sizeof(stats[idx].level) - 1);
          stats[idx].level[sizeof(stats[idx].level) - 1] = '\0';
          stats[idx].count = 0;
          statCount++;
        }
        if (idx < 16) {
          stats[idx].count++;
          strncpy(stats[idx].lastMsg, msg, sizeof(stats[idx].lastMsg) - 1);
          stats[idx].lastMsg[sizeof(stats[idx].lastMsg) - 1] = '\0';
        }

        RecentEv& r = recent[recHead];
        r.id = extractJsonUInt(fileLine, "id");
        r.up = extractJsonUInt(fileLine, "uptime_s");
        r.pos = static_cast<uint8_t>(extractJsonUInt(fileLine, "pos_pct"));
        strncpy(r.level, level, sizeof(r.level) - 1); r.level[sizeof(r.level) - 1] = '\0';
        strncpy(r.code, code, sizeof(r.code) - 1); r.code[sizeof(r.code) - 1] = '\0';
        strncpy(r.state, state, sizeof(r.state) - 1); r.state[sizeof(r.state) - 1] = '\0';
        strncpy(r.msg, msg, sizeof(r.msg) - 1); r.msg[sizeof(r.msg) - 1] = '\0';
        recHead = (recHead + 1) % 12;
        if (recCount < 12) recCount++;
      }
      f.close();
    }
    xSemaphoreGive(logFsMutex);
  }

  writeReportLine(writer, ctx, "\n--- AUTO-DETECTED FINDINGS ---\n");
  uint32_t findings = 0;
  if (isAbnormalReset(bootResetReasonCode)) {
    writeReportLine(writer, ctx, "[ERR] Abnormal reboot detected: %s (check power supply / WDT / crash).\n",
      getResetReasonString(bootResetReasonCode));
    findings++;
  }
  if (core0MaxGapMs >= CORE0_SOFT_STALL_MS || core1MaxGapMs >= CORE1_SOFT_STALL_MS) {
    writeReportLine(writer, ctx, "[WARN] Loop stall observed (c0_max_gap=%lums, c1_max_gap=%lums).\n",
      static_cast<unsigned long>(core0MaxGapMs),
      static_cast<unsigned long>(core1MaxGapMs));
    findings++;
  }
  if (safetyStackMinBytes > 0 && safetyStackMinBytes < STACK_LOW_WARN_BYTES) {
    writeReportLine(writer, ctx, "[WARN] Low doorSafetyTask stack high-water: %lu B.\n",
      static_cast<unsigned long>(safetyStackMinBytes));
    findings++;
  }
  if (invariantFaultCount > 0) {
    writeReportLine(writer, ctx, "[ERR] %lu firmware logic invariant violation(s) recorded.\n",
      static_cast<unsigned long>(invariantFaultCount));
    findings++;
  }
  if (hwEvents > 0) {
    writeReportLine(writer, ctx, "[ERR] %lu hardware/door/logic event(s) in log history.\n",
      static_cast<unsigned long>(hwEvents));
    findings++;
  }
  if (lockTimeouts > 0) {
    writeReportLine(writer, ctx, "[ERR] %lu mutex lock timeout(s) detected.\n",
      static_cast<unsigned long>(lockTimeouts));
    findings++;
  }
  if (!snap.lockAcquired) {
    writeReportLine(writer, ctx, "[WARN] Live snapshot failed to acquire doorStateMutex.\n");
    findings++;
  }
  if (snap.minFreeHeap > 0 && snap.minFreeHeap < HEAP_LOW_WARN_BYTES) {
    writeReportLine(writer, ctx, "[WARN] Low min free heap watermark: %lu B.\n",
      static_cast<unsigned long>(snap.minFreeHeap));
    findings++;
  }
  if (snap.rawOpenPin == 0 && snap.rawClosedPin == 0) {
    writeReportLine(writer, ctx, "[ERR] Both limit switches currently active (raw LOW) simultaneously.\n");
    findings++;
  }
  if ((snap.state == STATE_CLOSED && snap.rawClosedPin == 1) ||
      (snap.state == STATE_OPEN && snap.rawOpenPin == 1)) {
    writeReportLine(writer, ctx, "[WARN] State (%s) disagrees with raw endpoint pin right now.\n",
      getDebugString(static_cast<DoorState>(snap.state)));
    findings++;
  }
  if (snapOpenChatter >= 5 || snapClosedChatter >= 5) {
    writeReportLine(writer, ctx, "[WARN] Rapid switch chatter (<200ms) detected (O=%lu, C=%lu) - check loose reed/wiring.\n",
      static_cast<unsigned long>(snapOpenChatter),
      static_cast<unsigned long>(snapClosedChatter));
    findings++;
  }
  if (droppedCount > 0) {
    writeReportLine(writer, ctx, "[WARN] %lu log record(s) dropped (queue or LittleFS full).\n",
      static_cast<unsigned long>(droppedCount));
    findings++;
  }
  if (snap.wifiRssi != 0 && snap.wifiRssi < -80) {
    writeReportLine(writer, ctx, "[WARN] Weak Wi-Fi RSSI (%d dBm) - expect latency or drops.\n",
      static_cast<int>(snap.wifiRssi));
    findings++;
  }
  if (wifiDrops > 0) {
    writeReportLine(writer, ctx, "[INFO] Wi-Fi disconnects=%lu (beacon=%lu, sa_query=%lu, ap_fallbacks=%lu).\n",
      static_cast<unsigned long>(wifiDrops),
      static_cast<unsigned long>(beaconDrops),
      static_cast<unsigned long>(saQueryDrops),
      static_cast<unsigned long>(apFallbacks));
    findings++;
  }
  if (findings == 0) {
    writeReportLine(writer, ctx, "OK: No hardware, logic, or Wi-Fi issues detected.\n");
  }

  writeReportLine(writer, ctx, "\n--- EVENT BREAKDOWN BY CODE ---\n");
  if (statCount == 0) {
    writeReportLine(writer, ctx, "(none stored)\n");
  } else {
    for (size_t i = 0; i < statCount; ++i) {
      writeReportLine(writer, ctx, "%-5s %-22s x%-4lu last: %s\n",
        stats[i].level,
        stats[i].code,
        static_cast<unsigned long>(stats[i].count),
        stats[i].lastMsg);
    }
  }

  writeReportLine(writer, ctx, "\n--- RECENT EVENTS (LAST %u) ---\n", static_cast<unsigned int>(recCount));
  if (recCount == 0) {
    writeReportLine(writer, ctx, "(none stored)\n");
  } else {
    for (size_t i = 0; i < recCount; ++i) {
      size_t idx = (recHead + 12 - recCount + i) % 12;
      const RecentEv& r = recent[idx];
      writeReportLine(writer, ctx, "#%-3lu [%s] %-18s @%lus (%s %u%%) %s\n",
        static_cast<unsigned long>(r.id),
        r.level,
        r.code,
        static_cast<unsigned long>(r.up),
        r.state,
        static_cast<unsigned int>(r.pos),
        r.msg);
    }
  }

  // Live RAM flight-recorder trace (last 16 entries)
  static TraceEntry trSnap[TRACE_EMBED_MAX];
  uint8_t trN = 0;
  uint32_t nowMs = millis();
  portENTER_CRITICAL(&logDataMux);
  copyRecentTraceLocked(trSnap, &trN);
  portEXIT_CRITICAL(&logDataMux);

  writeReportLine(writer, ctx, "\n--- LIVE RAM TRACE (LAST %u) ---\n", static_cast<unsigned int>(trN));
  if (trN == 0) {
    writeReportLine(writer, ctx, "(empty)\n");
  } else {
    for (uint8_t i = 0; i < trN; ++i) {
      uint32_t ageMs = elapsedSinceMs(nowMs, trSnap[i].uptimeMs);
      writeReportLine(writer, ctx, "-%lums  %-5s %-10s a=%ld b=%ld\n",
        static_cast<unsigned long>(ageMs),
        traceKindToString(trSnap[i].kind),
        trSnap[i].tag,
        static_cast<long>(trSnap[i].detailA),
        static_cast<long>(trSnap[i].detailB));
    }
  }
  return true;
}
