#pragma once
#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

enum LogLevel : uint8_t {
  LOG_WARN = 1,
  LOG_ERROR = 2
};

enum TraceKind : uint8_t {
  TRACE_CMD = 1,
  TRACE_STATE = 2,
  TRACE_RELAY = 3,
  TRACE_CAL = 4,
  TRACE_WIFI = 5,
  TRACE_INVARIANT = 6
};

enum BreadcrumbStage : uint8_t {
  STAGE_IDLE = 0,
  STAGE_RELAY = 1,
  STAGE_DEBOUNCE = 2,
  STAGE_LOGIC = 3,
  STAGE_LOGGER_TICK = 4,
  STAGE_WIFI_RECONN = 5,
  STAGE_SSE = 6,
  STAGE_LOG_FLUSH = 7,
  STAGE_OTA = 8
};

struct RawSensorSnapshot {
  uint8_t rawOpenPin;
  uint8_t rawClosedPin;
  uint8_t rawRelayPin;
  bool debouncedOpen;
  bool debouncedClosed;
  bool lastReadOpen;
  bool lastReadClosed;
  bool lockAcquired;
  uint8_t state;
  uint8_t prevState;
  uint8_t lastDir;
  uint8_t posPct;
  uint8_t cycleIdx;
  bool relayActive;
  uint8_t pendingState;
  int8_t pendingPulses;
  bool unseated;
  uint8_t faultMask;
  uint32_t openDurationMs;
  uint32_t closeDurationMs;
  uint32_t freeHeap;
  uint32_t minFreeHeap;
  int16_t wifiRssi;
};

struct LogStatusInfo {
  bool fsReady;
  uint32_t bootCount;
  uint32_t eventCount;
  uint32_t errorCount;
  uint32_t warningCount;
  uint32_t droppedCount;
  uint32_t dedupSuppressed;
  uint32_t invariantFaultCount;
  uint32_t openPinBounces;
  uint32_t closedPinBounces;
  uint32_t minFreeHeap;
  uint8_t resetReasonCode;
  uint32_t eventsBytes;
  uint32_t sensorsBytes;
  uint32_t fsUsedBytes;
  uint32_t fsTotalBytes;
  uint32_t ageSeconds;
  uint32_t resetIntervalSeconds;
  uint32_t secondsUntilReset;
  uint32_t lastResetEpoch;
  uint32_t currentEpoch;
  uint16_t traceCount;
  uint32_t core0MaxGapMs;
  uint32_t core1MaxGapMs;
  uint32_t core0StallAgeMs;
  uint32_t core1StallAgeMs;
  uint32_t safetyStackMinBytes;
  uint8_t core0Stage;
  uint8_t core1Stage;
  bool prevCrashValid;
};

typedef void (*LogChunkWriter)(const char* chunk, size_t len, void* ctx);

void initEventLogger();
void handleEventLogger();
void flushPendingLogs();
void recordSensorHistoryTick();
void recordTraceEvent(TraceKind kind, const char* tag, int32_t detailA = 0, int32_t detailB = 0);
void setLoggerWifiRssi(int16_t rssi);
void setLoggerStage(uint8_t coreId, BreadcrumbStage stage);
void setLoggerSafetyStackFree(uint32_t freeBytes);
const char* getBreadcrumbStageString(uint8_t stage);
void logSystemEvent(LogLevel level, const char* code, const char* message);
const char* getResetReasonString(uint8_t code);
bool resetEventLogs(bool automatic = false);
void syncLoggerEpoch(uint32_t epochSec);
void persistLoggerClock();
LogStatusInfo getEventLogStatus();
size_t getEventsLogTotalBytes();
size_t getSensorsLogTotalBytes();
bool streamEventsLog(LogChunkWriter writer, void* ctx);
bool streamSensorsLog(LogChunkWriter writer, void* ctx);
bool readEventsLogChunk(size_t offset, uint8_t* outBuf, size_t maxLen, size_t* bytesRead);
bool readSensorsLogChunk(size_t offset, uint8_t* outBuf, size_t maxLen, size_t* bytesRead);
bool streamTraceBuffer(LogChunkWriter writer, void* ctx);
bool streamDiagnosticReport(LogChunkWriter writer, void* ctx);
