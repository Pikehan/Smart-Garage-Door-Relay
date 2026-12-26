#include "door_logic.h"
#include "web_portal.h"
#include "event_logger.h"

volatile DoorState currentState = STATE_UNKNOWN;
volatile DoorState previousState = STATE_UNKNOWN;

unsigned long lastStateChangeTime = 0;
unsigned long lastDebounceTimeClosed = 0;
unsigned long lastDebounceTimeOpen = 0;
bool realClosedSensor = false;
bool realOpenSensor = false;
bool lastReadingClosed = false;
bool lastReadingOpen = false;

volatile bool relayActive = false;
volatile unsigned long relayTriggerTime = 0;
volatile DoorState pendingState = STATE_UNKNOWN;
volatile int pendingPulsesCount = 0;
volatile uint8_t openerCycleIndex = CYCLE_STOPPED_AFTER_DN;

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <esp_timer.h>
#include <esp_task_wdt.h>
static esp_timer_handle_t relayReleaseTimer = nullptr;
static void onRelayTimeout(void* arg) {
  digitalWrite(RELAY_PIN, HIGH);
  relayActive = false;
}
static void initRelayTimer() {
  if (relayReleaseTimer == nullptr) {
    const esp_timer_create_args_t timerArgs = {
      .callback = &onRelayTimeout,
      .arg = nullptr,
      .dispatch_method = ESP_TIMER_TASK,
      .name = "relay_release",
      .skip_unhandled_events = false
    };
    esp_timer_create(&timerArgs, &relayReleaseTimer);
  }
}
static void stopRelayTimer() {
  if (relayReleaseTimer != nullptr) {
    esp_timer_stop(relayReleaseTimer);
  }
}
static void armRelayTimer() {
  if (relayReleaseTimer != nullptr) {
    esp_timer_stop(relayReleaseTimer);
    esp_timer_start_once(relayReleaseTimer, (uint64_t)RELAY_PRESS_TIME * 1000ULL);
  }
}
#else
static void initRelayTimer() {}
static void stopRelayTimer() {}
static void armRelayTimer() {}
#endif

bool obstacleWarning = false;
bool sensorFault = false;
bool sensorTimeoutError = false;
bool failedToMove = false;
bool midTrackStall = false;
DoorState lastCommandedDirection = STATE_UNKNOWN;
unsigned long lastPulseTime = 0;
bool pulseVerificationPending = false;
DoorState pulseOriginState = STATE_UNKNOWN;

unsigned long openDurationMs = DEFAULT_OPEN_DURATION_MS;
unsigned long closeDurationMs = DEFAULT_CLOSE_DURATION_MS;
unsigned long nvsStoredOpenMs = DEFAULT_OPEN_DURATION_MS;
unsigned long nvsStoredCloseMs = DEFAULT_CLOSE_DURATION_MS;
bool isCalibrated = false;
bool isCalibratedOpen = false;
bool isCalibratedClose = false;
uint8_t currentPositionPct = 0;
uint8_t startPositionPct = 0;
unsigned long activeFlightStartTime = 0;
bool switchUnseated = false;
unsigned long lastCalibrationTimeOpen = 0;
unsigned long lastCalibrationTimeClose = 0;
unsigned long lastNVSWriteTime = 0;
bool hasIntermediateStop = false;

static TaskHandle_t safetyTaskHandle = NULL;
static volatile bool safetyTaskPaused = false;

void suspendSafetyTask() {
  if (doorStateMutex != NULL) {
    xSemaphoreTakeRecursive(doorStateMutex, portMAX_DELAY);
  }
  safetyTaskPaused = true;
  stopRelayTimer();
  digitalWrite(RELAY_PIN, HIGH);
  relayActive = false;
  pendingState = STATE_UNKNOWN;
  pendingPulsesCount = 0;
  pulseVerificationPending = false;
  if (doorStateMutex != NULL) {
    xSemaphoreGiveRecursive(doorStateMutex);
  }
  Serial.println("[Task] doorSafetyTask paused for OTA flash operation.");
}

void resumeSafetyTask() {
  if (doorStateMutex != NULL) {
    xSemaphoreTakeRecursive(doorStateMutex, portMAX_DELAY);
  }
  safetyTaskPaused = false;
  if (doorStateMutex != NULL) {
    xSemaphoreGiveRecursive(doorStateMutex);
  }
  Serial.println("[Task] doorSafetyTask resumed.");
}

bool isFirmwareUpdating() {
  return safetyTaskPaused;
}

void doorSafetyTask(void *pvParameters) {
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
  esp_task_wdt_add(NULL);
#endif
  unsigned long lastStackCheck = 0;
  for (;;) {
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
    esp_task_wdt_reset();
#endif
    if (safetyTaskPaused) {
      setLoggerStage(0, STAGE_OTA);
      vTaskDelay(pdMS_TO_TICKS(50));
      continue;
    }

    if (doorStateMutex != NULL && xSemaphoreTakeRecursive(doorStateMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
      if (!safetyTaskPaused) {
        setLoggerStage(0, STAGE_RELAY);
        handleRelay();
        setLoggerStage(0, STAGE_DEBOUNCE);
        checkSensorsWithDebounce();
        setLoggerStage(0, STAGE_LOGIC);
        updateLogic();
        setLoggerStage(0, STAGE_LOGGER_TICK);
        recordSensorHistoryTick();
        setLoggerStage(0, STAGE_IDLE);
      }
      xSemaphoreGiveRecursive(doorStateMutex);
    }

    if (!safetyTaskPaused && (millis() - lastStackCheck > 10000)) {
      lastStackCheck = millis();
      UBaseType_t highWaterMark = uxTaskGetStackHighWaterMark(NULL);
      setLoggerSafetyStackFree(static_cast<uint32_t>(highWaterMark));
#if ENABLE_SERIAL_DEBUG
      Serial.printf("[Task] doorSafetyTask Stack High-Water: %u bytes remaining\n", (unsigned int)highWaterMark);
#endif
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void startDoorSafetyTask() {
  xTaskCreatePinnedToCore(doorSafetyTask, "SafetyTask", 6144, NULL, 5, &safetyTaskHandle, 0);
}

SemaphoreHandle_t doorStateMutex = NULL;

DoorStateLock::DoorStateLock(TickType_t timeout) {
  acquired = (doorStateMutex != NULL && xSemaphoreTakeRecursive(doorStateMutex, timeout) == pdTRUE);
}

DoorStateLock::~DoorStateLock() {
  if (acquired && doorStateMutex != NULL) {
    xSemaphoreGiveRecursive(doorStateMutex);
  }
}

void clearFaultFlags() {
  obstacleWarning = false;
  sensorFault = false;
  sensorTimeoutError = false;
  failedToMove = false;
  midTrackStall = false;
}

uint8_t calculateCurrentPosition() {
  if (currentState == STATE_CLOSED) {
    return 0;
  }
  if (currentState == STATE_OPEN) {
    return 100;
  }
  if (currentState == STATE_STOPPED) {
    return currentPositionPct;
  }
  if (currentState == STATE_OPENING) {
    if (activeFlightStartTime == 0) return startPositionPct;
    unsigned long elapsed = millis() - activeFlightStartTime;
    unsigned long dur = (openDurationMs >= MIN_TRAVEL_TIME_MS) ? openDurationMs : DEFAULT_OPEN_DURATION_MS;
    unsigned long addedPct = (elapsed * 100UL) / dur;
    unsigned long pos = (unsigned long)startPositionPct + addedPct;
    if (pos > 100) pos = 100;
    return (uint8_t)pos;
  }
  if (currentState == STATE_CLOSING) {
    if (activeFlightStartTime == 0) return startPositionPct;
    unsigned long elapsed = millis() - activeFlightStartTime;
    unsigned long dur = (closeDurationMs >= MIN_TRAVEL_TIME_MS) ? closeDurationMs : DEFAULT_CLOSE_DURATION_MS;
    unsigned long subPct = (elapsed * 100UL) / dur;
    if (subPct >= (unsigned long)startPositionPct) {
      return 0;
    }
    return (uint8_t)(startPositionPct - subPct);
  }
  return currentPositionPct;
}

void initDoorHardware() {
  if (doorStateMutex == NULL) {
    doorStateMutex = xSemaphoreCreateRecursiveMutex();
  }

  // Active-LOW relay: drive HIGH before OUTPUT mode to prevent boot pulse
  digitalWrite(RELAY_PIN, HIGH);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(OPEN_SENSOR_PIN, INPUT_PULLUP);
  pinMode(CLOSED_SENSOR_PIN, INPUT_PULLUP);
  initRelayTimer();

  pendingState = STATE_UNKNOWN;
  pendingPulsesCount = 0;
  pulseVerificationPending = false;
  lastPulseTime = 0;
  relayTriggerTime = 0;
  relayActive = false;

  bool initialClose = !digitalRead(CLOSED_SENSOR_PIN);
  bool initialOpen = !digitalRead(OPEN_SENSOR_PIN);

  realClosedSensor = initialClose;
  realOpenSensor = initialOpen;
  lastReadingClosed = initialClose;
  lastReadingOpen = initialOpen;

  Preferences prefs;
  prefs.begin("garage", true);
  uint32_t packedState = prefs.getUInt("state_pk", 0);
  uint8_t savedCurr = (uint8_t)STATE_STOPPED;
  uint8_t savedPrev = (uint8_t)STATE_UNKNOWN;
  uint8_t savedStopPos = 0;
  if ((packedState >> 16) == 0x5A5A) {
    savedCurr = packedState & 0x07;
    savedPrev = (packedState >> 3) & 0x07;
    savedStopPos = (packedState >> 8) & 0x7F;
    openerCycleIndex = ((packedState >> 15) & 0x01) ? CYCLE_STOPPED_AFTER_UP : CYCLE_STOPPED_AFTER_DN;
  } else {
    savedCurr = prefs.getUChar("curr", (uint8_t)STATE_STOPPED);
    savedPrev = prefs.getUChar("prev", (uint8_t)STATE_UNKNOWN);
    savedStopPos = prefs.getUChar("stop_pos", 0);
  }
  openDurationMs = prefs.getUInt("open_ms", DEFAULT_OPEN_DURATION_MS);
  closeDurationMs = prefs.getUInt("close_ms", DEFAULT_CLOSE_DURATION_MS);
  isCalibratedOpen = prefs.getBool("cal_open", false);
  isCalibratedClose = prefs.getBool("cal_close", false);
  isCalibrated = prefs.getBool("cal_done", false) || (isCalibratedOpen && isCalibratedClose);
  prefs.end();

  if (openDurationMs < MIN_TRAVEL_TIME_MS || openDurationMs > MAX_TRAVEL_TIME_MS) {
    openDurationMs = DEFAULT_OPEN_DURATION_MS;
    logSystemEvent(LOG_WARN, "NVS_CAL_CLAMPED", "Stored open duration out of bounds; restored default");
  }
  if (closeDurationMs < MIN_TRAVEL_TIME_MS || closeDurationMs > MAX_TRAVEL_TIME_MS) {
    closeDurationMs = DEFAULT_CLOSE_DURATION_MS;
    logSystemEvent(LOG_WARN, "NVS_CAL_CLAMPED", "Stored close duration out of bounds; restored default");
  }
  nvsStoredOpenMs = openDurationMs;
  nvsStoredCloseMs = closeDurationMs;

  lastCalibrationTimeOpen = 0;
  lastCalibrationTimeClose = 0;

  if (initialClose && !initialOpen) {
    currentState = STATE_CLOSED;
    previousState = STATE_CLOSED;
    openerCycleIndex = CYCLE_STOPPED_AFTER_DN;
    lastCommandedDirection = STATE_CLOSING;
    currentPositionPct = 0;
    startPositionPct = 0;
    switchUnseated = false;
    Serial.println("BOOT (1st Order): CLOSED limit switch active. State set to CLOSED.");
    saveStateToNVS();
  }
  else if (initialOpen && !initialClose) {
    currentState = STATE_OPEN;
    previousState = STATE_OPEN;
    openerCycleIndex = CYCLE_STOPPED_AFTER_UP;
    lastCommandedDirection = STATE_OPENING;
    currentPositionPct = 100;
    startPositionPct = 100;
    switchUnseated = false;
    Serial.println("BOOT (1st Order): OPEN limit switch active. State set to OPEN.");
    saveStateToNVS();
  }
  else {
    currentState = STATE_STOPPED;
    currentPositionPct = (savedStopPos <= 100) ? savedStopPos : 50;
    startPositionPct = currentPositionPct;
    switchUnseated = false;

    if (savedCurr == STATE_OPENING || savedPrev == STATE_OPENING) {
      previousState = STATE_OPENING;
      openerCycleIndex = CYCLE_STOPPED_AFTER_UP;
      lastCommandedDirection = previousState;
      Serial.println("BOOT (2nd Order): Pre-power loss movement recovered -> WAS OPENING.");
    }
    else if (savedCurr == STATE_CLOSING || savedPrev == STATE_CLOSING) {
      previousState = STATE_CLOSING;
      openerCycleIndex = CYCLE_STOPPED_AFTER_DN;
      lastCommandedDirection = previousState;
      Serial.println("BOOT (2nd Order): Pre-power loss movement recovered -> WAS CLOSING.");
    }
    else if (savedPrev != STATE_UNKNOWN) {
      previousState = (DoorState)savedPrev;
      openerCycleIndex = (previousState == STATE_OPENING) ? CYCLE_STOPPED_AFTER_UP : CYCLE_STOPPED_AFTER_DN;
      lastCommandedDirection = previousState;
      Serial.printf("BOOT (2nd Order): Recovered previousState -> %s.\n", getDebugString(previousState));
    }
    else {
      previousState = STATE_UNKNOWN;
      openerCycleIndex = CYCLE_STOPPED_AFTER_DN;
      lastCommandedDirection = STATE_UNKNOWN;
      Serial.println("BOOT (2nd Order): No prior state in NVS. Defaulting previousState to UNKNOWN.");
    }

    if (initialClose && initialOpen) {
      logSystemEvent(LOG_ERROR, "BOOT_SENSOR_FAULT", "Booted with both limit switches active simultaneously");
    } else {
      logSystemEvent(LOG_WARN, "BOOT_MIDTRACK", "Mid-track power-loss recovery; door forced STOPPED");
    }

    saveStateToNVS();
  }
}

// Commit states to NVS on transition; change-filters prevent flash wear
void saveStateToNVS() {
  Preferences prefs;
  prefs.begin("garage", false);
  uint8_t existingCurr = prefs.getUChar("curr", 255);
  uint8_t existingPrev = prefs.getUChar("prev", 255);

  if (existingCurr != (uint8_t)currentState || existingPrev != (uint8_t)previousState) {
    prefs.putUChar("curr", (uint8_t)currentState);
    prefs.putUChar("prev", (uint8_t)previousState);
    prefs.putBool("s_close", realClosedSensor);
    prefs.putBool("s_open", realOpenSensor);
  }

  uint8_t targetStopPos = 50;
  if (currentState == STATE_CLOSED) {
    targetStopPos = 0;
  } else if (currentState == STATE_OPEN) {
    targetStopPos = 100;
  } else if (currentState == STATE_STOPPED) {
    targetStopPos = currentPositionPct;
  } else {
    uint8_t existingStopPos = prefs.getUChar("stop_pos", 50);
    targetStopPos = (existingStopPos > 0 && existingStopPos < 100) ? existingStopPos : 50;
  }

  uint32_t packedState = (currentState & 0x07) |
                         ((previousState & 0x07) << 3) |
                         ((realClosedSensor ? 1 : 0) << 6) |
                         ((realOpenSensor ? 1 : 0) << 7) |
                         ((targetStopPos & 0x7F) << 8) |
                         (((openerCycleIndex == CYCLE_STOPPED_AFTER_UP || openerCycleIndex == CYCLE_MOVING_DOWN) ? 1 : 0) << 15) |
                         ((uint32_t)0x5A5A << 16);

  if (prefs.getUInt("state_pk", 0) != packedState) {
    prefs.putUInt("state_pk", packedState);
  }

  if (currentState == STATE_CLOSED || currentState == STATE_OPEN || currentState == STATE_STOPPED) {
    if (prefs.getUChar("stop_pos", 255) != targetStopPos) {
      prefs.putUChar("stop_pos", targetStopPos);
    }
  }

  // NVS write throttling: resting at CLOSED, >=5min cooldown, >=200ms drift or pending calibration commit
  if (currentState == STATE_CLOSED && (millis() - lastNVSWriteTime >= NVS_WRITE_COOLDOWN_MS || lastNVSWriteTime == 0)) {
    bool nvsUpdated = false;
    unsigned long openDelta = (openDurationMs > nvsStoredOpenMs) ? (openDurationMs - nvsStoredOpenMs) : (nvsStoredOpenMs - openDurationMs);
    if (openDelta >= CALIBRATION_NVS_MIN_DELTA_MS) {
      prefs.putUInt("open_ms", (uint32_t)openDurationMs);
      nvsStoredOpenMs = openDurationMs;
      nvsUpdated = true;
    }
    unsigned long closeDelta = (closeDurationMs > nvsStoredCloseMs) ? (closeDurationMs - nvsStoredCloseMs) : (nvsStoredCloseMs - closeDurationMs);
    if (closeDelta >= CALIBRATION_NVS_MIN_DELTA_MS) {
      prefs.putUInt("close_ms", (uint32_t)closeDurationMs);
      nvsStoredCloseMs = closeDurationMs;
      nvsUpdated = true;
    }
    if ((isCalibratedOpen && !prefs.getBool("cal_open", false)) ||
        (isCalibratedClose && !prefs.getBool("cal_close", false))) {
      nvsUpdated = true;
    }
    if (nvsUpdated) {
      prefs.putBool("cal_open", isCalibratedOpen);
      prefs.putBool("cal_close", isCalibratedClose);
      prefs.putBool("cal_done", isCalibrated);
      lastNVSWriteTime = millis();
      Serial.printf("NVS Flash Commit: open_ms=%lu, close_ms=%lu\n", openDurationMs, closeDurationMs);
    }
  }

  prefs.end();
}

void handleCalibrateReset(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\", \"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\", \"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating()) {
    request->send(409, "application/json", "{\"status\":\"error\", \"message\":\"Firmware update in progress. Controls locked.\"}");
    return;
  }
  {
    DoorStateLock lock;
    if (!lock.acquired) {
      logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on POST /calibrate/reset");
      request->send(503, "application/json", "{\"status\":\"error\", \"message\":\"Door controller busy\"}");
      return;
    }

    if (currentState == STATE_OPENING || currentState == STATE_CLOSING || relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0)) {
      logSystemEvent(LOG_WARN, "CAL_RESET_BUSY", "Calibration reset rejected while door moving or busy");
      request->send(409, "application/json", "{\"status\":\"error\", \"message\":\"Cannot reset calibration while door is in motion\"}");
      return;
    }

    openDurationMs = DEFAULT_OPEN_DURATION_MS;
    closeDurationMs = DEFAULT_CLOSE_DURATION_MS;
    nvsStoredOpenMs = DEFAULT_OPEN_DURATION_MS;
    nvsStoredCloseMs = DEFAULT_CLOSE_DURATION_MS;
    isCalibrated = false;
    isCalibratedOpen = false;
    isCalibratedClose = false;
    lastCalibrationTimeOpen = 0;
    lastCalibrationTimeClose = 0;

    Preferences prefs;
    prefs.begin("garage", false);
    prefs.putUInt("open_ms", (uint32_t)DEFAULT_OPEN_DURATION_MS);
    prefs.putUInt("close_ms", (uint32_t)DEFAULT_CLOSE_DURATION_MS);
    prefs.putBool("cal_open", false);
    prefs.putBool("cal_close", false);
    prefs.putBool("cal_done", false);
    prefs.end();
  }

  Serial.println("ACTION: Calibration reset to defaults (17.0s) & daily quota cleared.");
  recordTraceEvent(TRACE_CAL, "CAL_RST", 0, 0);
  request->send(200, "application/json", "{\"status\":\"success\", \"message\":\"Calibration reset to defaults.\"}");
}

void triggerRelay() {
  Serial.println("ACTION: Toggling Relay Pulse (200ms)");
  stopRelayTimer();
  relayTriggerTime = millis();
  lastPulseTime = relayTriggerTime;
  digitalWrite(RELAY_PIN, LOW);
  relayActive = true;
  armRelayTimer();
  openerCycleIndex = (openerCycleIndex + 1) % 4;
  recordTraceEvent(TRACE_RELAY, "PULSE", static_cast<int32_t>(currentState), static_cast<int32_t>(pendingPulsesCount));
}

void releaseRelayIfExpired() {
  if (relayActive && (millis() - relayTriggerTime >= RELAY_PRESS_TIME)) {
    stopRelayTimer();
    digitalWrite(RELAY_PIN, HIGH);
    relayActive = false;
  }
}

void handleRelay() {
  releaseRelayIfExpired();

  if (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0 && !relayActive && (millis() - relayTriggerTime >= PENDING_RELAY_DELAY)) {
    triggerRelay();

    if (pendingState == STATE_STOPPED) {
      currentState = STATE_STOPPED;
      lastStateChangeTime = millis();
      switchUnseated = false;
      pulseVerificationPending = false;
      pendingState = STATE_UNKNOWN;
      pendingPulsesCount = 0;
      saveStateToNVS();
      Serial.println("Auto-Stop Sequence Completed: Door STOPPED cleanly.");
    } else if (pendingPulsesCount > 1) {
      pendingPulsesCount = pendingPulsesCount - 1;
    } else {
      bool fromClosedSwitch = (currentState == STATE_CLOSED || realClosedSensor) && (pendingState == STATE_OPENING);
      bool fromOpenSwitch = (currentState == STATE_OPEN || realOpenSensor) && (pendingState == STATE_CLOSING);

      if (currentState != STATE_STOPPED) {
        previousState = currentState;
      }
      currentState = pendingState;
      lastCommandedDirection = currentState;
      lastStateChangeTime = millis();
      activeFlightStartTime = relayTriggerTime;

      if (fromClosedSwitch) {
        previousState = STATE_CLOSED;
        currentPositionPct = 0;
        startPositionPct = 0;
        hasIntermediateStop = false;
        switchUnseated = false;
        pulseVerificationPending = true;
        pulseOriginState = STATE_CLOSED;
      } else if (fromOpenSwitch) {
        previousState = STATE_OPEN;
        currentPositionPct = 100;
        startPositionPct = 100;
        hasIntermediateStop = false;
        switchUnseated = false;
        pulseVerificationPending = true;
        pulseOriginState = STATE_OPEN;
      } else {
        startPositionPct = currentPositionPct;
        hasIntermediateStop = true;
        switchUnseated = true;
        pulseVerificationPending = false;
      }

      Serial.printf("Auto-Reverse State Transition: %s\n", getDebugString(currentState));
      recordTraceEvent(TRACE_STATE, "REV_TR", static_cast<int32_t>(previousState), static_cast<int32_t>(currentState));
      saveStateToNVS();
      pendingState = STATE_UNKNOWN;
      pendingPulsesCount = 0;
    }
  }

  if (pulseVerificationPending && (millis() - lastPulseTime >= SENSOR_DISENGAGE_TIMEOUT)) {
    if ((pulseOriginState == STATE_CLOSED && realClosedSensor) ||
        (pulseOriginState == STATE_OPEN && realOpenSensor)) {
      failedToMove = true;
      logSystemEvent(LOG_ERROR, "FAILED_TO_MOVE", "Relay pulsed but origin limit switch failed to disengage");
      Serial.println("FAULT: Pulse sent but limit switch failed to disengage! Motor locked or unpowered.");
      if (currentState == STATE_OPENING || currentState == STATE_CLOSING) {
        currentState = (pulseOriginState == STATE_CLOSED) ? STATE_CLOSED : STATE_OPEN;
        openerCycleIndex = (pulseOriginState == STATE_CLOSED) ? CYCLE_STOPPED_AFTER_DN : CYCLE_STOPPED_AFTER_UP;
        pendingState = STATE_UNKNOWN;
        pendingPulsesCount = 0;
        saveStateToNVS();
      }
    }
    pulseVerificationPending = false;
  }
}

void handleToggle(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\", \"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\", \"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating()) {
    request->send(409, "application/json", "{\"status\":\"error\", \"message\":\"Firmware update in progress. Controls locked.\"}");
    return;
  }

  int httpCode = 200;
  const char* responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered\"}";

  {
    DoorStateLock lock;
    if (!lock.acquired) {
      logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on POST /toggle");
      request->send(503, "application/json", "{\"status\":\"error\", \"message\":\"Door controller busy\"}");
      return;
    }

    if (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0) {
      if (pendingState == STATE_STOPPED) {
        httpCode = 200;
        responseJson = "{\"status\":\"ignored\", \"message\":\"Stop pulse already queued for moving door.\"}";
      } else {
        bool motorMoving = (pendingPulsesCount == 2);
        bool relayBusy = relayActive || (millis() - relayTriggerTime < PENDING_RELAY_DELAY);
        if (motorMoving && relayBusy) {
          previousState = (pendingState == STATE_OPENING) ? STATE_CLOSING : STATE_OPENING;
          lastCommandedDirection = previousState;
          pendingState = STATE_STOPPED;
          pendingPulsesCount = 1;
          currentState = STATE_STOPPED;
          lastStateChangeTime = millis();
          saveStateToNVS();
          clearFaultFlags();
          httpCode = 200;
          responseJson = "{\"status\":\"success\", \"message\":\"Queued clean stop pulse for moving door. Door remains stopped.\"}";
        } else {
          if (motorMoving) {
            previousState = (pendingState == STATE_OPENING) ? STATE_CLOSING : STATE_OPENING;
            lastCommandedDirection = previousState;
          }
          pendingState = STATE_UNKNOWN;
          pendingPulsesCount = 0;
          currentState = STATE_STOPPED;
          lastStateChangeTime = millis();
          saveStateToNVS();
          if (motorMoving) {
            triggerRelay();
          }
          clearFaultFlags();
          httpCode = 200;
          responseJson = "{\"status\":\"success\", \"message\":\"Cancelled pending movement. Door remains stopped.\"}";
        }
      }
    }
    else if (lastPulseTime > 0 && (millis() - lastPulseTime < COMMAND_LOCKOUT_MS)) {
      logSystemEvent(LOG_WARN, "CMD_RATE_LIMIT", "POST /toggle rejected by 500ms command lockout");
      httpCode = 429;
      responseJson = "{\"status\":\"error\", \"message\":\"Command rate limit: Please wait 500ms between triggers.\"}";
    }
    else if (relayActive) {
      logSystemEvent(LOG_WARN, "CMD_BUSY", "POST /toggle rejected while relay active");
      httpCode = 429;
      responseJson = "{\"status\":\"error\", \"message\":\"Relay is actively pressing. Please wait.\"}";
    }
    else {
      clearFaultFlags();
      pendingState = STATE_UNKNOWN;
      pendingPulsesCount = 0;

      if (currentState == STATE_CLOSED || currentState == STATE_OPEN) {
        pulseVerificationPending = true;
        pulseOriginState = currentState;
      } else {
        pulseVerificationPending = false;
      }

      triggerRelay();

      DoorState nextState = currentState;

      if (currentState == STATE_OPENING || currentState == STATE_CLOSING) {
        nextState = STATE_STOPPED;
        currentPositionPct = calculateCurrentPosition();
        startPositionPct = currentPositionPct;
        hasIntermediateStop = true;
        switchUnseated = false;
      }
      else if (currentState == STATE_STOPPED || currentState == STATE_UNKNOWN) {
        startPositionPct = currentPositionPct;
        hasIntermediateStop = true;
        switchUnseated = true;
        activeFlightStartTime = relayTriggerTime;

        if (realClosedSensor && realOpenSensor) {
          lastCommandedDirection = (lastCommandedDirection == STATE_OPENING) ? STATE_CLOSING : STATE_OPENING;
          nextState = lastCommandedDirection;
        }
        else if (realClosedSensor) {
          currentState = STATE_CLOSED;
          pulseVerificationPending = true;
          pulseOriginState = STATE_CLOSED;
          currentPositionPct = 0;
          startPositionPct = 0;
          switchUnseated = false;
          hasIntermediateStop = false;
          nextState = STATE_OPENING;
        }
        else if (realOpenSensor) {
          currentState = STATE_OPEN;
          pulseVerificationPending = true;
          pulseOriginState = STATE_OPEN;
          currentPositionPct = 100;
          startPositionPct = 100;
          switchUnseated = false;
          hasIntermediateStop = false;
          nextState = STATE_CLOSING;
        }
        else if (previousState == STATE_OPENING) nextState = STATE_CLOSING;
        else if (previousState == STATE_CLOSING) nextState = STATE_OPENING;
        else if (previousState == STATE_CLOSED) nextState = STATE_OPENING;
        else if (previousState == STATE_OPEN) nextState = STATE_CLOSING;
        else {
          lastCommandedDirection = (lastCommandedDirection == STATE_OPENING) ? STATE_CLOSING : STATE_OPENING;
          nextState = lastCommandedDirection;
        }
        lastCommandedDirection = nextState;
      }
      else if (currentState == STATE_CLOSED) {
        nextState = STATE_OPENING;
        lastCommandedDirection = STATE_OPENING;
        startPositionPct = 0;
        switchUnseated = false;
        activeFlightStartTime = relayTriggerTime;
        hasIntermediateStop = false;
      }
      else if (currentState == STATE_OPEN) {
        nextState = STATE_CLOSING;
        lastCommandedDirection = STATE_CLOSING;
        startPositionPct = 100;
        switchUnseated = false;
        activeFlightStartTime = relayTriggerTime;
        hasIntermediateStop = false;
      }

      if (nextState != currentState) {
        previousState = currentState;
        currentState = nextState;
        lastStateChangeTime = millis();
        Serial.printf("Toggle State Transition: %s\n", getDebugString(currentState));
        recordTraceEvent(TRACE_CMD, "TOGGLE", static_cast<int32_t>(previousState), static_cast<int32_t>(currentState));
        saveStateToNVS();
      }

      httpCode = 200;
      responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered\"}";
    }
  }

  request->send(httpCode, "application/json", responseJson);
}

void handleOn(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\", \"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\", \"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating()) {
    request->send(409, "application/json", "{\"status\":\"error\", \"message\":\"Firmware update in progress. Controls locked.\"}");
    return;
  }

  int httpCode = 200;
  const char* responseJson = "";

  {
    DoorStateLock lock;
    if (!lock.acquired) {
      logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on POST /on");
      request->send(503, "application/json", "{\"status\":\"error\", \"message\":\"Door controller busy\"}");
      return;
    }

    if ((pendingState == STATE_OPENING && pendingPulsesCount > 0) || currentState == STATE_OPEN || currentState == STATE_OPENING || (realOpenSensor && !realClosedSensor)) {
      httpCode = 200;
      responseJson = "{\"status\":\"ignored\", \"message\":\"Door is already open or opening.\"}";
    }
    else if (lastPulseTime > 0 && (millis() - lastPulseTime < COMMAND_LOCKOUT_MS)) {
      logSystemEvent(LOG_WARN, "CMD_RATE_LIMIT", "POST /on rejected by 500ms command lockout");
      httpCode = 429;
      responseJson = "{\"status\":\"error\", \"message\":\"Command rate limit: Please wait 500ms between triggers.\"}";
    }
    else if (relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0)) {
      logSystemEvent(LOG_WARN, "CMD_BUSY", "POST /on rejected while relay active or sequence pending");
      httpCode = 429;
      responseJson = "{\"status\":\"error\", \"message\":\"Relay is actively pressing or pending sequence. Please wait.\"}";
    }
    else {
      clearFaultFlags();

      triggerRelay();
      lastCommandedDirection = STATE_OPENING;
      recordTraceEvent(TRACE_CMD, "CMD_ON", static_cast<int32_t>(currentState), static_cast<int32_t>(currentPositionPct));

      if (currentState == STATE_CLOSED || (realClosedSensor && !realOpenSensor)) {
        currentState = STATE_CLOSED;
        pulseVerificationPending = true;
        pulseOriginState = STATE_CLOSED;
        startPositionPct = 0;
        switchUnseated = false;
        activeFlightStartTime = relayTriggerTime;
        hasIntermediateStop = false;
        previousState = currentState;
        currentState = STATE_OPENING;
        lastStateChangeTime = millis();
        pendingState = STATE_UNKNOWN;
        pendingPulsesCount = 0;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered to OPEN door.\"}";
      }
      else if (currentState == STATE_CLOSING) {
        currentPositionPct = calculateCurrentPosition();
        startPositionPct = currentPositionPct;
        hasIntermediateStop = true;
        switchUnseated = false;
        previousState = currentState;
        currentState = STATE_STOPPED;
        pendingState = STATE_OPENING;
        pendingPulsesCount = 1;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered to STOP closing; queued OPEN in 500ms.\"}";
      }
      else if (currentState == STATE_STOPPED && previousState == STATE_OPENING && (!realClosedSensor || !realOpenSensor)) {
        pendingState = STATE_OPENING;
        pendingPulsesCount = 2;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay sequence started; queued OPEN in 500ms.\"}";
      }
      else {
        startPositionPct = currentPositionPct;
        activeFlightStartTime = relayTriggerTime;
        hasIntermediateStop = true;
        switchUnseated = true;
        pulseVerificationPending = false;
        previousState = currentState;
        currentState = STATE_OPENING;
        lastStateChangeTime = millis();
        // Retain target direction with 0 pulses so updateLogic() auto-reverses if the door hits CLOSED limit
        pendingState = STATE_OPENING;
        pendingPulsesCount = 0;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered to OPEN door.\"}";
      }
    }
  }

  request->send(httpCode, "application/json", responseJson);
}

void handleOff(AsyncWebServerRequest* request) {
  if (!isSameOriginRequest(request)) {
    request->send(403, "application/json", "{\"status\":\"error\", \"message\":\"Cross-origin request forbidden\"}");
    return;
  }
  if (!isAuthorizedRequest(request)) {
    request->send(401, "application/json", "{\"status\":\"error\", \"message\":\"Unauthorized: invalid or missing API token\"}");
    return;
  }
  if (isFirmwareUpdating()) {
    request->send(409, "application/json", "{\"status\":\"error\", \"message\":\"Firmware update in progress. Controls locked.\"}");
    return;
  }

  int httpCode = 200;
  const char* responseJson = "";

  {
    DoorStateLock lock;
    if (!lock.acquired) {
      logSystemEvent(LOG_ERROR, "LOCK_TIMEOUT", "Mutex timeout on POST /off");
      request->send(503, "application/json", "{\"status\":\"error\", \"message\":\"Door controller busy\"}");
      return;
    }

    if ((pendingState == STATE_CLOSING && pendingPulsesCount > 0) || currentState == STATE_CLOSED || currentState == STATE_CLOSING || (realClosedSensor && !realOpenSensor)) {
      httpCode = 200;
      responseJson = "{\"status\":\"ignored\", \"message\":\"Door is already closed or closing.\"}";
    }
    else if (lastPulseTime > 0 && (millis() - lastPulseTime < COMMAND_LOCKOUT_MS)) {
      logSystemEvent(LOG_WARN, "CMD_RATE_LIMIT", "POST /off rejected by 500ms command lockout");
      httpCode = 429;
      responseJson = "{\"status\":\"error\", \"message\":\"Command rate limit: Please wait 500ms between triggers.\"}";
    }
    else if (relayActive || (pendingState != STATE_UNKNOWN && pendingPulsesCount > 0)) {
      logSystemEvent(LOG_WARN, "CMD_BUSY", "POST /off rejected while relay active or sequence pending");
      httpCode = 429;
      responseJson = "{\"status\":\"error\", \"message\":\"Relay is actively pressing or pending sequence. Please wait.\"}";
    }
    else {
      clearFaultFlags();

      triggerRelay();
      lastCommandedDirection = STATE_CLOSING;
      recordTraceEvent(TRACE_CMD, "CMD_OFF", static_cast<int32_t>(currentState), static_cast<int32_t>(currentPositionPct));

      if (currentState == STATE_OPEN || (realOpenSensor && !realClosedSensor)) {
        currentState = STATE_OPEN;
        pulseVerificationPending = true;
        pulseOriginState = STATE_OPEN;
        startPositionPct = 100;
        switchUnseated = false;
        activeFlightStartTime = relayTriggerTime;
        hasIntermediateStop = false;
        previousState = currentState;
        currentState = STATE_CLOSING;
        lastStateChangeTime = millis();
        pendingState = STATE_UNKNOWN;
        pendingPulsesCount = 0;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered to CLOSE door.\"}";
      }
      else if (currentState == STATE_OPENING) {
        currentPositionPct = calculateCurrentPosition();
        startPositionPct = currentPositionPct;
        hasIntermediateStop = true;
        switchUnseated = false;
        previousState = currentState;
        currentState = STATE_STOPPED;
        pendingState = STATE_CLOSING;
        pendingPulsesCount = 1;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered to STOP opening; queued CLOSE in 500ms.\"}";
      }
      else if (currentState == STATE_STOPPED && previousState == STATE_CLOSING && (!realClosedSensor || !realOpenSensor)) {
        pendingState = STATE_CLOSING;
        pendingPulsesCount = 2;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay sequence started; queued CLOSE in 500ms.\"}";
      }
      else {
        startPositionPct = currentPositionPct;
        activeFlightStartTime = relayTriggerTime;
        hasIntermediateStop = true;
        switchUnseated = true;
        pulseVerificationPending = false;
        previousState = currentState;
        currentState = STATE_CLOSING;
        lastStateChangeTime = millis();
        // Retain target direction with 0 pulses so updateLogic() auto-reverses if the door hits OPEN limit
        pendingState = STATE_CLOSING;
        pendingPulsesCount = 0;
        saveStateToNVS();
        httpCode = 200;
        responseJson = "{\"status\":\"success\", \"message\":\"Relay triggered to CLOSE door.\"}";
      }
    }
  }

  request->send(httpCode, "application/json", responseJson);
}

void checkSensorsWithDebounce() {
  bool readingClosed = !digitalRead(CLOSED_SENSOR_PIN);
  bool readingOpen = !digitalRead(OPEN_SENSOR_PIN);

  if (readingClosed != lastReadingClosed) {
    lastDebounceTimeClosed = millis();
  }
  if (readingOpen != lastReadingOpen) {
    lastDebounceTimeOpen = millis();
  }

  if ((millis() - lastDebounceTimeClosed) > DEBOUNCE_DELAY) {
    realClosedSensor = readingClosed;
  }
  if ((millis() - lastDebounceTimeOpen) > DEBOUNCE_DELAY) {
    realOpenSensor = readingOpen;
  }

  lastReadingClosed = readingClosed;
  lastReadingOpen = readingOpen;
}

void updateLogic() {
  DoorState detectedState = currentState;

  if (pulseVerificationPending) {
    if ((pulseOriginState == STATE_CLOSED && !realClosedSensor) ||
        (pulseOriginState == STATE_OPEN && !realOpenSensor)) {
      pulseVerificationPending = false;
      failedToMove = false;
      switchUnseated = true;
    }
  }

  if (realClosedSensor && realOpenSensor) {
    if (!sensorFault) {
      logSystemEvent(LOG_ERROR, "SENSOR_FAULT", "Both open and closed limit switches active simultaneously");
    }
    sensorFault = true;
    hasIntermediateStop = true;
    if (currentState != STATE_STOPPED) {
      Serial.println("FAULT: Both Open and Closed limit switches reading active! Forcing STOPPED.");
    }
    detectedState = STATE_STOPPED;
  }
  else if (realClosedSensor) {
    sensorFault = false;
    sensorTimeoutError = false;
    midTrackStall = false;

    if (currentState == STATE_OPENING && previousState == STATE_CLOSED && (millis() - lastStateChangeTime < SENSOR_DISENGAGE_TIMEOUT)) {
      if (!pulseVerificationPending && switchUnseated) {
        detectedState = STATE_CLOSED;
        currentPositionPct = 0;
        startPositionPct = 0;
        switchUnseated = false;
      } else {
        detectedState = STATE_OPENING;
      }
    } else {
      if (currentState == STATE_OPENING) {
        Serial.println("DIRECTION CORRECTION / OBSTACLE: Expected OPENING, but CLOSED limit switch triggered! Flagging OBSTACLE_WARNING.");
        obstacleWarning = true;
        hasIntermediateStop = true;
        logSystemEvent(LOG_WARN, "OBSTACLE_OPENING", "Expected OPENING but CLOSED limit switch triggered");
      } else if (currentState == STATE_CLOSING) {
        if (activeFlightStartTime > 0 && !hasIntermediateStop) {
          unsigned long rawFlightMs = millis() - activeFlightStartTime;
          unsigned long measuredFlightMs = rawFlightMs + REED_SWITCH_CLOSE_OFFSET_MS;
          bool inWindow = (measuredFlightMs >= MIN_TRAVEL_TIME_MS && measuredFlightMs <= MAX_TRAVEL_TIME_MS);
          unsigned long closeFlightDelta = (measuredFlightMs > closeDurationMs) ? (measuredFlightMs - closeDurationMs) : (closeDurationMs - measuredFlightMs);
          bool closeCalibrated = isCalibratedClose || (isCalibrated && lastCalibrationTimeClose > 0);
          bool noOutlier = (!closeCalibrated || (closeFlightDelta <= CALIBRATION_MAX_DEVIATION_MS));
          bool dailyReady = (!closeCalibrated || (lastCalibrationTimeClose == 0) || (millis() - lastCalibrationTimeClose >= CALIBRATION_INTERVAL_MS));

          if (inWindow && noOutlier && dailyReady) {
            closeDurationMs = (closeDurationMs * 3UL + measuredFlightMs) / 4UL;
            isCalibratedClose = true;
            isCalibrated = true;
            lastCalibrationTimeClose = millis();
            Serial.printf("CALIBRATION: CLOSE duration calibrated: %lu ms (raw: %lu ms + %lu ms offset)\n", closeDurationMs, rawFlightMs, REED_SWITCH_CLOSE_OFFSET_MS);
            recordTraceEvent(TRACE_CAL, "CAL_CLS", static_cast<int32_t>(closeDurationMs), static_cast<int32_t>(measuredFlightMs));
          } else if (!inWindow || !noOutlier) {
            logSystemEvent(LOG_WARN, "CAL_CLOSE_OUTLIER", "Full close stroke duration outside calibration bounds");
          }
        }
      }
      detectedState = STATE_CLOSED;
      currentPositionPct = 0;
      startPositionPct = 0;
      switchUnseated = false;
      if (pendingState == STATE_OPENING) {
        pendingPulsesCount = 1;
      } else {
        pendingState = STATE_UNKNOWN;
        pendingPulsesCount = 0;
      }
    }
  }
  else if (realOpenSensor) {
    sensorFault = false;
    sensorTimeoutError = false;
    midTrackStall = false;

    if (currentState == STATE_CLOSING && previousState == STATE_OPEN && (millis() - lastStateChangeTime < SENSOR_DISENGAGE_TIMEOUT)) {
      if (!pulseVerificationPending && switchUnseated) {
        detectedState = STATE_OPEN;
        currentPositionPct = 100;
        startPositionPct = 100;
        switchUnseated = false;
      } else {
        detectedState = STATE_CLOSING;
      }
    } else {
      if (currentState == STATE_CLOSING) {
        Serial.println("DIRECTION CORRECTION / OBSTACLE: Expected CLOSING, but OPEN limit switch triggered! Flagging OBSTACLE_WARNING.");
        obstacleWarning = true;
        hasIntermediateStop = true;
        logSystemEvent(LOG_WARN, "OBSTACLE_CLOSING", "Expected CLOSING but OPEN limit switch triggered");
      } else if (currentState == STATE_OPENING) {
        if (activeFlightStartTime > 0 && !hasIntermediateStop) {
          unsigned long rawFlightMs = millis() - activeFlightStartTime;
          unsigned long measuredFlightMs = rawFlightMs + REED_SWITCH_OPEN_OFFSET_MS;
          bool inWindow = (measuredFlightMs >= MIN_TRAVEL_TIME_MS && measuredFlightMs <= MAX_TRAVEL_TIME_MS);
          unsigned long openFlightDelta = (measuredFlightMs > openDurationMs) ? (measuredFlightMs - openDurationMs) : (openDurationMs - measuredFlightMs);
          bool openCalibrated = isCalibratedOpen || (isCalibrated && lastCalibrationTimeOpen > 0);
          bool noOutlier = (!openCalibrated || (openFlightDelta <= CALIBRATION_MAX_DEVIATION_MS));
          bool dailyReady = (!openCalibrated || (lastCalibrationTimeOpen == 0) || (millis() - lastCalibrationTimeOpen >= CALIBRATION_INTERVAL_MS));

          if (inWindow && noOutlier && dailyReady) {
            openDurationMs = (openDurationMs * 3UL + measuredFlightMs) / 4UL;
            isCalibratedOpen = true;
            isCalibrated = true;
            lastCalibrationTimeOpen = millis();
            Serial.printf("CALIBRATION: OPEN duration calibrated: %lu ms (raw: %lu ms + %lu ms offset)\n", openDurationMs, rawFlightMs, REED_SWITCH_OPEN_OFFSET_MS);
            recordTraceEvent(TRACE_CAL, "CAL_OPN", static_cast<int32_t>(openDurationMs), static_cast<int32_t>(measuredFlightMs));
          } else if (!inWindow || !noOutlier) {
            logSystemEvent(LOG_WARN, "CAL_OPEN_OUTLIER", "Full open stroke duration outside calibration bounds");
          }
        }
      }
      detectedState = STATE_OPEN;
      currentPositionPct = 100;
      startPositionPct = 100;
      switchUnseated = false;
      if (pendingState == STATE_CLOSING) {
        pendingPulsesCount = 1;
      } else {
        pendingState = STATE_UNKNOWN;
        pendingPulsesCount = 0;
      }
    }
  }
  else if (!realClosedSensor && !realOpenSensor) {
    sensorFault = false;
    if (currentState == STATE_CLOSED) {
      if (previousState == STATE_CLOSING && (millis() - lastStateChangeTime < SENSOR_DISENGAGE_TIMEOUT)) {
        detectedState = STATE_CLOSED;
      } else {
        Serial.println("MANUAL OVERRIDE: CLOSED switch opened externally! Transitioning to OPENING.");
        logSystemEvent(LOG_WARN, "MANUAL_OVERRIDE", "CLOSED limit switch unseated externally without ESP32 pulse");
        detectedState = STATE_OPENING;
        lastCommandedDirection = detectedState;
        startPositionPct = 0;
        switchUnseated = true;
        activeFlightStartTime = millis();
        hasIntermediateStop = true;
        pendingState = STATE_UNKNOWN;
        pendingPulsesCount = 0;
        failedToMove = false;
      }
    }
    else if (currentState == STATE_OPEN) {
      if (previousState == STATE_OPENING && (millis() - lastStateChangeTime < SENSOR_DISENGAGE_TIMEOUT)) {
        detectedState = STATE_OPEN;
      } else {
        Serial.println("MANUAL OVERRIDE: OPEN switch opened externally! Transitioning to CLOSING.");
        logSystemEvent(LOG_WARN, "MANUAL_OVERRIDE", "OPEN limit switch unseated externally without ESP32 pulse");
        detectedState = STATE_CLOSING;
        lastCommandedDirection = detectedState;
        startPositionPct = 100;
        switchUnseated = true;
        activeFlightStartTime = millis();
        hasIntermediateStop = true;
        pendingState = STATE_UNKNOWN;
        pendingPulsesCount = 0;
        failedToMove = false;
      }
    }
  }

  if ((currentState == STATE_OPENING || currentState == STATE_CLOSING) &&
      (detectedState == STATE_OPENING || detectedState == STATE_CLOSING) &&
      (millis() - lastStateChangeTime >= MOVEMENT_TIMEOUT)) {
    detectedState = STATE_STOPPED;
    sensorTimeoutError = true;
    midTrackStall = true;
    hasIntermediateStop = true;
    currentPositionPct = calculateCurrentPosition();
    startPositionPct = currentPositionPct;
    switchUnseated = false;
    pendingState = STATE_UNKNOWN;
    pendingPulsesCount = 0;
    Serial.println("TIMEOUT / STALL: Door movement exceeded timeout without hitting limit switch. Forcing STOPPED.");
    logSystemEvent(LOG_ERROR, "MOVEMENT_TIMEOUT", "Door movement exceeded 27s timeout without hitting limit switch");
  }

  if (detectedState != currentState) {
    previousState = currentState;
    currentState = detectedState;
    lastStateChangeTime = millis();
    if (currentState == STATE_CLOSED) {
      openerCycleIndex = CYCLE_STOPPED_AFTER_DN;
    } else if (currentState == STATE_OPEN) {
      openerCycleIndex = CYCLE_STOPPED_AFTER_UP;
    } else if (currentState == STATE_STOPPED) {
      if (previousState == STATE_OPENING) openerCycleIndex = CYCLE_STOPPED_AFTER_UP;
      else if (previousState == STATE_CLOSING) openerCycleIndex = CYCLE_STOPPED_AFTER_DN;
    }
    Serial.printf("State Transition: %s\n", getDebugString(currentState));
    recordTraceEvent(TRACE_STATE, "STATE_TR", static_cast<int32_t>(previousState), static_cast<int32_t>(currentState));
    saveStateToNVS();
  }
}
