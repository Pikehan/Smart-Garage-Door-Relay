/**
 * Automated test suite for ESP32 garage door logic.
 */

const fs = require('fs');
const path = require('path');

const cppPath = path.join(__dirname, '..', 'src', 'door_logic.cpp');
if (!fs.existsSync(cppPath)) {
  console.error('Error: src/door_logic.cpp file not found at ' + cppPath);
  process.exit(1);
}

const cppCode = fs.readFileSync(cppPath, 'utf8');

// Simulated Hardware Environment
let RELAY_PIN = 27;
let OPEN_SENSOR_PIN = 25;
let CLOSED_SENSOR_PIN = 26;
let MOVEMENT_TIMEOUT = 27000;
let DEBOUNCE_DELAY = 50;
let RELAY_PRESS_TIME = 200;
let PENDING_RELAY_DELAY = 500;

let COMMAND_LOCKOUT_MS = 500;
let SENSOR_DISENGAGE_TIMEOUT = 2500;

// Calibration & Position Tracking parameters
let DEFAULT_OPEN_DURATION_MS = 17000;
let DEFAULT_CLOSE_DURATION_MS = 17000;
let MIN_TRAVEL_TIME_MS = 15000;
let MAX_TRAVEL_TIME_MS = 25000;
let CALIBRATION_NVS_MIN_DELTA_MS = 200;
let CALIBRATION_MAX_DEVIATION_MS = 3500;
let CALIBRATION_INTERVAL_MS = 86400000;
let NVS_WRITE_COOLDOWN_MS = 300000;
let REED_SWITCH_OPEN_OFFSET_MS = 0;
let REED_SWITCH_CLOSE_OFFSET_MS = 0;

// Enums
const STATE_UNKNOWN = 0;
const STATE_CLOSED = 1;
const STATE_OPENING = 2;
const STATE_CLOSING = 3;
const STATE_OPEN = 4;
const STATE_STOPPED = 5;

// Variables
let currentState = STATE_UNKNOWN;
let previousState = STATE_UNKNOWN;
let lastStateChangeTime = Date.now();
let realClosedSensor = false;
let realOpenSensor = false;
let lastReadingClosed = false;
let lastReadingOpen = false;
let relayActive = false;
let relayTriggerTime = 0;
let pendingState = STATE_UNKNOWN;
let pendingPulsesCount = 0;
const CYCLE_MOVING_UP = 0;
const CYCLE_STOPPED_AFTER_UP = 1;
const CYCLE_MOVING_DOWN = 2;
const CYCLE_STOPPED_AFTER_DN = 3;
let openerCycleIndex = CYCLE_STOPPED_AFTER_DN;

// Telemetry & Diagnostic Variables
let obstacleWarning = false;
let sensorFault = false;
let sensorTimeoutError = false;
let failedToMove = false;
let midTrackStall = false;
let lastCommandedDirection = STATE_UNKNOWN;
let lastPulseTime = 0;
let pulseVerificationPending = false;
let pulseOriginState = STATE_UNKNOWN;

// Calibration & Position Tracking variables
let openDurationMs = 17000;
let closeDurationMs = 17000;
let nvsStoredOpenMs = 17000;
let nvsStoredCloseMs = 17000;
let isCalibrated = false;
let isCalibratedOpen = false;
let isCalibratedClose = false;
let currentPositionPct = 0;
let startPositionPct = 0;
let activeFlightStartTime = 0;
let switchUnseated = false;
let lastCalibrationTimeOpen = 0;
let lastCalibrationTimeClose = 0;
let lastNVSWriteTime = 0;
let hasIntermediateStop = false;

let pinRelayState = 1; // 1 = HIGH (OFF), 0 = LOW (ON)
let pinOpenSensor = 1; // 1 = Inactive, 0 = Active
let pinClosedSensor = 1; // 1 = Inactive, 0 = Active

let pulseLog = [];

function digitalWrite(pin, val) {
  if (pin === RELAY_PIN) {
    if (global.pinRelayState === 1 && val === 0) {
      pulseLog.push(Date.now());
    }
    global.pinRelayState = val;
  }
}

function digitalRead(pin) {
  if (pin === OPEN_SENSOR_PIN) return global.pinOpenSensor !== undefined ? global.pinOpenSensor : pinOpenSensor;
  if (pin === CLOSED_SENSOR_PIN) return global.pinClosedSensor !== undefined ? global.pinClosedSensor : pinClosedSensor;
  return 1;
}

function millis() {
  if (global.simulatedMillis !== undefined) return global.simulatedMillis;
  return Date.now();
}

function saveStateToNVS() {}
function sendCORSHeaders() {}
function clearFaultFlags() {
  global.obstacleWarning = false;
  global.sensorFault = false;
  global.sensorTimeoutError = false;
  global.failedToMove = false;
  global.midTrackStall = false;
}

let lastServerResponse = null;

const server = {
  send: function(code, type, body) {
    lastServerResponse = { code, type, body };
    return lastServerResponse;
  }
};

const Serial = {
  begin: function() {},
  println: function() {},
  printf: function() {},
  print: function() {}
};

function getDebugString(s) {
  switch(s) {
    case STATE_CLOSED: return "Closed";
    case STATE_OPENING: return "Opening";
    case STATE_CLOSING: return "Closing";
    case STATE_OPEN: return "Open";
    case STATE_STOPPED: return "Stopped";
    default: return "Unknown";
  }
}

global.RELAY_PIN = RELAY_PIN;
global.OPEN_SENSOR_PIN = OPEN_SENSOR_PIN;
global.CLOSED_SENSOR_PIN = CLOSED_SENSOR_PIN;
global.MOVEMENT_TIMEOUT = MOVEMENT_TIMEOUT;
global.DEBOUNCE_DELAY = DEBOUNCE_DELAY;
global.RELAY_PRESS_TIME = RELAY_PRESS_TIME;
global.PENDING_RELAY_DELAY = PENDING_RELAY_DELAY;
global.COMMAND_LOCKOUT_MS = COMMAND_LOCKOUT_MS;
global.SENSOR_DISENGAGE_TIMEOUT = SENSOR_DISENGAGE_TIMEOUT;

global.STATE_UNKNOWN = STATE_UNKNOWN;
global.STATE_CLOSED = STATE_CLOSED;
global.STATE_OPENING = STATE_OPENING;
global.STATE_CLOSING = STATE_CLOSING;
global.STATE_OPEN = STATE_OPEN;
global.STATE_STOPPED = STATE_STOPPED;

global.currentState = currentState;
global.previousState = previousState;
global.lastStateChangeTime = lastStateChangeTime;
global.lastDebounceTimeClosed = 0;
global.lastDebounceTimeOpen = 0;
global.realClosedSensor = realClosedSensor;
global.realOpenSensor = realOpenSensor;
global.lastReadingClosed = lastReadingClosed;
global.lastReadingOpen = lastReadingOpen;
global.relayActive = relayActive;
global.relayTriggerTime = relayTriggerTime;
global.pendingState = pendingState;
global.pendingPulsesCount = pendingPulsesCount;
global.CYCLE_MOVING_UP = CYCLE_MOVING_UP;
global.CYCLE_STOPPED_AFTER_UP = CYCLE_STOPPED_AFTER_UP;
global.CYCLE_MOVING_DOWN = CYCLE_MOVING_DOWN;
global.CYCLE_STOPPED_AFTER_DN = CYCLE_STOPPED_AFTER_DN;
global.openerCycleIndex = openerCycleIndex;
global.initRelayTimer = function() {};
global.armRelayTimer = function() {};
global.stopRelayTimer = function() {};

global.obstacleWarning = obstacleWarning;
global.sensorFault = sensorFault;
global.sensorTimeoutError = sensorTimeoutError;
global.failedToMove = failedToMove;
global.midTrackStall = midTrackStall;
global.lastCommandedDirection = lastCommandedDirection;
global.lastPulseTime = lastPulseTime;
global.pulseVerificationPending = pulseVerificationPending;
global.pulseOriginState = pulseOriginState;

global.DEFAULT_OPEN_DURATION_MS = DEFAULT_OPEN_DURATION_MS;
global.DEFAULT_CLOSE_DURATION_MS = DEFAULT_CLOSE_DURATION_MS;
global.MIN_TRAVEL_TIME_MS = MIN_TRAVEL_TIME_MS;
global.MAX_TRAVEL_TIME_MS = MAX_TRAVEL_TIME_MS;
global.CALIBRATION_NVS_MIN_DELTA_MS = CALIBRATION_NVS_MIN_DELTA_MS;
global.CALIBRATION_MAX_DEVIATION_MS = CALIBRATION_MAX_DEVIATION_MS;
global.CALIBRATION_INTERVAL_MS = CALIBRATION_INTERVAL_MS;
global.NVS_WRITE_COOLDOWN_MS = NVS_WRITE_COOLDOWN_MS;
global.REED_SWITCH_OPEN_OFFSET_MS = REED_SWITCH_OPEN_OFFSET_MS;
global.REED_SWITCH_CLOSE_OFFSET_MS = REED_SWITCH_CLOSE_OFFSET_MS;

global.openDurationMs = openDurationMs;
global.closeDurationMs = closeDurationMs;
global.nvsStoredOpenMs = nvsStoredOpenMs;
global.nvsStoredCloseMs = nvsStoredCloseMs;
global.isCalibrated = isCalibrated;
global.isCalibratedOpen = isCalibratedOpen;
global.isCalibratedClose = isCalibratedClose;
global.currentPositionPct = currentPositionPct;
global.startPositionPct = startPositionPct;
global.activeFlightStartTime = activeFlightStartTime;
global.switchUnseated = switchUnseated;
global.lastCalibrationTimeOpen = lastCalibrationTimeOpen;
global.lastCalibrationTimeClose = lastCalibrationTimeClose;
global.lastNVSWriteTime = lastNVSWriteTime;
global.hasIntermediateStop = hasIntermediateStop;

global.digitalWrite = digitalWrite;
global.digitalRead = digitalRead;
global.millis = millis;
global.sendCORSHeaders = sendCORSHeaders;
global.clearFaultFlags = clearFaultFlags;
global.server = server;
global.Serial = Serial;
global.getDebugString = getDebugString;

global.nvsStore = {
  curr: STATE_STOPPED,
  prev: STATE_UNKNOWN,
  s_close: false,
  s_open: false
};


// C++ Transpiler Helper
function transpileBodyToJS(cppBody) {
  let js = cppBody;
  js = js.replace(/\/\/#.*/g, '');
  js = js.replace(/\/\/.*$/gm, '');
  js = js.replace(/\bconst\s+char\s+PROGMEM\s+updatePage\[\]\s*=\s*[\s\S]*?;\s*/g, '');
  js = js.replace(/\bWiFi\.mode[\s\S]*/, '');
  js = js.replace(/server\.on\s*\([\s\S]*?\);\s*/g, '');
  js = js.replace(/server\.onNotFound\s*\([^;]*\);\s*/g, '');
  js = js.replace(/server\.sendHeader\s*\([^;]*\);?/g, '');
  js = js.replace(/(?:server\.send|request->send)\s*\(/g, 'global.server.send(');
  js = js.replace(/(?:WiFi|ArduinoOTA)\.[^;]+;/g, '');
  js = js.replace(/(?:pinMode|setupOTA)\s*\([^;]*\);?/g, '');
  js = js.replace(/\((?:uint8_t)\)\s*(\([^;]+?\))/g, 'Math.floor($1)');
  js = js.replace(/\((?:uint8_t)\)\s*([a-zA-Z0-9_]+)/g, 'Math.floor($1)');
  js = js.replace(/static_cast<[^>]+>\(([^)]+)\)/g, '$1');
  js = js.replace(/\((?:uint8_t|DoorState|int|uint16_t|unsigned\s+int|uint32_t|unsigned\s+long|long)\)/g, '');
  js = js.replace(/\b(\d+)UL\b/g, '$1');
  js = js.replace(/\blabs\b/g, 'Math.abs');
  js = js.replace(/\b(?:unsigned\s+long|long|int|bool|uint8_t|uint16_t|uint32_t|DoorState|char\*|const\s+char\*|String)\s+/g, 'let ');
  js = js.replace(/^[ \t]*#(?:if|ifdef|ifndef|elif|else|endif).*$/gm, '');
  js = js.replace(/(?:preferences|prefs)\.getUChar\s*\(\s*"([^"]+)"\s*,\s*([^)]+)\)/g, '(global.nvsStore["$1"] !== undefined ? global.nvsStore["$1"] : $2)');
  js = js.replace(/(?:preferences|prefs)\.getBool\s*\(\s*"([^"]+)"\s*,\s*([^)]+)\)/g, '(global.nvsStore["$1"] !== undefined ? global.nvsStore["$1"] : $2)');
  js = js.replace(/(?:preferences|prefs)\.getUInt\s*\(\s*"([^"]+)"\s*,\s*([^)]+)\)/g, '(global.nvsStore["$1"] !== undefined ? global.nvsStore["$1"] : $2)');
  js = js.replace(/(?:preferences|prefs)\.putUChar\s*\(\s*"([^"]+)"\s*,\s*([^)]+)\)/g, '(global.nvsStore["$1"] = $2)');
  js = js.replace(/(?:preferences|prefs)\.putBool\s*\(\s*"([^"]+)"\s*,\s*([^)]+)\)/g, '(global.nvsStore["$1"] = $2)');
  js = js.replace(/(?:preferences|prefs)\.putUInt\s*\(\s*"([^"]+)"\s*,\s*([^)]+)\)/g, '(global.nvsStore["$1"] = $2)');
  js = js.replace(/(?:preferences|prefs)\.(?:begin|end)\s*\([^;]*\);?/g, '');
  js = js.replace(/Preferences\s+\w+;?/g, '');
  js = js.replace(/if\s*\(!isSameOriginRequest\([^)]*\)\)\s*\{[\s\S]*?return;\s*\}/g, '');
  js = js.replace(/if\s*\(!isAuthorizedRequest\([^)]*\)\)\s*\{[\s\S]*?return;\s*\}/g, '');
  js = js.replace(/if\s*\(!server\.authenticate\([^)]*\)\)\s*\{[\s\S]*?return;\s*\}/g, '');
  js = js.replace(/DoorStateLock\s+\w+(?:\([^)]*\))?;?/g, '');
  js = js.replace(/if\s*\(!lock\.acquired\)\s*\{[\s\S]*?return;\s*\}/g, '');
  js = js.replace(/if\s*\(\s*doorStateMutex[\s\S]*?\}/g, '');
  js = js.replace(/xSemaphore(?:CreateRecursiveMutex|TakeRecursive|GiveRecursive)\s*\([^;]*\);?/g, '');
  js = js.replace(/doorStateMutex\s*=\s*[^;]+;/g, '');
  js = js.replace(/millis\(\)\s*-\s*([a-zA-Z0-9_]+)/g, '((millis() - $1) >>> 0)');
  js = js.replace(/\bHIGH\b/g, '1').replace(/\bLOW\b/g, '0');
  return js;
}

function extractFunctionBody(code, funcName) {
  const pattern = new RegExp('\\b(?:void|DoorState|int|bool|String|uint8_t)\\s+' + funcName + '\\s*\\([^)]*\\)\\s*\\{');
  const match = code.match(pattern);
  if (!match) return null;

  let startIndex = match.index + match[0].length - 1;
  let depth = 0;
  let endIndex = -1;
  let inString = false;
  let stringChar = '';
  let inLineComment = false;
  let inBlockComment = false;

  for (let i = startIndex; i < code.length; i++) {
    const c = code[i];
    const prev = (i > startIndex) ? code[i - 1] : '';

    if (inLineComment) {
      if (c === '\n') inLineComment = false;
      continue;
    }
    if (inBlockComment) {
      if (c === '/' && prev === '*') inBlockComment = false;
      continue;
    }
    if (inString) {
      if (c === stringChar && prev !== '\\') inString = false;
      continue;
    }

    if (c === '/' && i + 1 < code.length && code[i + 1] === '/') {
      inLineComment = true;
      i++;
      continue;
    }
    if (c === '/' && i + 1 < code.length && code[i + 1] === '*') {
      inBlockComment = true;
      i++;
      continue;
    }
    if (c === '"' || c === "'") {
      inString = true;
      stringChar = c;
      continue;
    }

    if (c === '{') depth++;
    else if (c === '}') {
      depth--;
      if (depth === 0) {
        endIndex = i;
        break;
      }
    }
  }

  if (endIndex === -1) return null;
  return code.substring(startIndex + 1, endIndex);
}

function compileFunc(funcName) {
  const targetName = (funcName === 'setup') ? 'initDoorHardware' : funcName;
  const body = extractFunctionBody(cppCode, targetName) || extractFunctionBody(cppCode, funcName);
  if (!body) throw new Error(`Could not find function ${funcName} (or ${targetName}) in src/door_logic.cpp`);
  const jsCode = transpileBodyToJS(body);
  return new Function(jsCode);
}

// Dynamic JS Bindings
global.triggerRelay = function() { fnTriggerRelay(); };
global.handleRelay = function() { fnHandleRelay(); };
global.handleOn = function() { return fnHandleOn(); };
global.handleOff = function() { return fnHandleOff(); };
global.handleToggle = function() { return fnHandleToggle(); };
global.checkSensorsWithDebounce = function() { fnCheckSensors(); };
global.updateLogic = function() { fnUpdateLogic(); };
global.setup = function() { fnSetup(); };
global.calculateCurrentPosition = function() { return fnCalculateCurrentPosition(); };
global.handleCalibrateReset = function() { return fnHandleCalibrateReset(); };
global.saveStateToNVS = function() { fnSaveStateToNVS(); };
global.releaseRelayIfExpired = function() { fnReleaseRelayIfExpired(); };
global.isSameOriginRequest = function() { return true; };
global.isFirmwareUpdating = function() { return false; };
global.LOG_WARN = 1;
global.LOG_ERROR = 2;
global.loggedEvents = [];
global.logSystemEvent = function(level, code, message) {
  global.loggedEvents.push({ level, code, message });
};
global.TRACE_CMD = 1;
global.TRACE_STATE = 2;
global.TRACE_RELAY = 3;
global.TRACE_CAL = 4;
global.TRACE_WIFI = 5;
global.TRACE_INVARIANT = 6;
global.traceEvents = [];
global.recordTraceEvent = function(kind, tag, a, b) {
  global.traceEvents.push({ kind, tag, a, b });
};

const fnTriggerRelay = compileFunc('triggerRelay');
const fnHandleRelay = compileFunc('handleRelay');
const fnHandleOn = compileFunc('handleOn');
const fnHandleOff = compileFunc('handleOff');
const fnHandleToggle = compileFunc('handleToggle');
const fnCheckSensors = compileFunc('checkSensorsWithDebounce');
const fnUpdateLogic = compileFunc('updateLogic');
const fnSetup = compileFunc('setup');
const fnCalculateCurrentPosition = compileFunc('calculateCurrentPosition');
const fnHandleCalibrateReset = compileFunc('handleCalibrateReset');
const fnSaveStateToNVS = compileFunc('saveStateToNVS');
const fnReleaseRelayIfExpired = compileFunc('releaseRelayIfExpired');

function triggerRelay() { global.triggerRelay(); }
function handleRelay() { global.handleRelay(); }
function handleOn() { return global.handleOn(); }
function handleOff() { return global.handleOff(); }
function handleToggle() { return global.handleToggle(); }
function checkSensorsWithDebounce() { global.checkSensorsWithDebounce(); }
function updateLogic() { global.updateLogic(); }
function setup() { global.setup(); }
function calculateCurrentPosition() { return global.calculateCurrentPosition(); }
function handleCalibrateReset() { return global.handleCalibrateReset(); }
function saveStateToNVS() { global.saveStateToNVS(); }
function releaseRelayIfExpired() { global.releaseRelayIfExpired(); }
function isSameOriginRequest() { return true; }

// Test Runner Engine
let totalTests = 0;
let passedTests = 0;
let failedTests = 0;

function assert(condition, testName, failureDetails) {
  totalTests++;
  if (condition) {
    passedTests++;
    console.log(`  [PASS] ${testName}`);
  } else {
    failedTests++;
    console.error(`  [FAIL] ${testName} -> ${failureDetails}`);
  }
}

function resetEnvironment() {
  global.currentState = STATE_UNKNOWN;
  global.previousState = STATE_UNKNOWN;
  global.lastStateChangeTime = millis();
  global.lastDebounceTimeClosed = 0;
  global.lastDebounceTimeOpen = 0;
  global.openerCycleIndex = CYCLE_STOPPED_AFTER_DN;
  global.nvsStore = {
    curr: STATE_STOPPED,
    prev: STATE_UNKNOWN,
    s_close: false,
    s_open: false
  };
  global.realClosedSensor = false;
  global.realOpenSensor = false;
  global.lastReadingClosed = false;
  global.lastReadingOpen = false;
  global.relayActive = false;
  global.relayTriggerTime = 0;
  global.pendingState = STATE_UNKNOWN;
  global.pendingPulsesCount = 0;
  global.obstacleWarning = false;
  global.sensorFault = false;
  global.sensorTimeoutError = false;
  global.failedToMove = false;
  global.midTrackStall = false;
  global.lastCommandedDirection = STATE_UNKNOWN;
  global.lastPulseTime = 0;
  global.pulseVerificationPending = false;
  global.pulseOriginState = STATE_UNKNOWN;

  global.openDurationMs = 17000;
  global.closeDurationMs = 17000;
  global.nvsStoredOpenMs = 17000;
  global.nvsStoredCloseMs = 17000;
  global.isCalibrated = false;
  global.isCalibratedOpen = false;
  global.isCalibratedClose = false;
  global.currentPositionPct = 0;
  global.startPositionPct = 0;
  global.activeFlightStartTime = 0;
  global.switchUnseated = false;
  global.lastCalibrationTimeOpen = 0;
  global.lastCalibrationTimeClose = 0;
  global.lastNVSWriteTime = 0;
  global.hasIntermediateStop = false;
  delete global.simulatedMillis;

  global.pinRelayState = 1;
  global.pinOpenSensor = 1;
  global.pinClosedSensor = 1;
  pinRelayState = 1;
  pulseLog = [];
  global.loggedEvents = [];
  lastServerResponse = null;
}


console.log('ESP32 Garage Door Controller Test Suite\n');

// Test 1: Open command from closed state
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSED;
  global.previousState = STATE_CLOSED;
  global.pinClosedSensor = 0;
  global.realClosedSensor = true;

  handleOn();
  assert(global.currentState === STATE_OPENING, 'Test 1.1: When CLOSED, pressing OPEN starts OPENING the door', `got ${getDebugString(global.currentState)}`);
  assert(pulseLog.length === 1, 'Test 1.2: When CLOSED, pressing OPEN sends just 1 relay pulse', `got ${pulseLog.length} pulses`);
})();

// Test 2: Redundant open command ignored
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  
  handleOn();
  assert(lastServerResponse && lastServerResponse.body && lastServerResponse.body.includes('ignored'), 'Test 2.1: When OPENING, pressing OPEN does not do anything (returns IGNORED)', JSON.stringify(lastServerResponse));
  assert(pulseLog.length === 0, 'Test 2.2: When OPENING, pressing OPEN sends 0 relay pulses', `got ${pulseLog.length} pulses`);
})();

// Test 3: Auto-reversal to open when closing
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;

  handleOn();
  assert(global.currentState === STATE_STOPPED, 'Test 3.1: When CLOSING, pressing OPEN sends 1st pulse immediately to STOP', `got ${getDebugString(global.currentState)}`);
  assert(global.pendingState === STATE_OPENING, 'Test 3.2: When CLOSING, pressing OPEN queues pending state to OPENING', `got ${getDebugString(global.pendingState)}`);
  assert(pulseLog.length === 1, 'Test 3.3: 1st pulse sent immediately', `got ${pulseLog.length} pulses`);

  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();

  assert(global.currentState === STATE_OPENING, 'Test 3.4: After waiting 500ms, state transitions to OPENING', `got ${getDebugString(global.currentState)}`);
  assert(pulseLog.length === 2, 'Test 3.5: After waiting 500ms, 2nd pulse sent to OPEN again', `got ${pulseLog.length} pulses`);
})();

// Test 4: Close command from open state
(() => {
  resetEnvironment();
  global.currentState = STATE_OPEN;
  global.previousState = STATE_OPEN;

  handleOff();
  assert(global.currentState === STATE_CLOSING, 'Test 4.1: When OPEN, pressing CLOSE starts CLOSING the door', `got ${getDebugString(global.currentState)}`);
  assert(pulseLog.length === 1, 'Test 4.2: When OPEN, pressing CLOSE sends just 1 relay pulse', `got ${pulseLog.length} pulses`);
})();

// Test 5: Redundant close command ignored
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;

  handleOff();
  assert(lastServerResponse && lastServerResponse.body && lastServerResponse.body.includes('ignored'), 'Test 5.1: When CLOSING, pressing CLOSE does not do anything (returns IGNORED)', JSON.stringify(lastServerResponse));
  assert(pulseLog.length === 0, 'Test 5.2: When CLOSING, pressing CLOSE sends 0 relay pulses', `got ${pulseLog.length} pulses`);
})();

// Test 6: Auto-reversal to close when opening
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;

  handleOff();
  assert(global.currentState === STATE_STOPPED, 'Test 6.1: When OPENING, pressing CLOSE sends 1st pulse immediately to STOP', `got ${getDebugString(global.currentState)}`);
  assert(global.pendingState === STATE_CLOSING, 'Test 6.2: When OPENING, pressing CLOSE queues pending state to CLOSING', `got ${getDebugString(global.pendingState)}`);
  assert(pulseLog.length === 1, 'Test 6.3: 1st pulse sent immediately', `got ${pulseLog.length} pulses`);

  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();

  assert(global.currentState === STATE_CLOSING, 'Test 6.4: After waiting 500ms, state transitions to CLOSING', `got ${getDebugString(global.currentState)}`);
  assert(pulseLog.length === 2, 'Test 6.5: After waiting 500ms, 2nd pulse sent to CLOSE again', `got ${pulseLog.length} pulses`);
})();

// Test 6b: POST /toggle cancels pending auto-reverse
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.pendingState = STATE_OPENING;
  global.pendingPulsesCount = 1;

  handleToggle();
  assert(global.pendingState === STATE_UNKNOWN, 'Test 6b.1: handleToggle() clears pendingState to UNKNOWN', `got ${global.pendingState}`);
  assert(global.pendingPulsesCount === 0, 'Test 6b.2: handleToggle() resets pendingPulsesCount to 0', `got ${global.pendingPulsesCount}`);
  assert(global.currentState === STATE_STOPPED, 'Test 6b.3: Door remains STOPPED upon cancelling pending action', `got ${getDebugString(global.currentState)}`);
})();

// Test 7: Self-Healing Limit Switch Activation
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_STOPPED;
  global.realClosedSensor = true; // Unexpected closed sensor trip

  updateLogic();
  assert(global.currentState === STATE_CLOSED, 'Test 7.1: updateLogic() self-heals STATE_OPENING to STATE_CLOSED on Closed sensor', `got ${getDebugString(global.currentState)}`);
})();

// Test 8: Post-Reboot Leaving Sensor Protection
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.realClosedSensor = true; // Magnet still leaving sensor switch

  updateLogic();
  assert(global.currentState === STATE_OPENING, 'Test 8.1: updateLogic() ignores leaving sensor contact and preserves OPENING', `got ${getDebugString(global.currentState)}`);
})();

// Test 9: Movement Safety Timeout (27 Seconds)
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.lastStateChangeTime = millis() - (MOVEMENT_TIMEOUT + 1000); // Exceeded movement timeout

  updateLogic();
  assert(global.currentState === STATE_STOPPED, 'Test 9.1: updateLogic() forces STOPPED after movement timeout', `got ${getDebugString(global.currentState)}`);
})();

// Test 10: Hardware Fault Protection (Dual Sensors Active)
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.realClosedSensor = true;
  global.realOpenSensor = true;

  updateLogic();
  assert(global.currentState === STATE_STOPPED, 'Test 10.1: updateLogic() forces STOPPED when both limit switches read active', `got ${getDebugString(global.currentState)}`);
})();

// Test 11: handleOn() when STOPPED after OPENING (3-pulse sequence)
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_OPENING;

  handleOn();
  assert(pulseLog.length === 1, 'Test 11.1: handleOn() from STOPPED (was OPENING) sends 1st pulse immediately', `got ${pulseLog.length}`);
  assert(global.pendingState === STATE_OPENING, 'Test 11.2: Queues pendingState to OPENING', `got ${getDebugString(global.pendingState)}`);
  assert(global.pendingPulsesCount === 2, 'Test 11.3: Sets pendingPulsesCount to 2', `got ${global.pendingPulsesCount}`);

  // Simulate 500ms delay -> Pulse 2 (stop closing)
  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();

  assert(pulseLog.length === 2, 'Test 11.4: Sends 2nd pulse after 500ms to stop opposite movement', `got ${pulseLog.length}`);
  assert(global.pendingPulsesCount === 1, 'Test 11.5: Decrements pendingPulsesCount to 1', `got ${global.pendingPulsesCount}`);

  // Simulate another 500ms delay -> Pulse 3 (start opening)
  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();

  assert(pulseLog.length === 3, 'Test 11.6: Sends 3rd pulse after 500ms to start desired opening', `got ${pulseLog.length}`);
  assert(global.currentState === STATE_OPENING, 'Test 11.7: State transitions to OPENING', `got ${getDebugString(global.currentState)}`);
  assert(global.pendingState === STATE_UNKNOWN, 'Test 11.8: Clears pendingState to UNKNOWN', `got ${global.pendingState}`);
})();

// Test 12: handleOn() when STOPPED after CLOSING (1-pulse sequence)
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_CLOSING;
  global.currentPositionPct = 40;

  handleOn();
  assert(pulseLog.length === 1, 'Test 12.1: handleOn() from STOPPED (was CLOSING) sends 1 pulse to open', `got ${pulseLog.length}`);
  assert(global.currentState === STATE_OPENING, 'Test 12.2: State transitions immediately to OPENING', `got ${getDebugString(global.currentState)}`);
  assert(global.startPositionPct === 40 && global.activeFlightStartTime === global.relayTriggerTime, 'Test 12.3: Initializes flight start time and position from stopped state', `start=${global.startPositionPct}`);

  // Verify 500ms elapsed does NOT fire a phantom 2nd pulse
  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();
  assert(pulseLog.length === 1, 'Test 12.4: No phantom 2nd pulse fired after 500ms on 1-pulse mid-track OPEN', `got ${pulseLog.length}`);
})();

// Test 13: handleOff() when STOPPED after CLOSING (3-pulse sequence)
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_CLOSING;

  handleOff();
  assert(pulseLog.length === 1, 'Test 13.1: handleOff() from STOPPED (was CLOSING) sends 1st pulse immediately', `got ${pulseLog.length}`);
  assert(global.pendingState === STATE_CLOSING, 'Test 13.2: Queues pendingState to CLOSING', `got ${getDebugString(global.pendingState)}`);
  assert(global.pendingPulsesCount === 2, 'Test 13.3: Sets pendingPulsesCount to 2', `got ${global.pendingPulsesCount}`);

  // Simulate 500ms delay -> Pulse 2 (stop opening)
  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();

  assert(pulseLog.length === 2, 'Test 13.4: Sends 2nd pulse after 500ms to stop opposite movement', `got ${pulseLog.length}`);
  assert(global.pendingPulsesCount === 1, 'Test 13.5: Decrements pendingPulsesCount to 1', `got ${global.pendingPulsesCount}`);

  // Simulate another 500ms delay -> Pulse 3 (start closing)
  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();

  assert(pulseLog.length === 3, 'Test 13.6: Sends 3rd pulse after 500ms to start desired closing', `got ${pulseLog.length}`);
  assert(global.currentState === STATE_CLOSING, 'Test 13.7: State transitions to CLOSING', `got ${getDebugString(global.currentState)}`);
  assert(global.pendingState === STATE_UNKNOWN, 'Test 13.8: Clears pendingState to UNKNOWN', `got ${global.pendingState}`);
})();

// Test 14: handleOff() when STOPPED after OPENING (1-pulse sequence)
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_OPENING;
  global.currentPositionPct = 60;

  handleOff();
  assert(pulseLog.length === 1, 'Test 14.1: handleOff() from STOPPED (was OPENING) sends 1 pulse to close', `got ${pulseLog.length}`);
  assert(global.currentState === STATE_CLOSING, 'Test 14.2: State transitions immediately to CLOSING', `got ${getDebugString(global.currentState)}`);
  assert(global.startPositionPct === 60 && global.activeFlightStartTime === global.relayTriggerTime, 'Test 14.3: Initializes flight start time and position from stopped state', `start=${global.startPositionPct}`);

  // Verify 500ms elapsed does NOT fire a phantom 2nd pulse
  global.relayTriggerTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;
  handleRelay();
  assert(pulseLog.length === 1, 'Test 14.4: No phantom 2nd pulse fired after 500ms on 1-pulse mid-track CLOSE', `got ${pulseLog.length}`);

  // Verify timeout clears pendingState so subsequent /off is not ignored
  global.lastStateChangeTime = millis() - (MOVEMENT_TIMEOUT + 1000);
  updateLogic();
  assert(global.currentState === STATE_STOPPED && global.pendingState === STATE_UNKNOWN, 'Test 14.5: Timeout clears pendingState to UNKNOWN', `pending=${global.pendingState}`);
})();

// Test 15: handleToggle() cancelling 3-pulse sequence while motor is actively moving
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_OPENING;

  handleOn(); // Pulse 1 sent (starts motor closing)
  assert(pulseLog.length === 1, 'Test 15.1: Pulse 1 fired');
  assert(global.pendingPulsesCount === 2, 'Test 15.2: 2 pulses remaining');

  // Relay releases after 200ms
  global.relayTriggerTime = millis() - 250;
  global.relayActive = false;
  global.pinRelayState = 1;

  // User hits toggle to cancel while motor is actively closing mid-interval (< 500ms since pulse 1)
  // System cleanly queues pendingState = STATE_STOPPED with pendingPulsesCount = 1 to prevent pulse merge
  handleToggle();
  assert(global.currentState === STATE_STOPPED, 'Test 15.3: Door remains in STATE_STOPPED');
  assert(global.pendingState === STATE_STOPPED, 'Test 15.4: pendingState set to STATE_STOPPED for clean stop pulse');
  assert(global.pendingPulsesCount === 1, 'Test 15.5: pendingPulsesCount queued as 1 stop pulse');

  // Simulate arrival of PENDING_RELAY_DELAY (500ms) -> handleRelay fires clean stop pulse
  global.relayTriggerTime = millis() - 600;
  handleRelay();
  assert(pulseLog.length === 2, 'Test 15.6: handleRelay() fires clean stop pulse after spacing interval', `got ${pulseLog.length}`);
  assert(global.currentState === STATE_STOPPED, 'Test 15.7: Door confirmed in STATE_STOPPED');
  assert(global.pendingState === STATE_UNKNOWN, 'Test 15.8: pendingState cleared to UNKNOWN');
  assert(global.pendingPulsesCount === 0, 'Test 15.9: pendingPulsesCount cleared to 0');
})();

// Test 15b: Double-tap toggle preserves queued clean stop pulse & single-pulse mid-track toggle stops motor
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_OPENING;

  handleOn(); // Pulse 1 starts motor closing
  global.relayTriggerTime = millis() - 250;
  global.relayActive = false;
  global.pinRelayState = 1;

  handleToggle(); // Queues pendingState = STATE_STOPPED, pendingPulsesCount = 1
  handleToggle(); // Second rapid toggle must NOT erase the queued stop pulse
  assert(global.pendingState === STATE_STOPPED && global.pendingPulsesCount === 1, 'Test 15b.1: Double-tap toggle preserves queued STATE_STOPPED pulse', `pending=${global.pendingState}, count=${global.pendingPulsesCount}`);

  global.relayTriggerTime = millis() - 600;
  handleRelay();
  assert(pulseLog.length === 2, 'Test 15b.2: Queued stop pulse still fires cleanly after double-tap', `got ${pulseLog.length}`);

  // Toggle while moving from 1-pulse mid-track handleOn() (pendingPulsesCount == 0) must fire stop pulse
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_CLOSING;
  handleOn();
  global.relayTriggerTime = millis() - 600;
  global.lastPulseTime = millis() - 600;
  global.relayActive = false;
  global.pinRelayState = 1;

  handleToggle();
  assert(pulseLog.length === 2, 'Test 15b.3: Toggle during 1-pulse mid-track OPEN fires physical stop pulse', `got ${pulseLog.length}`);
  assert(global.currentState === STATE_STOPPED && global.pendingState === STATE_UNKNOWN, 'Test 15b.4: Door transitions to STOPPED and clears pendingState', `state=${getDebugString(global.currentState)}, pending=${global.pendingState}`);
})();

// Test 16: Leaving sensor grace period when starting movement
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.lastStateChangeTime = millis();
  global.realClosedSensor = true; // Magnet still resting on switch

  updateLogic();
  assert(global.currentState === STATE_OPENING, 'Test 16.1: updateLogic() preserves OPENING when starting from CLOSED sensor', `got ${getDebugString(global.currentState)}`);

  // Same for OPEN sensor when closing from OPEN
  resetEnvironment();
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;
  global.lastStateChangeTime = millis();
  global.realOpenSensor = true; // Magnet still resting on switch

  updateLogic();
  assert(global.currentState === STATE_CLOSING, 'Test 16.2: updateLogic() preserves CLOSING when starting from OPEN sensor', `got ${getDebugString(global.currentState)}`);
})();

// Test 17: Concurrent request rejected with 429 during active pending sequence
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_OPENING;

  handleOn();
  handleOff(); // Attempt opposite command while sequence is pending
  assert(lastServerResponse && lastServerResponse.code === 429, 'Test 17.1: Concurrent command returns 429 while sequence is pending', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
})();

// Reboot state recovery

// Reboot Test 1: Reboot at Fully Closed Position (0%)
(() => {
  resetEnvironment();
  global.pinClosedSensor = 0; // CLOSED switch active
  global.pinOpenSensor = 1;
  global.nvsStore = { curr: STATE_CLOSED, prev: STATE_CLOSED, s_close: true, s_open: false };

  setup();
  assert(global.currentState === STATE_CLOSED, 'Reboot 1.1: Reboot at CLOSED limit switch sets currentState to CLOSED', `got ${getDebugString(global.currentState)}`);
  assert(global.previousState === STATE_CLOSED, 'Reboot 1.2: Reboot at CLOSED limit switch sets previousState to CLOSED', `got ${getDebugString(global.previousState)}`);
})();

// Reboot Test 2: Reboot at Fully Open Position (100%)
(() => {
  resetEnvironment();
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 0; // OPEN switch active
  global.nvsStore = { curr: STATE_OPEN, prev: STATE_OPEN, s_close: false, s_open: true };

  setup();
  assert(global.currentState === STATE_OPEN, 'Reboot 2.1: Reboot at OPEN limit switch sets currentState to OPEN', `got ${getDebugString(global.currentState)}`);
  assert(global.previousState === STATE_OPEN, 'Reboot 2.2: Reboot at OPEN limit switch sets previousState to OPEN', `got ${getDebugString(global.previousState)}`);
})();

// Reboot Test 3: Reboot Mid-Track after STATE_OPENING pre-power loss
(() => {
  resetEnvironment();
  global.pinClosedSensor = 0; // CLOSED switch active
  global.pinOpenSensor = 1;
  setup(); // Initial boot at CLOSED

  handleOn(); // Commands door to OPEN, transitions to STATE_OPENING and saves to NVS
  assert(global.currentState === STATE_OPENING, 'Pre-reboot state is OPENING');

  // Power loss occurs mid-track (sensors unseat)
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;

  setup(); // Reboot mid-track
  assert(global.currentState === STATE_STOPPED, 'Reboot 3.1: Reboot mid-track sets motor currentState to STOPPED', `got ${getDebugString(global.currentState)}`);
  assert(global.previousState === STATE_OPENING, 'Reboot 3.2: Reboot mid-track recovers pre-power loss direction -> WAS OPENING', `got ${getDebugString(global.previousState)}`);
})();

// Reboot Test 4: Reboot Mid-Track after STATE_CLOSING pre-power loss
(() => {
  resetEnvironment();
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 0; // OPEN switch active
  setup(); // Initial boot at OPEN

  handleOff(); // Commands door to CLOSE, transitions to STATE_CLOSING and saves to NVS
  assert(global.currentState === STATE_CLOSING, 'Pre-reboot state is CLOSING');

  // Power loss occurs mid-track (sensors unseat)
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;

  setup(); // Reboot mid-track
  assert(global.currentState === STATE_STOPPED, 'Reboot 4.1: Reboot mid-track sets motor currentState to STOPPED', `got ${getDebugString(global.currentState)}`);
  assert(global.previousState === STATE_CLOSING, 'Reboot 4.2: Reboot mid-track recovers pre-power loss direction -> WAS CLOSING', `got ${getDebugString(global.previousState)}`);
})();

// Reboot Test 5: Reboot Mid-Track after STATE_STOPPED pre-power loss
(() => {
  resetEnvironment();
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;
  global.nvsStore = { curr: STATE_STOPPED, prev: STATE_CLOSING, s_close: false, s_open: false };

  setup();
  assert(global.currentState === STATE_STOPPED, 'Reboot 5.1: Reboot mid-track sets motor currentState to STOPPED', `got ${getDebugString(global.currentState)}`);
  assert(global.previousState === STATE_CLOSING, 'Reboot 5.2: Reboot mid-track preserves previousState direction', `got ${getDebugString(global.previousState)}`);
})();

// Reboot Test 6: Reboot Mid-Track on Fresh ESP32 Flash (Zero NVS History)
(() => {
  resetEnvironment();
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;
  global.nvsStore = {}; // Empty NVS

  setup();
  assert(global.currentState === STATE_STOPPED, 'Reboot 6.1: Reboot on fresh flash sets currentState to STOPPED', `got ${getDebugString(global.currentState)}`);
  assert(global.previousState === STATE_UNKNOWN, 'Reboot 6.2: Reboot on fresh flash sets previousState to UNKNOWN', `got ${getDebugString(global.previousState)}`);
})();

// External manual override
// Test 18: External Manual Override from CLOSED position (sensor unseats without relay pulse)
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSED;
  global.previousState = STATE_CLOSED;
  global.realClosedSensor = true;
  global.pinClosedSensor = 0;

  // Door physically pulled or opened via manual wall button/remote
  global.realClosedSensor = false;
  global.pinClosedSensor = 1;

  updateLogic();
  assert(global.currentState === STATE_OPENING, 'Test 18.1: Unseating CLOSED sensor without pulse transitions to STATE_OPENING', `got ${getDebugString(global.currentState)}`);
})();

// Test 19: External Manual Override from OPEN position (sensor unseats without relay pulse)
(() => {
  resetEnvironment();
  global.currentState = STATE_OPEN;
  global.previousState = STATE_OPEN;
  global.realOpenSensor = true;
  global.pinOpenSensor = 0;

  // Door physically pulled or closed via manual wall button/remote
  global.realOpenSensor = false;
  global.pinOpenSensor = 1;

  updateLogic();
  assert(global.currentState === STATE_CLOSING, 'Test 19.1: Unseating OPEN sensor without pulse transitions to STATE_CLOSING', `got ${getDebugString(global.currentState)}`);
})();

// Test 19b: External manual override after >27s idle must NOT immediately fire false MOVEMENT_TIMEOUT
(() => {
  resetEnvironment();
  global.simulatedMillis = 600000;
  global.currentState = STATE_CLOSED;
  global.previousState = STATE_CLOSED;
  global.lastStateChangeTime = global.simulatedMillis - (MOVEMENT_TIMEOUT + 5000);
  global.realClosedSensor = false;
  global.realOpenSensor = false;

  updateLogic();
  assert(global.currentState === STATE_OPENING, 'Test 19b.1: Manual unseat from CLOSED after >27s idle transitions to STATE_OPENING', `got ${getDebugString(global.currentState)}`);
  assert(global.sensorTimeoutError === false && global.midTrackStall === false, 'Test 19b.2: No false timeout/stall flags set on manual departure', `timeout=${global.sensorTimeoutError}, stall=${global.midTrackStall}`);
  assert(!global.loggedEvents.some(e => e.code === 'MOVEMENT_TIMEOUT'), 'Test 19b.3: No false MOVEMENT_TIMEOUT logged on manual departure', JSON.stringify(global.loggedEvents));

  resetEnvironment();
  global.simulatedMillis = 600000;
  global.currentState = STATE_OPEN;
  global.previousState = STATE_OPEN;
  global.lastStateChangeTime = global.simulatedMillis - (MOVEMENT_TIMEOUT + 5000);
  global.realClosedSensor = false;
  global.realOpenSensor = false;

  updateLogic();
  assert(global.currentState === STATE_CLOSING, 'Test 19b.4: Manual unseat from OPEN after >27s idle transitions to STATE_CLOSING', `got ${getDebugString(global.currentState)}`);
  assert(global.sensorTimeoutError === false && global.midTrackStall === false, 'Test 19b.5: No false timeout/stall flags set on manual close departure', `timeout=${global.sensorTimeoutError}, stall=${global.midTrackStall}`);
})();

// Obstacle auto-reversals and stall detection
// Test 20: Auto-Reversal while CLOSING (obstruction trips motor auto-reverse back to OPEN limit switch)
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;
  global.lastStateChangeTime = millis() - 5000;
  global.realOpenSensor = true; // Bounced back and triggered OPEN sensor

  updateLogic();
  assert(global.currentState === STATE_OPEN, 'Test 20.1: Door bounces back to OPEN limit switch', `got ${getDebugString(global.currentState)}`);
  assert(global.obstacleWarning === true, 'Test 20.2: OBSTACLE_WARNING flag set on opposite limit switch trip', `got ${global.obstacleWarning}`);
})();

// Test 21: Mid-Track Stall recovery and sensor priority
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;
  global.lastStateChangeTime = millis() - (MOVEMENT_TIMEOUT + 1000); // > MOVEMENT_TIMEOUT

  updateLogic();
  assert(global.currentState === STATE_STOPPED, 'Test 21.1: Movement timeout forces STATE_STOPPED', `got ${getDebugString(global.currentState)}`);
  assert(global.midTrackStall === true, 'Test 21.2: midTrackStall flag set', `got ${global.midTrackStall}`);
  assert(global.sensorTimeoutError === true, 'Test 21.3: sensorTimeoutError flag set', `got ${global.sensorTimeoutError}`);
  assert(global.sensorFault === false, 'Test 21.4: sensorFault is NOT set on timeout', `got ${global.sensorFault}`);

  // Automated handleOff() recovers from stall and executes movement
  global.lastPulseTime = millis() - 2000;
  handleOff();
  assert(lastServerResponse && lastServerResponse.code === 200, 'Test 21.5: handleOff() accepted with 200 OK from stall', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
  assert(global.midTrackStall === false, 'Test 21.6: handleOff() clears midTrackStall flag', `got ${global.midTrackStall}`);

  // Dual sensor fault does not block - triggers toggle with dynamic correction
  resetEnvironment();
  global.realClosedSensor = true;
  global.realOpenSensor = true;
  updateLogic();
  assert(global.sensorFault === true, 'Test 21.7: sensorFault set when both sensors active', `got ${global.sensorFault}`);
  global.lastPulseTime = millis() - 2000;
  handleOff();
  assert(lastServerResponse && lastServerResponse.code === 200, 'Test 21.8: handleOff() does not block completely on dual sensors; executes toggle with 200 OK', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
  assert(global.pendingState === STATE_CLOSING, 'Test 21.9: Queues dynamic target STATE_CLOSING', `got ${getDebugString(global.pendingState)}`);
})();

// Test 21b: Dynamic State Correction when approaching opposite limit switch
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_CLOSING;
  global.realClosedSensor = false;
  global.realOpenSensor = false;

  // User commands OPEN
  global.lastPulseTime = millis() - 2000;
  handleOn();
  assert(lastServerResponse && lastServerResponse.code === 200, 'Test 21b.1: handleOn() succeeds with 200 OK', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
  assert(global.pendingState === STATE_OPENING, 'Test 21b.2: pendingState tracked as OPENING', `got ${getDebugString(global.pendingState)}`);

  // Door moves wrong way and hits CLOSED sensor
  global.realClosedSensor = true;
  updateLogic();
  assert(global.currentState === STATE_CLOSED, 'Test 21b.3: Reached CLOSED limit switch', `got ${getDebugString(global.currentState)}`);
  assert(global.pendingPulsesCount === 1, 'Test 21b.4: Queues 1 reverse pulse for dynamic state correction', `got ${global.pendingPulsesCount}`);

  // After 500ms, relay fires reverse pulse
  global.relayActive = false;
  global.relayTriggerTime = millis() - 600;
  global.lastPulseTime = millis() - 600;
  handleRelay();
  assert(global.currentState === STATE_OPENING, 'Test 21b.5: Automatically reversed to OPENING', `got ${getDebugString(global.currentState)}`);
  assert(global.pendingPulsesCount === 0, 'Test 21b.6: Pending pulse consumed', `got ${global.pendingPulsesCount}`);
})();

// Pulse verification (failed-to-move)
// Test 22: Pulse verification marks failedToMove when switch fails to disengage
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSED;
  global.realClosedSensor = true;

  handleToggle(); // Triggers relay from CLOSED
  assert(global.pulseVerificationPending === true, 'Test 22.1: pulseVerificationPending set to true', `got ${global.pulseVerificationPending}`);

  // 2.6 seconds pass, switch still engaged (motor locked or power disconnected)
  global.relayActive = false;
  global.lastPulseTime = millis() - 2600;
  handleRelay();
  updateLogic();

  assert(global.failedToMove === true, 'Test 22.2: failedToMove flag set when switch fails to disengage', `got ${global.failedToMove}`);
  assert(global.currentState === STATE_CLOSED, 'Test 22.3: Door resting at STATE_CLOSED on failed movement (sensor priority)', `got ${getDebugString(global.currentState)}`);

  // Retry handleOn() clears failedToMove and retries
  global.relayActive = false;
  global.lastPulseTime = millis() - 2000;
  handleOn();
  assert(lastServerResponse && lastServerResponse.code === 200, 'Test 22.4: handleOn() retries from failed-to-move with 200 OK', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
  assert(global.failedToMove === false, 'Test 22.5: handleOn() clears failedToMove flag', `got ${global.failedToMove}`);
})();

// Test 22b: handleToggle() from STATE_STOPPED while resting on a limit switch preserves departure grace
(() => {
  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_UNKNOWN;
  global.realClosedSensor = true;
  global.realOpenSensor = false;

  handleToggle();
  updateLogic(); // Next 10ms tick before magnet clears switch
  assert(global.currentState === STATE_OPENING, 'Test 22b.1: Toggle from STOPPED on CLOSED switch remains OPENING during grace period', `got ${getDebugString(global.currentState)}`);
  assert(global.obstacleWarning === false, 'Test 22b.2: No false obstacleWarning triggered on departure', `got ${global.obstacleWarning}`);
  assert(global.pulseVerificationPending === true, 'Test 22b.3: pulseVerificationPending armed for switch departure', `got ${global.pulseVerificationPending}`);
})();

// NVS flash persistence
// Test 23: NVS writes commit moving states for mid-travel power-loss recovery
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.nvsStore = { curr: STATE_CLOSED, prev: STATE_CLOSED, s_close: true, s_open: false };

  // Call saveStateToNVS() directly
  saveStateToNVS();
  assert(global.nvsStore.curr === STATE_OPENING, 'Test 23.1: NVS curr updated to STATE_OPENING on state transition', `got ${global.nvsStore.curr}`);

  // Transitions to resting STATE_OPEN
  global.currentState = STATE_OPEN;
  saveStateToNVS();
  assert(global.nvsStore.curr === STATE_OPEN, 'Test 23.2: NVS curr updated on stable resting STATE_OPEN', `got ${global.nvsStore.curr}`);
})();

// Fallback button cycling
// Test 24: When limit switches fail/unresponsive (severed wires, both inactive), toggle cycles Opening -> Stopped -> Closing -> Stopped
(() => {
  resetEnvironment();
  global.realClosedSensor = false;
  global.realOpenSensor = false; // Cut wires / severed sensors: both inactive
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_UNKNOWN;
  global.lastCommandedDirection = STATE_UNKNOWN;
  global.lastPulseTime = millis() - 2000;

  // Toggle 1: Starts Opening
  handleToggle();
  assert(global.currentState === STATE_OPENING, 'Test 24.1: Toggle 1 starts fallback OPENING cycle', `got ${getDebugString(global.currentState)}`);

  // Relay releases after 200ms
  global.relayActive = false;
  global.lastPulseTime = millis() - 2000;

  // Toggle 2: Stops movement mid-track
  handleToggle();
  assert(global.currentState === STATE_STOPPED, 'Test 24.2: Toggle 2 STOPPED fallback cycle', `got ${getDebugString(global.currentState)}`);

  // Relay releases after 200ms
  global.relayActive = false;
  global.lastPulseTime = millis() - 2000;

  // Toggle 3: Starts Closing (Reversed)
  handleToggle();
  assert(global.currentState === STATE_CLOSING, 'Test 24.3: Toggle 3 starts fallback CLOSING cycle (reversed)', `got ${getDebugString(global.currentState)}`);

  // Relay releases after 200ms
  global.relayActive = false;
  global.lastPulseTime = millis() - 2000;

  // Toggle 4: Stops movement again
  handleToggle();
  assert(global.currentState === STATE_STOPPED, 'Test 24.4: Toggle 4 STOPPED fallback cycle again', `got ${getDebugString(global.currentState)}`);
})();



// Command rate limit lockout
// Test 25: Commands within 500ms lockout are rejected
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSED;
  global.realClosedSensor = true;
  global.lastPulseTime = millis(); // Pulse just happened 50ms ago

  handleToggle();
  assert(lastServerResponse && lastServerResponse.code === 429, 'Test 25.1: handleToggle() rejects rapid flood with 429', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);

  handleOn();
  assert(lastServerResponse && lastServerResponse.code === 429, 'Test 25.2: handleOn() rejects rapid flood with 429', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
})();

// Position tracking and flight progression
// Test 26: calculateCurrentPosition() interpolates from relay-initiated flight start time
(() => {
  resetEnvironment();
  const t0 = 100000;
  global.simulatedMillis = t0;
  global.currentState = STATE_OPENING;
  global.openDurationMs = 17000;
  global.startPositionPct = 0;
  global.activeFlightStartTime = t0;

  // 26.1: Opening: Starts at 0% when relay fires
  assert(calculateCurrentPosition() === 0, 'Test 26.1: Opening position starts at 0% upon relay trigger', `got ${calculateCurrentPosition()}`);

  // 26.2: Advances halfway through flight (8500ms / 17000ms = 50%)
  global.activeFlightStartTime = millis() - 8500;
  assert(calculateCurrentPosition() === 50, 'Test 26.2: Opening position advances to 50% halfway through flight', `got ${calculateCurrentPosition()}`);

  // 26.3: Closing: Starts at 100% when relay fires
  global.currentState = STATE_CLOSING;
  global.closeDurationMs = 17000;
  global.startPositionPct = 100;
  global.activeFlightStartTime = t0;
  assert(calculateCurrentPosition() === 100, 'Test 26.3: Closing position starts at 100% upon relay trigger', `got ${calculateCurrentPosition()}`);

  // 26.4: Closing: Halfway through flight (8500ms / 17000ms = 50%)
  global.activeFlightStartTime = millis() - 8500;
  assert(calculateCurrentPosition() === 50, 'Test 26.4: Closing position reduces to 50% halfway through flight', `got ${calculateCurrentPosition()}`);

  // 26.5: Stopped: Returns latched currentPositionPct
  global.currentState = STATE_STOPPED;
  global.currentPositionPct = 42;
  assert(calculateCurrentPosition() === 42, 'Test 26.5: Stopped door returns latched currentPositionPct', `got ${calculateCurrentPosition()}`);
})();

// Passive auto-calibration
// Test 27: Passive calibration runs on complete natural strokes
(() => {
  resetEnvironment();
  const now = 200000;
  global.simulatedMillis = now;
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.openDurationMs = 17000;
  global.switchUnseated = true;
  global.hasIntermediateStop = false;
  global.activeFlightStartTime = now - 20000; // 20.0s flight between switches
  global.isCalibrated = false;

  // Door completes flight and triggers OPEN sensor
  global.realOpenSensor = true;
  global.realClosedSensor = false;
  updateLogic();

  // (17000 * 3 + 20000) / 4 = 71000 / 4 = 17750
  assert(global.isCalibrated === true, 'Test 27.1: Full stroke sets isCalibrated to true', `got ${global.isCalibrated}`);
  assert(global.openDurationMs === 17750, 'Test 27.2: openDurationMs smoothed via EMA (17750ms)', `got ${global.openDurationMs}`);
  assert(global.lastCalibrationTimeOpen > 0, 'Test 27.3: lastCalibrationTimeOpen recorded', `got ${global.lastCalibrationTimeOpen}`);

  // 27.4: Daily Lockout: Second stroke in the same day does not recalibrate
  let previousOpenMs = global.openDurationMs;
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.switchUnseated = true;
  global.hasIntermediateStop = false;
  global.activeFlightStartTime = now - 19000;
  global.realOpenSensor = true;
  updateLogic();
  assert(global.openDurationMs === previousOpenMs, 'Test 27.4: Daily lockout prevents second calibration within 24h', `got ${global.openDurationMs}`);

  // 27.5: Independent Closing Calibration
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;
  global.closeDurationMs = 17000;
  global.switchUnseated = true;
  global.hasIntermediateStop = false;
  global.activeFlightStartTime = now - 17000; // 17.0s flight between switches
  global.realOpenSensor = false;
  global.realClosedSensor = true; // hits closed switch
  updateLogic();
  // (17000 * 3 + 17000) / 4 = 68000 / 4 = 17000
  assert(global.closeDurationMs === 17000, 'Test 27.5: Closing stroke independently calibrates closeDurationMs', `got ${global.closeDurationMs}`);
  delete global.simulatedMillis;
})();

// Outlier and intermediate stop rejection
// Test 28: Rejects flights outside plausible window (<15s, >25s) or deviation > 3.5s
(() => {
  resetEnvironment();
  global.openDurationMs = 17000;
  global.isCalibrated = true;
  global.lastCalibrationTimeOpen = 0; // ready for daily calibration

  // 28.1: Too short (< 15.0s, e.g. 11.0s)
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.switchUnseated = true;
  global.hasIntermediateStop = false;
  global.activeFlightStartTime = millis() - 11000;
  global.realOpenSensor = true;
  updateLogic();
  assert(global.openDurationMs === 17000, 'Test 28.1: Flight < 15s discarded from calibration', `got ${global.openDurationMs}`);

  // 28.2: Too long (> 25.0s, e.g. 26.0s)
  resetEnvironment();
  global.openDurationMs = 17000;
  global.isCalibrated = true;
  global.lastCalibrationTimeOpen = 0;
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.switchUnseated = true;
  global.hasIntermediateStop = false;
  global.activeFlightStartTime = millis() - 26000;
  global.realOpenSensor = true;
  updateLogic();
  assert(global.openDurationMs === 17000, 'Test 28.2: Flight > 25s discarded from calibration', `got ${global.openDurationMs}`);

  // 28.3: Deviation > 3.5s from baseline (e.g. 21.0s vs 17.0s baseline = 4.0s deviation)
  resetEnvironment();
  global.openDurationMs = 17000;
  global.isCalibrated = true;
  global.lastCalibrationTimeOpen = millis() - CALIBRATION_INTERVAL_MS - 1000;
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.switchUnseated = true;
  global.hasIntermediateStop = false;
  global.activeFlightStartTime = millis() - 21000;
  global.realOpenSensor = true;
  updateLogic();
  assert(global.openDurationMs === 17000, 'Test 28.3: Flight with >3.5s deviation from baseline discarded (manual pause)', `got ${global.openDurationMs}`);

  // 28.4: Intermediate stop flag prevents calibration
  resetEnvironment();
  global.openDurationMs = 17000;
  global.isCalibrated = false;
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  global.switchUnseated = true;
  global.hasIntermediateStop = true; // had manual stop during stroke
  global.activeFlightStartTime = millis() - 18000;
  global.realOpenSensor = true;
  updateLogic();
  assert(global.openDurationMs === 17000, 'Test 28.4: Stroke with intermediate stop discarded', `got ${global.openDurationMs}`);
})();

// NVS wear protection and cooldown
// Test 29: NVS Flash commits only when resting at CLOSED, delta >= 200ms, and cooldown respected
(() => {
  resetEnvironment();
  global.nvsStore = {};
  global.currentState = STATE_CLOSED;
  global.openDurationMs = 17100;
  global.nvsStoredOpenMs = 17000; // delta 100ms (< 200ms)
  global.lastNVSWriteTime = 0;

  saveStateToNVS();
  assert(global.nvsStore["open_ms"] === undefined, 'Test 29.1: Delta < 200ms is NOT committed to NVS', `got ${global.nvsStore["open_ms"]}`);

  // Drift >= 200ms triggers write at STATE_CLOSED
  global.openDurationMs = 17250; // delta 250ms (>= 200ms)
  saveStateToNVS();
  assert(global.nvsStore["open_ms"] === 17250, 'Test 29.2: Cumulative drift >= 200ms is committed to NVS', `got ${global.nvsStore["open_ms"]}`);
  assert(global.nvsStoredOpenMs === 17250, 'Test 29.3: nvsStoredOpenMs updated in RAM', `got ${global.nvsStoredOpenMs}`);

  // Immediate subsequent write is blocked by 5-minute cooldown
  global.openDurationMs = 18000; // another delta > 200ms
  saveStateToNVS();
  assert(global.nvsStore["open_ms"] === 17250, 'Test 29.4: Write blocked during 5-minute cooldown', `got ${global.nvsStore["open_ms"]}`);

  // STATE_STOPPED writes stop_pos
  global.currentState = STATE_STOPPED;
  global.currentPositionPct = 65;
  saveStateToNVS();
  assert(global.nvsStore["stop_pos"] === 65, 'Test 29.5: STATE_STOPPED writes stop_pos to NVS', `got ${global.nvsStore["stop_pos"]}`);
})();

// Calibration reset endpoint
// Test 30: handleCalibrateReset() resets durations and clears calibration flag safely
(() => {
  resetEnvironment();
  pulseLog = [];
  global.loggedEvents = [];
  global.openDurationMs = 19500;
  global.closeDurationMs = 18800;
  global.lastCalibrationTimeOpen = millis();
  global.lastCalibrationTimeClose = millis();

  handleCalibrateReset();

  assert(global.openDurationMs === 17000, 'Test 30.1: handleCalibrateReset() resets openDurationMs to 17000', `got ${global.openDurationMs}`);
  assert(global.closeDurationMs === 17000, 'Test 30.2: handleCalibrateReset() resets closeDurationMs to 17000', `got ${global.closeDurationMs}`);
  assert(global.isCalibrated === false, 'Test 30.3: handleCalibrateReset() resets isCalibrated to false', `got ${global.isCalibrated}`);
  assert(global.lastCalibrationTimeOpen === 0, 'Test 30.4: Clears open daily calibration quota', `got ${global.lastCalibrationTimeOpen}`);
  assert(global.lastCalibrationTimeClose === 0, 'Test 30.5: Clears close daily calibration quota', `got ${global.lastCalibrationTimeClose}`);
  assert(pulseLog.length === 0, 'Test 30.6: Zero relay pulses sent during calibration reset', `got ${pulseLog.length}`);
  assert(lastServerResponse && lastServerResponse.code === 200, 'Test 30.7: Returns HTTP 200 OK', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
})();

// Test 31: 32-bit unsigned millis() rollover (~49.7 days) does not disrupt timing or trigger lockout
(() => {
  resetEnvironment();
  pulseLog = [];
  global.loggedEvents = [];
  global.currentState = STATE_CLOSED;
  global.previousState = STATE_CLOSED;

  // Set clock right before 32-bit rollover (0xFFFFFFFF = 4294967295)
  global.simulatedMillis = 4294967290;
  handleToggle();

  assert(pulseLog.length === 1, 'Test 31.1: Pulse fired before rollover', `got ${pulseLog.length}`);
  assert(global.lastPulseTime === 4294967290, 'Test 31.2: lastPulseTime recorded near 0xFFFFFFFF', `got ${global.lastPulseTime}`);

  // Advance time past 0xFFFFFFFF into rollover window (+100ms past rollover)
  global.simulatedMillis = 94; // Total elapsed: (4294967295 - 4294967290) + 1 + 94 = 100ms
  handleToggle(); // Should be rejected by COMMAND_LOCKOUT_MS (500ms)
  assert(pulseLog.length === 1, 'Test 31.3: Command rejected during 500ms lockout across rollover', `got ${pulseLog.length}`);
  assert(lastServerResponse && lastServerResponse.code === 429, 'Test 31.4: Returns 429 Too Many Requests across rollover', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);

  // Advance time past lockout window (+2000ms past pulse)
  global.simulatedMillis = 1994; // Total elapsed: 2000ms > 500ms lockout
  handleRelay(); // Release active relay pulse (200ms duration)
  handleToggle(); // Should now be accepted
  assert(pulseLog.length === 2, 'Test 31.5: Command accepted once lockout expires past rollover', `got ${pulseLog.length}`);
  assert(lastServerResponse && lastServerResponse.code === 200, 'Test 31.6: Returns 200 OK after rollover', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
})();

// Test 32: Commands locked out during OTA firmware update (isFirmwareUpdating() == true)
(() => {
  resetEnvironment();
  pulseLog = [];
  global.loggedEvents = [];
  global.currentState = STATE_CLOSED;
  global.previousState = STATE_CLOSED;

  global.isFirmwareUpdating = () => true;

  handleToggle();
  assert(lastServerResponse && lastServerResponse.code === 409, 'Test 32.1: handleToggle() returns 409 during OTA', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
  assert(pulseLog.length === 0, 'Test 32.2: Zero pulses fired on handleToggle() during OTA', `got ${pulseLog.length}`);

  handleOn();
  assert(lastServerResponse && lastServerResponse.code === 409, 'Test 32.3: handleOn() returns 409 during OTA', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
  assert(pulseLog.length === 0, 'Test 32.4: Zero pulses fired on handleOn() during OTA', `got ${pulseLog.length}`);

  handleOff();
  assert(lastServerResponse && lastServerResponse.code === 409, 'Test 32.5: handleOff() returns 409 during OTA', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);
  assert(pulseLog.length === 0, 'Test 32.6: Zero pulses fired on handleOff() during OTA', `got ${pulseLog.length}`);

  handleCalibrateReset();
  assert(lastServerResponse && lastServerResponse.code === 409, 'Test 32.7: handleCalibrateReset() returns 409 during OTA', `got ${lastServerResponse ? lastServerResponse.code : 'none'}`);

  global.isFirmwareUpdating = () => false;
})();

// Test 33: Mechanical switch settling bounce upon reaching CLOSED does not falsely trigger OPENING or obstacle
(() => {
  resetEnvironment();
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;
  global.activeFlightStartTime = millis() - 17000;
  global.realClosedSensor = true; // Hits closed switch

  updateLogic();
  assert(global.currentState === STATE_CLOSED, 'Test 33.1: Reaching closed switch transitions to STATE_CLOSED', `got ${getDebugString(global.currentState)}`);
  assert(global.previousState === STATE_CLOSING, 'Test 33.2: previousState recorded as STATE_CLOSING');

  // Mechanical bounce / vibration 100ms later: closed switch momentarily opens
  global.realClosedSensor = false;
  updateLogic();
  assert(global.currentState === STATE_CLOSED, 'Test 33.3: Mechanical bounce does NOT trigger false STATE_OPENING', `got ${getDebugString(global.currentState)}`);
  assert(global.obstacleWarning === false, 'Test 33.4: Zero obstacle warning on mechanical bounce');

  // Closed switch settles back to true
  global.realClosedSensor = true;
  updateLogic();
  assert(global.currentState === STATE_CLOSED, 'Test 33.5: Door remains cleanly in STATE_CLOSED');
  assert(global.obstacleWarning === false, 'Test 33.6: Obstacle warning remains false after settling');
})();

// Test 34: 3-pulse reversal hitting limit switch during intermediate pulse does not falsely revert on final pulse
(() => {
  resetEnvironment();
  global.simulatedMillis = 10000;
  global.currentState = STATE_STOPPED;
  global.previousState = STATE_OPENING;
  global.realClosedSensor = false;
  global.realOpenSensor = false;

  // handleOn() from STOPPED (was OPENING) queues 3-pulse reversal (pulse 1 starts CLOSING)
  handleOn();
  assert(global.pendingState === STATE_OPENING, 'Test 34.1: pendingState set to OPENING');
  assert(global.pendingPulsesCount === 2, 'Test 34.2: pendingPulsesCount set to 2');

  // Motor moves towards CLOSED switch during pulse 1
  global.simulatedMillis += 300;
  global.realClosedSensor = true;
  updateLogic();
  assert(global.currentState === STATE_CLOSED, 'Test 34.3: Hitting CLOSED limit sets STATE_CLOSED');
  assert(global.pendingPulsesCount === 1, 'Test 34.4: pendingPulsesCount reduced to 1');

  // 500ms delay elapses, handleRelay() executes the final pulse
  global.simulatedMillis += 500;
  handleRelay();
  assert(global.currentState === STATE_OPENING, 'Test 34.5: Final pulse transitions currentState to STATE_OPENING');
  assert(global.switchUnseated === false, 'Test 34.6: switchUnseated is FALSE (starting from closed limit)');
  assert(global.pulseVerificationPending === true, 'Test 34.7: pulseVerificationPending is TRUE');

  // Next 10ms tick runs before door physically leaves the closed limit switch
  global.simulatedMillis += 10;
  updateLogic();
  assert(global.currentState === STATE_OPENING, 'Test 34.8: Does NOT falsely revert to STATE_CLOSED while switchUnseated is false');
  assert(global.obstacleWarning === false, 'Test 34.9: Zero false obstacle warning');

  // Door physically disengages switch
  global.simulatedMillis += 500;
  global.realClosedSensor = false;
  updateLogic();
  assert(global.currentState === STATE_OPENING, 'Test 34.10: Continues opening normally');
  assert(global.pulseVerificationPending === false, 'Test 34.11: pulseVerificationPending cleared on switch departure');
})();

// Test 35: Reboot with isCalibrated does not lockout clean stroke calibration
(() => {
  resetEnvironment();
  global.simulatedMillis = 1000;
  global.isCalibrated = true;
  global.isCalibratedOpen = true;
  global.isCalibratedClose = false;
  global.lastCalibrationTimeOpen = 0;
  global.lastCalibrationTimeClose = 0;

  // Full closing stroke (18000ms)
  global.currentState = STATE_CLOSING;
  global.previousState = STATE_OPEN;
  global.activeFlightStartTime = global.simulatedMillis;
  global.hasIntermediateStop = false;

  global.simulatedMillis += 18000;
  global.realClosedSensor = true;
  updateLogic();

  assert(global.isCalibratedClose === true, 'Test 35.1: isCalibratedClose successfully calibrated on clean stroke after reboot');
  assert(global.lastCalibrationTimeClose > 0, 'Test 35.2: lastCalibrationTimeClose set to current millis');
  assert(global.closeDurationMs !== 17000, 'Test 35.3: closeDurationMs updated from baseline');
})();

// Test 36: handleCalibrateReset() rejects reset during active door motion, relay pulse, or pending sequence
(() => {
  resetEnvironment();
  global.currentState = STATE_OPENING;
  handleCalibrateReset();
  assert(lastServerResponse.code === 409, 'Test 36.1: handleCalibrateReset() returns 409 while OPENING');

  resetEnvironment();
  global.currentState = STATE_CLOSING;
  handleCalibrateReset();
  assert(lastServerResponse.code === 409, 'Test 36.2: handleCalibrateReset() returns 409 while CLOSING');

  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.relayActive = true;
  handleCalibrateReset();
  assert(lastServerResponse.code === 409, 'Test 36.3: handleCalibrateReset() returns 409 while relayActive is true');

  resetEnvironment();
  global.currentState = STATE_STOPPED;
  global.pendingState = STATE_OPENING;
  global.pendingPulsesCount = 1;
  handleCalibrateReset();
  assert(lastServerResponse.code === 409, 'Test 36.4: handleCalibrateReset() returns 409 during pending multi-pulse sequence');

  resetEnvironment();
  global.currentState = STATE_STOPPED;
  handleCalibrateReset();
  assert(lastServerResponse.code === 200, 'Test 36.5: handleCalibrateReset() returns 200 while idle STOPPED');
})();

// Test 37: Direction contract at boot
(() => {
  resetEnvironment();
  // CLOSED switch active
  global.pinClosedSensor = 0;
  global.pinOpenSensor = 1;
  global.nvsStore = { curr: STATE_CLOSED, prev: STATE_CLOSED };
  setup();
  assert(global.lastCommandedDirection === STATE_CLOSING, 'Test 37.1: Boot at CLOSED sets lastCommandedDirection to CLOSING');

  resetEnvironment();
  // OPEN switch active
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 0;
  global.nvsStore = { curr: STATE_OPEN, prev: STATE_OPEN };
  setup();
  assert(global.lastCommandedDirection === STATE_OPENING, 'Test 37.2: Boot at OPEN sets lastCommandedDirection to OPENING');

  resetEnvironment();
  // Mid-track boot recovery with pre-power loss OPENING
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;
  global.nvsStore = { curr: STATE_OPENING, prev: STATE_CLOSED };
  setup();
  assert(global.lastCommandedDirection === STATE_OPENING, 'Test 37.3: Mid-track recovery preserves pre-power loss direction');
})();

// Test 38: saveStateToNVS() stop_pos and state_pk preservation across mid-flight reboot
(() => {
  resetEnvironment();
  global.nvsStore = {};
  global.currentState = STATE_STOPPED;
  global.currentPositionPct = 42;
  saveStateToNVS();
  assert(global.nvsStore.stop_pos === 42, 'Test 38.1: stop_pos written when STOPPED', `got ${global.nvsStore.stop_pos}`);

  global.currentState = STATE_OPENING;
  global.currentPositionPct = 65;
  saveStateToNVS();
  assert(global.nvsStore.stop_pos === 42, 'Test 38.2: stop_pos not overwritten during OPENING in-flight state', `got ${global.nvsStore.stop_pos}`);
  assert(((global.nvsStore.state_pk >> 8) & 0x7F) === 42, 'Test 38.3: state_pk preserves stop_pos=42 during OPENING', `got ${(global.nvsStore.state_pk >> 8) & 0x7F}`);

  // Reboot mid-track (both sensors inactive) must restore 42% from state_pk
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;
  setup();
  assert(global.currentPositionPct === 42, 'Test 38.4: Mid-track reboot restores 42% from state_pk', `got ${global.currentPositionPct}`);

  // Opening from CLOSED (stop_pos=0) must pack 50% fallback in state_pk for mid-track outage recovery
  resetEnvironment();
  global.nvsStore = { stop_pos: 0 };
  global.currentState = STATE_OPENING;
  global.previousState = STATE_CLOSED;
  saveStateToNVS();
  assert(((global.nvsStore.state_pk >> 8) & 0x7F) === 50, 'Test 38.5: state_pk packs 50% midpoint fallback when departing endpoint', `got ${(global.nvsStore.state_pk >> 8) & 0x7F}`);
})();

// Test 39: checkSensorsWithDebounce() filters <50ms bounce, latches after >50ms, and survives 32-bit rollover
(() => {
  resetEnvironment();
  global.simulatedMillis = 10000;
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;
  global.lastReadingClosed = false;
  global.lastReadingOpen = false;
  global.realClosedSensor = false;
  global.realOpenSensor = false;

  // Transient spike (<50ms) must NOT latch realClosedSensor
  global.pinClosedSensor = 0;
  checkSensorsWithDebounce();
  global.simulatedMillis += 30;
  checkSensorsWithDebounce();
  assert(global.realClosedSensor === false, 'Test 39.1: Transient <50ms spike does not latch closed sensor', `got ${global.realClosedSensor}`);

  // Contact settles for >50ms -> latches true
  global.simulatedMillis += 30;
  checkSensorsWithDebounce();
  assert(global.realClosedSensor === true, 'Test 39.2: Stable contact >50ms latches closed sensor true', `got ${global.realClosedSensor}`);

  // 32-bit millis() rollover debounce test on open sensor
  global.simulatedMillis = 4294967280; // 15ms before 0xFFFFFFFF
  global.pinOpenSensor = 0;
  checkSensorsWithDebounce();
  global.simulatedMillis = 20; // 36ms total elapsed (<50ms)
  checkSensorsWithDebounce();
  assert(global.realOpenSensor === false, 'Test 39.3: Open sensor does not latch prematurely across rollover', `got ${global.realOpenSensor}`);

  global.simulatedMillis = 50; // 66ms total elapsed (>50ms)
  checkSensorsWithDebounce();
  assert(global.realOpenSensor === true, 'Test 39.4: Open sensor latches cleanly after >50ms across rollover', `got ${global.realOpenSensor}`);
})();

// Test 40: Error/warning logging fires only on anomalies and never continuously on idle ticks
(() => {
  resetEnvironment();
  global.pinClosedSensor = 0;
  global.pinOpenSensor = 1;
  setup();
  updateLogic();
  updateLogic();
  assert(global.loggedEvents.length === 0, 'Test 40.1: Normal CLOSED boot and idle ticks emit 0 logged events', `got ${JSON.stringify(global.loggedEvents)}`);

  // Dual-sensor fault logs SENSOR_FAULT once on entry and does not spam subsequent ticks
  resetEnvironment();
  global.realClosedSensor = true;
  global.realOpenSensor = true;
  updateLogic();
  updateLogic();
  assert(global.loggedEvents.length === 1 && global.loggedEvents[0].code === 'SENSOR_FAULT' && global.loggedEvents[0].level === LOG_ERROR,
    'Test 40.2: Persistent dual-sensor fault logs SENSOR_FAULT once on edge', `got ${JSON.stringify(global.loggedEvents)}`);

  // Obstacle reversal logs OBSTACLE_OPENING warning
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.previousState = STATE_STOPPED;
  global.realClosedSensor = true;
  updateLogic();
  assert(global.loggedEvents.some(e => e.code === 'OBSTACLE_OPENING' && e.level === LOG_WARN),
    'Test 40.3: Unexpected CLOSED switch while OPENING logs OBSTACLE_OPENING', `got ${JSON.stringify(global.loggedEvents)}`);

  // Failed-to-move logs FAILED_TO_MOVE error
  resetEnvironment();
  global.currentState = STATE_CLOSED;
  global.realClosedSensor = true;
  handleToggle();
  global.relayActive = false;
  global.lastPulseTime = millis() - 2600;
  handleRelay();
  assert(global.loggedEvents.some(e => e.code === 'FAILED_TO_MOVE' && e.level === LOG_ERROR),
    'Test 40.4: Unmoved switch past disengage timeout logs FAILED_TO_MOVE', `got ${JSON.stringify(global.loggedEvents)}`);

  // 27s movement timeout logs MOVEMENT_TIMEOUT error
  resetEnvironment();
  global.currentState = STATE_OPENING;
  global.lastStateChangeTime = millis() - (MOVEMENT_TIMEOUT + 500);
  updateLogic();
  assert(global.loggedEvents.some(e => e.code === 'MOVEMENT_TIMEOUT' && e.level === LOG_ERROR),
    'Test 40.5: 27s travel stall logs MOVEMENT_TIMEOUT', `got ${JSON.stringify(global.loggedEvents)}`);

  // Manual external switch release logs MANUAL_OVERRIDE warning
  resetEnvironment();
  global.currentState = STATE_CLOSED;
  global.previousState = STATE_CLOSED;
  global.realClosedSensor = false;
  updateLogic();
  assert(global.loggedEvents.some(e => e.code === 'MANUAL_OVERRIDE' && e.level === LOG_WARN),
    'Test 40.6: External switch unseat logs MANUAL_OVERRIDE', `got ${JSON.stringify(global.loggedEvents)}`);

  // Rate-limited command logs CMD_RATE_LIMIT warning
  resetEnvironment();
  global.currentState = STATE_CLOSED;
  global.lastPulseTime = millis();
  handleToggle();
  assert(global.loggedEvents.some(e => e.code === 'CMD_RATE_LIMIT' && e.level === LOG_WARN),
    'Test 40.7: Rate-limited command logs CMD_RATE_LIMIT', `got ${JSON.stringify(global.loggedEvents)}`);

  // Mid-track power-loss recovery logs BOOT_MIDTRACK warning
  resetEnvironment();
  global.pinClosedSensor = 1;
  global.pinOpenSensor = 1;
  setup();
  assert(global.loggedEvents.some(e => e.code === 'BOOT_MIDTRACK' && e.level === LOG_WARN),
    'Test 40.8: Mid-track boot recovery logs BOOT_MIDTRACK', `got ${JSON.stringify(global.loggedEvents)}`);
})();

console.log(`\nResults: ${passedTests}/${totalTests} passed (${failedTests} failed)\n`);

if (failedTests > 0) {
  process.exit(1);
} else {
  process.exit(0);
}

