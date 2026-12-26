/**
 * Automated test suite for ESP32 Error/Warning & Pre-Trigger Raw Sensor Logger.
 */

const fs = require('fs');
const path = require('path');

const configPath = path.join(__dirname, '..', 'include', 'config.h');
const configSrc = fs.readFileSync(configPath, 'utf8');
const loggerCppPath = path.join(__dirname, '..', 'src', 'event_logger.cpp');
const loggerCppSrc = fs.readFileSync(loggerCppPath, 'utf8');

function parseConfigConst(name) {
  const m = configSrc.match(new RegExp(`\\b${name}\\s*=\\s*(\\d+)`));
  if (!m) throw new Error(`Missing constant ${name} in include/config.h`);
  return Number(m[1]);
}

const LOG_RESET_INTERVAL_SEC = parseConfigConst('LOG_RESET_INTERVAL_SEC');
const LOG_PRETRIGGER_WINDOW_SEC = parseConfigConst('LOG_PRETRIGGER_WINDOW_SEC');
const LOG_HIST_IDLE_HEARTBEAT_MS = parseConfigConst('LOG_HIST_IDLE_HEARTBEAT_MS');
const LOG_HIST_MOVING_HEARTBEAT_MS = parseConfigConst('LOG_HIST_MOVING_HEARTBEAT_MS');
const LOG_HIST_RAW_PIN_MIN_MS = parseConfigConst('LOG_HIST_RAW_PIN_MIN_MS');
const LOG_PRETRIGGER_MAX_SAMPLES = parseConfigConst('LOG_PRETRIGGER_MAX_SAMPLES');
const LOG_EVENTS_MAX_BYTES = parseConfigConst('LOG_EVENTS_MAX_BYTES');
const LOG_SENSORS_MAX_BYTES = parseConfigConst('LOG_SENSORS_MAX_BYTES');
const LOG_DEDUP_WINDOW_MS = parseConfigConst('LOG_DEDUP_WINDOW_MS');

const SENSOR_HISTORY_CAPACITY = 128;
const LOG_QUEUE_CAPACITY = 8;
const MIN_VALID_EPOCH = 1700000000;

let passed = 0;
let failed = 0;

function assertEqual(actual, expected, name) {
  if (JSON.stringify(actual) === JSON.stringify(expected)) {
    passed++;
    console.log(`  [PASS] ${name}`);
  } else {
    failed++;
    console.error(`  [FAIL] ${name} (expected ${JSON.stringify(expected)}, got ${JSON.stringify(actual)})`);
  }
}

function assert(cond, name, details = '') {
  if (cond) {
    passed++;
    console.log(`  [PASS] ${name}`);
  } else {
    failed++;
    console.error(`  [FAIL] ${name}${details ? ' -> ' + details : ''}`);
  }
}

class LoggerHarness {
  constructor() {
    this.nowMs = 0 >>> 0;
    this.uptimeSec = 0;
    this.firmwareUpdating = false;
    this.files = new Map();
    this.flashWriteOps = 0;

    this.historyRing = new Array(SENSOR_HISTORY_CAPACITY);
    this.histTail = 0;
    this.histCount = 0;
    this.lastHist = null;
    this.lastRawPinEdgeMs = 0 >>> 0;

    this.queue = [];
    this.lastDedupLevel = 0;
    this.lastDedupCode = '';
    this.lastDedupMs = 0 >>> 0;

    this.bootCount = 1;
    this.nextEventId = 1;
    this.errorCount = 0;
    this.warningCount = 0;
    this.droppedCount = 0;
    this.persistedAgeSec = 0;
    this.lastClockCheckpointSec = 0;
    this.lastResetEpoch = 0;
    this.epochSynced = false;
    this.bootEpochBase = 0;
  }

  advanceMs(deltaMs) {
    this.nowMs = (this.nowMs + deltaMs) >>> 0;
    this.uptimeSec += Math.floor(deltaMs / 1000);
  }

  computeCurrentAgeSec() {
    const delta = this.uptimeSec >= this.lastClockCheckpointSec ? (this.uptimeSec - this.lastClockCheckpointSec) : 0;
    const uptimeAge = this.persistedAgeSec + delta;
    if (this.epochSynced && this.lastResetEpoch > 0) {
      const nowEp = this.bootEpochBase + this.uptimeSec;
      if (nowEp > this.lastResetEpoch) {
        return Math.max(uptimeAge, nowEp - this.lastResetEpoch);
      }
    }
    return uptimeAge;
  }

  recordSensorHistoryTick(hw) {
    const sample = {
      uptimeMs: this.nowMs,
      rawOpen: hw.rawOpen ? 1 : 0,
      rawClosed: hw.rawClosed ? 1 : 0,
      rawRelay: hw.rawRelay ? 1 : 0,
      debOpen: hw.debOpen ? 1 : 0,
      debClosed: hw.debClosed ? 1 : 0,
      relayActive: hw.relayActive ? 1 : 0,
      state: hw.state || 1,
      posPct: hw.posPct || 0,
      faultMask: hw.faultMask || 0,
      wifiRssi: hw.wifiRssi !== undefined ? hw.wifiRssi : -60,
      reason: 0
    };
    const isMoving = (sample.state === 2 || sample.state === 3);
    const hbMs = isMoving ? LOG_HIST_MOVING_HEARTBEAT_MS : LOG_HIST_IDLE_HEARTBEAT_MS;

    let shouldRecord = false;
    if (!this.lastHist) {
      sample.reason = 0;
      shouldRecord = true;
    } else {
      const stateOrRelay = sample.state !== this.lastHist.state || sample.faultMask !== this.lastHist.faultMask || sample.relayActive !== this.lastHist.relayActive;
      const debounceChanged = sample.debOpen !== this.lastHist.debOpen || sample.debClosed !== this.lastHist.debClosed;
      const rawPinChanged = sample.rawOpen !== this.lastHist.rawOpen || sample.rawClosed !== this.lastHist.rawClosed || sample.rawRelay !== this.lastHist.rawRelay;
      const sinceLast = (this.nowMs - this.lastHist.uptimeMs) >>> 0;
      const sinceRaw = (this.nowMs - this.lastRawPinEdgeMs) >>> 0;

      if (stateOrRelay) {
        sample.reason = 3;
        shouldRecord = true;
      } else if (debounceChanged) {
        sample.reason = 2;
        shouldRecord = true;
      } else if (rawPinChanged && sinceRaw >= LOG_HIST_RAW_PIN_MIN_MS) {
        sample.reason = 1;
        this.lastRawPinEdgeMs = this.nowMs;
        shouldRecord = true;
      } else if (sinceLast >= hbMs) {
        sample.reason = 0;
        shouldRecord = true;
      }
    }

    if (shouldRecord) {
      this.historyRing[this.histTail] = sample;
      this.histTail = (this.histTail + 1) % SENSOR_HISTORY_CAPACITY;
      if (this.histCount < SENSOR_HISTORY_CAPACITY) this.histCount++;
      this.lastHist = sample;
    }
  }

  copyPreTrigger(triggerMs) {
    const windowMs = LOG_PRETRIGGER_WINDOW_SEC * 1000;
    let matched = 0;
    for (let back = 0; back < this.histCount && matched < LOG_PRETRIGGER_MAX_SAMPLES; back++) {
      const idx = (this.histTail + SENSOR_HISTORY_CAPACITY - 1 - back) % SENSOR_HISTORY_CAPACITY;
      const ageMs = (triggerMs - this.historyRing[idx].uptimeMs) >>> 0;
      if (ageMs > windowMs) break;
      matched++;
    }
    const out = [];
    for (let i = 0; i < matched; i++) {
      const back = matched - 1 - i;
      const idx = (this.histTail + SENSOR_HISTORY_CAPACITY - 1 - back) % SENSOR_HISTORY_CAPACITY;
      out.push(this.historyRing[idx]);
    }
    return out;
  }

  logSystemEvent(level, code, message, state = 5, posPct = 50) {
    const triggerMs = this.nowMs;
    const isDup = this.lastDedupLevel === level &&
      this.lastDedupCode === code &&
      this.lastDedupMs > 0 &&
      (((triggerMs - this.lastDedupMs) >>> 0) < LOG_DEDUP_WINDOW_MS);
    if (isDup) return false;

    this.lastDedupLevel = level;
    this.lastDedupCode = code;
    this.lastDedupMs = triggerMs;

    if (this.queue.length >= LOG_QUEUE_CAPACITY) {
      this.droppedCount++;
      return false;
    }
    this.queue.push({
      level,
      code,
      message,
      state,
      posPct,
      uptimeMs: triggerMs,
      uptimeSec: this.uptimeSec,
      epochSec: this.epochSynced ? (this.bootEpochBase + this.uptimeSec) : 0,
      preSamples: this.copyPreTrigger(triggerMs)
    });
    return true;
  }

  rotateIfNeeded(activePath, prevPath, maxBytes) {
    const cur = this.files.get(activePath) || '';
    if (Buffer.byteLength(cur, 'utf8') < maxBytes) return;
    this.files.set(prevPath, cur);
    this.files.delete(activePath);
  }

  flush() {
    if (this.firmwareUpdating) return;
    if (this.computeCurrentAgeSec() >= LOG_RESET_INTERVAL_SEC) {
      this.reset(true);
    }
    while (this.queue.length > 0) {
      const rec = this.queue.shift();
      const id = this.nextEventId++;
      const evLine = JSON.stringify({
        id,
        boot: this.bootCount,
        uptime_s: rec.uptimeSec,
        epoch_s: rec.epochSec,
        level: rec.level === 2 ? 'ERROR' : 'WARN',
        code: rec.code,
        msg: rec.message,
        state: rec.state,
        pos_pct: rec.posPct,
        pre_samples: rec.preSamples.length
      }) + '\n';

      const snLine = JSON.stringify({
        event_id: id,
        boot: this.bootCount,
        uptime_s: rec.uptimeSec,
        epoch_s: rec.epochSec,
        pre_window_s: LOG_PRETRIGGER_WINDOW_SEC,
        pre_sample_count: rec.preSamples.length,
        pre_samples: rec.preSamples.map(s => [
          -((rec.uptimeMs - s.uptimeMs) >>> 0),
          s.rawOpen, s.rawClosed, s.rawRelay, s.debOpen, s.debClosed, s.state, s.posPct, s.reason, s.wifiRssi
        ])
      }) + '\n';

      this.rotateIfNeeded('/logs/events.jsonl', '/logs/events.prev.jsonl', LOG_EVENTS_MAX_BYTES);
      this.rotateIfNeeded('/logs/raw_sensors.jsonl', '/logs/raw_sensors.prev.jsonl', LOG_SENSORS_MAX_BYTES);

      this.files.set('/logs/events.jsonl', (this.files.get('/logs/events.jsonl') || '') + evLine);
      this.files.set('/logs/raw_sensors.jsonl', (this.files.get('/logs/raw_sensors.jsonl') || '') + snLine);
      this.flashWriteOps += 2;
      if (rec.level === 2) this.errorCount++;
      else this.warningCount++;
    }
  }

  reset(automatic) {
    if (this.firmwareUpdating) return false;
    if (!automatic) {
      this.queue = [];
      this.lastDedupLevel = 0;
      this.lastDedupCode = '';
      this.lastDedupMs = 0;
    }
    this.files.clear();
    this.nextEventId = 1;
    this.errorCount = 0;
    this.warningCount = 0;
    this.droppedCount = 0;
    this.persistedAgeSec = 0;
    this.lastClockCheckpointSec = this.uptimeSec;
    this.lastResetEpoch = this.epochSynced ? (this.bootEpochBase + this.uptimeSec) : 0;
    return true;
  }

  syncEpoch(epochSec) {
    if (epochSec < MIN_VALID_EPOCH || epochSec < this.uptimeSec) return false;
    this.bootEpochBase = epochSec - this.uptimeSec;
    this.epochSynced = true;
    if (this.lastResetEpoch === 0) {
      const age = this.computeCurrentAgeSec();
      this.lastResetEpoch = epochSec > age ? (epochSec - age) : epochSec;
    }
    if (this.computeCurrentAgeSec() >= LOG_RESET_INTERVAL_SEC) {
      this.reset(true);
    }
    return true;
  }

  readCombined(prevPath, activePath) {
    return (this.files.get(prevPath) || '') + (this.files.get(activePath) || '');
  }
}

console.log('ESP32 Event & Pre-Trigger Sensor Logger Test Suite\n');

// Suite 1: Config & LittleFS partition safety bounds
assertEqual(LOG_RESET_INTERVAL_SEC, 2592000, 'Suite 1.1: Monthly auto-reset interval is 30 days (2592000s)');
assertEqual(LOG_PRETRIGGER_WINDOW_SEC, 180, 'Suite 1.2: Optimized pre-trigger window is 180s (3 minutes)');
assert((2 * LOG_EVENTS_MAX_BYTES + 2 * LOG_SENSORS_MAX_BYTES) <= 106496,
  'Suite 1.3: Combined active + prev rotation caps fit safely within 128 KB usable LittleFS volume');

const headerBufMatch = loggerCppSrc.match(/char\s+headerBuf\[(\d+)\]/);
const eventLineMatch = loggerCppSrc.match(/char\s+eventLine\[(\d+)\]/);
assert(headerBufMatch && Number(headerBufMatch[1]) >= 800,
  'Suite 1.4: appendSensorRecord() headerBuf >= 800 bytes to prevent silent sensor-log overflow');
assert(eventLineMatch && Number(eventLineMatch[1]) >= 576,
  'Suite 1.5: flushRecordsLocked() eventLine >= 576 bytes to prevent JSONL truncation');
assert(loggerCppSrc.includes('\\"rssi\\"'),
  'Suite 1.6: pre_schema includes per-sample Wi-Fi RSSI for pre-disconnect signal-drop diagnostics');

// Suite 2: Zero continuous flash writes & hybrid RAM capture
(() => {
  const h = new LoggerHarness();
  const idleHw = { rawOpen: 1, rawClosed: 0, rawRelay: 1, debOpen: 0, debClosed: 1, relayActive: 0, state: 1, posPct: 0, faultMask: 0 };
  for (let t = 0; t <= 60000; t += 100) {
    h.nowMs = t >>> 0;
    h.uptimeSec = Math.floor(t / 1000);
    h.recordSensorHistoryTick(idleHw);
  }
  h.flush();
  assertEqual(h.flashWriteOps, 0, 'Suite 2.1: 60s idle sampling performs 0 flash writes');
  assertEqual(h.histCount, 13, 'Suite 2.2: 60s idle at 5s heartbeat buffers exactly 13 RAM samples');

  // Rapid 10ms raw-pin chatter is throttled to 100ms
  const beforeCount = h.histCount;
  for (let i = 1; i <= 20; i++) {
    h.nowMs = (60000 + i * 10) >>> 0;
    h.recordSensorHistoryTick({ ...idleHw, rawClosed: i % 2 });
  }
  assert((h.histCount - beforeCount) <= 3, 'Suite 2.3: 200ms of 10ms raw-pin chatter throttled to <= 3 samples');
})();

// Suite 3: Separate event/sensor stores, 180s window cutoff, 80-sample cap, and 32-bit millis() rollover
(() => {
  const h = new LoggerHarness();
  const base = { rawOpen: 1, rawClosed: 1, rawRelay: 1, debOpen: 0, debClosed: 0, relayActive: 0, state: 2, posPct: 20, faultMask: 0 };
  // Push 220s of 1s moving samples (older than 180s must be trimmed; >80 capped to newest 80)
  for (let s = 0; s < 220; s++) {
    h.nowMs = (s * 1000) >>> 0;
    h.uptimeSec = s;
    h.recordSensorHistoryTick({ ...base, posPct: Math.min(100, s % 100) });
  }
  h.nowMs = (220 * 1000) >>> 0;
  h.uptimeSec = 220;
  h.logSystemEvent(2, 'MOVEMENT_TIMEOUT', 'Door exceeded 27s timeout', 5, 62);
  h.flush();

  const evLines = h.readCombined('/logs/events.prev.jsonl', '/logs/events.jsonl').trim().split('\n').map(JSON.parse);
  const snLines = h.readCombined('/logs/raw_sensors.prev.jsonl', '/logs/raw_sensors.jsonl').trim().split('\n').map(JSON.parse);

  assertEqual(evLines.length, 1, 'Suite 3.1: Exactly 1 error record written to events.jsonl');
  assertEqual(snLines.length, 1, 'Suite 3.2: Exactly 1 correlated sensor record written to raw_sensors.jsonl');
  assertEqual(evLines[0].id, snLines[0].event_id, 'Suite 3.3: Separate files correlated by id === event_id');
  assertEqual(snLines[0].pre_samples.length, LOG_PRETRIGGER_MAX_SAMPLES, 'Suite 3.4: Pre-trigger dump capped at LOG_PRETRIGGER_MAX_SAMPLES (80)');
  const dts = snLines[0].pre_samples.map(s => s[0]);
  const strictlyOrdered = dts.every((v, i) => i === 0 || v > dts[i - 1]);
  assert(strictlyOrdered, 'Suite 3.5: Pre-trigger samples are strictly chronological (oldest -> newest)');
  assert(dts[0] >= -(LOG_PRETRIGGER_WINDOW_SEC * 1000) && dts[dts.length - 1] <= 0,
    'Suite 3.6: All pre-trigger timestamps fall within [-180000ms, 0ms]');

  // 32-bit millis() rollover wraparound test
  const r = new LoggerHarness();
  r.nowMs = (0xFFFFFFFF - 4000) >>> 0;
  r.recordSensorHistoryTick({ ...base, state: 1 });
  r.nowMs = 6000 >>> 0; // +10001ms across wrap
  r.recordSensorHistoryTick({ ...base, state: 2 });
  r.nowMs = 7000 >>> 0;
  r.logSystemEvent(2, 'SENSOR_FAULT', 'Wrap test');
  r.flush();
  const wrapSn = JSON.parse(r.files.get('/logs/raw_sensors.jsonl').trim());
  assertEqual(wrapSn.pre_samples.length, 2, 'Suite 3.7: 32-bit millis() rollover retains pre-wrap samples');
  assertEqual(wrapSn.pre_samples[0][0], -11001, 'Suite 3.8: Exact negative dt_ms computed across 0xFFFFFFFF wrap');
})();

// Suite 4: Deduplication, OTA lockout, and file rotation
(() => {
  const h = new LoggerHarness();
  h.nowMs = 10000;
  assertEqual(h.logSystemEvent(1, 'CMD_RATE_LIMIT', '1st'), true, 'Suite 4.1: Initial warning accepted');
  h.nowMs = 10500;
  assertEqual(h.logSystemEvent(1, 'CMD_RATE_LIMIT', '2nd'), false, 'Suite 4.2: Duplicate within 2s suppressed');
  h.nowMs = 12500;
  assertEqual(h.logSystemEvent(1, 'CMD_RATE_LIMIT', '3rd'), true, 'Suite 4.3: Same code after >2s accepted');

  h.firmwareUpdating = true;
  h.flush();
  assertEqual(h.flashWriteOps, 0, 'Suite 4.4: Zero flash writes while OTA update is active');
  h.firmwareUpdating = false;
  h.flush();
  assertEqual(h.warningCount, 2, 'Suite 4.5: Queued events flush cleanly after OTA finishes');

  // Force rotation
  h.files.set('/logs/events.jsonl', 'x'.repeat(LOG_EVENTS_MAX_BYTES + 10));
  h.nowMs = 20000;
  h.logSystemEvent(2, 'SENSOR_FAULT', 'Post-rotation');
  h.flush();
  assert(h.files.has('/logs/events.prev.jsonl'), 'Suite 4.6: Oversized active events.jsonl rotates to .prev.jsonl');
  assert(h.readCombined('/logs/events.prev.jsonl', '/logs/events.jsonl').includes('Post-rotation'),
    'Suite 4.7: Streaming combines .prev and active files seamlessly');
})();

// Suite 5: Manual reset & 30-day offline/epoch monthly auto-reset
(() => {
  const h = new LoggerHarness();
  h.nowMs = 10000;
  h.uptimeSec = 10;
  h.recordSensorHistoryTick({ rawOpen: 1, rawClosed: 0, rawRelay: 1, debOpen: 0, debClosed: 1, relayActive: 0, state: 1, posPct: 0, faultMask: 0 });
  h.logSystemEvent(2, 'FAILED_TO_MOVE', 'Stuck');
  h.flush();
  assertEqual(h.errorCount, 1, 'Suite 5.1: Event recorded before manual reset');

  assertEqual(h.reset(false), true, 'Suite 5.2: Manual reset succeeds');
  assertEqual(h.errorCount, 0, 'Suite 5.3: Error counter cleared on manual reset');
  assertEqual(h.files.size, 0, 'Suite 5.4: Both event and raw sensor files erased on manual reset');
  assertEqual(h.histCount, 1, 'Suite 5.5: Live RAM pre-trigger history preserved across manual reset');

  // Invalid epoch rejected; valid epoch accepted; >30 days triggers monthly auto-reset
  assertEqual(h.syncEpoch(1000), false, 'Suite 5.6: Bogus epoch < 1700000000 rejected');
  assertEqual(h.syncEpoch(1796716800), true, 'Suite 5.7: Valid 2026 epoch synced');
  h.logSystemEvent(1, 'MANUAL_OVERRIDE', 'Before month end');
  h.flush();
  assertEqual(h.warningCount, 1, 'Suite 5.8: Warning stored prior to monthly rollover');

  // Advance 30 days offline (uptime accumulation)
  h.uptimeSec += LOG_RESET_INTERVAL_SEC;
  h.flush();
  assertEqual(h.warningCount, 0, 'Suite 5.9: Monthly auto-reset clears logs after 30 days');
  assertEqual(h.files.size, 0, 'Suite 5.10: Files cleared by monthly auto-reset');
})();

// Suite 6: Logic diagnostics & Wi-Fi idle compaction invariants
(() => {
  const portalSrc = fs.readFileSync(path.join(__dirname, '..', 'src', 'web_portal.cpp'), 'utf8');
  const doorSrc = fs.readFileSync(path.join(__dirname, '..', 'src', 'door_logic.cpp'), 'utf8');

  // 6.1 Expanded pre_schema & lock_ok visibility
  for (const field of ['last_o', 'last_c', 'rly', 'prev', 'pend', 'pcnt', 'flts', 'rssi']) {
    assert(loggerCppSrc.includes(`\\"${field}\\"`), `Suite 6.1: pre_schema exposes "${field}"`);
  }
  assert(loggerCppSrc.includes('\\"lock_ok\\"'), 'Suite 6.2: raw sensor snapshot records lock_ok flag');
  assert(loggerCppSrc.includes('\\"pre_raw_count\\"'), 'Suite 6.3: raw sensor snapshot records pre_raw_count');

  // 6.2 Boot reset diagnostics, RAM trace recorder, and runtime invariants
  assert(loggerCppSrc.includes('esp_reset_reason()') && loggerCppSrc.includes('"BOOT_ABNORMAL"'),
    'Suite 6.4: initEventLogger() logs BOOT_ABNORMAL on crash/WDT/brownout reset');
  for (const inv of [
    'INV_STATE_RANGE',
    'INV_PENDING_RANGE',
    'INV_RELAY_STUCK',
    'INV_POS_RANGE',
    'INV_DUAL_SENSOR_MOVING',
    'INV_TIMEOUT_LEAK',
    'INV_ENDPOINT_DRIFT',
    'HEAP_LOW'
  ]) {
    assert(loggerCppSrc.includes(inv), `Suite 6.5: runtime invariant checker monitors ${inv}`);
  }
  assert(loggerCppSrc.includes('DEDUP_SLOT_COUNT = 4'), 'Suite 6.6: 4-slot per-code dedup table present');
  assert(loggerCppSrc.includes('TRACE_RING_CAPACITY = 48') && loggerCppSrc.includes('bool streamTraceBuffer'),
    'Suite 6.7: 48-entry RAM flight-recorder trace buffer and streamer implemented');
  assert(doorSrc.includes('recordTraceEvent('), 'Suite 6.8: door_logic.cpp records commands, relay pulses, and transitions into RAM trace');
  assert(portalSrc.includes('"/logs/trace"') && portalSrc.includes('handleDownloadTrace'),
    'Suite 6.9: web_portal.cpp exposes GET /logs/trace endpoint');

  // 6.3 Wi-Fi idle compaction math check (36 flat idle samples @ 5s -> <= 7 kept)
  function compactWifiIdleSamples(samples) {
    if (samples.length === 0) return [];
    const kept = [samples[0]];
    let last = samples[0];
    for (let i = 1; i < samples.length; i++) {
      const s = samples[i];
      const isLast = (i + 1 === samples.length);
      const rssiEdge = ((s.rssi === 0) !== (last.rssi === 0)) || Math.abs(s.rssi - last.rssi) >= 3;
      const gapMs = s.uptimeMs - last.uptimeMs;
      if (isLast || s.pinKey !== last.pinKey || rssiEdge || gapMs >= 30000) {
        kept.push(s);
        last = s;
      }
    }
    return kept;
  }
  const flatSamples = [];
  for (let i = 0; i < 36; i++) {
    flatSamples.push({ uptimeMs: i * 5000, pinKey: '1,0,1,0,1,1,0,0', rssi: -86 + (i % 2) });
  }
  const compacted = compactWifiIdleSamples(flatSamples);
  assert(compacted.length <= 7 && compacted[0] === flatSamples[0] && compacted[compacted.length - 1] === flatSamples[35],
    'Suite 6.10: Wi-Fi idle compaction reduces 36 flat samples to <= 7 while preserving endpoints',
    `kept=${compacted.length}`);

  // 6.4 Alternating 4-slot dedup catches A, B, A, B bursts
  const slots = [];
  function dedupCheck(level, code, nowMs) {
    let idx = slots.findIndex(s => s.level === level && s.code === code);
    if (idx >= 0 && nowMs - slots[idx].lastMs < LOG_DEDUP_WINDOW_MS) {
      slots[idx].suppressed++;
      return false;
    }
    if (idx < 0) {
      if (slots.length < 4) {
        slots.push({ level, code, lastMs: nowMs, suppressed: 0 });
      } else {
        slots[0] = { level, code, lastMs: nowMs, suppressed: 0 };
      }
    } else {
      slots[idx].lastMs = nowMs;
      slots[idx].suppressed = 0;
    }
    return true;
  }
  assertEqual(dedupCheck(1, 'CODE_A', 1000), true, 'Suite 6.11a: First CODE_A accepted');
  assertEqual(dedupCheck(1, 'CODE_B', 1100), true, 'Suite 6.11b: First CODE_B accepted');
  assertEqual(dedupCheck(1, 'CODE_A', 1200), false, 'Suite 6.11c: Alternating CODE_A suppressed within 2s');
  assertEqual(dedupCheck(1, 'CODE_B', 1300), false, 'Suite 6.11d: Alternating CODE_B suppressed within 2s');
  assertEqual(dedupCheck(1, 'CODE_A', 3500), true, 'Suite 6.11e: CODE_A accepted again after 2s window');

  // 6.5 Verify compaction skips pure WIFI_* warnings ONLY when door is flat
  assert(loggerCppSrc.includes('isWifiEventCode(rec.code) && rec.level == LOG_WARN && !preHistoryHasDoorActivity(rec)'),
    'Suite 6.12: Compaction only applies to flat idle WIFI_* warnings; door/error records stay uncompressed');

  // 6.6 Diagnostic report & reed-switch bounce tracking
  assert(loggerCppSrc.includes('openPinBounceCount') && loggerCppSrc.includes('closedPinBounceCount'),
    'Suite 6.13: recordSensorHistoryTick() tracks open/closed raw-pin bounce counts');
  assert(loggerCppSrc.includes('bool streamDiagnosticReport(') && loggerCppSrc.includes('AUTO-DETECTED FINDINGS'),
    'Suite 6.14: streamDiagnosticReport() generates human-readable hardware/logic triage report');
  assert(loggerCppSrc.includes('isHardwareOrLogicCode(') && loggerCppSrc.includes('EVENT BREAKDOWN BY CODE') && loggerCppSrc.includes('LIVE RAM TRACE'),
    'Suite 6.15: report classifies hardware/logic errors, breaks down event codes, and includes live RAM trace');
  assert(portalSrc.includes('"/logs/report"') && portalSrc.includes('handleDownloadReport'),
    'Suite 6.16: web_portal.cpp exposes GET /logs/report endpoint');
  assert(portalSrc.includes('\\"open_pin_bounces\\"') && portalSrc.includes('\\"closed_pin_bounces\\"'),
    'Suite 6.17: GET /logs/status exposes open/closed switch bounce counters');
})();

// Suite 7: Watchdog, RTC crash breadcrumb, and runtime invariants
(() => {
  const portalSrc = fs.readFileSync(path.join(__dirname, '..', 'src', 'web_portal.cpp'), 'utf8');
  const doorSrc = fs.readFileSync(path.join(__dirname, '..', 'src', 'door_logic.cpp'), 'utf8');

  assert(loggerCppSrc.includes('RTC_NOINIT_ATTR static CrashBreadcrumb rtcBreadcrumb;') &&
         loggerCppSrc.includes('computeBreadcrumbChecksum('),
    'Suite 7.1: RTC_NOINIT_ATTR post-mortem crash breadcrumb with FNV-1a checksum implemented');
  assert(loggerCppSrc.includes('CORE0_STALL') && loggerCppSrc.includes('CORE1_STALL') &&
         loggerCppSrc.includes('LOOP_STALL') && loggerCppSrc.includes('STACK_LOW'),
    'Suite 7.2: Cross-core hang, soft stall, and stack low detectors implemented');
  assert(loggerCppSrc.includes('wasUpdatingForWatchdog'),
    'Suite 7.3: Stall detectors suppress false alarms during/immediately after OTA pause');
  assert(loggerCppSrc.includes('newDrops = 0;') && loggerCppSrc.includes('uint32_t remainingDrops = 0;'),
    'Suite 7.4: flushRecordsLocked() accounts for dropped records without double-counting');
  assert(loggerCppSrc.includes('invariantActiveMask = static_cast<uint16_t>((invariantActiveMask & nextMask) | triggerBit);'),
    'Suite 7.5: checkLogicInvariants() does not mask simultaneous unfired invariants');
  for (const inv of ['INV_SWITCH_UNRESOLVED', 'INV_FLIGHT_START_ZERO', 'INV_CAL_BOUNDS']) {
    assert(loggerCppSrc.includes(inv), `Suite 7.6: runtime invariant checker monitors ${inv}`);
  }
  assert(doorSrc.includes('setLoggerSafetyStackFree(') && doorSrc.includes('setLoggerStage(0,'),
    'Suite 7.7: doorSafetyTask reports stack high-water and Core 0 stage checkpoints even when serial debug is off');
  for (const field of ['core0_max_gap_ms', 'core1_max_gap_ms', 'safety_stack_min', 'core0_stage', 'core1_stage', 'prev_crash_valid']) {
    assert(portalSrc.includes(`\\"${field}\\"`), `Suite 7.8: GET /logs/status exposes ${field}`);
  }
  const mainSrc = fs.readFileSync(path.join(__dirname, '..', 'src', 'main.cpp'), 'utf8');
  assert(loggerCppSrc.includes('rtcBreadcrumb.checksum = computeBreadcrumbChecksum(rtcBreadcrumb);') &&
         loggerCppSrc.indexOf('portENTER_CRITICAL(&logDataMux);', loggerCppSrc.indexOf('void setLoggerStage(')) > -1,
    'Suite 7.9: setLoggerStage() updates rtcBreadcrumb checksum atomically under logDataMux');
  assert(mainSrc.includes('esp_task_wdt_reconfigure') && mainSrc.includes('esp_task_wdt_reset()') &&
         doorSrc.includes('esp_task_wdt_add(NULL)') && doorSrc.includes('esp_task_wdt_reset()'),
    'Suite 7.10: Hardware Task Watchdog (esp_task_wdt) monitors and resets both Core 0 and Core 1');
  assert(mainSrc.indexOf('initEventLogger();') < mainSrc.indexOf('initDoorHardware();'),
    'Suite 7.11: initEventLogger() runs before initDoorHardware() so boot events record cleanly');
  assert(!doorSrc.includes('pendingPulsesCount--;'),
    'Suite 7.12: volatile pendingPulsesCount avoids deprecated decrement');
  assert(portalSrc.includes('bool isAuthorizedRequest(') && portalSrc.includes('constantTimeEquals('),
    'Suite 7.13: Optional constant-time API_AUTH_TOKEN guard implemented on mutating endpoints');
  assert(loggerCppSrc.includes('static inline uint32_t elapsedSinceMs(uint32_t nowMs, uint32_t thenMs)') &&
         loggerCppSrc.includes('c1Age = elapsedSinceMs(nowMs, c1Snap);') &&
         loggerCppSrc.includes('c0Age = elapsedSinceMs(nowMs, c0Snap);') &&
         !loggerCppSrc.includes('c1Age = static_cast<uint32_t>(nowMs - c1Snap);') &&
         !loggerCppSrc.includes('c0Age = static_cast<uint32_t>(nowMs - c0Snap);'),
    'Suite 7.14: Cross-core heartbeat age uses signed wrap-safe elapsedSinceMs() to prevent uint32 underflow false stalls');
  // Functional check of elapsedSinceMs semantics (cross-core skew & 32-bit wraparound)
  const elapsedSinceMs = (nowMs, thenMs) => {
    const diff = (nowMs - thenMs) | 0;
    return diff > 0 ? diff >>> 0 : 0;
  };
  assertEqual(elapsedSinceMs(1000, 1002), 0, 'Suite 7.14a: elapsedSinceMs clamps -2ms cross-core skew to 0');
  assertEqual(elapsedSinceMs(1005, 1000), 5, 'Suite 7.14b: elapsedSinceMs returns positive delta');
  assertEqual(elapsedSinceMs(5, 0xFFFFFFFC), 9, 'Suite 7.14c: elapsedSinceMs handles uint32 millis() rollover');
  assertEqual(elapsedSinceMs(0xFFFFFFFC, 5), 0, 'Suite 7.14d: elapsedSinceMs clamps negative delta across rollover');
})();

console.log(`\nResults: ${passed}/${passed + failed} passed (${failed} failed)\n`);

process.exit(failed > 0 ? 1 : 0);
