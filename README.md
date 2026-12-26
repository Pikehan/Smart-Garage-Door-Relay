# ESP32 Garage Door Controller

Offline ESP32 garage door controller with two magnetic limit switches, an active-LOW relay output, NVS state persistence, a local web dashboard, Server-Sent Events, diagnostic logging, and WebOTA updates.

## Hardware & Pinout

Designed for an `esp32dev` (ESP-WROOM-32) wired to a single-button cyclic garage door opener (`Open -> Stop -> Close -> Stop`) and two reed limit switches.

| Component | GPIO | Mode | Active Level | Notes |
| :--- | :---: | :--- | :--- | :--- |
| Relay control | `27` | `OUTPUT` | LOW | 200ms pulse simulates a wall-button press |
| Open limit switch | `25` | `INPUT_PULLUP` | LOW | Closed when the door is fully open |
| Closed limit switch | `26` | `INPUT_PULLUP` | LOW | Closed when the door is fully closed |

The relay pin is driven `HIGH` before calling `pinMode(RELAY_PIN, OUTPUT)` during startup so the opener does not receive a spurious pulse on boot or reset. Limit switch inputs use internal pull-ups and are inverted in software with a 50ms debounce window.

## Behavior & Safety

- Single commands (`/toggle`) stop a moving door or start/reverse a stationary one.
- Directional commands (`/on`, `/off`) are idempotent when already in or moving toward the target state. When traveling the opposite way, the controller sends a stop pulse, waits 500ms, and sends a second pulse to reverse.
- Limit switches take priority over software state. Manual operation or an external remote updates the controller automatically when a switch engages or releases.
- Moving for more than 27 seconds without reaching a limit switch transitions the state to `Stopped` and sets a timeout/stall fault.
- If both limit switches read active at once, the controller sets `sensor_fault` and forces `Stopped`.
- On boot, physical switches take first priority. If neither switch is active (mid-track power loss), the previous direction and estimated position are restored from NVS flash.
- Complete uninterrupted strokes within 15 to 25 seconds update the learned open/close travel duration via an exponential moving average (default 17 seconds, max once per day per direction).

| State | Description | Limit Switches |
| :--- | :--- | :--- |
| `Closed` | Resting at the bottom | Closed active, Open inactive |
| `Open` | Fully open overhead | Open active, Closed inactive |
| `Opening` | Moving toward the open switch | Both inactive |
| `Closing` | Moving toward the closed switch | Both inactive |
| `Stopped` | Halted midway, timed out, or faulted | Both inactive (or both active on fault) |
| `Unknown` | Initial state prior to boot verification | Evaluated immediately at startup |

## Getting Connected

On first boot without saved Wi-Fi credentials, or after being offline for more than 3 minutes, the controller starts a temporary setup access point:

1. Join Wi-Fi network `Garage-Door-Setup` (default password `garage1234`, override with `DEFAULT_AP_PASS`).
2. Open `http://192.168.4.1/setup`.
3. Select or enter your 2.4 GHz primary network credentials (and an optional backup SSID) and submit.
4. Once connected, access the dashboard at `http://garage-door.local` or the device IP (`192.168.1.33` by default when using compile-time credentials with static IP enabled; `/setup` saves DHCP mode).

## Building, Testing & Flashing

Requirements: PlatformIO Core (`pio`) and Node.js.

1. Copy the credentials template and fill in your Wi-Fi details:
   ```bash
   cp include/secrets.example.h include/secrets.h
   ```
   Optional: define `API_AUTH_TOKEN` in `include/secrets.h` to require a token on all mutating `POST` requests.
2. Run the automated unit tests (logic, OTA, and logger suites):
   ```bash
   npm test
   ```
3. Build the dashboard asset and firmware:
   ```bash
   npm run build
   ```
4. Flash over USB (use `npm run flash:monitor` to attach the 115200 baud serial monitor):
   ```bash
   npm run flash
   ```

## Web Dashboard & REST API

The dashboard at `/` provides live status via Server-Sent Events (`/events`), open/close/toggle controls, Wi-Fi link diagnostics, calibration reset, reboot, and a viewer for stored error, warning, trace, and pre-fault sensor logs.

![Desktop Dashboard](assets/dashboard-desktop.png)

<details>
<summary>Mobile Dashboard View</summary>
<br>
<img src="assets/dashboard-mobile.png" alt="Mobile Dashboard" width="280">
</details>

| Endpoint | Method | Description |
| :--- | :---: | :--- |
| `/` (and `/index.html`) | `GET` | GZIP web dashboard (`ETag` / `304 Not Modified`). |
| `/state` | `GET` | JSON status, limit switches, faults, calibration, heap, and Wi-Fi metrics. |
| `/events` | `GET` | SSE stream emitting `state`, throttled `pos` (`1s`), and `ping` (`15s`) events. |
| `/scan` | `GET` | Async 2.4 GHz Wi-Fi scan (`202` while running, `200` JSON list). |
| `/logs/status` | `GET` | Event/warning counts, bounce/invariant/stall counters, storage usage, and reset countdown. |
| `/logs/report` | `GET` | Plain-text diagnostic summary (`garage-diagnostic-report.txt`; `?inline=1` for inline text). |
| `/logs/events` | `GET` | Downloads error and warning JSONL log (`garage-error-warning-logs.jsonl`). |
| `/logs/sensors` | `GET` | Downloads pre-fault raw sensor JSONL log (`garage-raw-sensor-logs.jsonl`). |
| `/logs/trace` | `GET` | JSON dump of the 48-entry in-RAM event trace buffer. |
| `/logs/reset` | `POST` | Clears stored logs and resets the 30-day auto-reset counter. |
| `/logs/sync` | `POST` | Sets the offline log clock from a Unix timestamp (`?epoch=<sec>`). |
| `/toggle` | `POST` | Simulates a wall button press. |
| `/on` | `POST` | Commands the door open (ignored if already open or opening). |
| `/off` | `POST` | Commands the door closed (ignored if already closed or closing). |
| `/calibrate/reset` | `POST` | Resets learned travel durations back to 17.0s. |
| `/reboot` | `POST` | Reboots the ESP32 when idle. |
| `/setup` | `GET`, `POST` | Wi-Fi provisioning form and NVS save handler. |
| `/update` | `GET`, `POST` | WebOTA upload form and binary handler (supports `x-MD5`). |

Mutating `POST` endpoints enforce same-origin checks (`Origin`/`Referer`). If `API_AUTH_TOKEN` is defined in `include/secrets.h`, callers must pass it via `X-Garage-Token`, `Authorization: Bearer <token>`, or a `token` query/form parameter. The dashboard, `/setup`, and `/update` pages prompt for and cache the token in `localStorage` on HTTP `401`.

```bash
curl -s http://garage-door.local/state
curl -X POST http://garage-door.local/on
curl -X POST http://garage-door.local/off
curl -X POST http://garage-door.local/toggle
```

Example `GET /state` response:

```json
{
  "version": "v1.0.19",
  "state": "Closed",
  "open_sensor": false,
  "close_sensor": true,
  "obstacle_warning": false,
  "sensor_fault": false,
  "sensor_timeout_error": false,
  "failed_to_move": false,
  "mid_track_stall": false,
  "last_commanded_direction": "Closing",
  "uptime_seconds": 1420,
  "position_pct": 0,
  "open_duration_ms": 17000,
  "close_duration_ms": 17000,
  "is_calibrated": false,
  "switch_unseated": false,
  "free_heap": 182400,
  "wifi_rssi": -62,
  "wifi_channel": 6,
  "wifi_bssid": "AA:BB:CC:DD:EE:FF",
  "wifi_ip_mode": "static",
  "wifi_net_slot": "primary",
  "wifi_connected_seconds": 1412,
  "wifi_disconnects": 0,
  "wifi_ap_fallbacks": 0,
  "wifi_reconnect_attempts": 1,
  "wifi_last_reason_code": 0,
  "wifi_last_reason": "NONE",
  "wifi_last_rssi": 0,
  "wifi_last_session_seconds": 0,
  "wifi_last_downtime_seconds": 0
}
```

## Home Assistant Integration

Add this to `configuration.yaml` to expose the door as a `cover` entity:

```yaml
template:
  - cover:
      - name: "Garage Door"
        device_class: garage
        state: >-
          {% if states('sensor.garage_state') == 'Open' %}
            open
          {% elif states('sensor.garage_state') == 'Closed' %}
            closed
          {% elif states('sensor.garage_state') == 'Opening' %}
            opening
          {% elif states('sensor.garage_state') == 'Closing' %}
            closing
          {% else %}
            open
          {% endif %}
        position: "{{ state_attr('sensor.garage_state', 'position_pct') | int(0) }}"
        open_cover:
          action: rest_command.garage_open
        close_cover:
          action: rest_command.garage_close
        stop_cover:
          action: rest_command.garage_toggle

rest_command:
  garage_open:
    url: "http://garage-door.local/on"
    method: POST
  garage_close:
    url: "http://garage-door.local/off"
    method: POST
  garage_toggle:
    url: "http://garage-door.local/toggle"
    method: POST

sensor:
  - platform: rest
    name: "Garage State"
    resource: "http://garage-door.local/state"
    value_template: "{{ value_json.state }}"
    scan_interval: 2
    json_attributes:
      - open_sensor
      - close_sensor
      - obstacle_warning
      - sensor_fault
      - sensor_timeout_error
      - failed_to_move
      - mid_track_stall
      - position_pct
      - switch_unseated
      - free_heap
      - wifi_rssi
```

## OTA Updates

To update through a browser, navigate to `http://garage-door.local/update`, select `.pio/build/esp32dev/firmware.bin`, and click **Upload & Flash**. The controller verifies the ESP32 `0xE9` image header (and optional `x-MD5` checksum), flashes the alternate OTA slot, and restarts.

From the command line:

```bash
curl -F "update=@.pio/build/esp32dev/firmware.bin" http://garage-door.local/update
```

If `API_AUTH_TOKEN` is set in `include/secrets.h`, add `-H "X-Garage-Token: <token>"` to the `curl` command.

OTA uploads are rejected with HTTP `409` while the door is moving, the relay is active, or a pulse sequence is pending. NVS settings, door state, and LittleFS logs persist across updates. If a newly flashed build cannot reach Wi-Fi for more than 180 seconds after boot, it automatically rolls back to the previous OTA partition.
