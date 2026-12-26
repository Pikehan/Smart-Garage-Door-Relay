#pragma once
#include <Arduino.h>
#include <IPAddress.h>

#if __has_include("secrets.h")
#ifndef WIFI_SSID_PRIMARY
#include "secrets.h"
#endif
#endif

#ifndef WIFI_SSID_PRIMARY
#define WIFI_SSID_PRIMARY ""
#endif
#ifndef WIFI_PASS_PRIMARY
#define WIFI_PASS_PRIMARY ""
#endif
#ifndef WIFI_SSID_BACKUP
#define WIFI_SSID_BACKUP ""
#endif
#ifndef WIFI_PASS_BACKUP
#define WIFI_PASS_BACKUP ""
#endif

#ifndef RELAY_PIN
#define RELAY_PIN 27
#endif
const int OPEN_SENSOR_PIN = 25;
const int CLOSED_SENSOR_PIN = 26;

// Timing parameters (ms)
const unsigned long MOVEMENT_TIMEOUT = 27000;
const unsigned long DEBOUNCE_DELAY = 50;
const unsigned long RELAY_PRESS_TIME = 200;
const unsigned long PENDING_RELAY_DELAY = 500;
const unsigned long COMMAND_LOCKOUT_MS = 500;
const unsigned long SENSOR_DISENGAGE_TIMEOUT = 2500;
const unsigned long TASK_WDT_TIMEOUT_MS = 15000;
const unsigned long RECONNECT_INTERVAL_MS = 10000;
const unsigned long WIFI_AP_FALLBACK_TIMEOUT_MS = 180000UL;  // 3 min before opening setup AP when creds exist
const unsigned long WIFI_AP_RETRY_INTERVAL_MS = 15000UL;     // Retry STA every 15s while SoftAP has 0 clients

// Calibration & Position Tracking (ms)
const unsigned long DEFAULT_OPEN_DURATION_MS = 17000;
const unsigned long DEFAULT_CLOSE_DURATION_MS = 17000;
const unsigned long MIN_TRAVEL_TIME_MS = 15000;
const unsigned long MAX_TRAVEL_TIME_MS = 25000;
const unsigned long CALIBRATION_NVS_MIN_DELTA_MS = 200;
const unsigned long CALIBRATION_MAX_DEVIATION_MS = 3500;
const unsigned long CALIBRATION_INTERVAL_MS = 86400000UL;
const unsigned long NVS_WRITE_COOLDOWN_MS = 300000UL;

// Error/Warning & Pre-Trigger Raw Sensor Logging
const unsigned long LOG_RESET_INTERVAL_SEC = 2592000UL;      // 30 days (monthly auto-reset)
const unsigned long LOG_AGE_PERSIST_INTERVAL_SEC = 3600UL;   // Persist monthly age counter hourly
const unsigned long LOG_DEDUP_WINDOW_MS = 2000UL;            // Suppress identical bursts within 2s
const unsigned long LOG_PRETRIGGER_WINDOW_SEC = 180UL;       // Pre-fault RAM history window (seconds)
const unsigned long LOG_HIST_IDLE_HEARTBEAT_MS = 5000UL;     // 5s RAM heartbeat when idle
const unsigned long LOG_HIST_MOVING_HEARTBEAT_MS = 1000UL;   // 1s RAM heartbeat while moving
const unsigned long LOG_HIST_RAW_PIN_MIN_MS = 100UL;         // Cap raw-pin chatter capture to 10 Hz
const size_t LOG_PRETRIGGER_MAX_SAMPLES = 80;                // Max pre-fault samples dumped per event
const size_t LOG_EVENTS_MAX_BYTES = 20480;                   // 20 KB active + 20 KB .prev = 40 KB max
const size_t LOG_SENSORS_MAX_BYTES = 28672;                  // 28 KB active + 28 KB .prev = 56 KB max

const unsigned long REED_SWITCH_OPEN_OFFSET_MS = 0;
const unsigned long REED_SWITCH_CLOSE_OFFSET_MS = 0;

#ifndef ENABLE_SERIAL_DEBUG
#define ENABLE_SERIAL_DEBUG 1
#endif
#ifndef ENABLE_ARDUINO_OTA
#define ENABLE_ARDUINO_OTA 1
#endif
#ifndef ENABLE_WIFI_SLEEP
#define ENABLE_WIFI_SLEEP 0
#endif
#ifndef WIFI_TX_POWER
#define WIFI_TX_POWER WIFI_POWER_20dBm
#endif
#ifndef WIFI_STA_HT20
#define WIFI_STA_HT20 1
#endif
#ifndef WIFI_STA_INACTIVE_TIME_SEC
#define WIFI_STA_INACTIVE_TIME_SEC 20
#endif
#ifndef WIFI_FAST_RECONNECT_RETRIES
#define WIFI_FAST_RECONNECT_RETRIES 2
#endif
#ifndef ENABLE_STATIC_IP
#define ENABLE_STATIC_IP 1
#endif
#ifndef DEFAULT_AP_PASS
#define DEFAULT_AP_PASS "garage1234"
#endif
#ifndef API_AUTH_TOKEN
#define API_AUTH_TOKEN ""
#endif
#ifndef FORCE_WIFI_PROVISION
#define FORCE_WIFI_PROVISION 0
#endif

// Network settings
const IPAddress LOCAL_IP(192, 168, 1, 33);
const IPAddress GATEWAY(192, 168, 1, 1);
const IPAddress SUBNET(255, 255, 255, 0);
const IPAddress PRIMARY_DNS(8, 8, 8, 8);
const IPAddress SECONDARY_DNS(8, 8, 4, 4);

const char DEVICE_HOSTNAME[] = "garage-door";

#ifndef FIRMWARE_VERSION
#define FIRMWARE_VERSION "v1.0.19"
#endif
