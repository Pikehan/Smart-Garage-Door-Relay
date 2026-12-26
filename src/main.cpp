#include <Arduino.h>
#include <WiFi.h>
#include <esp_task_wdt.h>
#include "config.h"
#include "door_logic.h"
#include "web_portal.h"
#include "event_logger.h"

void setup() {
  Serial.begin(115200);
  Serial.println("\n=== ESP32 GARAGE DOOR CONTROLLER BOOT ===");
  esp_task_wdt_config_t wdtCfg = {
    .timeout_ms = TASK_WDT_TIMEOUT_MS,
    .idle_core_mask = (1 << configNUM_CORES) - 1,
    .trigger_panic = true
  };
  if (esp_task_wdt_reconfigure(&wdtCfg) != ESP_OK) {
    esp_task_wdt_init(&wdtCfg);
  }
  initEventLogger();
  initDoorHardware();
  startDoorSafetyTask();
  initWiFi();
  WiFi.setSleep(ENABLE_WIFI_SLEEP ? true : false);
  initWebPortal();
  esp_task_wdt_add(NULL);
}

void loop() {
  setLoggerStage(1, STAGE_WIFI_RECONN);
  handleWiFiReconnection();
  setLoggerStage(1, STAGE_IDLE);
  validateAppRollback();
  handleOTA();
  handleWebClients();
  handleEventLogger();
  esp_task_wdt_reset();
  vTaskDelay(pdMS_TO_TICKS(5));
}