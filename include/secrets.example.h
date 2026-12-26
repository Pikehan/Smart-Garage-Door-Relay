#pragma once

// Wi-Fi Credentials Template
// Copy this file to "secrets.h" and insert your actual network credentials.
// "secrets.h" is ignored by Git to protect your privacy and credentials.

#define WIFI_SSID_PRIMARY     "YOUR_PRIMARY_WIFI_SSID"
#define WIFI_PASS_PRIMARY     "YOUR_PRIMARY_WIFI_PASSWORD"

#define WIFI_SSID_BACKUP      "YOUR_BACKUP_HOTSPOT_SSID"
#define WIFI_PASS_BACKUP      "YOUR_BACKUP_HOTSPOT_PASSWORD"

// Optional AP Password Override
// #define DEFAULT_AP_PASS    "YOUR_CUSTOM_AP_PASSWORD"

// Optional LAN API Token for mutating POST endpoints (header: X-Garage-Token, Bearer, or ?token=)
// Leave empty/commented to disable auth for unauthenticated LAN access.
// #define API_AUTH_TOKEN     "YOUR_RANDOM_SECRET_TOKEN"
