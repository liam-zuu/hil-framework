/* wifi_secrets.example.h - copy to wifi_secrets.h (not in git, panel/.gitignore) and fill in.
 * Used only by the UPDATE PANEL entry (OTA over WiFi, design 7, Liam 29/11); without
 * wifi_secrets.h the panel builds and works, the entry shows "No WiFi config in this build". */
#pragma once
#define PANEL_WIFI_SSID "your-ssid"
#define PANEL_WIFI_PASS "your-wifi-password"
#define PANEL_OTA_PASS  "your-ota-password"   /* asked by pio run -e panel_s3_ota (PANEL_OTA_PASS env) */
