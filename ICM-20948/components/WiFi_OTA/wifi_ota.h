#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Start the WiFi OTA push service.
 *
 * Initializes NVS, esp-netif and the default event loop, then starts a
 * background task that connects to the configured 2.4 GHz hotspot and
 * runs the HTTP OTA server and UDP discovery responder.
 *
 * Returns after the background task has been created.
 */
esp_err_t wifi_ota_start(void);

#ifdef __cplusplus
}
#endif
