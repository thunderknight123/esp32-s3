#pragma once

#include <stdbool.h>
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

/**
 * @brief Return true while the WiFi station has an IP address.
 *
 * Updated by the WIFI_EVENT/IP_EVENT handlers: true after got IP,
 * false when disconnected.
 */
bool wifi_ota_is_connected(void);

#ifdef __cplusplus
}
#endif
