/*
 * WiFi OTA (push) component for ESP32-S3.
 *
 * - Connects to a 2.4 GHz hotspot as a WiFi station.
 * - Accepts firmware uploads on POST /ota (X-OTA-Token required).
 * - Answers UDP discovery requests so the PC tool can find this device.
 * - After an upload is verified, switches boot partition and reboots.
 * - Confirms the running image after WiFi is up when rollback is enabled.
 */
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sdkconfig.h"

#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "lwip/inet.h"
#include "lwip/sockets.h"

#include "wifi_ota.h"

#define TAG "wifi_ota"

#define WIFI_CONNECTED_BIT BIT0
#define OTA_RX_BUF_SIZE 4096
#define OTA_TOKEN_BUF_SIZE 129
#define DISCOVERY_REQUEST "ESP32_OTA_DISCOVER"
#define DISCOVERY_REPLY_PREFIX "ESP32_OTA"

static EventGroupHandle_t s_wifi_event_group;
static esp_netif_t *s_sta_netif;
static char s_ip_str[16] = "0.0.0.0";
static httpd_handle_t s_httpd;
static bool s_started = false;

static void confirm_running_app_if_pending(void)
{
#if CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;

    if (running != NULL &&
        esp_ota_get_state_partition(running, &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        ESP_LOGI(TAG, "Running app marked valid: %s", esp_err_to_name(err));
    }
#endif
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *event = (wifi_event_sta_disconnected_t *)event_data;
        ESP_LOGW(TAG, "WiFi disconnected (reason %d), reconnecting...",
                 event != NULL ? event->reason : -1);
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        snprintf(s_ip_str, sizeof(s_ip_str), IPSTR, IP2STR(&event->ip_info.ip));
        ESP_LOGI(TAG, "WiFi connected. Device IP: %s", s_ip_str);
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

bool wifi_ota_is_connected(void)
{
    if (s_wifi_event_group == NULL) {
        return false;
    }
    return (xEventGroupGetBits(s_wifi_event_group) & WIFI_CONNECTED_BIT) != 0;
}

static esp_err_t respond_text(httpd_req_t *req, const char *status, const char *text)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_sendstr(req, text);
}

static bool ota_token_ok(httpd_req_t *req)
{
    char token[OTA_TOKEN_BUF_SIZE] = {0};

    if (CONFIG_OTA_TOKEN[0] == '\0') {
        ESP_LOGE(TAG, "CONFIG_OTA_TOKEN is empty; OTA uploads are disabled");
        return false;
    }

    if (httpd_req_get_hdr_value_str(req, "X-OTA-Token", token, sizeof(token)) != ESP_OK) {
        return false;
    }
    return strcmp(token, CONFIG_OTA_TOKEN) == 0;
}

static esp_err_t ota_status_handler(httpd_req_t *req)
{
    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    char json[320];
    int len = snprintf(json, sizeof(json),
                       "{\"project\":\"%s\",\"version\":\"%s\",\"date\":\"%s\","
                       "\"time\":\"%s\",\"partition\":\"%s\",\"ip\":\"%s\","
                       "\"http_port\":%d}",
                       app->project_name, app->version, app->date, app->time,
                       running != NULL ? running->label : "unknown",
                       s_ip_str, CONFIG_OTA_HTTP_PORT);

    if (len < 0 || len >= (int)sizeof(json)) {
        return respond_text(req, "500 Internal Server Error", "status buffer overflow\n");
    }
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_sendstr(req, json);
}

static esp_err_t ota_upload_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "OTA upload request (%u bytes)", (unsigned)req->content_len);

    if (!ota_token_ok(req)) {
        ESP_LOGW(TAG, "OTA upload rejected: invalid or missing token");
        return respond_text(req, "401 Unauthorized", "invalid OTA token\n");
    }

    if (req->content_len == 0) {
        return respond_text(req, "400 Bad Request", "empty firmware\n");
    }

    const esp_partition_t *update = esp_ota_get_next_update_partition(NULL);
    if (update == NULL) {
        ESP_LOGE(TAG, "No OTA update partition found");
        return respond_text(req, "500 Internal Server Error", "no OTA partition\n");
    }

    if (req->content_len > update->size) {
        ESP_LOGE(TAG, "Firmware too large: %u > partition '%s' size %u",
                 (unsigned)req->content_len, update->label, (unsigned)update->size);
        return respond_text(req, "413 Payload Too Large", "firmware does not fit OTA partition\n");
    }

    /* esp_ota_begin() refuses to start if this image is still pending verification. */
    confirm_running_app_if_pending();

    esp_ota_handle_t handle = 0;
    esp_err_t err = esp_ota_begin(update, req->content_len, &handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
        return respond_text(req, "500 Internal Server Error", "esp_ota_begin failed\n");
    }

    char *buf = (char *)malloc(OTA_RX_BUF_SIZE);
    if (buf == NULL) {
        esp_ota_abort(handle);
        ESP_LOGE(TAG, "Out of memory for OTA receive buffer");
        return respond_text(req, "500 Internal Server Error", "out of memory\n");
    }

    size_t remaining = req->content_len;
    err = ESP_OK;
    while (remaining > 0) {
        size_t to_read = remaining < OTA_RX_BUF_SIZE ? remaining : OTA_RX_BUF_SIZE;
        int received = httpd_req_recv(req, buf, to_read);
        if (received == HTTPD_SOCK_ERR_TIMEOUT) {
            continue;
        }
        if (received <= 0) {
            ESP_LOGE(TAG, "Firmware upload interrupted (%d)", received);
            err = ESP_FAIL;
            break;
        }
        err = esp_ota_write(handle, buf, received);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(err));
            break;
        }
        remaining -= (size_t)received;
    }
    free(buf);

    if (err != ESP_OK) {
        esp_ota_abort(handle);
        return respond_text(req, "500 Internal Server Error", "firmware transfer or write failed\n");
    }

    err = esp_ota_end(handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_end failed: %s", esp_err_to_name(err));
        return respond_text(req, "400 Bad Request", "invalid firmware image\n");
    }

    err = esp_ota_set_boot_partition(update);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
        return respond_text(req, "500 Internal Server Error", "could not set boot partition\n");
    }

    ESP_LOGI(TAG, "OTA image verified and written to partition '%s'. Rebooting...", update->label);
    httpd_resp_set_type(req, "text/plain");
    httpd_resp_sendstr(req, "OTA OK, rebooting...\n");
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
    return ESP_OK;
}

static esp_err_t start_ota_http_server(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = CONFIG_OTA_HTTP_PORT;
    config.stack_size = 12288;
    config.max_uri_handlers = 4;
    config.lru_purge_enable = true;

    esp_err_t err = httpd_start(&s_httpd, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
        return err;
    }

    httpd_uri_t ota_uri = {
        .uri = "/ota",
        .method = HTTP_POST,
        .handler = ota_upload_handler,
        .user_ctx = NULL,
    };
    httpd_uri_t status_uri = {
        .uri = "/status",
        .method = HTTP_GET,
        .handler = ota_status_handler,
        .user_ctx = NULL,
    };

    err = httpd_register_uri_handler(s_httpd, &ota_uri);
    if (err == ESP_OK) {
        err = httpd_register_uri_handler(s_httpd, &status_uri);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Unable to register OTA HTTP handlers: %s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "OTA HTTP server listening on port %d", CONFIG_OTA_HTTP_PORT);
    return ESP_OK;
}

static void udp_discovery_task(void *arg)
{
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock < 0) {
        ESP_LOGE(TAG, "Unable to create UDP discovery socket");
        vTaskDelete(NULL);
        return;
    }

    int reuse = 1;
    setsockopt(sock, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    struct sockaddr_in bind_addr;
    memset(&bind_addr, 0, sizeof(bind_addr));
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(CONFIG_OTA_DISCOVERY_PORT);
    bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);

    if (bind(sock, (struct sockaddr *)&bind_addr, sizeof(bind_addr)) < 0) {
        ESP_LOGE(TAG, "Unable to bind UDP discovery port %d", CONFIG_OTA_DISCOVERY_PORT);
        close(sock);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "UDP discovery listening on port %d", CONFIG_OTA_DISCOVERY_PORT);

    while (true) {
        char msg[64];
        struct sockaddr_in from;
        socklen_t from_len = sizeof(from);
        int len = recvfrom(sock, msg, sizeof(msg) - 1, 0,
                           (struct sockaddr *)&from, &from_len);
        if (len <= 0) {
            continue;
        }
        msg[len] = '\0';

        if (strncmp(msg, DISCOVERY_REQUEST, strlen(DISCOVERY_REQUEST)) == 0) {
            char reply[128];
            const esp_app_desc_t *app = esp_app_get_description();
            snprintf(reply, sizeof(reply), "%s %d %s",
                     DISCOVERY_REPLY_PREFIX, CONFIG_OTA_HTTP_PORT, app->version);
            sendto(sock, reply, strlen(reply), 0,
                   (struct sockaddr *)&from, from_len);
        }
    }
}

static void wifi_init_sta(void)
{
    s_sta_netif = esp_netif_create_default_wifi_sta();
    ESP_ERROR_CHECK(esp_netif_set_hostname(s_sta_netif, CONFIG_OTA_HOSTNAME));

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    esp_event_handler_instance_t wifi_event_instance;
    esp_event_handler_instance_t ip_event_instance;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &wifi_event_instance));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &ip_event_instance));

    wifi_config_t wifi_config = {0};
    size_t ssid_len = strlen(CONFIG_OTA_WIFI_SSID);
    if (ssid_len > sizeof(wifi_config.sta.ssid)) {
        ssid_len = sizeof(wifi_config.sta.ssid);
    }
    memcpy(wifi_config.sta.ssid, CONFIG_OTA_WIFI_SSID, ssid_len);

    size_t password_len = strlen(CONFIG_OTA_WIFI_PASSWORD);
    if (password_len > sizeof(wifi_config.sta.password)) {
        password_len = sizeof(wifi_config.sta.password);
    }
    memcpy(wifi_config.sta.password, CONFIG_OTA_WIFI_PASSWORD, password_len);

    wifi_config.sta.threshold.authmode =
        (CONFIG_OTA_WIFI_PASSWORD[0] == '\0') ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    wifi_config.sta.pmf_cfg.capable = true;
    wifi_config.sta.pmf_cfg.required = false;
    wifi_config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_LOGI(TAG, "Connecting to WiFi SSID: %s", CONFIG_OTA_WIFI_SSID);
}

static void wifi_ota_task(void *arg)
{
    (void)arg;
    wifi_init_sta();

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT,
                                           pdFALSE, pdFALSE, portMAX_DELAY);
    if (bits & WIFI_CONNECTED_BIT) {
        bool services_ok = (start_ota_http_server() == ESP_OK);
        if (xTaskCreate(udp_discovery_task, "ota_udp", 4096, NULL, 5, NULL) != pdPASS) {
            ESP_LOGE(TAG, "Unable to create UDP discovery task");
            services_ok = false;
        }

        if (services_ok) {
            confirm_running_app_if_pending();
            ESP_LOGI(TAG, "OTA endpoint ready: http://%s:%d/ota",
                     s_ip_str, CONFIG_OTA_HTTP_PORT);
        } else {
            ESP_LOGE(TAG, "WiFi connected but OTA services failed; not confirming this image");
        }
    }

    vTaskDelete(NULL);
}

esp_err_t wifi_ota_start(void)
{
    if (s_started) {
        return ESP_OK;
    }

    if (CONFIG_OTA_WIFI_SSID[0] == '\0') {
        ESP_LOGE(TAG, "CONFIG_OTA_WIFI_SSID is empty. Run menuconfig and set the hotspot name.");
        return ESP_ERR_INVALID_ARG;
    }
    if (CONFIG_OTA_TOKEN[0] == '\0') {
        ESP_LOGE(TAG, "CONFIG_OTA_TOKEN is empty. Set an OTA token in menuconfig.");
        return ESP_ERR_INVALID_ARG;
    }
    if (strcmp(CONFIG_OTA_TOKEN, "change-me-ota-token") == 0) {
        ESP_LOGW(TAG, "The default OTA token is in use. Change it in menuconfig.");
    }

    const esp_app_desc_t *app = esp_app_get_description();
    const esp_partition_t *running = esp_ota_get_running_partition();
    ESP_LOGI(TAG, "WiFi OTA firmware: %s %s (%s %s), partition %s",
             app->project_name, app->version, app->date, app->time,
             running != NULL ? running->label : "unknown");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ret = nvs_flash_erase();
        if (ret == ESP_OK) {
            ret = nvs_flash_init();
        }
    }
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "NVS init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "Default event loop init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    s_wifi_event_group = xEventGroupCreate();
    if (s_wifi_event_group == NULL) {
        ESP_LOGE(TAG, "Unable to create WiFi event group");
        return ESP_ERR_NO_MEM;
    }

    if (xTaskCreate(wifi_ota_task, "wifi_ota", 6144, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Unable to create WiFi OTA task");
        return ESP_ERR_NO_MEM;
    }

    s_started = true;
    return ESP_OK;
}
