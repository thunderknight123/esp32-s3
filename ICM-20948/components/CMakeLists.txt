# Single-component layout: LED and WiFi_OTA are source subdirectories of this
# ESP-IDF component, not separate components.
set(src_dirs
        ICM20948
        HC05
        LED
        WiFi_OTA
    )

set(include_dirs
        ICM20948
        HC05
        LED
        WiFi_OTA
    )

set(requires
        app_update
        driver
        esp_app_format
        esp_event
        esp_http_server
        esp_netif
        esp_system
        esp_wifi
        freertos
        lwip
        nvs_flash
    )

idf_component_register(SRC_DIRS ${src_dirs}
                    INCLUDE_DIRS ${include_dirs}
                    REQUIRES ${requires})

component_compile_options(-ffast-math -O3 -Wno-error=format -Wno-format)
