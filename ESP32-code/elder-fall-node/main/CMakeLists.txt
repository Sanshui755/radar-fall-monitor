idf_component_register(
    SRCS "main.c"
         "ld6002c_tf.c" "radar_config.c" "radar_uart.c"
         "stm32_link.c" "stm32_app.c" "stm32_uart.c"
         "app_time.c" "app_json.c" "cache_store.c" "cache_port_lfs.c"
         "event_id.c" "evid_nvs.c"
         "wifi_mgr.c" "uplink.c" "mqtt_conn.c" "sntp_time.c"
    INCLUDE_DIRS "."
    # v6.1 起 GPIO/UART 从 driver 大组件拆成独立组件 esp_driver_gpio / esp_driver_uart，
    # 旧写法只写 driver 会报 driver/gpio.h: No such file or directory。
    # joltwallet__littlefs 是组件管理器拉下来的 esp_littlefs（IDF 本体只有 spiffs）。
    # espressif__mqtt 是组件管理器拉下来的 esp-mqtt（v6.1 已把它移出内核）。
    # mbedtls 提供 esp_crt_bundle.h（mqtt_conn.c 用它挂根证书 bundle 走 mqtts://）。
    REQUIRES esp_driver_gpio esp_driver_uart esp_timer joltwallet__littlefs
             esp_wifi esp_event esp_netif nvs_flash espressif__mqtt mbedtls
)
