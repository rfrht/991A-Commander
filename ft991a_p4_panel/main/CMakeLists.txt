idf_component_register(
    SRCS "main.c" "p4_display.c" "p4_net.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES nvs_flash esp_driver_uart esp_driver_gpio esp_driver_ledc esp_driver_i2c esp_lcd esp_hw_support esp_eth esp_netif esp_event esp_wifi esp_http_server spiffs lwip app_core
)
