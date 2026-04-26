idf_component_register(SRCS "app_main.cpp"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES usb esp_driver_gpio esp_driver_ledc esp_wifi esp_netif esp_http_server nvs_flash esp_timer esp_event)
