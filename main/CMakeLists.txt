idf_component_register(
    SRCS "main.c"
         "ble_ota_gatts.c"
         "ble_ota_proto.c"
         "custom_svc.c"
         "ads1256.c"
         "mcp23017.c"
         "board_periph.c"
         "adc_monitor.c"
    INCLUDE_DIRS "."
    # In ESP-IDF v6 the `driver` component no longer re-exports the peripheral
    # drivers, so each one has to be named. `REQUIRES driver` would only get us
    # the deprecated legacy I2C headers.
    REQUIRES bt
             app_update
             nvs_flash
             esp_app_format
             esp_partition
             esp_timer
             esp_driver_spi
             esp_driver_i2c
             esp_driver_gpio
)
