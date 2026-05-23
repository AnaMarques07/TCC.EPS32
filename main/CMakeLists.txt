idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES 
        nvs_flash 
        esp_wifi 
        esp_http_server 
        spiffs 
        esp_adc 
        esp_ringbuf
        esp_driver_spi
        esp_driver_gpio
        driver
)