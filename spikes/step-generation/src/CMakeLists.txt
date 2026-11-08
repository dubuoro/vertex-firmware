idf_component_register(SRCS "main.cpp"
    PRIV_REQUIRES esp_driver_pcnt esp_driver_gpio esp_driver_dma esp_hw_support esp_hal_lcd
                  esp_hal_dma soc hal esp_timer esp_rom)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow)
