idf_component_register(SRCS main.cpp
    PRIV_REQUIRES nvs_flash esp_partition app_update spi_flash esp_timer esp_rom esp_system
                  esp_driver_gptimer esp_hw_support)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow)
target_compile_definitions(${COMPONENT_LIB} PRIVATE FS_MODE=${FS_MODE})
