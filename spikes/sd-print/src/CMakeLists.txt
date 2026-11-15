idf_component_register(SRCS main.cpp
    PRIV_REQUIRES fatfs sdmmc esp_driver_sdspi esp_driver_spi esp_driver_gpio esp_timer esp_system
                  vfs)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow)
target_compile_definitions(${COMPONENT_LIB} PRIVATE SD_MODE=${SD_MODE})
if(DEFINED SD_PHASES)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SD_PHASES=${SD_PHASES})
endif()
if(DEFINED SD_WRITER_GAP_MS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SD_WRITER_GAP_MS=${SD_WRITER_GAP_MS})
endif()
