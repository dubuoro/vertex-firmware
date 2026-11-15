idf_component_register(SRCS main.cpp
    PRIV_REQUIRES esp_driver_uart esp_driver_gpio esp_timer esp_system)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow)
