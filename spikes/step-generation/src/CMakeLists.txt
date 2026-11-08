# One firmware per experiment: the environment passes -DEXP=<n> (platformio.ini,
# board_build.cmake_extra_args). ESP-IDF ignores build_src_filter, so the choice is made here.
if(EXP STREQUAL "2")
    set(EXP_SRC "exp2/main.cpp")
else()
    set(EXP_SRC "main.cpp")
endif()
idf_component_register(SRCS ${EXP_SRC}
    PRIV_REQUIRES esp_driver_pcnt esp_driver_gpio esp_driver_dma esp_hw_support esp_hal_lcd
                  esp_hal_dma soc hal esp_timer esp_rom)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow)
