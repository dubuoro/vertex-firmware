# One firmware per experiment: the environment passes -DEXP=<n> (platformio.ini,
# board_build.cmake_extra_args). ESP-IDF ignores build_src_filter, so the choice is made here.
set(EXTRA_REQUIRES "")
if(EXP STREQUAL "3")
    set(EXP_SRC "exp3/main.cpp")
    set(EXTRA_REQUIRES esp_wifi esp_netif esp_event esp_http_server nvs_flash esp_driver_twai
                       lwip esp_psram esp_cpu)
elseif(EXP STREQUAL "2")
    set(EXP_SRC "exp2/main.cpp")
else()
    set(EXP_SRC "main.cpp")
endif()
idf_component_register(SRCS ${EXP_SRC}
    PRIV_REQUIRES esp_driver_pcnt esp_driver_gpio esp_driver_dma esp_hw_support esp_hal_lcd
                  esp_hal_dma soc hal esp_timer esp_rom ${EXTRA_REQUIRES})
target_compile_options(${COMPONENT_LIB} PRIVATE -Wall -Wextra -Wshadow)
# Experiment 3 plan: 1 short, 2 accuracy under load, 3 soak at R, 4 soak at the stress rate.
if(DEFINED PLAN)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE PLAN=${PLAN})
endif()
if(DEFINED SOAK_S)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE SOAK_S=${SOAK_S})
endif()
if(DEFINED EXP3_CAN)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE EXP3_CAN=${EXP3_CAN})
endif()
if(DEFINED FILL_TASK)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE FILL_TASK=${FILL_TASK})
endif()
