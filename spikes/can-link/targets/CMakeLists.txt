# ESP-IDF selects sources through CMake and ignores build_src_filter; the toolhead sources
# (targets/stm32g0) are not part of this image. The experiment is chosen by the environment
# (platformio.ini, board_build.cmake_extra_args -DCAN_LINK_MODE=<n>), and each mode file is
# empty unless its mode is selected.
idf_component_register(
    SRCS esp32s3/main.cpp esp32s3/can_node.cpp esp32s3/link_main.cpp esp32s3/clock_main.cpp
         esp32s3/loss_main.cpp esp32s3/l3_main.cpp esp32s3/failsafe_main.cpp esp32s3/katapult_main.cpp esp32s3/tickbench_main.cpp
    INCLUDE_DIRS esp32s3 ../shared ../../../lib/core/include
    PRIV_REQUIRES esp_driver_twai esp_driver_gpio esp_driver_gptimer esp_hw_support esp_timer
                  esp_common freertos hal soc)

if(NOT DEFINED CAN_LINK_MODE)
    message(FATAL_ERROR "CAN_LINK_MODE is not set: use one of the main_* environments")
endif()
target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_MODE=${CAN_LINK_MODE})
if(DEFINED CAN_LINK_LATE_ISR_US)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_LATE_ISR_US=${CAN_LINK_LATE_ISR_US})
endif()
if(DEFINED CAN_LINK_L3A_PULL)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_L3A_PULL=${CAN_LINK_L3A_PULL})
endif()
if(DEFINED CAN_LINK_KAT_STOP_AFTER)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_KAT_STOP_AFTER=${CAN_LINK_KAT_STOP_AFTER})
endif()
if(DEFINED CAN_LINK_KAT_STUB)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_KAT_STUB=${CAN_LINK_KAT_STUB})
endif()
if(DEFINED CAN_LINK_KAT_STOP_BEFORE_STUB)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_KAT_STOP_BEFORE_STUB=${CAN_LINK_KAT_STOP_BEFORE_STUB})
endif()
if(DEFINED CAN_LINK_KAT_PARTIAL)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_KAT_PARTIAL=${CAN_LINK_KAT_PARTIAL})
endif()
if(DEFINED CAN_LINK_KAT_COMPLETE_ANYWAY)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_KAT_COMPLETE_ANYWAY=${CAN_LINK_KAT_COMPLETE_ANYWAY})
endif()
if(DEFINED CAN_LINK_L3A_LONG)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE CAN_LINK_L3A_LONG=${CAN_LINK_L3A_LONG})
endif()

# IDF appends its own -std after the project's, so the project's C++ version has to come last.
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17>
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
    $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wconversion)
