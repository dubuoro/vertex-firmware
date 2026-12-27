# ESP-IDF selects sources through CMake and ignores build_src_filter, so this names the one
# entry point that belongs to this image (conventions section 9).
idf_component_register(SRCS "esp32s3/main.cpp"
                            "esp32s3/platform/Bench.cpp"
                            "esp32s3/platform/AssertFailed.cpp"
                            "esp32s3/platform/CanBus.cpp"
                            "esp32s3/platform/FileServer.cpp"
                            "esp32s3/platform/FlashWrap.cpp"
                            "esp32s3/platform/HaltNotifier.cpp"
                            "esp32s3/platform/MotionTask.cpp"
                            "esp32s3/platform/Network.cpp"
                            "esp32s3/platform/Platform.cpp"
                            "esp32s3/platform/CardStore.cpp"
                            "esp32s3/platform/CardTask.cpp"
                            "esp32s3/platform/SdCard.cpp"
                            "esp32s3/platform/StepOutput.cpp"
                            "esp32s3/platform/WebServer.cpp")

# ESP-IDF adds its own -std; the project's, here, has to come last, and this is its only place in
# the ESP32-S3 image: PlatformIO drops a second copy of a flag and keeps the earlier one (#85).
# The build identifier (ADR 0013) is a header that tools/pio_build_id.py writes there.
target_include_directories(${COMPONENT_LIB} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/../.pio/generated")

target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17>
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wconversion -Wsign-conversion
    $<$<COMPILE_LANGUAGE:CXX>:-Wnon-virtual-dtor>
    -Werror)

# ADR 0014: every ESP-IDF flash write and erase takes the interlock of motion.
foreach(fn esp_flash_write esp_flash_write_encrypted esp_flash_erase_region esp_flash_erase_chip)
    target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=${fn}")
endforeach()
