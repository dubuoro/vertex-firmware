# ESP-IDF selects sources through CMake and ignores build_src_filter, so this names the one
# entry point that belongs to this image (conventions section 9).
idf_component_register(SRCS "esp32s3/main.cpp")

# ESP-IDF appends its own -std after the project's; the project's version has to come last.
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17>
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wconversion -Wsign-conversion
    $<$<COMPILE_LANGUAGE:CXX>:-Wnon-virtual-dtor>
    -Werror)
