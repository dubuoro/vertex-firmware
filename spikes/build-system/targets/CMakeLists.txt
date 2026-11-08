# ESP-IDF selects sources through CMake and ignores build_src_filter. The other targets are
# not part of this image, so this names the one entry point that is.
idf_component_register(SRCS "esp32s3/main.cpp")

# IDF appends its own -std after the project's, so the project's C++ version has to come last.
target_compile_options(${COMPONENT_LIB} PRIVATE
    $<$<COMPILE_LANGUAGE:CXX>:-std=gnu++17>
    -Wall -Wextra -Wshadow -Wdouble-promotion -Wconversion -Wsign-conversion)
