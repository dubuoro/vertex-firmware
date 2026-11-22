"""C++ language subset for the toolhead image: C++17, no exceptions, no RTTI.

C++-only flags, so they go on CXXFLAGS and not on build_flags (which would also reach the
vendor HAL's C files and warn once per file).
"""

Import("env")  # noqa: F821 - injected by SCons

env.Append(  # noqa: F821
    CXXFLAGS=[
        "-std=gnu++17",
        "-fno-exceptions",
        "-fno-rtti",
        "-fno-threadsafe-statics",
    ]
)
