"""C++-only flags for the motion-architecture spike.

PlatformIO's build_flags go to C as well, and the generated Unity config is C: -fno-rtti is an
error there and -Werror would fail on code that is not ours. The strict set is applied to
C++ translation units only.
"""
Import("env")  # noqa: F821

env.Append(  # noqa: F821
    CXXFLAGS=[
        "-std=c++17",
        "-O2",
        "-fno-exceptions",
        "-fno-rtti",
        "-Wall",
        "-Wextra",
        "-Wshadow",
        "-Wdouble-promotion",
        "-Wconversion",
        "-Wsign-conversion",
        "-Werror",
    ],
    CPPPATH=["src"],
)
