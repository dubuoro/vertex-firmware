"""Apply the C++ language subset (no exceptions, no RTTI) to every environment.

These are C++-only flags. Putting them in `build_flags` would apply them to C sources
too, and GCC warns once per C file that the option is not valid for C — which buries
real diagnostics under thousands of lines of noise in an ESP-IDF build.
"""

Import("env")  # noqa: F821 — injected by SCons

# With ESP-IDF the standard comes from targets/CMakeLists.txt: PlatformIO drops a second copy of a
# flag, so one added here would keep that one from coming after ESP-IDF's own (#85).
if "espidf" not in env.get("PIOFRAMEWORK", []):
    env.Append(CXXFLAGS=["-std=gnu++17"])

env.Append(
    CXXFLAGS=[
        "-fno-exceptions",
        "-fno-rtti",
        # A function-local static in a no-heap, no-exception build should not pull in
        # __cxa_guard_acquire and its lock (the motion path never blocks).
        "-fno-threadsafe-statics",
    ]
)
