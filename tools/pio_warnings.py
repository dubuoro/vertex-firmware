"""Strict warnings, applied to project sources only.

Registered as a `post:` script because `projenv` — the environment that compiles this
repository's own code, as opposed to vendor SDKs and third-party libraries — does not
exist until then. Putting these in `build_flags` instead would apply them to ESP-IDF,
the STM32Cube HAL and Unity, burying our diagnostics in thousands of lines about
somebody else's code.

-Wdouble-promotion is load-bearing: the project forbids `double`, and the usual way one
appears is a float silently promoted by a maths function or a literal.
"""

Import("projenv")  # noqa: F821 — injected by SCons

WARNINGS = [
    "-Wall",
    "-Wextra",
    "-Wshadow",
    "-Wdouble-promotion",
    "-Wconversion",
    "-Wsign-conversion",
]

# C++-only; on a C source these produce a "not valid for C" warning of their own.
#
# -Wold-style-cast is deliberately absent:
# as a compiler flag it fires inside Unity's assertion macros, which are C and expand into
# every test. There is no clang-tidy to cover it instead, so old-style casts are a review
# item.
CXX_ONLY_WARNINGS = [
    "-Wnon-virtual-dtor",
]

projenv.Append(CCFLAGS=WARNINGS, CXXFLAGS=CXX_ONLY_WARNINGS)  # noqa: F821
