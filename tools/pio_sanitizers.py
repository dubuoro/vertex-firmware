"""Builds the host tests with AddressSanitizer and UBSan on Linux.

The Windows MinGW toolchain has neither, so the flag depends on the host the build runs on and
lives in a script, like pio_host_sockets.py. `-fno-sanitize-recover` makes an undefined-behaviour
report fail the test instead of only printing. The compile flags go to `projenv` (the test and
project sources) and the link flags to `env`.
"""

import sys

Import("env", "projenv")  # noqa: F821 - injected by PlatformIO

if sys.platform.startswith("linux"):
    FLAGS = [
        "-fsanitize=address,undefined",
        "-fno-sanitize-recover=undefined",
        "-fno-omit-frame-pointer",
    ]
    projenv.Append(CCFLAGS=FLAGS)  # noqa: F821
    env.Append(CCFLAGS=FLAGS, LINKFLAGS=FLAGS)  # noqa: F821
