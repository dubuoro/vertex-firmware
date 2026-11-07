"""Links the host build against the platform's socket library.

The host simulator serves the interface on a laptop, and
sockets are not in the default link set everywhere. Windows keeps them in `ws2_32`; the
Unixes have them in libc and need nothing.

This lives in a script rather than in `platformio.ini` because the flag depends on the host
the build is running on, and an `.ini` has no way to ask.
"""

import sys

Import("env")  # noqa: F821 - injected by PlatformIO

if sys.platform == "win32":
    env.Append(LIBS=["ws2_32"])  # noqa: F821
