"""Give every environment the identifier of the build (ADR 0013).

The value comes from tools/build_id.py and is written as a macro into a header under
`.pio/generated/`, which is on the include path of every environment (targets/CMakeLists.txt does
the same for ESP-IDF). A header and not a `-D` flag: a flag would change the command line of every
source whenever the value changes, and every edit of the firmware changes it, so each edit would
recompile the whole project. With a header only the file that includes it is rebuilt.
Registered as a `pre:` script so the header exists before any source is compiled.
"""

import sys
from pathlib import Path

Import("env")  # noqa: F821 — injected by SCons

project = Path(env["PROJECT_DIR"])  # noqa: F821
sys.path.insert(0, str(project / "tools"))
from build_id import build_id  # noqa: E402

generated = project / ".pio" / "generated"
generated.mkdir(parents=True, exist_ok=True)
header = generated / "vertex_build_id.h"
text = f"#define VERTEX_BUILD_ID 0x{build_id():08X}UL\n"
# Written only when it changed, so an edit that leaves the identifier alone recompiles nothing.
if not header.exists() or header.read_text() != text:
    header.write_text(text)

env.Append(CPPPATH=[str(generated)])  # noqa: F821
