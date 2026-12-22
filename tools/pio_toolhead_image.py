"""Put the toolhead image in the main board's build (ADR 0022).

`pio run -e stm32g0` marks its image with the build identifier; `pio run -e esp32s3` takes that
image, and `esp32s3-bench` the one of `stm32g0-bench`. The other environments do nothing.
"""

import sys
from pathlib import Path

Import("env")  # noqa: F821 — injected by SCons

project = Path(env["PROJECT_DIR"])  # noqa: F821
sys.path.insert(0, str(project / "tools"))
import toolhead_image  # noqa: E402
from build_id import build_id  # noqa: E402

name = env["PIOENV"]  # noqa: F821

if name.startswith("stm32g0"):
    identifier = build_id()

    def mark(target, source, env):  # noqa: ARG001 — the signature of an SCons action
        toolhead_image.write_identifier(Path(env.subst("$BUILD_DIR")), identifier)

    env.AddPostAction("$BUILD_DIR/${PROGNAME}.bin", mark)  # noqa: F821
elif name.startswith("esp32s3"):
    toolhead = Path(env.subst("$PROJECT_BUILD_DIR")) / name.replace("esp32s3", "stm32g0")  # noqa: F821
    try:
        text = toolhead_image.header(toolhead, build_id())
    except toolhead_image.Stale as error:
        sys.stderr.write(f"error: {error}\n")
        env.Exit(1)  # noqa: F821
    generated = project / ".pio" / "generated" / "vertex_toolhead_image.h"
    generated.parent.mkdir(parents=True, exist_ok=True)
    # Written only when it changed, so that nothing is rebuilt for an image that did not.
    if not generated.exists() or generated.read_text() != text:
        generated.write_text(text)
