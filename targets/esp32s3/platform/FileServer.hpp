#pragma once

// The files of the interface from the `www` partition, on port 80, on core 0 (ADR 0011).
#include "vertex/core/Status.hpp"

namespace vertex::platform
{

// Once, with the network started. A partition with no image answers 404 to everything.
[[nodiscard]] core::Status startFileServer();

} // namespace vertex::platform
