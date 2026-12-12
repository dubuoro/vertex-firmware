#pragma once

#include <cstdint>

// Written by tools/pio_build_id.py under .pio/generated/. Without it the handshake would have
// nothing to compare, so a missing header is a build error and not a default.
#include "vertex_build_id.h"

namespace vertex::core
{

// The identifier of this build (ADR 0013): the hash of the firmware sources, equal in the two
// images built from one checkout. Zero is never produced, so an unset value is not a match.
// A bench image (#106) has another one, so that it does not pass the handshake with a production
// image: the sources of the two are the same, and a mixed pair would ignore the bench frames.
#ifdef VERTEX_BENCH
inline constexpr uint32_t BUILD_ID = VERTEX_BUILD_ID ^ 0x80000000UL;
#else
inline constexpr uint32_t BUILD_ID = VERTEX_BUILD_ID;
#endif

static_assert(BUILD_ID != 0, "tools/build_id.py never returns 0");

} // namespace vertex::core
