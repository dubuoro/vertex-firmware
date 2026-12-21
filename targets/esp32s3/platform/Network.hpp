#pragma once

// The Wi-Fi station of the main board (#183). Joins the network of net_secrets.hpp; an image built
// without that header starts no network.
#include <cstddef>

#include "vertex/core/Status.hpp"
#include "vertex/core/Tick.hpp"

namespace vertex::platform
{

// Starts the radio and asks to join, without waiting for the answer. The radio is calibrated, and
// the calibration stored when it is missing, before this returns: call it before the console takes
// a command, so that the write happens with the machine stopped. Rejected, with no network, at the
// boot after one that was reset in here.
[[nodiscard]] core::Status startNetwork();

// Called by the state task at each pass. Asks for the network again after a failure, and writes
// into `line` what changed since the last call, for the console: the address joined, the network
// lost or a join that failed. Returns false when there is nothing to say.
bool networkNotice(core::Tick now, char* line, size_t size);

} // namespace vertex::platform
