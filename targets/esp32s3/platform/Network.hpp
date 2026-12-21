#pragma once

// The Wi-Fi station of the main board (#183). Joins the network of net_secrets.hpp; an image built
// without that header starts no network.
#include <cstddef>

#include "vertex/core/Status.hpp"

namespace vertex::platform
{

// Starts the radio and asks to join, without waiting for the answer. The radio is calibrated, and
// the calibration stored when it is missing, before this returns: call it before the console takes
// a command, so that the write happens with the machine stopped. Rejected, with no network, at the
// boot after one that was reset in here.
[[nodiscard]] core::Status startNetwork();

// Writes into `line` what changed on the network since the last call, for the console: the address
// joined, or the loss of the network. Returns false when nothing changed.
bool networkNotice(char* line, size_t size);

} // namespace vertex::platform
