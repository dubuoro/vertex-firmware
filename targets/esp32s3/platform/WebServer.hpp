#pragma once

// The sockets of the web layer: the WebSocket of Mainsail on port 7125, on core 0 (resources §1).
#include "CardTask.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/web/IMachine.hpp"

namespace vertex::platform
{

// Once, with the network started. The server task is the only one that reads `machine`; it takes
// the priority of the caller, which is still below the network: raiseStateTask comes after.
[[nodiscard]] core::Status startWebServer(web::IMachine& machine, CardTask& card,
                                          const hal::ITickSource& clock);

} // namespace vertex::platform
