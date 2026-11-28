#include "platform/Platform.hpp"
#include "vertex/core/BuildId.hpp"
#include "vertex/core/assertion.hpp"

// TODO(#74): the composition root, once the driver UART, CAN and the step output exist.
extern "C" void app_main()
{
    static vertex::platform::DriverEnable drivers;
    VERTEX_ALWAYS_ASSERT(drivers.init() == vertex::core::Status::Ok);
}
