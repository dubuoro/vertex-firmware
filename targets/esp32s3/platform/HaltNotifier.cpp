#include "HaltNotifier.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "vertex/core/HaltNotice.hpp"
#include "vertex/proto/Messages.hpp"

namespace vertex::platform
{

namespace
{

// Twenty passes of the state task, and many frame times: the frame on the wire at the assertion has
// left the controller when this one is submitted.
constexpr uint32_t PERIOD_MS = 20;

struct Targets
{
    CanBus* can;
    const core::EstopLatch* latch;
    const std::atomic<uint32_t>* passes;
};

void notifyTask(void* context)
{
    const Targets& targets = *static_cast<const Targets*>(context);
    core::HaltNotice notice;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(PERIOD_MS));
        if (notice.due(targets.latch->reason(), targets.passes->load(std::memory_order_relaxed)) &&
            targets.can->sendAfterHalt(proto::makeEstop(core::EstopReason::Assert)) ==
                core::Status::Ok) {
            vTaskSuspend(nullptr); // the controller has it, and sends it until a node acknowledges
        }
    }
}

} // namespace

core::Status startHaltNotifier(CanBus& can, const core::EstopLatch& latch,
                               const std::atomic<uint32_t>& passes)
{
    constexpr uint32_t STACK_BYTES = 3072;
    static StackType_t stack[STACK_BYTES];
    static StaticTask_t task;
    static Targets targets;
    targets = {&can, &latch, &passes};
    return xTaskCreateStaticPinnedToCore(notifyTask, "halt", STACK_BYTES, &targets,
                                         configMAX_PRIORITIES - 2, stack, &task, 1) != nullptr
               ? core::Status::Ok
               : core::Status::IoError;
}

} // namespace vertex::platform
