#include "HaltNotifier.hpp"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// IDF's timer header trips -Wconversion in its inline functions; off for it only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#include "driver/gptimer.h"
#pragma GCC diagnostic pop

#include "vertex/core/HaltNotice.hpp"
#include "vertex/core/assertion.hpp"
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

bool onPeriod(gptimer_handle_t, const gptimer_alarm_event_data_t*, void* task)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(static_cast<TaskHandle_t>(task), &woken);
    return woken == pdTRUE;
}

// A hardware timer and not vTaskDelay(): core 0 alone advances the tick count, so an assertion in
// one of its interrupts stops every timed wait of core 1. Made here, so its interrupt is on core 1.
gptimer_handle_t startPeriodTimer()
{
    gptimer_handle_t timer = nullptr;
    gptimer_config_t config{};
    config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    config.direction = GPTIMER_COUNT_UP;
    config.resolution_hz = 1000000;
    gptimer_event_callbacks_t callbacks{};
    callbacks.on_alarm = onPeriod;
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = PERIOD_MS * 1000U;
    alarm.flags.auto_reload_on_alarm = true;
    VERTEX_ALWAYS_ASSERT(gptimer_new_timer(&config, &timer) == ESP_OK &&
                         gptimer_register_event_callbacks(timer, &callbacks,
                                                          xTaskGetCurrentTaskHandle()) == ESP_OK &&
                         gptimer_enable(timer) == ESP_OK &&
                         gptimer_set_alarm_action(timer, &alarm) == ESP_OK &&
                         gptimer_start(timer) == ESP_OK);
    return timer;
}

void notifyTask(void* context)
{
    const Targets& targets = *static_cast<const Targets*>(context);
    core::HaltNotice notice;
    const gptimer_handle_t timer = startPeriodTimer();
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (notice.due(targets.latch->reason(), targets.passes->load(std::memory_order_relaxed)) &&
            targets.can->sendAfterHalt(proto::makeEstop(core::EstopReason::Assert)) ==
                core::Status::Ok) {
            (void)gptimer_stop(timer);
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
