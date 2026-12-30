#ifdef VERTEX_BENCH

#    include "Bench.hpp"

#    include <cstdint>
#    include <cstdio>
#    include <cstring>

#    include "esp_cpu.h"
#    include "esp_flash.h"
#    include "esp_heap_caps.h"
#    include "esp_partition.h"
#    include "esp_rom_sys.h"
#    include "esp_wifi.h"
#    include "freertos/FreeRTOS.h"
#    include "freertos/task.h"

#    include "driver/gpio.h"

// IDF's timer header trips -Wconversion in its inline functions; off for it only.
#    pragma GCC diagnostic push
#    pragma GCC diagnostic ignored "-Wconversion"
#    include "driver/gptimer.h"
#    pragma GCC diagnostic pop

#    include "../platform/MotionTask.hpp"
#    include "../platform/Platform.hpp"
#    include "vertex/core/assertion.hpp"
#    include "vertex/proto/Bench.hpp"
#    include "vertex/proto/Messages.hpp"
#    include "vertex/proto/Tmc2209.hpp"

extern "C" esp_err_t __real_esp_flash_erase_region(esp_flash_t*, uint32_t, uint32_t);
extern "C" esp_err_t __real_esp_flash_write(esp_flash_t*, const void*, uint32_t, uint32_t);

namespace vertex::bench
{
namespace
{

constexpr uint32_t SECTOR_BYTES = hal::FLASH_SECTOR_BYTES;

// GPIO 2 is free (hardware.md); its rising edge is the request of an e-stop on the analyser.
constexpr gpio_num_t ESTOP_MARK = GPIO_NUM_2;

uint32_t scratchBase()
{
    const esp_partition_t* part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_COREDUMP, nullptr);
    VERTEX_ALWAYS_ASSERT(part != nullptr);
    return part->address;
}

[[noreturn]] void failAssertion()
{
    // Not a constant, so the compiler keeps the check.
    volatile bool never = false;
    VERTEX_ALWAYS_ASSERT(never);
    for (;;) {
    }
}

// The assertion in an interrupt, where no task can feed a watchdog (ADR 0015).
bool onAssertAlarm(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*)
{
    failAssertion();
}

gptimer_handle_t assert_timer = nullptr;
TaskHandle_t dry_task = nullptr;

core::Status makeAssertTimer()
{
    gptimer_config_t config{};
    config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    config.direction = GPTIMER_COUNT_UP;
    config.resolution_hz = 1000000;
    gptimer_event_callbacks_t callbacks{};
    callbacks.on_alarm = onAssertAlarm;
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = 1000; // 1 ms
    if (gptimer_new_timer(&config, &assert_timer) != ESP_OK ||
        gptimer_register_event_callbacks(assert_timer, &callbacks, nullptr) != ESP_OK ||
        gptimer_enable(assert_timer) != ESP_OK ||
        gptimer_set_alarm_action(assert_timer, &alarm) != ESP_OK) {
        return core::Status::IoError;
    }
    return core::Status::Ok;
}

// Interrupts masked on core 1, where the fill of the step buffers runs, for the time asked.
void dryTask(void*)
{
    static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
    for (;;) {
        uint32_t ms = 0;
        if (xTaskNotifyWait(0, 0, &ms, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        portENTER_CRITICAL(&lock);
        esp_rom_delay_us(ms * 1000U);
        portEXIT_CRITICAL(&lock);
    }
}

core::Status makeDryTask()
{
    constexpr uint32_t STACK_BYTES = 2048;
    static StackType_t stack[STACK_BYTES];
    static StaticTask_t task;
    dry_task = xTaskCreateStaticPinnedToCore(dryTask, "dry", STACK_BYTES, nullptr,
                                             configMAX_PRIORITIES - 1, stack, &task, 1);
    return dry_task != nullptr ? core::Status::Ok : core::Status::IoError;
}

const char* statusText(core::Status status)
{
    if (status == core::Status::ParseError) {
        return "!! parse"; // as MainBoard says it: a typo is not a failure of the board
    }
    switch (status) {
    case core::Status::Rejected:
        return "!! rejected";
    case core::Status::ToolheadLinkDown: // of `!th heat`, as MainBoard says them
        return "!! toolhead link down";
    case core::Status::ToolheadEstop:
        return "!! toolhead in estop";
    case core::Status::ToolheadError:
        return "!! toolhead in error";
    case core::Status::ToolheadNotSynced:
        return "!! toolhead not synced";
    default:
        return "!! failed";
    }
}

} // namespace

core::Status BenchFlash::erase(uint32_t sector)
{
    return esp_flash_erase_region(esp_flash_default_chip, scratchBase() + sector * SECTOR_BYTES,
                                  SECTOR_BYTES) == ESP_OK
               ? core::Status::Ok
               : core::Status::IoError;
}

core::Status BenchFlash::write(uint32_t offset, const uint8_t* data, size_t size)
{
    return esp_flash_write(esp_flash_default_chip, data, scratchBase() + offset,
                           static_cast<uint32_t>(size)) == ESP_OK
               ? core::Status::Ok
               : core::Status::IoError;
}

core::Status BenchConsole::init()
{
    gpio_config_t mark{};
    mark.pin_bit_mask = 1ULL << ESTOP_MARK;
    mark.mode = GPIO_MODE_OUTPUT;
    if (gpio_config(&mark) != ESP_OK) {
        return core::Status::IoError;
    }
    gpio_set_level(ESTOP_MARK, 0);
    const core::Status timer = makeAssertTimer();
    return timer == core::Status::Ok ? makeDryTask() : timer;
}

bool BenchConsole::readLine(char* out, size_t capacity)
{
    while (inner_.readLine(out, capacity)) {
        if (out[0] != '!') {
            // Before the line goes on: from here to the last STEP and to ENABLE is the path of
            // M112 in the state task, which a console line otherwise leaves unmarked (#26).
            if (std::strncmp(out, "M112", 4) == 0) {
                gpio_set_level(ESTOP_MARK, 1);
            }
            return true;
        }
        run(out);
    }
    return false;
}

void BenchConsole::run(const char* line)
{
    proto::BenchLine parsed;
    const core::Status parse = proto::parseBenchLine(line, parsed);
    if (parse != core::Status::Ok) {
        inner_.writeLine(statusText(parse));
        return;
    }
    char text[128];
    core::Status status = core::Status::Ok;
    switch (parsed.command) {
    case proto::BenchCommand::AssertTask:
        failAssertion();
    case proto::BenchCommand::AssertIsr:
        status = gptimer_start(assert_timer) == ESP_OK ? core::Status::Ok : core::Status::IoError;
        break;
    case proto::BenchCommand::Dry:
        (void)xTaskNotify(dry_task, parsed.arg, eSetValueWithOverwrite);
        break;
    case proto::BenchCommand::EraseGate:
        status = ports_.gate.erase(0);
        break;
    case proto::BenchCommand::EraseWrapped: {
        // Refused during a move, and with assertions compiled in the wrapper then asserts (ADR
        // 0014).
        const esp_err_t err =
            esp_flash_erase_region(esp_flash_default_chip, scratchBase(), SECTOR_BYTES);
        std::snprintf(text, sizeof text, "erase wrapped err %d", static_cast<int>(err));
        inner_.writeLine(text);
        status = err == ESP_OK ? core::Status::Ok : core::Status::Rejected;
        break;
    }
    case proto::BenchCommand::EraseRaw: {
        // A bypass on purpose: no lock, the case of #91. What the fill interrupt did meanwhile is
        // printed too: during a move, about one fill each 512 us with no long gap (#38).
        // Written first: a blank sector was erased in under 400 us, too short to test anything.
        const uint8_t zeros[256] = {};
        if (__real_esp_flash_write(esp_flash_default_chip, zeros, scratchBase(), sizeof zeros) !=
            ESP_OK) {
            status = core::Status::IoError;
            break;
        }
        ports_.steps.resetFillStats();
        const uint32_t begin = esp_cpu_get_cycle_count();
        status = __real_esp_flash_erase_region(esp_flash_default_chip, scratchBase(),
                                               SECTOR_BYTES) == ESP_OK
                     ? core::Status::Ok
                     : core::Status::IoError;
        const uint32_t took = (esp_cpu_get_cycle_count() - begin) / esp_rom_get_cpu_ticks_per_us();
        esp_rom_delay_us(2000); // an interrupt held back has run by now
        const platform::StepOutput::FillStats stats = ports_.steps.fillStats();
        std::snprintf(text, sizeof text, "erase %u us, fills %u, gap %u us",
                      static_cast<unsigned>(took), static_cast<unsigned>(stats.fills),
                      static_cast<unsigned>(stats.gap_us));
        inner_.writeLine(text);
        break;
    }
    case proto::BenchCommand::EstopRx:
        // The node receives its own frame (loopback), so it reaches the receive interrupt; the
        // state task, which is this one, then stalls so that only the interrupt can have acted.
        status = ports_.can.send(proto::makeEstop(core::EstopReason::Remote));
        esp_rom_delay_us(parsed.arg * 1000U);
        break;
    case proto::BenchCommand::ThAssert:
        status = ports_.can.send(proto::makeBenchFrame(proto::BenchToolheadCommand::Assert, 0));
        break;
    case proto::BenchCommand::ThEstop:
        status = ports_.can.send(proto::makeBenchFrame(proto::BenchToolheadCommand::Estop, 0));
        break;
    case proto::BenchCommand::ThStall:
        status =
            ports_.can.send(proto::makeBenchFrame(proto::BenchToolheadCommand::Stall, parsed.arg));
        break;
    case proto::BenchCommand::ThHeat:
        status = board_ == nullptr
                     ? core::Status::Rejected
                     : board_->setHotendTarget(static_cast<uint8_t>(parsed.arg)); // parsed to 245
        break;
    case proto::BenchCommand::ThDriver: {
        ports_.can.clearBenchReply();
        status = ports_.can.send(proto::makeBenchFrame(proto::BenchToolheadCommand::Driver, 0));
        uint32_t value = 0;
        for (uint32_t waited = 0; status == core::Status::Ok && waited < 30; ++waited) {
            if (ports_.can.benchReply(value)) {
                if (value == UINT32_MAX) {
                    inner_.writeLine("th drv does not answer");
                    return;
                }
                std::snprintf(text, sizeof text, "th drv mres %u cs %u gconf 0x%x",
                              static_cast<unsigned>(value >> 24U),
                              static_cast<unsigned>((value >> 16U) & 0xFFU),
                              static_cast<unsigned>(value & 0xFFFFU));
                inner_.writeLine(text);
                return;
            }
            vTaskDelay(1);
        }
        if (status == core::Status::Ok) {
            inner_.writeLine("th drv no reply");
            return;
        }
        break;
    }
    case proto::BenchCommand::ThAdc: {
        ports_.can.clearBenchReply();
        status = ports_.can.send(proto::makeBenchFrame(proto::BenchToolheadCommand::Adc, 0));
        uint32_t value = 0;
        for (uint32_t waited = 0; status == core::Status::Ok && waited < 30; ++waited) {
            if (ports_.can.benchReply(value)) {
                // 5000 is a failed read; 9999 is no count out of range since the boot.
                std::snprintf(text, sizeof text, "th adc %u last bad %u",
                              static_cast<unsigned>(value & 0xFFFFU),
                              static_cast<unsigned>(value >> 16U));
                inner_.writeLine(text);
                return;
            }
            vTaskDelay(1);
        }
        if (status == core::Status::Ok) {
            inner_.writeLine("th adc no reply");
            return;
        }
        break;
    }
    case proto::BenchCommand::ThQueue: {
        ports_.can.clearBenchReply();
        status = ports_.can.send(proto::makeBenchFrame(proto::BenchToolheadCommand::Queue, 0));
        uint32_t value = 0;
        for (uint32_t waited = 0; status == core::Status::Ok && waited < 30; ++waited) {
            if (ports_.can.benchReply(value)) {
                std::snprintf(text, sizeof text, "th queue max %u dry %u",
                              static_cast<unsigned>(value >> 16U),
                              static_cast<unsigned>(value & 0xFFFFU));
                inner_.writeLine(text);
                return;
            }
            vTaskDelay(1);
        }
        if (status == core::Status::Ok) {
            inner_.writeLine("th queue no reply");
            return;
        }
        break;
    }
    case proto::BenchCommand::ThRxDropped:
    case proto::BenchCommand::ThPass: {
        // The reply comes from the toolhead's loop, within a few ms. Waited for here, in the task
        // that is stalling the state task on purpose in the other commands.
        ports_.can.clearBenchReply();
        const bool pass = parsed.command == proto::BenchCommand::ThPass;
        status = ports_.can.send(proto::makeBenchFrame(
            pass ? proto::BenchToolheadCommand::Pass : proto::BenchToolheadCommand::RxDropped, 0));
        uint32_t value = 0;
        for (uint32_t waited = 0; status == core::Status::Ok && waited < 30; ++waited) {
            if (ports_.can.benchReply(value)) {
                // The pass comes in ticks of 0.5 us.
                std::snprintf(text, sizeof text, pass ? "th pass %u us" : "th rx dropped %u",
                              static_cast<unsigned>(pass ? (value + 1) / 2 : value));
                inner_.writeLine(text);
                return;
            }
            vTaskDelay(1);
        }
        if (status == core::Status::Ok) {
            inner_.writeLine(pass ? "th pass no reply" : "th rx no reply");
            return;
        }
        break;
    }
    case proto::BenchCommand::Can:
        std::snprintf(text, sizeof text, "can busoff %u",
                      static_cast<unsigned>(ports_.can.busOffs()));
        inner_.writeLine(text);
        return;
    case proto::BenchCommand::Tmc:
        // One try each: a silent driver holds the state task 20 ms, within its watch (#26).
        for (uint8_t axis = 0; axis < 3; ++axis) {
            uint8_t scale = 0;
            bool standstill = false;
            if (proto::tmc2209::readCurrentScale(ports_.drivers, axis, scale, standstill) ==
                core::Status::Ok) {
                std::snprintf(text, sizeof text, "tmc %c cs=%u stst=%u", "xyz"[axis],
                              static_cast<unsigned>(scale), static_cast<unsigned>(standstill));
            } else {
                std::snprintf(text, sizeof text, "tmc %c no reply", "xyz"[axis]);
            }
            inner_.writeLine(text);
        }
        return;
    case proto::BenchCommand::ChopSpread:
    case proto::BenchCommand::ChopStealth: {
        const bool spread = parsed.command == proto::BenchCommand::ChopSpread;
        for (uint8_t axis = 0; axis < 3; ++axis) {
            const bool ok =
                proto::tmc2209::setSpreadCycle(ports_.drivers, axis, spread) == core::Status::Ok;
            std::snprintf(text, sizeof text, "chop %c %s", "xyz"[axis],
                          !ok ? "failed" : (spread ? "spread" : "stealth"));
            inner_.writeLine(text);
        }
        return;
    }
    case proto::BenchCommand::ThBoot:
        status = ports_.can.send(proto::makeBootRequest());
        break;
    case proto::BenchCommand::ThQuery: {
        // Waited for as in ThRxDropped. A toolhead that runs its application does not answer.
        ports_.can.clearBootReply();
        status = ports_.can.send(proto::makeBootloaderQuery());
        uint64_t uuid = 0;
        for (uint32_t waited = 0; status == core::Status::Ok && waited < 30; ++waited) {
            if (ports_.can.bootReply(uuid)) {
                std::snprintf(text, sizeof text, "th uuid %04x%08x",
                              static_cast<unsigned>(uuid >> 32U), static_cast<unsigned>(uuid));
                inner_.writeLine(text);
                return;
            }
            vTaskDelay(1);
        }
        if (status == core::Status::Ok) {
            inner_.writeLine("th query no reply");
            return;
        }
        break;
    }
    case proto::BenchCommand::Fill: {
        const platform::StepOutput::FillStats stats = ports_.steps.fillStats();
        ports_.steps.resetFillStats();
        std::snprintf(text, sizeof text,
                      "fills %u longest %u us fill %u us service %u us gap %u us pass %u us",
                      static_cast<unsigned>(stats.fills), static_cast<unsigned>(stats.longest_us),
                      static_cast<unsigned>(stats.fill_us), static_cast<unsigned>(stats.service_us),
                      static_cast<unsigned>(stats.gap_us), static_cast<unsigned>(stats.pass_us));
        inner_.writeLine(text);
        return;
    }
    case proto::BenchCommand::Steps: {
        int32_t made[core::AXIS_COUNT] = {};
        int32_t seen[core::AXIS_COUNT] = {};
        ports_.motion.takeSteps(made);
        ports_.steps.takePinSteps(seen);
        std::snprintf(text, sizeof text, "steps gen %d %d %d pin %d %d %d",
                      static_cast<int>(made[0]), static_cast<int>(made[1]),
                      static_cast<int>(made[2]), static_cast<int>(seen[0]),
                      static_cast<int>(seen[1]), static_cast<int>(seen[2]));
        inner_.writeLine(text);
        return;
    }
    case proto::BenchCommand::Pause:
        // A request leaves no mark on an analyser: the time comes from the counters of the fill.
        std::snprintf(
            text, sizeof text, "pause %u us",
            static_cast<unsigned>(ports_.motion.lastPauseTicks() / (motion::TICK_HZ / 1'000'000U)));
        inner_.writeLine(text);
        return;
    case proto::BenchCommand::HangState: {
        // The mark as for M112: from here the outputs are cut by the task watchdog alone (#26).
        gpio_set_level(ESTOP_MARK, 1);
        volatile uint32_t spin = 0;
        for (;;) {
            spin = spin + 1U;
        }
    }
    case proto::BenchCommand::WifiDrop:
        // The rejoin of Network.cpp takes it from here, a Rejoin::PERIOD later.
        status = esp_wifi_disconnect() == ESP_OK ? core::Status::Ok : core::Status::IoError;
        break;
    case proto::BenchCommand::HangMotion:
        gpio_set_level(ESTOP_MARK, 1);
        platform::suspendMotionTask();
        break;
    case proto::BenchCommand::Beat: {
        const platform::BeatGaps gaps = platform::beatGaps(true);
        std::snprintf(text, sizeof text, "beat service %u us state %u us",
                      static_cast<unsigned>(gaps.service_us), static_cast<unsigned>(gaps.state_us));
        inner_.writeLine(text);
        return;
    }
    case proto::BenchCommand::Counters:
        std::snprintf(text, sizeof text, "writes %u last %u ms refused %u latch %u",
                      static_cast<unsigned>(platform::flashWritesPassed()),
                      static_cast<unsigned>(platform::flashLastWriteMs()),
                      static_cast<unsigned>(platform::flashWritesRefused()),
                      static_cast<unsigned>(ports_.latch.reason()));
        inner_.writeLine(text);
        // The lowest there has been since boot: what the servers of the web take (resources 3).
        std::snprintf(text, sizeof text, "heap min %u",
                      static_cast<unsigned>(heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL)));
        inner_.writeLine(text);
        return;
    }
    inner_.writeLine(status == core::Status::Ok ? "ok" : statusText(status));
}

} // namespace vertex::bench

#endif // VERTEX_BENCH
