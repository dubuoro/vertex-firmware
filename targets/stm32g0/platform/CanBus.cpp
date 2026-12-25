#include "CanBus.hpp"

#include "vertex/proto/Tmc2209.hpp"

// The vendor headers trip the conversion warnings; off for them only.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wconversion"
#pragma GCC diagnostic ignored "-Wsign-conversion"
#include "stm32g0xx_hal.h"
#pragma GCC diagnostic pop

#include "Platform.hpp"
#include "vertex/core/assertion.hpp"
#include "vertex/proto/Bench.hpp"
#include "vertex/proto/Messages.hpp"

namespace vertex::platform
{

namespace
{

// 1 Mbit/s from the 64 MHz kernel clock: 32 quanta of 31.25 ns, the sample point at 27 of 32
// (84%). The setting of the link spike, against the 85% of the main board (#19).
constexpr uint32_t PRESCALER = 2;
constexpr uint32_t SEGMENT_1 = 26;
constexpr uint32_t SEGMENT_2 = 5;
constexpr uint32_t JUMP_WIDTH = 4;
static_assert(SYSTEM_CLOCK_HZ / PRESCALER / (1U + SEGMENT_1 + SEGMENT_2) == 1000000U,
              "a bit of 1 us");

// The largest payload a frame of the controller's RAM can name, in the HAL's table of lengths.
constexpr size_t LONGEST_PAYLOAD = 64;

FDCAN_HandleTypeDef controller;

#ifdef VERTEX_BENCH
// The command of the last bench frame: the command in the high half, the stall in ms in the low.
// Written by the interrupt, taken by benchPoll().
volatile uint32_t bench_pending = 0;
// The target of the last `Heat`, for main() to take. benchPoll() and main() are one task.
uint32_t bench_heat_c = 0;
bool bench_heat_new = false;
#endif

} // namespace

core::Status CanBus::init()
{
    // FDCAN2 on PB0 (RX) and PB1 (TX), alternate function 3 (hardware §2). Not FDCAN1.
    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef pins{};
    pins.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    pins.Mode = GPIO_MODE_AF_PP;
    pins.Pull = GPIO_NOPULL;
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    pins.Alternate = GPIO_AF3_FDCAN2;
    HAL_GPIO_Init(GPIOB, &pins);

    controller.Instance = FDCAN2;
    controller.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    controller.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    controller.Init.Mode = FDCAN_MODE_NORMAL;
    // A frame that failed is sent again until it succeeds: none is dropped in silence.
    controller.Init.AutoRetransmission = ENABLE;
    controller.Init.TransmitPause = DISABLE;
    controller.Init.ProtocolException = DISABLE;
    controller.Init.NominalPrescaler = PRESCALER;
    controller.Init.NominalSyncJumpWidth = JUMP_WIDTH;
    controller.Init.NominalTimeSeg1 = SEGMENT_1;
    controller.Init.NominalTimeSeg2 = SEGMENT_2;
    // The structure asks for the data phase, which classic mode does not use.
    controller.Init.DataPrescaler = 1;
    controller.Init.DataSyncJumpWidth = 1;
    controller.Init.DataTimeSeg1 = 1;
    controller.Init.DataTimeSeg2 = 1;
    controller.Init.StdFiltersNbr = 1;
    controller.Init.ExtFiltersNbr = 0;
    // In the order they were handed over.
    controller.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&controller) != HAL_OK) {
        return core::Status::IoError;
    }
    // The identifiers of the link (link §1); everything else, remote and extended frames with it,
    // is rejected.
    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x001;
    filter.FilterID2 = 0x3FF;
    if (HAL_FDCAN_ConfigFilter(&controller, &filter) != HAL_OK ||
        HAL_FDCAN_ConfigGlobalFilter(&controller, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK ||
        HAL_FDCAN_Start(&controller) != HAL_OK) {
        return core::Status::IoError;
    }
    instance_ = this;
    ready_ = true;
    // Line 0, the one the interrupt enable of the new frame in FIFO 0 uses by default.
    if (HAL_FDCAN_ActivateNotification(&controller, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
        return core::Status::IoError;
    }
    SET_BIT(FDCAN2->ILE, FDCAN_ILE_EINT0);
    HAL_NVIC_SetPriority(TIM16_FDCAN_IT0_IRQn, 1, 0); // below the step interrupt
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
    return core::Status::Ok;
}

core::Status CanBus::send(const hal::CanFrame& frame)
{
    VERTEX_ASSERT(frame.dlc <= 8);
    if (state() == hal::CanBusState::BusOff) {
        return core::Status::BusOff;
    }
    if (__get_IPSR() != 0 || HAL_FDCAN_GetTxFifoFreeLevel(&controller) == 0) {
        return core::Status::TxFull;
    }
    FDCAN_TxHeaderTypeDef header{};
    header.Identifier = frame.id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = frame.dlc; // this HAL names the lengths of a classic frame by their number
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0;
    std::array<uint8_t, 8> data = frame.data; // the HAL takes it as not constant
    return HAL_FDCAN_AddMessageToTxFifoQ(&controller, &header, data.data()) == HAL_OK
               ? core::Status::Ok
               : core::Status::TxFull;
}

CanBus* CanBus::instance_ = nullptr;

// Not marked ISR-SAFE: the toolhead writes no flash while it runs (the update is the bootloader's),
// so its interrupts may run from flash.
void CanBus::onInterrupt()
{
    CanBus& bus = *instance_;
    FDCAN2->IR = FDCAN_IR_RF0N; // write one to clear
    while (HAL_FDCAN_GetRxFifoFillLevel(&controller, FDCAN_RX_FIFO0) != 0) {
        FDCAN_RxHeaderTypeDef header{};
        // Room for the longest length a frame can name: a dlc of 9 to 15 from another node makes
        // the HAL copy more than 8 bytes.
        uint8_t data[LONGEST_PAYLOAD] = {};
        if (HAL_FDCAN_GetRxMessage(&controller, FDCAN_RX_FIFO0, &header, data) != HAL_OK) {
            return;
        }
        if (header.DataLength > 8) {
            continue; // not in the contract of the seam
        }
        hal::CanFrame frame;
        frame.id = header.Identifier;
        // The reception, for the time map (time §3): TIM2 is the tick. Read for each frame, so
        // that one that arrives while another is drained is not stamped before it came.
        frame.rx_tick = TIM2->CNT;
        frame.dlc = static_cast<uint8_t>(header.DataLength);
        for (size_t i = 0; i < frame.data.size(); ++i) {
            frame.data[i] = data[i];
        }
#ifdef VERTEX_BENCH
        if (proto::isBenchFrame(frame)) {
            bench_pending =
                (static_cast<uint32_t>(frame.data[0]) << 16U) | proto::benchStallMs(frame);
            continue; // not a message of the link
        }
#endif
        if (proto::isEstop(frame) && bus.estop_latch_ != nullptr) {
            bus.estop_latch_->trip(core::EstopReason::Remote);
            disableExtruderNow();
            heaterOffNow();
#ifdef VERTEX_BENCH
            // The state task alone lights the LED in production. Here the interrupt does too, so
            // that a stalled state task can be told from one that took the frame (#106).
            setStatusLedNow(true);
#endif
        }
        (void)bus.received_.push(frame);
    }
}

hal::CanBusState CanBus::state() const
{
    if (!ready_) {
        return hal::CanBusState::BusOff; // no controller, no bus
    }
    const uint32_t status = FDCAN2->PSR;
    if ((status & FDCAN_PSR_BO) != 0U) {
        return hal::CanBusState::BusOff;
    }
    return (status & FDCAN_PSR_EP) != 0U ? hal::CanBusState::Passive : hal::CanBusState::Active;
}

core::Status CanBus::recover()
{
    if (!ready_) {
        return core::Status::IoError;
    }
    // A bus-off sets CCCR.INIT; clearing it starts the recovery, 128 times 11 recessive bits. With
    // INIT already clear a recovery is running.
    if ((FDCAN2->PSR & FDCAN_PSR_BO) != 0U && (FDCAN2->CCCR & FDCAN_CCCR_INIT) != 0U) {
        CLEAR_BIT(FDCAN2->CCCR, FDCAN_CCCR_INIT);
    }
    return core::Status::Ok;
}

} // namespace vertex::platform

// The vector shared by TIM16, FDCAN1 and FDCAN2 (line 0); neither timer is used.
extern "C" void TIM16_FDCAN_IT0_IRQHandler()
{
    vertex::platform::CanBus::onInterrupt();
}

#ifdef VERTEX_BENCH
namespace vertex::platform
{

bool takeBenchHeat(uint32_t& celsius)
{
    const bool taken = bench_heat_new;
    bench_heat_new = false;
    celsius = bench_heat_c;
    return taken;
}

void benchPoll()
{
    // Called once a pass: the interval between two calls is a pass, in ticks (#167).
    static proto::LongestGap passes;
    passes.mark(TIM2->CNT);
    const uint32_t pending = bench_pending;
    if (pending == 0) {
        return;
    }
    bench_pending = 0;
    const uint32_t command = pending >> 16U;
    if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Assert)) {
        volatile bool never = false; // not a constant, so the compiler keeps the check
        VERTEX_ALWAYS_ASSERT(never);
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::RxDropped)) {
        // A full transmit FIFO loses the answer; the main board asks again.
        (void)CanBus::instance_->send(proto::makeBenchReply(CanBus::instance_->droppedFrames()));
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Pass)) {
        (void)CanBus::instance_->send(proto::makeBenchReply(passes.take()));
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Queue)) {
        proto::QueueStats* stats = CanBus::instance_->queue_stats_;
        if (stats != nullptr) {
            const uint32_t max = stats->max < 0xFFFFU ? stats->max : 0xFFFFU;
            const uint32_t dry = stats->dry < 0xFFFFU ? stats->dry : 0xFFFFU;
            // Kept for the next read if the reply finds no room on the bus.
            if (CanBus::instance_->send(proto::makeBenchReply((max << 16U) | dry)) ==
                core::Status::Ok) {
                *stats = {};
            }
        }
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Driver)) {
        namespace t = proto::tmc2209;
        hal::IDriverBus* bus = CanBus::instance_->driver_bus_;
        uint32_t gconf = 0;
        uint32_t chopconf = 0;
        uint8_t scale = 0;
        bool standstill = false;
        uint32_t value = UINT32_MAX;
        if (bus != nullptr && t::readRegister(*bus, 0, t::REG_GCONF, gconf) == core::Status::Ok &&
            t::readRegister(*bus, 0, t::REG_CHOPCONF, chopconf) == core::Status::Ok &&
            t::readCurrentScale(*bus, 0, scale, standstill) == core::Status::Ok) {
            value = ((chopconf & t::CHOPCONF_MRES_MASK) << (24U - t::CHOPCONF_MRES_SHIFT)) |
                    (static_cast<uint32_t>(scale) << 16U) | (gconf & 0xFFFFU);
        }
        (void)CanBus::instance_->send(proto::makeBenchReply(value));
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Estop)) {
        // As a protection of the toolhead would: the latch, and the state task sends the ESTOP.
        // The LED first: it is the mark that the analyser times the stop from (#210).
        if (CanBus::instance_->estop_latch_ != nullptr) {
            setStatusLedNow(true);
            CanBus::instance_->estop_latch_->trip(core::EstopReason::Console);
            disableExtruderNow();
            heaterOffNow();
        }
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Adc)) {
        HeaterSensor* sensor = CanBus::instance_->sensor_;
        if (sensor != nullptr) {
            const uint32_t bad = sensor->lastBad(); // before this read can replace it
            uint16_t count = 0;
            if (sensor->read(count) != core::Status::Ok) {
                count = HeaterSensor::FAILED;
            }
            (void)CanBus::instance_->send(proto::makeBenchReply((bad << 16U) | count));
        }
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Heat)) {
        bench_heat_c = pending & 0xFFFFU;
        bench_heat_new = true;
    } else if (command == static_cast<uint32_t>(proto::BenchToolheadCommand::Stall)) {
        const uint32_t start = HAL_GetTick();
        while (HAL_GetTick() - start < (pending & 0xFFFFU)) {
        }
    }
}

} // namespace vertex::platform
#endif
