#include "can_driver.hpp"

#include "board.hpp"
#include "can_link_wire.hpp"

namespace can_driver {

volatile uint32_t g_bus_off_events = 0;
volatile uint32_t g_bus_off_uptime_s = 0;
volatile uint32_t g_rx_fifo_lost = 0;

namespace {

FDCAN_HandleTypeDef g_hfdcan;
RxHook g_hook = nullptr;
EstopHook g_estop_hook = nullptr;
volatile bool g_bus_off_pending = false;

}  // namespace

// Bit timing, 1 Mbit/s, classic CAN. Kernel clock = PCLK1 = 64 MHz (board.cpp).
//   prescaler 2          -> time quantum 31.25 ns
//   sync segment         = 1 quantum (fixed)
//   segment 1 (prop+ph1) = 26 quanta
//   segment 2            = 5 quanta
//   bit time             = 1 + 26 + 5 = 32 quanta = 1.000 us
//   sample point         = (1 + 26) / 32 = 84.4%
//   sync jump width      = 4 quanta
// The main board's driver picks 85% (can_node.cpp); the two are within 1% of each other. The
// oscillator tolerance budget is not worked out for this spike: both ends are crystals.
namespace timing {
constexpr uint32_t PRESCALER = 2;
constexpr uint32_t SEG1 = 26;
constexpr uint32_t SEG2 = 5;
constexpr uint32_t SJW = 4;
static_assert(board::SYSCLK_HZ / PRESCALER / (1U + SEG1 + SEG2) == 1'000'000U, "bit time must be 1 us");
}  // namespace timing

bool init(RxHook hook)
{
#ifdef CAN_LINK_FORCE_INIT_FAIL
    // Bench check of #49: the failure path is reached on demand, with the watchdog already
    // running, instead of by corrupting the bit timing.
    (void)hook;
    return false;
#endif
    g_hook = hook;
    g_hfdcan.Instance = FDCAN2;
    g_hfdcan.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    g_hfdcan.Init.FrameFormat = FDCAN_FRAME_CLASSIC;
    g_hfdcan.Init.Mode = FDCAN_MODE_NORMAL;
    g_hfdcan.Init.AutoRetransmission = ENABLE;  // standard CAN: a failed frame is repeated, not dropped
    g_hfdcan.Init.TransmitPause = DISABLE;
    g_hfdcan.Init.ProtocolException = DISABLE;
    g_hfdcan.Init.NominalPrescaler = timing::PRESCALER;
    g_hfdcan.Init.NominalSyncJumpWidth = timing::SJW;
    g_hfdcan.Init.NominalTimeSeg1 = timing::SEG1;
    g_hfdcan.Init.NominalTimeSeg2 = timing::SEG2;
    // The data-phase values are required by the structure and unused in classic mode.
    g_hfdcan.Init.DataPrescaler = 1;
    g_hfdcan.Init.DataSyncJumpWidth = 1;
    g_hfdcan.Init.DataTimeSeg1 = 1;
    g_hfdcan.Init.DataTimeSeg2 = 1;
    g_hfdcan.Init.StdFiltersNbr = 2;
    g_hfdcan.Init.ExtFiltersNbr = 0;
    // FIFO, not queue: frames leave in the order they were added, which the sequence checks need.
    g_hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&g_hfdcan) != HAL_OK) {
        return false;
    }

    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_RANGE;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x001;
    filter.FilterID2 = 0x3FF;
    if (HAL_FDCAN_ConfigFilter(&g_hfdcan, &filter) != HAL_OK) {
        return false;
    }
    // The e-stop identifier, 0x000, is below the range of the first filter: its own filter, to FIFO 1.
    FDCAN_FilterTypeDef estop_filter{};
    estop_filter.IdType = FDCAN_STANDARD_ID;
    estop_filter.FilterIndex = 1;
    estop_filter.FilterType = FDCAN_FILTER_DUAL;
    estop_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
    estop_filter.FilterID1 = 0x000;
    estop_filter.FilterID2 = 0x000;
    if (HAL_FDCAN_ConfigFilter(&g_hfdcan, &estop_filter) != HAL_OK) {
        return false;
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&g_hfdcan, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        return false;
    }
    // Interrupt line 0 (the reset assignment). The handler below services the flags itself; the
    // HAL's IRQ handler and callbacks are not used.
    if (HAL_FDCAN_ActivateNotification(&g_hfdcan,
                                       FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_BUS_OFF, 0) != HAL_OK) {
        return false;
    }
    return HAL_FDCAN_Start(&g_hfdcan) == HAL_OK;
}

void setEstopHook(EstopHook hook)
{
    g_estop_hook = hook;
}

bool send(uint16_t id, const uint8_t* data, uint8_t dlc)
{
    FDCAN_TxHeaderTypeDef header{};
    header.Identifier = id;
    header.IdType = FDCAN_STANDARD_ID;
    header.TxFrameType = FDCAN_DATA_FRAME;
    header.DataLength = dlc;  // the G0 HAL encodes 0..8 bytes as the plain number
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    header.BitRateSwitch = FDCAN_BRS_OFF;
    header.FDFormat = FDCAN_CLASSIC_CAN;
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    header.MessageMarker = 0;
    // The HAL takes a non-const pointer to the data.
    uint8_t copy[8] = {};
    for (uint8_t i = 0; i < dlc && i < 8; ++i) {
        copy[i] = data[i];
    }
    return HAL_FDCAN_AddMessageToTxFifoQ(&g_hfdcan, &header, copy) == HAL_OK;
}

Errors errors()
{
    const uint32_t ecr = FDCAN2->ECR;
    const uint32_t psr = FDCAN2->PSR;
    Errors out{};
    out.tec = static_cast<uint8_t>((ecr & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos);
    out.rec = static_cast<uint8_t>((ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos);
    if ((psr & FDCAN_PSR_BO) != 0U) {
        out.bus_state = static_cast<uint8_t>(can_link::wire::BusState::BusOff);
    } else if ((psr & FDCAN_PSR_EP) != 0U) {
        out.bus_state = static_cast<uint8_t>(can_link::wire::BusState::Passive);
    } else if ((psr & FDCAN_PSR_EW) != 0U) {
        out.bus_state = static_cast<uint8_t>(can_link::wire::BusState::Warning);
    } else {
        out.bus_state = static_cast<uint8_t>(can_link::wire::BusState::Active);
    }
    return out;
}

bool serviceBusOff(uint32_t delay_ms)
{
    if (!g_bus_off_pending) {
        return false;
    }
    if ((FDCAN2->PSR & FDCAN_PSR_BO) == 0U) {
        g_bus_off_pending = false;  // already back on the bus
        return false;
    }
    // The delay is visible on the analyser as a silent bus between the bus-off and the recovery.
    // The watchdog is kicked inside the wait so the delay itself cannot reset the board.
    const uint32_t start = HAL_GetTick();
    while (HAL_GetTick() - start < delay_ms) {
        board::kickWatchdog();
    }
    // Bus-off sets CCCR.INIT in hardware; clearing it starts the recovery sequence.
    CLEAR_BIT(FDCAN2->CCCR, FDCAN_CCCR_INIT);
    g_bus_off_pending = false;
    return true;
}

}  // namespace can_driver

// ---- Interrupt ---------------------------------------------------------------------------------

#ifdef CAN_LINK_APP_OFFSET
// Katapult's own contract (src/bootentry.c, armcm_reset.c): the first word of its vector table is the address of an
// 8-byte slot in RAM; writing REQUEST_CANBOOT there and resetting makes it stay in the bootloader. This image's
// stack ends below that slot (app_2000.ld). The reset also stops the watchdog, which cannot be stopped otherwise.
[[noreturn]] static void requestBootloader()
{
    __disable_irq();
    const uint32_t* bootloader_vectors = reinterpret_cast<const uint32_t*>(FLASH_BASE);
    volatile uint64_t* request = reinterpret_cast<volatile uint64_t*>(bootloader_vectors[0]);
    *request = 0x5984E3FA6CA1589BULL;
    NVIC_SystemReset();
    for (;;) {
    }
}
#endif

// ISR-SAFE: reads TIM2 first, then drains RX FIFO 0 into the hook. No allocation, no blocking.
extern "C" void TIM16_FDCAN_IT0_IRQHandler(void)
{
    // The timestamp for a SYNC: nothing may run before this read. Latency from the end of the
    // frame to here is the controller's interrupt assertion plus the Cortex-M0+ entry (16
    // cycles, 0.25 us at 64 MHz) plus the prologue; a higher-priority TIM2 interrupt in progress
    // adds its length (under 1 us here).
    const uint32_t entry_us = TIM2->CNT;
#ifdef CAN_LINK_FDCAN_BUSY
    GPIOB->BSRR = 1U << 9;  // PB9 high while this interrupt runs (L3a: its share of the CPU); after the timestamp
#endif
    const uint32_t ir = FDCAN2->IR;
    uint32_t fill = (FDCAN2->RXF0S & FDCAN_RXF0S_F0FL) >> FDCAN_RXF0S_F0FL_Pos;

    // The e-stop frame first, before anything of FIFO 0 is read (#26).
    if ((ir & FDCAN_IR_RF1N) != 0U) {
        while ((FDCAN2->RXF1S & FDCAN_RXF1S_F1FL) != 0U) {
            FDCAN_RxHeaderTypeDef eh;
            can_driver::RxMsg em{};
            if (HAL_FDCAN_GetRxMessage(&can_driver::g_hfdcan, FDCAN_RX_FIFO1, &eh, em.data) != HAL_OK) {
                break;
            }
            em.id = static_cast<uint16_t>(eh.Identifier);
            em.dlc = static_cast<uint8_t>(eh.DataLength);
            if (can_driver::g_estop_hook != nullptr) {
                can_driver::g_estop_hook(em, entry_us);
            }
        }
    }

    // Write-one-to-clear for the flags handled here; other flags are not enabled.
    FDCAN2->IR = ir & (FDCAN_IR_RF0N | FDCAN_IR_RF0L | FDCAN_IR_RF1N | FDCAN_IR_BO);

    if ((ir & FDCAN_IR_RF0L) != 0U) {
        can_driver::g_rx_fifo_lost = can_driver::g_rx_fifo_lost + 1U;
    }
    if ((ir & FDCAN_IR_BO) != 0U && (FDCAN2->PSR & FDCAN_PSR_BO) != 0U) {
        can_driver::g_bus_off_events = can_driver::g_bus_off_events + 1U;
        can_driver::g_bus_off_uptime_s = board::uptimeS();
        can_driver::g_bus_off_pending = true;
    }
    while ((FDCAN2->RXF0S & FDCAN_RXF0S_F0FL) != 0U) {
        FDCAN_RxHeaderTypeDef header;
        can_driver::RxMsg msg{};
        if (HAL_FDCAN_GetRxMessage(&can_driver::g_hfdcan, FDCAN_RX_FIFO0, &header, msg.data) != HAL_OK) {
            break;
        }
        msg.id = static_cast<uint16_t>(header.Identifier);
        msg.dlc = static_cast<uint8_t>(header.DataLength);
#ifdef CAN_LINK_APP_OFFSET
        // Klipper's admin frame "reboot" (0x02); the UUID that follows is not checked: one toolhead on the bench.
        if (msg.id == 0x3F0 && msg.dlc >= 1 && msg.data[0] == 0x02) {
            requestBootloader();
        }
#endif
        if (can_driver::g_hook != nullptr) {
            can_driver::g_hook(msg, entry_us, fill);
        }
        // Later frames of this pass were not alone at entry: their reception ended before this
        // interrupt, so `entry_us` is not their timestamp. The hook trusts a timestamp only
        // when fill is 1, which only the first frame can have.
        fill = 0;
    }
#ifdef CAN_LINK_FDCAN_BUSY
    GPIOB->BSRR = 1U << 25;
#endif
}

// FDCAN MSP: clocks and pins. Called by HAL_FDCAN_Init.
extern "C" void HAL_FDCAN_MspInit(FDCAN_HandleTypeDef*)
{
    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    GPIO_InitTypeDef gpio{};
    gpio.Pin = board::CAN_PINS_PORT_B;  // PB0 RX, PB1 TX
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    gpio.Alternate = GPIO_AF3_FDCAN2;
    HAL_GPIO_Init(GPIOB, &gpio);
    // Priority 1: below TIM2 (0), above the HAL tick (3).
    HAL_NVIC_SetPriority(TIM16_FDCAN_IT0_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(TIM16_FDCAN_IT0_IRQn);
}
