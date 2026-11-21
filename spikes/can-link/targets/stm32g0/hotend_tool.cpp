// Hotend loop cost, toolhead (issue #21, step 2). Throwaway. No CAN: this image is the toolhead alone.
//
// What it does, with the heater PHYSICALLY DISCONNECTED and a resistor in place of the NTC on PA3:
//   - every 10 ms the thermistor is read (ADC, 12 bit) and the raw count is compared with the limits
//     of the cut-off (a count of 273 or less is 250 C, 4076 or more an open sensor, 20 or less a short;
//     a read that fails counts as a fault): the safety path, 100 Hz;
//   - every 10th sample a control iteration runs: the count becomes a temperature and a PID gives a duty,
//     either in float or in integers, the two paths taking turns every 5 s; the duty is made into a slow
//     PWM of 100 ms on the heater pin.
// The cost is read on the analyser, with no assumption about cycles:
//   D0  PB3   a mirror of the heater output PB13 (both are written by one store)
//   D1  PD3   high from the count being read to the duty being computed: its width is the cost of one
//             iteration, its duty the load of the loop
//   D2  PB4   rises where the safety compare finds a fault, just before the heater is switched off, and
//             falls when the count has been good for 1 s: heater off minus this rise is the latency
//   D3  PB9   high while the integer path is on, low while the float path is
// The width of an iteration plus the 10 ms of the sample period, plus the conversion, is the worst case
// from an over-temperature to the heater off, since a reading can arrive just after a sample.
// PB3, PB4, PB9, PD3 and PB13 are those of hardware.md section 2. The firmware reports nothing else.

#include "board.hpp"
#include "can_link_config.hpp"
#include "modes.hpp"

#if CAN_LINK_MODE == 7

#include "hotend_math.hpp"
#include "ntc_table.hpp"

namespace {

constexpr uint32_t SAMPLE_PERIOD_US = 10'000;
constexpr uint32_t CONTROL_EVERY = 10;      // samples: 10 Hz
constexpr uint32_t PATH_SWITCH_SAMPLES = 500;  // 5 s
constexpr uint32_t GOOD_SAMPLES_TO_CLEAR = 100;  // 1 s
constexpr uint32_t PWM_PERIOD_US = 100'000;
constexpr float SETPOINT_C = 215.0f;
constexpr int32_t SETPOINT_Q4 = 215 * hotend::TEMP_UNITS_PER_DEGREE;
constexpr uint32_t ADC_TIMEOUT_MS = 2;

constexpr uint32_t HEATER_MASK = (1U << 13) | (1U << 3);  // PB13 and its mirror PB3
constexpr uint32_t MARKER_SHIFT = 4;                      // PB4
constexpr uint32_t PATH_SHIFT = 9;                        // PB9
constexpr uint32_t BUSY_SHIFT = 3;                        // PD3

inline void heaterOn() { GPIOB->BSRR = HEATER_MASK; }
inline void heaterOff() { GPIOB->BSRR = HEATER_MASK << 16U; }
inline void busyHigh() { GPIOD->BSRR = 1U << BUSY_SHIFT; }
inline void busyLow() { GPIOD->BSRR = 1U << (16U + BUSY_SHIFT); }

void makeOutput(GPIO_TypeDef* port, uint32_t pin)
{
    port->BSRR = 1U << (16U + pin);
    port->OSPEEDR |= 3U << (2U * pin);
    port->PUPDR &= ~(3U << (2U * pin));
    port->MODER = (port->MODER & ~(3U << (2U * pin))) | (1U << (2U * pin));
}

ADC_HandleTypeDef g_hadc{};

bool adcInit()
{
    __HAL_RCC_ADC_CLK_ENABLE();
    GPIOA->MODER |= 3U << (2U * 3U);  // PA3 analog
    g_hadc.Instance = ADC1;
    g_hadc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;  // 16 MHz
    g_hadc.Init.Resolution = ADC_RESOLUTION_12B;
    g_hadc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    g_hadc.Init.ScanConvMode = ADC_SCAN_SEQ_FIXED;
    g_hadc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    g_hadc.Init.LowPowerAutoWait = DISABLE;
    g_hadc.Init.LowPowerAutoPowerOff = DISABLE;
    g_hadc.Init.ContinuousConvMode = DISABLE;
    g_hadc.Init.NbrOfConversion = 1;
    g_hadc.Init.DiscontinuousConvMode = DISABLE;
    g_hadc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    g_hadc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    g_hadc.Init.DMAContinuousRequests = DISABLE;
    g_hadc.Init.Overrun = ADC_OVR_DATA_PRESERVED;
    g_hadc.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5;  // a 4.7 kOhm source wants a long sample
    g_hadc.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_160CYCLES_5;
    g_hadc.Init.OversamplingMode = DISABLE;
    g_hadc.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
    if (HAL_ADC_Init(&g_hadc) != HAL_OK || HAL_ADCEx_Calibration_Start(&g_hadc) != HAL_OK) {
        return false;
    }
    ADC_ChannelConfTypeDef channel{};
    channel.Channel = ADC_CHANNEL_3;
    channel.Rank = ADC_REGULAR_RANK_1;
    channel.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
    return HAL_ADC_ConfigChannel(&g_hadc, &channel) == HAL_OK;
}

// The count of PA3, or -1 if the conversion did not finish: a failed read is a fault.
int adcRead()
{
    int value = -1;
    if (HAL_ADC_Start(&g_hadc) == HAL_OK) {
        if (HAL_ADC_PollForConversion(&g_hadc, ADC_TIMEOUT_MS) == HAL_OK) {
            value = static_cast<int>(HAL_ADC_GetValue(&g_hadc));
        }
        (void)HAL_ADC_Stop(&g_hadc);
    }
    return value;
}

hotend::PidFloat<float> g_pid_float{hotend::KP, hotend::KI * hotend::CONTROL_PERIOD_S, hotend::KD / hotend::CONTROL_PERIOD_S};
hotend::PidFixed<int32_t> g_pid_fixed{hotend::KP_Q16, hotend::KI_Q24, hotend::KD_Q16};

void resetPids()
{
    g_pid_float = hotend::PidFloat<float>{hotend::KP, hotend::KI * hotend::CONTROL_PERIOD_S, hotend::KD / hotend::CONTROL_PERIOD_S};
    g_pid_fixed = hotend::PidFixed<int32_t>{hotend::KP_Q16, hotend::KI_Q24, hotend::KD_Q16};
}

}  // namespace

namespace modes {

void runHotend()
{
    // Heater off and the marker low before anything else; PB13 is a spike output only, the heater is not connected.
    makeOutput(GPIOB, 13);
    makeOutput(GPIOB, 3);
    makeOutput(GPIOB, MARKER_SHIFT);
    makeOutput(GPIOB, PATH_SHIFT);
    makeOutput(GPIOD, BUSY_SHIFT);
    heaterOff();
    if (!adcInit()) {
        board::fatalBlink(250);
    }

    bool latched = false;  // the heater is cut and stays off until the count has been good for a second
    uint32_t good = 0;
    uint32_t sample = 0;
    bool integer_path = false;
    uint32_t pwm_off_us = 0;
    bool pwm_on = false;
    uint32_t next_us = board::nowUs() + SAMPLE_PERIOD_US;
    for (;;) {
        // wait for the next sample, switching the heater off when its on-time is over
        while (static_cast<int32_t>(board::nowUs() - next_us) < 0) {
            board::kickWatchdog();
            if (pwm_on && static_cast<int32_t>(board::nowUs() - pwm_off_us) >= 0) {
                heaterOff();
                pwm_on = false;
            }
        }
        next_us += SAMPLE_PERIOD_US;
        ++sample;

        const int adc = adcRead();

        // the safety path: the raw count, no conversion
        if (adc < 0 || hotend::fault(hotend::BENCH_LIMITS, adc)) {
            GPIOB->BSRR = 1U << MARKER_SHIFT;  // the compare has found a fault
            heaterOff();
            pwm_on = false;
            if (!latched) {
                resetPids();
            }
            latched = true;
            good = 0;
            continue;
        }
        if (latched && ++good >= GOOD_SAMPLES_TO_CLEAR) {
            latched = false;
            GPIOB->BSRR = 1U << (16U + MARKER_SHIFT);
        }

        if (sample % PATH_SWITCH_SAMPLES == 0) {
            integer_path = !integer_path;
            GPIOB->BSRR = integer_path ? (1U << PATH_SHIFT) : (1U << (16U + PATH_SHIFT));
        }

        // the control iteration, 10 Hz
        if (!latched && sample % CONTROL_EVERY == 0) {
            int32_t duty_q16;
            busyHigh();
            if (integer_path) {
                const int32_t temp = hotend::tableToTemp16<4>(hotend::NTC_TABLE_16, adc);
                duty_q16 = g_pid_fixed.step(SETPOINT_Q4, temp);
                busyLow();
            } else {
                const float temp = hotend::adcToCelsius<float>(adc);
                const float u = g_pid_float.step(SETPOINT_C, temp);
                busyLow();
                duty_q16 = static_cast<int32_t>(u * 65536.0f);
            }
            const uint32_t on_us = (static_cast<uint32_t>(duty_q16) * 6250U) >> 12;  // duty * 100 ms
            if (on_us > 0U) {
                heaterOn();
                pwm_on = on_us < PWM_PERIOD_US;
                pwm_off_us = board::nowUs() + on_us;
            } else {
                heaterOff();
                pwm_on = false;
            }
        }
    }
}

}  // namespace modes

#else

namespace modes {
void runHotend()
{
    for (;;) {
    }
}
}  // namespace modes

#endif
