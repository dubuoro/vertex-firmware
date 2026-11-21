// The hotend loop of the cost spike (issue #21), shared by toolhead_hotend (mode 7, the toolhead alone) and
// by toolhead_l3a_hotend (mode 6 with CAN_LINK_HOTEND, the same loop with the step stream, the receive path
// and the stop deadline running). Throwaway. The heater is PHYSICALLY DISCONNECTED in every run and a
// resistor from PA3 to ground replaces the NTC.
//
// `service()` is called as often as the main loop allows. Every 10 ms it reads PA3 and compares the raw count
// with the limits of the cut-off (a read that fails is a fault); every 10th sample it runs one control
// iteration, in float or in integers, taking turns every 5 s; the duty becomes a PWM of 100 ms on PB13.
// Pins, as hardware.md section 2 and the analyser see them:
//   PB3   a mirror of the heater output PB13 (one store writes both)
//   PD3   high from the count being read to the duty being computed
//   marker (PB4 alone, PB9 with the step stream)  rises where the compare finds a fault, falls when the count
//         has been good for 1 s
//   PB9   alone only: high while the integer path is on
#pragma once

#include "board.hpp"
#include "hotend_math.hpp"
#include "ntc_table.hpp"

namespace hotend_loop {

#ifdef CAN_LINK_HOTEND
inline constexpr uint32_t MARKER_SHIFT = 9;  // PB9: PB4 is the STEP mirror here, PB8 the step interrupt's busy pin
inline constexpr bool HAS_PATH_PIN = false;
inline constexpr uint32_t PATH_SHIFT = 0;
#else
inline constexpr uint32_t MARKER_SHIFT = 4;  // PB4
inline constexpr bool HAS_PATH_PIN = true;
inline constexpr uint32_t PATH_SHIFT = 9;    // PB9
#endif

inline constexpr uint32_t SAMPLE_PERIOD_US = 10'000;
inline constexpr uint32_t CONTROL_EVERY = 10;          // samples: 10 Hz
inline constexpr uint32_t PATH_SWITCH_SAMPLES = 500;   // 5 s
inline constexpr uint32_t GOOD_SAMPLES_TO_CLEAR = 100; // 1 s
inline constexpr uint32_t PWM_PERIOD_US = 100'000;
inline constexpr float SETPOINT_C = 215.0f;
inline constexpr int32_t SETPOINT_Q4 = 215 * hotend::TEMP_UNITS_PER_DEGREE;
inline constexpr uint32_t ADC_TIMEOUT_MS = 2;
inline constexpr uint32_t HEATER_MASK = (1U << 13) | (1U << 3);  // PB13 and its mirror PB3
inline constexpr uint32_t BUSY_SHIFT = 3;                         // PD3

inline void heaterOn() { GPIOB->BSRR = HEATER_MASK; }
inline void heaterOff() { GPIOB->BSRR = HEATER_MASK << 16U; }
inline void busyHigh() { GPIOD->BSRR = 1U << BUSY_SHIFT; }
inline void busyLow() { GPIOD->BSRR = 1U << (16U + BUSY_SHIFT); }

inline void makeOutput(GPIO_TypeDef* port, uint32_t pin)
{
    port->BSRR = 1U << (16U + pin);
    port->OSPEEDR |= 3U << (2U * pin);
    port->PUPDR &= ~(3U << (2U * pin));
    port->MODER = (port->MODER & ~(3U << (2U * pin))) | (1U << (2U * pin));
}

class Loop {
public:
    bool init()
    {
        makeOutput(GPIOB, 13);
        makeOutput(GPIOB, 3);
        makeOutput(GPIOB, MARKER_SHIFT);
        if (HAS_PATH_PIN) {
            makeOutput(GPIOB, PATH_SHIFT);
        }
        makeOutput(GPIOD, BUSY_SHIFT);
        heaterOff();
        if (!adcInit()) {
            return false;
        }
        next_us_ = board::nowUs() + SAMPLE_PERIOD_US;
        return true;
    }

    void service()
    {
        const uint32_t now = board::nowUs();
        if (pwm_on_ && static_cast<int32_t>(now - pwm_off_us_) >= 0) {
            heaterOff();
            pwm_on_ = false;
        }
        if (static_cast<int32_t>(now - next_us_) < 0) {
            return;
        }
        next_us_ += SAMPLE_PERIOD_US;
        ++sample_;

        const int adc = adcRead();

        // the safety path: the raw count, no conversion
        if (adc < 0 || hotend::fault(hotend::BENCH_LIMITS, adc)) {
            GPIOB->BSRR = 1U << MARKER_SHIFT;  // the compare has found a fault
            heaterOff();
            pwm_on_ = false;
            if (!latched_) {
                resetPids();
            }
            latched_ = true;
            good_ = 0;
            return;
        }
        if (latched_ && ++good_ >= GOOD_SAMPLES_TO_CLEAR) {
            latched_ = false;
            GPIOB->BSRR = 1U << (16U + MARKER_SHIFT);
        }

        if (sample_ % PATH_SWITCH_SAMPLES == 0) {
            integer_path_ = !integer_path_;
            if (HAS_PATH_PIN) {
                GPIOB->BSRR = integer_path_ ? (1U << PATH_SHIFT) : (1U << (16U + PATH_SHIFT));
            }
        }

        // the control iteration, 10 Hz
        if (!latched_ && sample_ % CONTROL_EVERY == 0) {
            int32_t duty_q16;
            busyHigh();
            if (integer_path_) {
                const int32_t temp = hotend::tableToTemp16<4>(hotend::NTC_TABLE_16, adc);
                duty_q16 = pid_fixed_.step(SETPOINT_Q4, temp);
                busyLow();
            } else {
                const float temp = hotend::adcToCelsius<float>(adc);
                const float u = pid_float_.step(SETPOINT_C, temp);
                busyLow();
                duty_q16 = static_cast<int32_t>(u * 65536.0f);
            }
#ifdef CAN_LINK_HOTEND_DUTY_Q16
            duty_q16 = CAN_LINK_HOTEND_DUTY_Q16;  // a fixed duty, so that the PWM has edges to time with a static reading
#endif
            const uint32_t on_us = (static_cast<uint32_t>(duty_q16) * 6250U) >> 12;  // duty * 100 ms
            if (on_us > 0U) {
                heaterOn();
                pwm_on_ = on_us < PWM_PERIOD_US;
                pwm_off_us_ = board::nowUs() + on_us;
            } else {
                heaterOff();
                pwm_on_ = false;
            }
        }
    }

private:
    bool adcInit()
    {
        __HAL_RCC_ADC_CLK_ENABLE();
        GPIOA->MODER |= 3U << (2U * 3U);  // PA3 analog
        hadc_.Instance = ADC1;
        hadc_.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;  // 16 MHz
        hadc_.Init.Resolution = ADC_RESOLUTION_12B;
        hadc_.Init.DataAlign = ADC_DATAALIGN_RIGHT;
        hadc_.Init.ScanConvMode = ADC_SCAN_SEQ_FIXED;
        hadc_.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
        hadc_.Init.LowPowerAutoWait = DISABLE;
        hadc_.Init.LowPowerAutoPowerOff = DISABLE;
        hadc_.Init.ContinuousConvMode = DISABLE;
        hadc_.Init.NbrOfConversion = 1;
        hadc_.Init.DiscontinuousConvMode = DISABLE;
        hadc_.Init.ExternalTrigConv = ADC_SOFTWARE_START;
        hadc_.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
        hadc_.Init.DMAContinuousRequests = DISABLE;
        hadc_.Init.Overrun = ADC_OVR_DATA_PRESERVED;
        hadc_.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_160CYCLES_5;  // a 4.7 kOhm source wants a long sample
        hadc_.Init.SamplingTimeCommon2 = ADC_SAMPLETIME_160CYCLES_5;
        hadc_.Init.OversamplingMode = DISABLE;
        hadc_.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
        if (HAL_ADC_Init(&hadc_) != HAL_OK || HAL_ADCEx_Calibration_Start(&hadc_) != HAL_OK) {
            return false;
        }
        ADC_ChannelConfTypeDef channel{};
        channel.Channel = ADC_CHANNEL_3;
        channel.Rank = ADC_REGULAR_RANK_1;
        channel.SamplingTime = ADC_SAMPLINGTIME_COMMON_1;
        return HAL_ADC_ConfigChannel(&hadc_, &channel) == HAL_OK;
    }

    // The count of PA3, or -1 if the conversion did not finish: a failed read is a fault.
    int adcRead()
    {
        int value = -1;
        if (HAL_ADC_Start(&hadc_) == HAL_OK) {
            if (HAL_ADC_PollForConversion(&hadc_, ADC_TIMEOUT_MS) == HAL_OK) {
                value = static_cast<int>(HAL_ADC_GetValue(&hadc_));
            }
            (void)HAL_ADC_Stop(&hadc_);
        }
        return value;
    }

    void resetPids()
    {
        pid_float_ = hotend::PidFloat<float>{hotend::KP, hotend::KI * hotend::CONTROL_PERIOD_S, hotend::KD / hotend::CONTROL_PERIOD_S};
        pid_fixed_ = hotend::PidFixed<int32_t>{hotend::KP_Q16, hotend::KI_Q24, hotend::KD_Q16};
    }

    ADC_HandleTypeDef hadc_{};
    hotend::PidFloat<float> pid_float_{hotend::KP, hotend::KI * hotend::CONTROL_PERIOD_S, hotend::KD / hotend::CONTROL_PERIOD_S};
    hotend::PidFixed<int32_t> pid_fixed_{hotend::KP_Q16, hotend::KI_Q24, hotend::KD_Q16};
    bool latched_ = false;  // the heater is cut and stays off until the count has been good for a second
    uint32_t good_ = 0;
    uint32_t sample_ = 0;
    bool integer_path_ = false;
    uint32_t pwm_off_us_ = 0;
    bool pwm_on_ = false;
    uint32_t next_us_ = 0;
};

}  // namespace hotend_loop
