#include "Platform.hpp"

#include "esp_system.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "StepOutput.hpp"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/usb_serial_jtag.h"
#include "soc/gpio_reg.h"
#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/assertion.hpp"

namespace vertex::platform
{

namespace
{

// DRIVER_ENABLE, active low (hardware §1.1).
constexpr gpio_num_t DRIVER_ENABLE_PIN = GPIO_NUM_8;
static_assert(DRIVER_ENABLE_PIN < 32, "the first of the two output registers");
constexpr uint32_t DRIVER_ENABLE_BIT = 1U << DRIVER_ENABLE_PIN;

// BED_HEATER and BED_THERM (hardware §1.1).
constexpr gpio_num_t BED_PIN = GPIO_NUM_38;
static_assert(BED_PIN >= 32, "the second of the two output registers");
constexpr uint32_t BED_BIT = 1U << (BED_PIN - 32);
constexpr adc_channel_t BED_CHANNEL = ADC_CHANNEL_0; // GPIO 1 on ADC1
constexpr int ADC_RAW_FULL = 4095;
constexpr int REFERENCE_MV = 3300; // the rail of the pull-up

// TMC_UART_TX and TMC_UART_RX (hardware §1.1).
constexpr gpio_num_t DRIVER_TX_PIN = GPIO_NUM_18;
constexpr gpio_num_t DRIVER_RX_PIN = GPIO_NUM_17;
constexpr uart_port_t DRIVER_UART = UART_NUM_1;
// 12,000 transactions without a fault on this board (phase 0 report, experiment 7A).
constexpr int DRIVER_BAUD = 115200;
// A datagram and its reply take about 2 ms at that rate.
constexpr TickType_t DRIVER_TIMEOUT = pdMS_TO_TICKS(20);

constexpr uint32_t TICK_HZ = 2000000; // time §1
constexpr uint32_t TICKS_PER_MS = TICK_HZ / 1000;
constexpr size_t SECTOR_SIZE = 4096;
constexpr size_t OUTPUT_LINE = 128;

} // namespace

void sleepOneTick()
{
    vTaskDelay(1);
}

void raiseStateTask()
{
    vTaskPrioritySet(nullptr, configMAX_PRIORITIES - 1);
}

// A register write, so nothing here is read through the flash cache. High is disabled.
void disableDriversNow()
{
    REG_WRITE(GPIO_OUT_W1TS_REG, DRIVER_ENABLE_BIT);
}

void bedHeaterOffNow()
{
    REG_WRITE(GPIO_OUT1_W1TC_REG, BED_BIT);
}

bool bedHeaterOnNow()
{
    return (REG_READ(GPIO_OUT1_REG) & BED_BIT) != 0;
}

core::Status BedGate::init()
{
    // The level before the direction, so the pin is never driven high.
    bedHeaterOffNow();
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << BED_PIN;
    config.mode = GPIO_MODE_OUTPUT;
    return gpio_config(&config) == ESP_OK ? core::Status::Ok : core::Status::IoError;
}

void BedGate::set(bool on)
{
    REG_WRITE(on ? GPIO_OUT1_W1TS_REG : GPIO_OUT1_W1TC_REG, BED_BIT);
}

void BedGate::off()
{
    bedHeaterOffNow();
}

core::Status BedSensor::init()
{
    adc_oneshot_unit_init_cfg_t unit{};
    unit.unit_id = ADC_UNIT_1;
    adc_oneshot_chan_cfg_t channel{};
    channel.atten = ADC_ATTEN_DB_12;
    channel.bitwidth = ADC_BITWIDTH_12;
    adc_cali_curve_fitting_config_t calibration{};
    calibration.unit_id = ADC_UNIT_1;
    calibration.chan = BED_CHANNEL;
    calibration.atten = ADC_ATTEN_DB_12;
    calibration.bitwidth = ADC_BITWIDTH_12;
    const bool ok = adc_oneshot_new_unit(&unit, &unit_) == ESP_OK &&
                    adc_oneshot_config_channel(unit_, BED_CHANNEL, &channel) == ESP_OK &&
                    adc_cali_create_scheme_curve_fitting(&calibration, &calibration_) == ESP_OK;
    return ok ? core::Status::Ok : core::Status::IoError;
}

core::Status BedSensor::read(uint16_t& count)
{
    int raw = 0;
    int mv = 0;
    // Without its calibration the reading means nothing: a failed read is a sensor fault.
    if (calibration_ == nullptr || adc_oneshot_read(unit_, BED_CHANNEL, &raw) != ESP_OK ||
        adc_cali_raw_to_voltage(calibration_, raw, &mv) != ESP_OK) {
        return core::Status::IoError;
    }
    const int scaled = mv * ADC_RAW_FULL / REFERENCE_MV;
    // A saturated converter says the voltage is over its range, not what it is.
    count = static_cast<uint16_t>(raw >= ADC_RAW_FULL || scaled > ADC_RAW_FULL ? ADC_RAW_FULL
                                  : scaled < 0                                 ? 0
                                                                               : scaled);
    return core::Status::Ok;
}

core::Status DriverEnable::init()
{
    // The level before the direction, so the pin is never driven to the enabled level.
    disableDriversNow();
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << DRIVER_ENABLE_PIN;
    config.mode = GPIO_MODE_OUTPUT;
    return gpio_config(&config) == ESP_OK ? core::Status::Ok : core::Status::IoError;
}

void DriverEnable::enable()
{
    REG_WRITE(GPIO_OUT_W1TC_REG, DRIVER_ENABLE_BIT);
    enabled_.store(true, std::memory_order_relaxed);
}

void DriverEnable::disable()
{
    disableDriversNow();
    enabled_.store(false, std::memory_order_relaxed);
}

namespace
{

// hardware §1.1, in the order of the axes. All in the first input register.
constexpr gpio_num_t END_STOP_PINS[core::AXIS_COUNT] = {GPIO_NUM_11, GPIO_NUM_12, GPIO_NUM_13};

} // namespace

core::Status EndStops::init(StepOutput& steps)
{
    steps_ = &steps;
    // Through a flash operation, as the abort it calls (ADR 0017).
    if (gpio_install_isr_service(ESP_INTR_FLAG_IRAM) != ESP_OK) {
        return core::Status::IoError;
    }
    for (const gpio_num_t pin : END_STOP_PINS) {
        gpio_config_t config{};
        config.pin_bit_mask = 1ULL << pin;
        config.mode = GPIO_MODE_INPUT;
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        if (gpio_config(&config) != ESP_OK ||
            gpio_set_intr_type(pin, GPIO_INTR_POSEDGE) != ESP_OK ||
            gpio_isr_handler_add(pin, onEdge, this) != ESP_OK || gpio_intr_disable(pin) != ESP_OK) {
            return core::Status::IoError;
        }
    }
    return core::Status::Ok;
}

bool EndStops::pressed(uint8_t axis) const
{
    return gpio_get_level(END_STOP_PINS[axis]) != 0;
}

void EndStops::arm(uint8_t axis)
{
    disarm();
    fired_.store(false, std::memory_order_release);
    armed_mask_.store(1U << END_STOP_PINS[axis], std::memory_order_release);
    VERTEX_ALWAYS_ASSERT(gpio_intr_enable(END_STOP_PINS[axis]) == ESP_OK);
    onEdge(this); // already pressed: no edge will come
}

void EndStops::disarm()
{
    for (const gpio_num_t pin : END_STOP_PINS) {
        (void)gpio_intr_disable(pin);
    }
    armed_mask_.store(0, std::memory_order_release);
}

// The level is read again, so that a spike shorter than the interrupt latency, or an edge latched
// before the arming, does not set a false reference.
void EndStops::onEdge(void* context)
{
    EndStops& stops = *static_cast<EndStops*>(context);
    if ((REG_READ(GPIO_IN_REG) & stops.armed_mask_.load(std::memory_order_acquire)) != 0) {
        stops.fired_.store(true, std::memory_order_release);
        stops.steps_->abort();
    }
}

core::Status DriverBus::init()
{
    uart_config_t config{};
    config.baud_rate = DRIVER_BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    // No transmit buffer: the datagrams fit the hardware FIFO.
    const bool ok = uart_driver_install(DRIVER_UART, 256, 0, 0, nullptr, 0) == ESP_OK &&
                    uart_param_config(DRIVER_UART, &config) == ESP_OK &&
                    uart_set_pin(DRIVER_UART, DRIVER_TX_PIN, DRIVER_RX_PIN, UART_PIN_NO_CHANGE,
                                 UART_PIN_NO_CHANGE) == ESP_OK;
    return ok ? core::Status::Ok : core::Status::IoError;
}

core::Status DriverBus::transfer(const uint8_t* request, size_t request_length, uint8_t* reply,
                                 size_t reply_length)
{
    // What a failed transfer left behind would be taken for the echo of this one.
    if (uart_flush_input(DRIVER_UART) != ESP_OK ||
        uart_write_bytes(DRIVER_UART, request, request_length) !=
            static_cast<int>(request_length)) {
        return core::Status::IoError;
    }
    // An echo that differs means the line did not carry what was sent.
    for (size_t i = 0; i < request_length; ++i) {
        uint8_t echo = 0;
        if (uart_read_bytes(DRIVER_UART, &echo, 1, DRIVER_TIMEOUT) != 1 || echo != request[i]) {
            return core::Status::IoError;
        }
    }
    if (reply_length == 0) {
        return core::Status::Ok;
    }
    const int read =
        uart_read_bytes(DRIVER_UART, reply, static_cast<uint32_t>(reply_length), DRIVER_TIMEOUT);
    return read == static_cast<int>(reply_length) ? core::Status::Ok : core::Status::IoError;
}

core::Status TickSource::init()
{
    gptimer_config_t config{};
    config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    config.direction = GPTIMER_COUNT_UP;
    config.resolution_hz = TICK_HZ;
    const bool ok = gptimer_new_timer(&config, &timer_) == ESP_OK &&
                    gptimer_enable(timer_) == ESP_OK && gptimer_start(timer_) == ESP_OK;
    return ok ? core::Status::Ok : core::Status::IoError;
}

core::Tick TickSource::now() const
{
    uint64_t count = 0;
    // Fails only without a timer, which init() reports.
    (void)gptimer_get_raw_count(timer_, &count);
    return core::Tick(count);
}

uint32_t TickSource::isrTick() const
{
    uint64_t count = 0;
    (void)gptimer_get_raw_count(timer_, &count); // in RAM: CONFIG_GPTIMER_CTRL_FUNC_IN_IRAM
    return static_cast<uint32_t>(count);
}

core::Status Console::init()
{
    usb_serial_jtag_driver_config_t config{};
    config.tx_buffer_size = 1024;
    config.rx_buffer_size = 256;
    return usb_serial_jtag_driver_install(&config) == ESP_OK ? core::Status::Ok
                                                             : core::Status::IoError;
}

bool Console::readLine(char* out, size_t capacity)
{
    char c = 0;
    while (usb_serial_jtag_read_bytes(&c, 1, 0) == 1) {
        const core::Line line = line_.push(c, out, capacity);
        if (line == core::Line::Ready) {
            return true;
        }
        if (line == core::Line::TooLong) {
            writeLine("!! line too long"); // a sender waits for an answer to every command
        }
    }
    return false;
}

void Console::writeLine(const char* text)
{
    char buffer[OUTPUT_LINE];
    size_t length = 0;
    while (text[length] != '\0' && length < OUTPUT_LINE - 1) {
        buffer[length] = text[length];
        ++length;
    }
    buffer[length++] = '\n';
    // No wait: with no host reading, the text is dropped (hal IConsole).
    (void)usb_serial_jtag_write_bytes(buffer, length, 0);
}

core::Status Watchdog::start(core::Ticks timeout)
{
    VERTEX_ALWAYS_ASSERT(timeout.count() > 0);
    if (started_) {
        return core::Status::AlreadyStarted;
    }
    esp_task_wdt_config_t config{};
    // Rounded up: a timeout shorter than asked would reset a healthy board.
    config.timeout_ms =
        timeout.count() / TICKS_PER_MS + (timeout.count() % TICKS_PER_MS != 0 ? 1U : 0U);
    config.idle_core_mask = (1U << portNUM_PROCESSORS) - 1U;
    config.trigger_panic = true;
    // ESP-IDF has started it already (CONFIG_ESP_TASK_WDT_INIT).
    if (esp_task_wdt_reconfigure(&config) != ESP_OK || esp_task_wdt_add(nullptr) != ESP_OK) {
        return core::Status::IoError;
    }
    started_ = true;
    return core::Status::Ok;
}

void Watchdog::feed()
{
    // Fails only from a task that is not watched, and then the timeout is the answer.
    (void)esp_task_wdt_reset();
}

void BoardReset::reset()
{
    esp_restart();
}

core::Status BlobStore::init(const char* label)
{
    partition_ =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, label);
    if (partition_ == nullptr || partition_->size < hal::BLOB_COPY_COUNT * SECTOR_SIZE) {
        partition_ = nullptr;
        return core::Status::IoError;
    }
    return core::Status::Ok;
}

core::Status BlobStore::read(uint8_t copy, uint8_t* out, size_t size)
{
    VERTEX_ALWAYS_ASSERT(copy < hal::BLOB_COPY_COUNT);
    if (partition_ == nullptr || size > SECTOR_SIZE) {
        return core::Status::IoError;
    }
    return esp_partition_read(partition_, copy * SECTOR_SIZE, out, size) == ESP_OK
               ? core::Status::Ok
               : core::Status::IoError;
}

core::Status Flash::init(const char* label)
{
    partition_ =
        esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, label);
    return partition_ == nullptr ? core::Status::IoError : core::Status::Ok;
}

core::Status Flash::erase(uint32_t sector)
{
    const size_t offset = static_cast<size_t>(sector) * hal::FLASH_SECTOR_BYTES;
    if (partition_ == nullptr || offset + hal::FLASH_SECTOR_BYTES > partition_->size) {
        return core::Status::IoError;
    }
    return esp_partition_erase_range(partition_, offset, hal::FLASH_SECTOR_BYTES) == ESP_OK
               ? core::Status::Ok
               : core::Status::IoError;
}

core::Status Flash::write(uint32_t offset, const uint8_t* data, size_t size)
{
    if (partition_ == nullptr) {
        return core::Status::IoError;
    }
    return esp_partition_write(partition_, offset, data, size) == ESP_OK ? core::Status::Ok
                                                                         : core::Status::IoError;
}

} // namespace vertex::platform
