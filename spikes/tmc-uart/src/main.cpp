// TMC2209 UART protocol (experiment 7A of issue #12). Throwaway.
//
// The three drivers share one wire: GPIO 18 (TX, through 1 kOhm) and GPIO 17 (RX, direct) to
// PDN_UART (hardware.md 1.1). The transmitter's own bytes come back on RX, so every datagram is
// read together with its echo. DRIVER_ENABLE (GPIO 8, active low) is held high from the first
// instruction: the driver outputs stay off and the motors are free, whatever is written.
//
// The TMC2209 does not answer without VM, so the motor supply (VM) must be on while this runs.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace
{

constexpr gpio_num_t PIN_ENABLE = GPIO_NUM_8;
constexpr gpio_num_t PIN_TX = GPIO_NUM_18;
constexpr gpio_num_t PIN_RX = GPIO_NUM_17;
constexpr uart_port_t PORT = UART_NUM_1;

constexpr uint8_t REG_GCONF = 0x00;
constexpr uint8_t REG_GSTAT = 0x01;
constexpr uint8_t REG_IFCNT = 0x02;
constexpr uint8_t REG_IOIN = 0x06;
constexpr uint8_t REG_CHOPCONF = 0x6C;
constexpr uint8_t REG_DRV_STATUS = 0x6F;
constexpr uint8_t REG_PWMCONF = 0x70;
constexpr uint8_t TMC2209_VERSION = 0x21;

constexpr uint32_t TRANSACTIONS_PER_DRIVER = 1000;  // iterations of four transactions each

void delayMs(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

// CRC-8 of the TMC datagrams (polynomial 0x07, bits taken least significant first), as in the
// datasheet's reference code.
uint8_t crc8(const uint8_t* data, size_t n)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        uint8_t byte = data[i];
        for (int j = 0; j < 8; ++j) {
            if (((crc >> 7) ^ (byte & 1U)) != 0) {
                crc = static_cast<uint8_t>((crc << 1) ^ 0x07U);
            } else {
                crc = static_cast<uint8_t>(crc << 1);
            }
            byte = static_cast<uint8_t>(byte >> 1);
        }
    }
    return crc;
}

enum class Err : uint8_t
{
    None,
    NoEcho,      // nothing came back, not even the transmitter's own bytes: the wiring
    NoReply,     // the echo arrived and the driver stayed silent
    ShortReply,  // part of a reply
    BadCrc,
    BadHeader,   // sync, master address or register of the reply is wrong
    BadEcho,     // the echo differs from what was sent
};

const char* errName(Err e)
{
    switch (e) {
        case Err::None: return "none";
        case Err::NoEcho: return "no echo";
        case Err::NoReply: return "no reply";
        case Err::ShortReply: return "short reply";
        case Err::BadCrc: return "bad crc";
        case Err::BadHeader: return "bad header";
        case Err::BadEcho: return "bad echo";
        default: return "?";
    }
}

struct Latency
{
    uint32_t n = 0;
    uint32_t min_us = 0xFFFFFFFFU;
    uint32_t max_us = 0;
    uint64_t sum_us = 0;
    void add(uint32_t us)
    {
        ++n;
        sum_us += us;
        min_us = us < min_us ? us : min_us;
        max_us = us > max_us ? us : max_us;
    }
};

// Raw bytes of the first few failed reads, to see what is on the wire.
uint32_t g_dump_left = 20;

void dump(const char* what, const uint8_t* tx, int tn, const uint8_t* rx, int n)
{
    if (g_dump_left == 0) {
        return;
    }
    --g_dump_left;
    std::printf("RAW %s: sent", what);
    for (int i = 0; i < tn; ++i) {
        std::printf(" %02X", tx[i]);
    }
    std::printf(", received %d:", n);
    for (int i = 0; i < n; ++i) {
        std::printf(" %02X", rx[i]);
    }
    std::printf("\n");
}

Err readReg(uint8_t addr, uint8_t reg, uint32_t& value, Latency* latency)
{
    uint8_t tx[4] = {0x05, addr, reg, 0};
    tx[3] = crc8(tx, 3);
    uint8_t rx[12];
    uart_flush_input(PORT);
    uart_write_bytes(PORT, tx, sizeof tx);
    uart_wait_tx_done(PORT, pdMS_TO_TICKS(20));
    const int64_t t0 = esp_timer_get_time();
    const int n = uart_read_bytes(PORT, rx, sizeof rx, pdMS_TO_TICKS(15));
    const uint32_t us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    if (n < 4) {
        dump("no echo", tx, sizeof tx, rx, n);
        return Err::NoEcho;
    }
    if (std::memcmp(rx, tx, sizeof tx) != 0) {
        dump("bad echo", tx, sizeof tx, rx, n);
        return Err::BadEcho;
    }
    if (n == 4) {
        dump("no reply", tx, sizeof tx, rx, n);
        return Err::NoReply;
    }
    if (n < 12) {
        dump("short reply", tx, sizeof tx, rx, n);
        return Err::ShortReply;
    }
    if (rx[4] != 0x05 || rx[5] != 0xFF || rx[6] != reg) {
        dump("bad header", tx, sizeof tx, rx, n);
        return Err::BadHeader;
    }
    if (crc8(rx + 4, 7) != rx[11]) {
        dump("bad crc", tx, sizeof tx, rx, n);
        return Err::BadCrc;
    }
    value = (static_cast<uint32_t>(rx[7]) << 24) | (static_cast<uint32_t>(rx[8]) << 16) |
            (static_cast<uint32_t>(rx[9]) << 8) | rx[10];
    if (latency != nullptr) {
        latency->add(us);
    }
    return Err::None;
}

// `bad_crc` sends a corrupted checksum on purpose.
Err writeReg(uint8_t addr, uint8_t reg, uint32_t value, bool bad_crc = false)
{
    uint8_t tx[8] = {0x05, addr, static_cast<uint8_t>(reg | 0x80U), static_cast<uint8_t>(value >> 24),
                     static_cast<uint8_t>(value >> 16), static_cast<uint8_t>(value >> 8),
                     static_cast<uint8_t>(value), 0};
    tx[7] = static_cast<uint8_t>(crc8(tx, 7) ^ (bad_crc ? 0x5AU : 0U));
    uint8_t rx[8];
    uart_flush_input(PORT);
    uart_write_bytes(PORT, tx, sizeof tx);
    uart_wait_tx_done(PORT, pdMS_TO_TICKS(20));
    const int n = uart_read_bytes(PORT, rx, sizeof rx, pdMS_TO_TICKS(10));
    if (n < static_cast<int>(sizeof tx)) {
        return Err::NoEcho;
    }
    return std::memcmp(rx, tx, sizeof tx) == 0 ? Err::None : Err::BadEcho;
}

void setBaud(uint32_t baud)
{
    uart_set_baudrate(PORT, baud);
    delayMs(5);
    uart_flush_input(PORT);
}

struct Counts
{
    uint32_t transactions = 0;
    uint32_t no_echo = 0;
    uint32_t no_reply = 0;
    uint32_t short_reply = 0;
    uint32_t bad_crc = 0;
    uint32_t bad_header = 0;
    uint32_t bad_echo = 0;
    uint32_t wrong_version = 0;
    uint32_t readback_mismatch = 0;
    uint32_t ifcnt_wrong = 0;
};

void tally(Counts& c, Err e)
{
    ++c.transactions;
    switch (e) {
        case Err::None: break;
        case Err::NoEcho: ++c.no_echo; break;
        case Err::NoReply: ++c.no_reply; break;
        case Err::ShortReply: ++c.short_reply; break;
        case Err::BadCrc: ++c.bad_crc; break;
        case Err::BadHeader: ++c.bad_header; break;
        case Err::BadEcho: ++c.bad_echo; break;
    }
}

bool g_present[4];

void scan()
{
    std::printf("== 1. scan of addresses 0 to 3 (IOIN, version byte must be 0x%02X)\n", TMC2209_VERSION);
    // Several baud rates: the driver detects the rate from the sync byte, but the first run showed
    // the wire is not as the datasheet draws it, so every failure dumps its bytes.
    const uint32_t scan_bauds[] = {115200, 9600, 57600, 250000};
    for (const uint32_t baud : scan_bauds) {
        setBaud(baud);
        g_dump_left = 6;
        for (uint8_t addr = 0; addr < 4; ++addr) {
            uint32_t ioin = 0;
            const Err e = readReg(addr, REG_IOIN, ioin, nullptr);
            if (e == Err::None && (ioin >> 24) == TMC2209_VERSION) {
                g_present[addr] = true;
            }
            std::printf("SCAN %" PRIu32 " baud addr %u: %s", baud, static_cast<unsigned>(addr), errName(e));
            if (e == Err::None) {
                std::printf(" IOIN 0x%08" PRIX32, ioin);
            }
            std::printf("\n");
        }
    }
    setBaud(115200);
}

// Items 2 and 3: registers, read-back, IFCNT and a datagram with a wrong CRC.
void functional(uint8_t addr)
{
    uint32_t gconf = 0;
    uint32_t chop = 0;
    uint32_t pwm = 0;
    uint32_t drv = 0;
    uint32_t gstat = 0;
    uint32_t if0 = 0;
    uint32_t if1 = 0;
    uint32_t back = 0;
    const Err e1 = readReg(addr, REG_GCONF, gconf, nullptr);
    const Err e2 = readReg(addr, REG_CHOPCONF, chop, nullptr);
    const Err e3 = readReg(addr, REG_PWMCONF, pwm, nullptr);
    const Err e4 = readReg(addr, REG_DRV_STATUS, drv, nullptr);
    const Err e5 = readReg(addr, REG_GSTAT, gstat, nullptr);
    std::printf("FUNC addr %u: GCONF %s 0x%08" PRIX32 ", CHOPCONF %s 0x%08" PRIX32 ", PWMCONF %s 0x%08" PRIX32
                ", DRV_STATUS %s 0x%08" PRIX32 ", GSTAT %s 0x%" PRIX32 "\n",
                static_cast<unsigned>(addr), errName(e1), gconf, errName(e2), chop, errName(e3), pwm, errName(e4), drv,
                errName(e5), gstat);

    // A write that is accepted raises IFCNT by one and reads back; one with a wrong CRC does neither.
    (void)readReg(addr, REG_IFCNT, if0, nullptr);
    const uint32_t changed = pwm ^ 0x1U;
    const Err w = writeReg(addr, REG_PWMCONF, changed);
    (void)readReg(addr, REG_IFCNT, if1, nullptr);
    const Err r = readReg(addr, REG_PWMCONF, back, nullptr);
    std::printf("FUNC addr %u: write PWMCONF %s, IFCNT %" PRIu32 " -> %" PRIu32 " (expect +1), read back 0x%08" PRIX32
                " %s\n",
                static_cast<unsigned>(addr), errName(w), if0, if1, back, back == changed && r == Err::None ? "ok" : "MISMATCH");

    (void)readReg(addr, REG_IFCNT, if0, nullptr);
    const Err bad = writeReg(addr, REG_PWMCONF, pwm, true);
    delayMs(5);
    (void)readReg(addr, REG_IFCNT, if1, nullptr);
    (void)readReg(addr, REG_PWMCONF, back, nullptr);
    std::printf("FUNC addr %u: wrong-CRC write sent %s, IFCNT %" PRIu32 " -> %" PRIu32 " (expect equal), PWMCONF 0x%08"
                PRIX32 " (expect 0x%08" PRIX32 ") %s\n",
                static_cast<unsigned>(addr), errName(bad), if0, if1, back, changed,
                if0 == if1 && back == changed ? "ok" : "WRONG: the driver accepted it");
    (void)writeReg(addr, REG_PWMCONF, pwm);  // restore
}

// Item 4: reliability and latency at one baud rate.
Counts reliability(uint32_t baud, Latency& latency)
{
    Counts c;
    for (uint8_t addr = 0; addr < 4; ++addr) {
        if (!g_present[addr]) {
            continue;
        }
        uint32_t original = 0;
        (void)readReg(addr, REG_PWMCONF, original, nullptr);
        uint32_t ifcnt_prev = 0;
        bool have_prev = false;
        for (uint32_t i = 0; i < TRANSACTIONS_PER_DRIVER; ++i) {
            uint32_t v = 0;
            Err e = readReg(addr, REG_IOIN, v, &latency);
            tally(c, e);
            if (e == Err::None && (v >> 24) != TMC2209_VERSION) {
                ++c.wrong_version;
            }
            const uint32_t value = original ^ ((i & 1U) != 0 ? 0U : 1U);
            e = writeReg(addr, REG_PWMCONF, value);
            tally(c, e);
            e = readReg(addr, REG_PWMCONF, v, &latency);
            tally(c, e);
            if (e == Err::None && v != value) {
                ++c.readback_mismatch;
            }
            e = readReg(addr, REG_IFCNT, v, &latency);
            tally(c, e);
            if (e == Err::None) {
                if (have_prev && ((v - ifcnt_prev) & 0xFFU) != 1U) {
                    ++c.ifcnt_wrong;
                }
                ifcnt_prev = v;
                have_prev = true;
            }
        }
        (void)writeReg(addr, REG_PWMCONF, original);
    }
    std::printf("REL baud %" PRIu32 ": %" PRIu32 " transactions, no echo %" PRIu32 ", no reply %" PRIu32 ", short %" PRIu32
                ", bad crc %" PRIu32 ", bad header %" PRIu32 ", bad echo %" PRIu32 ", wrong version %" PRIu32
                ", read-back mismatch %" PRIu32 ", IFCNT not +1 %" PRIu32 "\n",
                baud, c.transactions, c.no_echo, c.no_reply, c.short_reply, c.bad_crc, c.bad_header, c.bad_echo,
                c.wrong_version, c.readback_mismatch, c.ifcnt_wrong);
    if (latency.n > 0) {
        std::printf("REL baud %" PRIu32 ": reply wait after the echo min %" PRIu32 " mean %" PRIu64 " max %" PRIu32
                    " us over %" PRIu32 " reads\n",
                    baud, latency.min_us, latency.sum_us / latency.n, latency.max_us, latency.n);
    }
    return c;
}

void run()
{
    std::printf("TMC2209 UART, DRIVER_ENABLE held high, the motor supply (VM) must be on\n");
    scan();
    bool any = false;
    for (uint8_t addr = 0; addr < 4; ++addr) {
        any = any || g_present[addr];
    }
    if (!any) {
        std::printf("FATAL no TMC2209 answered (VM off? wiring? addresses?)\n");
        return;
    }
    std::printf("== 2 and 3. registers, read-back, IFCNT and a wrong CRC\n");
    for (uint8_t addr = 0; addr < 4; ++addr) {
        if (g_present[addr]) {
            functional(addr);
        }
    }
    std::printf("== 4. reliability, %" PRIu32 " iterations of four transactions per driver\n", TRANSACTIONS_PER_DRIVER);
    uint32_t bad_total = 0;
    const uint32_t bauds[] = {115200, 250000, 500000};
    for (const uint32_t baud : bauds) {
        setBaud(baud);
        Latency latency;
        const Counts c = reliability(baud, latency);
        bad_total += c.no_echo + c.no_reply + c.short_reply + c.bad_crc + c.bad_header + c.bad_echo + c.wrong_version +
                     c.readback_mismatch + c.ifcnt_wrong;
    }
    setBaud(115200);
    std::printf("SUMMARY 7A: %" PRIu32 " faulty transactions in all\n", bad_total);
}

}  // namespace

extern "C" void app_main()
{
    // The enable line first: high keeps the outputs of the drivers off.
    gpio_config_t en = {};
    en.pin_bit_mask = 1ULL << PIN_ENABLE;
    en.mode = GPIO_MODE_OUTPUT;
    gpio_config(&en);
    gpio_set_level(PIN_ENABLE, 1);

    uart_config_t config = {};
    config.baud_rate = 115200;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 0, 0, nullptr, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(PORT, PIN_TX, PIN_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    delayMs(2500);  // lets the host open the console
    run();
    for (;;) {
        gpio_set_level(PIN_ENABLE, 1);
        delayMs(1000);
    }
}
