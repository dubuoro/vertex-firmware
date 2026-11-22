// Print from SD under motion with an upload running (issue #23). Throwaway.
//
// SD_MODE 1 (env `latency`): the latency of the SD card on SPI with FatFS, in three phases: a
// sequential write (what an upload does), a sequential read in 4 KB blocks (what a job reader
// does), and the reader paced at a print's byte rate while a writer fills a second file at full
// speed (the upload to the card during a print). Every call is timed.
// SD_MODE 2 (env `parse`): throughput of a G-code line parser, with no card.
//
// No motors, no step stream: this measures the card and the parser, not the machine.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sys/stat.h>
#include <unistd.h>

#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdmmc_cmd.h"

namespace
{

void delayMs(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

#if SD_MODE == 1

constexpr gpio_num_t PIN_SCK = GPIO_NUM_39;
constexpr gpio_num_t PIN_MISO = GPIO_NUM_40;
constexpr gpio_num_t PIN_MOSI = GPIO_NUM_41;
constexpr gpio_num_t PIN_CS = GPIO_NUM_42;
#ifndef SD_FREQ_KHZ
#define SD_FREQ_KHZ 20000
#endif

// Phases to run (bit mask): 1 write, 2 read, 4 paced read with a writer. SD_WRITER_GAP_MS is the
// pause the writer takes after each block (0: back to back).
#ifndef SD_PHASES
#define SD_PHASES 7
#endif
#ifndef SD_WRITER_GAP_MS
#define SD_WRITER_GAP_MS 0
#endif

constexpr size_t READ_BLOCK = 4096;
constexpr size_t WRITE_BLOCK = 16384;
constexpr uint32_t FILE_MB = 48;
constexpr uint32_t READ_PHASE_S = 120;
constexpr uint32_t MIXED_PHASE_S = 180;
// A print at R: 10,000 lines/s of about 30 bytes.
constexpr uint32_t PRINT_BYTES_PER_S = 300000;

// Latency histogram: bucket k holds calls that took [2^k, 2^(k+1)) microseconds.
struct Hist
{
    uint32_t bucket[26] = {};
    uint32_t n = 0;
    uint32_t max_us = 0;
    uint64_t sum_us = 0;
    uint32_t over_10ms = 0;
    uint32_t over_100ms = 0;
    uint32_t slow_us[12] = {};  // the first calls over 20 ms
    uint32_t slow_at_s[12] = {};
    uint32_t slow_n = 0;
};

void record(Hist& h, uint32_t us, uint32_t at_s)
{
    const uint32_t v = us == 0 ? 1U : us;
    uint32_t k = 31U - static_cast<uint32_t>(__builtin_clz(v));
    if (k > 25U) {
        k = 25U;
    }
    ++h.bucket[k];
    ++h.n;
    h.sum_us += us;
    if (us > h.max_us) {
        h.max_us = us;
    }
    if (us > 10000U) {
        ++h.over_10ms;
    }
    if (us > 100000U) {
        ++h.over_100ms;
    }
    if (us > 20000U && h.slow_n < 12U) {
        h.slow_us[h.slow_n] = us;
        h.slow_at_s[h.slow_n] = at_s;
        ++h.slow_n;
    }
}

// The upper edge of the bucket the quantile falls in (an upper bound, in microseconds).
uint32_t quantile(const Hist& h, uint32_t per_thousand)
{
    const uint64_t target = (static_cast<uint64_t>(h.n) * per_thousand + 999U) / 1000U;
    uint64_t seen = 0;
    for (uint32_t k = 0; k < 26U; ++k) {
        seen += h.bucket[k];
        if (seen >= target) {
            return 1U << (k + 1U);
        }
    }
    return h.max_us;
}

void report(const char* name, const Hist& h)
{
    if (h.n == 0) {
        std::printf("LAT %s: no calls\n", name);
        return;
    }
    std::printf("LAT %s: n=%" PRIu32 " mean=%" PRIu64 " p50<=%" PRIu32 " p99<=%" PRIu32 " p99.9<=%" PRIu32
                " max=%" PRIu32 " us, over 10 ms: %" PRIu32 ", over 100 ms: %" PRIu32 "\n",
                name, h.n, h.sum_us / h.n, quantile(h, 500), quantile(h, 990), quantile(h, 999), h.max_us,
                h.over_10ms, h.over_100ms);
    for (uint32_t i = 0; i < h.slow_n; ++i) {
        std::printf("LAT %s: slow call %" PRIu32 " us at %" PRIu32 " s\n", name, h.slow_us[i], h.slow_at_s[i]);
    }
}

uint32_t nowS(int64_t t0)
{
    return static_cast<uint32_t>((esp_timer_get_time() - t0) / 1000000);
}

uint8_t g_wbuf[WRITE_BLOCK];
uint8_t g_rbuf[READ_BLOCK];

void fillLines(uint8_t* buf, size_t n, unsigned& seed)
{
    // Text that looks like the G-code of a curve, so that the card sees real-looking data.
    size_t i = 0;
    while (i + 48 < n) {
        seed = seed * 1664525U + 1013904223U;
        const int len = std::snprintf(reinterpret_cast<char*>(buf + i), 48, "G1 X%u.%03u Y%u.%03u E%u.%05u F9000\n",
                                      (seed >> 8) % 200U, seed % 1000U, (seed >> 4) % 200U, (seed >> 12) % 1000U,
                                      (seed >> 16) % 10U, (seed >> 3) % 100000U);
        i += static_cast<size_t>(len);
    }
    std::memset(buf + i, '\n', n - i);
}

struct Mixed
{
    const char* path = nullptr;
    volatile bool stop = false;
    volatile bool done = false;
    Hist hist;
    volatile uint64_t bytes = 0;
    volatile uint64_t reader_bytes = 0;
    volatile uint32_t reader_reads = 0;
    volatile int64_t reader_last_us = 0;
    int64_t t0 = 0;
};

void writerTask(void* arg)
{
    Mixed* m = static_cast<Mixed*>(arg);
    unsigned seed = 12345;
    while (!m->stop) {
        FILE* f = std::fopen(m->path, "wb");
        if (f == nullptr) {
            break;
        }
        for (uint32_t i = 0; i < (FILE_MB * 1024U * 1024U) / WRITE_BLOCK && !m->stop; ++i) {
            fillLines(g_wbuf, sizeof g_wbuf, seed);
            const int64_t t = esp_timer_get_time();
            const size_t n = std::fwrite(g_wbuf, 1, WRITE_BLOCK, f);
            record(m->hist, static_cast<uint32_t>(esp_timer_get_time() - t), nowS(m->t0));
            m->bytes = m->bytes + n;
            if (n != WRITE_BLOCK) {
                m->stop = true;
            }
            if (SD_WRITER_GAP_MS > 0) {
                vTaskDelay(pdMS_TO_TICKS(SD_WRITER_GAP_MS));
            }
        }
        std::fclose(f);
        std::remove(m->path);
    }
    m->done = true;
    vTaskDelete(nullptr);
}

// Prints progress every 10 s and ends the phase: a reader that is starved by the writer cannot.
void monitorTask(void* arg)
{
    Mixed* m = static_cast<Mixed*>(arg);
    uint64_t last_r = 0;
    uint64_t last_w = 0;
    while (!m->done) {
        delayMs(10000);
        const uint64_t r = m->reader_bytes;
        const uint64_t w = m->bytes;
        const int64_t since = (esp_timer_get_time() - m->reader_last_us) / 1000;
        std::printf("MIX %" PRIu32 " s: reader %" PRIu64 " KB/s, writer %" PRIu64 " KB/s, last read finished %" PRId64
                    " ms ago\n",
                    nowS(m->t0), (r - last_r) / 10240U, (w - last_w) / 10240U, since);
        last_r = r;
        last_w = w;
        if (nowS(m->t0) >= MIXED_PHASE_S) {
            m->stop = true;
        }
    }
    vTaskDelete(nullptr);
}

bool mountCard(sdmmc_card_t** card)
{
    spi_bus_config_t bus = {};
    bus.mosi_io_num = PIN_MOSI;
    bus.miso_io_num = PIN_MISO;
    bus.sclk_io_num = PIN_SCK;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = 4096;
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
        std::printf("FATAL spi_bus_initialize failed\n");
        return false;
    }
    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI2_HOST;
    host.max_freq_khz = SD_FREQ_KHZ;
    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = PIN_CS;
    slot.host_id = SPI2_HOST;
    esp_vfs_fat_mount_config_t mount = {};
    mount.format_if_mount_failed = false;
    mount.max_files = 4;
    mount.allocation_unit_size = 16 * 1024;
    const esp_err_t err = esp_vfs_fat_sdspi_mount("/sd", &host, &slot, &mount, card);
    if (err != ESP_OK) {
        std::printf("FATAL mount failed: 0x%x (no card, wiring, or not FAT)\n", static_cast<unsigned>(err));
        return false;
    }
    return true;
}

void runLatency()
{
    sdmmc_card_t* card = nullptr;
    if (!mountCard(&card)) {
        return;
    }
    std::printf("CARD spi clock %d kHz\n", SD_FREQ_KHZ);
    sdmmc_card_print_info(stdout, card);
    uint64_t total = 0;
    uint64_t freeb = 0;
    if (esp_vfs_fat_info("/sd", &total, &freeb) == ESP_OK) {
        std::printf("CARD FAT total %" PRIu64 " MB, free %" PRIu64 " MB\n", total >> 20, freeb >> 20);
        if ((freeb >> 20) < 2U * FILE_MB + 16U) {
            std::printf("FATAL not enough free space for the test files\n");
            return;
        }
    }

    // Phase 1: sequential writes, with an fsync every 1 MB timed apart.
    if ((SD_PHASES & 1) != 0) {
        Hist wr;
        Hist sy;
        FILE* f = std::fopen("/sd/test.gco", "wb");
        if (f == nullptr) {
            std::printf("FATAL cannot create /sd/test.gco\n");
            return;
        }
        unsigned seed = 1;
        const int64_t t0 = esp_timer_get_time();
        for (uint32_t i = 0; i < (FILE_MB * 1024U * 1024U) / WRITE_BLOCK; ++i) {
            fillLines(g_wbuf, sizeof g_wbuf, seed);
            const int64_t t = esp_timer_get_time();
            (void)std::fwrite(g_wbuf, 1, WRITE_BLOCK, f);
            record(wr, static_cast<uint32_t>(esp_timer_get_time() - t), nowS(t0));
            if (i % 64U == 63U) {
                const int64_t ts = esp_timer_get_time();
                std::fflush(f);
                fsync(fileno(f));
                record(sy, static_cast<uint32_t>(esp_timer_get_time() - ts), nowS(t0));
            }
        }
        std::fclose(f);
        const int64_t dt = esp_timer_get_time() - t0;
        std::printf("PHASE write %" PRIu32 " MB in %" PRId64 " ms = %" PRId64 " KB/s\n", FILE_MB, dt / 1000,
                    (static_cast<int64_t>(FILE_MB) * 1024 * 1000000) / dt);
        report("write_16KB", wr);
        report("fsync_per_1MB", sy);
    }

    // Phase 2: sequential reads of the file in 4 KB blocks, as fast as the card goes.
    if ((SD_PHASES & 2) != 0) {
        Hist rd;
        uint64_t bytes = 0;
        const int64_t t0 = esp_timer_get_time();
        while (nowS(t0) < READ_PHASE_S) {
            FILE* f = std::fopen("/sd/test.gco", "rb");
            if (f == nullptr) {
                break;
            }
            for (;;) {
                const int64_t t = esp_timer_get_time();
                const size_t n = std::fread(g_rbuf, 1, READ_BLOCK, f);
                record(rd, static_cast<uint32_t>(esp_timer_get_time() - t), nowS(t0));
                bytes += n;
                if (n < READ_BLOCK) {
                    break;
                }
            }
            std::fclose(f);
        }
        const int64_t dt = esp_timer_get_time() - t0;
        std::printf("PHASE read %" PRIu64 " MB in %" PRId64 " ms = %" PRId64 " KB/s\n", bytes >> 20, dt / 1000,
                    static_cast<int64_t>(bytes / 1024) * 1000000 / dt);
        report("read_4KB_flat_out", rd);
    }

    // Phase 3: a reader paced at a print's byte rate, with a writer filling a second file at full
    // speed on the other core.
    if ((SD_PHASES & 4) != 0) {
        Mixed m;
        m.path = "/sd/upload.bin";
        m.t0 = esp_timer_get_time();
        m.reader_last_us = esp_timer_get_time();
        xTaskCreatePinnedToCore(writerTask, "writer", 6144, &m, 3, nullptr, 0);
        xTaskCreatePinnedToCore(monitorTask, "monitor", 4096, &m, 5, nullptr, 1);
        Hist rd;
        uint64_t bytes = 0;
        FILE* f = std::fopen("/sd/test.gco", "rb");
        const int64_t period_us = static_cast<int64_t>(READ_BLOCK) * 1000000 / PRINT_BYTES_PER_S;
        int64_t next = esp_timer_get_time();
        while (f != nullptr && !m.stop) {
            const int64_t t = esp_timer_get_time();
            size_t n = std::fread(g_rbuf, 1, READ_BLOCK, f);
            m.reader_last_us = esp_timer_get_time();
            record(rd, static_cast<uint32_t>(m.reader_last_us - t), nowS(m.t0));
            bytes += n;
            m.reader_bytes = bytes;
            m.reader_reads = m.reader_reads + 1U;
            if (n < READ_BLOCK) {
                std::rewind(f);
            }
            next += period_us;
            const int64_t wait = next - esp_timer_get_time();
            if (wait > 1000) {
                vTaskDelay(pdMS_TO_TICKS(static_cast<uint32_t>(wait / 1000)));
            } else if (wait < -200000) {
                next = esp_timer_get_time();  // fell far behind: the reads were stalled
            }
        }
        m.stop = true;
        while (!m.done) {
            delayMs(50);
        }
        if (f != nullptr) {
            std::fclose(f);
        }
        const int64_t dt = esp_timer_get_time() - m.t0;
        std::printf("PHASE mixed %" PRId64 " s: reader %" PRIu64 " KB/s (target %" PRIu32 "), writer %" PRIu64 " KB/s\n",
                    dt / 1000000, bytes / 1024 * 1000000 / static_cast<uint64_t>(dt), PRINT_BYTES_PER_S / 1024U,
                    m.bytes / 1024 * 1000000 / static_cast<uint64_t>(dt));
        report("read_4KB_paced_with_writer", rd);
        report("write_16KB_during_reads", m.hist);
    }
    std::printf("SUMMARY done\n");
}

#else  // SD_MODE == 2

// A G-code parser for G0/G1 lines (X Y Z E F), integer and float arithmetic only, no double.
struct Segment
{
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
    float e = 0.0F;
    float f = 0.0F;
    uint8_t mask = 0;  // bit per word present: X Y Z E F
};

const float POW10[] = {1.0F, 10.0F, 100.0F, 1000.0F, 10000.0F, 100000.0F, 1000000.0F};

// Parses a decimal number at `p`; returns the first character after it.
inline const char* parseNumber(const char* p, float& out)
{
    bool neg = false;
    if (*p == '-') {
        neg = true;
        ++p;
    } else if (*p == '+') {
        ++p;
    }
    uint32_t mantissa = 0;
    uint32_t decimals = 0;
    bool frac = false;
    for (;; ++p) {
        const char c = *p;
        if (c >= '0' && c <= '9') {
            if (mantissa < 100000000U) {
                mantissa = mantissa * 10U + static_cast<uint32_t>(c - '0');
                decimals += frac ? 1U : 0U;
            }
        } else if (c == '.' && !frac) {
            frac = true;
        } else {
            break;
        }
    }
    if (decimals > 6U) {
        decimals = 6U;
    }
    const float v = static_cast<float>(mantissa) / POW10[decimals];
    out = neg ? -v : v;
    return p;
}

// Returns false for a line that is not a G0/G1 move (comment, other command).
bool parseLine(const char* p, const char* end, Segment& seg)
{
    while (p < end && (*p == ' ' || *p == '\t')) {
        ++p;
    }
    if (p >= end || (*p != 'G' && *p != 'g')) {
        return false;
    }
    ++p;
    if (p >= end || (*p != '0' && *p != '1') || (p + 1 < end && p[1] >= '0' && p[1] <= '9')) {
        return false;
    }
    ++p;
    seg.mask = 0;
    while (p < end && *p != ';') {
        const char c = *p++;
        float v = 0.0F;
        switch (c) {
            case 'X': case 'x': p = parseNumber(p, v); seg.x = v; seg.mask |= 1U; break;
            case 'Y': case 'y': p = parseNumber(p, v); seg.y = v; seg.mask |= 2U; break;
            case 'Z': case 'z': p = parseNumber(p, v); seg.z = v; seg.mask |= 4U; break;
            case 'E': case 'e': p = parseNumber(p, v); seg.e = v; seg.mask |= 8U; break;
            case 'F': case 'f': p = parseNumber(p, v); seg.f = v; seg.mask |= 16U; break;
            default: break;
        }
    }
    return seg.mask != 0;
}

constexpr size_t BUF_BYTES = 32768;
char g_text[BUF_BYTES];
size_t g_text_len = 0;
size_t g_text_lines = 0;

void makeText(uint32_t flavour)
{
    // flavour 0: absolute coordinates with 3 decimals; 1: short curve segments with a fifth
    // decimal on E; 2: terse lines such as "G1 X1.5 Y2".
    unsigned seed = 99;
    size_t i = 0;
    g_text_lines = 0;
    while (i + 64 < BUF_BYTES) {
        seed = seed * 1664525U + 1013904223U;
        int len = 0;
        char* out = g_text + i;
        if (flavour == 0) {
            len = std::snprintf(out, 64, "G1 X%u.%03u Y%u.%03u E%u.%05u F9000\n", (seed >> 8) % 200U, seed % 1000U,
                                (seed >> 4) % 200U, (seed >> 12) % 1000U, (seed >> 16) % 10U, (seed >> 3) % 100000U);
        } else if (flavour == 1) {
            len = std::snprintf(out, 64, "G1 X%u.%04u Y%u.%04u Z0.%u E0.%05u\n", (seed >> 8) % 200U, seed % 10000U,
                                (seed >> 4) % 200U, (seed >> 12) % 10000U, (seed >> 20) % 400U, (seed >> 3) % 100000U);
        } else {
            len = std::snprintf(out, 64, "G1 X%u.%u Y%u\n", (seed >> 8) % 200U, seed % 10U, (seed >> 4) % 200U);
        }
        i += static_cast<size_t>(len);
        ++g_text_lines;
    }
    g_text_len = i;
}

struct Result
{
    uint64_t lines = 0;
    uint64_t sink = 0;
    int64_t us = 0;
};

Result bench(uint32_t seconds)
{
    Result r;
    const int64_t t0 = esp_timer_get_time();
    Segment seg;
    while (esp_timer_get_time() - t0 < static_cast<int64_t>(seconds) * 1000000) {
        const char* p = g_text;
        const char* end = g_text + g_text_len;
        while (p < end) {
            const char* nl = static_cast<const char*>(std::memchr(p, '\n', static_cast<size_t>(end - p)));
            if (nl == nullptr) {
                break;
            }
            if (parseLine(p, nl, seg)) {
                ++r.lines;
                r.sink += static_cast<uint64_t>(seg.mask) + static_cast<uint32_t>(seg.x);
            }
            p = nl + 1;
        }
    }
    r.us = esp_timer_get_time() - t0;
    return r;
}

struct Job
{
    uint32_t core = 0;
    uint32_t flavour = 0;
    volatile bool done = false;
    Result result;
};

void benchTask(void* arg)
{
    Job* job = static_cast<Job*>(arg);
    job->result = bench(5);
    job->done = true;
    vTaskDelete(nullptr);
}

void selfCheck()
{
    Segment s;
    const char* line = "G1 X12.345 Y-0.5 Z0.2 E0.01234 F9000 ; note";
    const bool ok = parseLine(line, line + std::strlen(line), s) && s.mask == 31U && s.x > 12.344F && s.x < 12.346F &&
                    s.y < -0.499F && s.y > -0.501F && s.f == 9000.0F;
    const char* other = "M104 S200";
    const char* comment = "; just a comment";
    const bool rejects = !parseLine(other, other + std::strlen(other), s) &&
                         !parseLine(comment, comment + std::strlen(comment), s);
    std::printf("SELFCHECK parser %s\n", ok && rejects ? "ok" : "FAILED");
}

void runParse()
{
    selfCheck();
    for (uint32_t flavour = 0; flavour < 3U; ++flavour) {
        makeText(flavour);
        for (uint32_t core = 0; core < 2U; ++core) {
            Job job;
            job.core = core;
            job.flavour = flavour;
            xTaskCreatePinnedToCore(benchTask, "bench", 4096, &job, 5, nullptr, static_cast<BaseType_t>(core));
            while (!job.done) {
                delayMs(100);
            }
            std::printf("PARSE flavour %" PRIu32 " core %" PRIu32 ": %" PRIu64 " lines in %" PRId64 " ms = %" PRIu64
                        " lines/s, %" PRIu64 " ns/line (bytes/line %" PRIu64 ")\n",
                        flavour, core, job.result.lines, job.result.us / 1000,
                        job.result.lines * 1000000ULL / static_cast<uint64_t>(job.result.us),
                        static_cast<uint64_t>(job.result.us) * 1000ULL / job.result.lines,
                        static_cast<uint64_t>(g_text_len / g_text_lines));
        }
    }
    std::printf("SUMMARY done\n");
}

#endif

}  // namespace

extern "C" void app_main()
{
    delayMs(2500);  // lets the host open the console
#if SD_MODE == 1
    runLatency();
#else
    runParse();
#endif
    for (;;) {
        delayMs(1000);
    }
}
