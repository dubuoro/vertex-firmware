// Flash layout, OTA rollback and resume after power loss (issue #25). Throwaway.
//
// FS_MODE 1 (env `ota`): the board copies the image it is running into the other OTA slot, over and
// over, and is reset by a timer at a random moment of the copy (inside an erase or a write, as
// the interrupt is IRAM-safe). Every boot reports which slot it came up in. Some trials instead
// boot the new image and make it fail without confirming itself, to see the rollback.
// FS_MODE 2 (env `resume`): the cost of writing a resume record while the machine is stopped,
// and the same record log reset at random moments.
//
// A reset is not a power cut: the flash chip keeps its supply and finishes or abandons the
// operation by itself. It is the closest cut this board can make without a switchable supply.
#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_random.h"
#include "esp_rom_crc.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace
{

// Makes the image about 1.3 MB, the size order of a real firmware, so that the copy takes a
// realistic time. Non-zero first byte: it stays in flash instead of .bss.
__attribute__((used)) const volatile uint8_t g_pad[1U << 20] = {1};

void delayMs(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

// The timer resets the chip from the interrupt: the callback and what it calls are in IRAM/ROM.
bool IRAM_ATTR onCut(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*)
{
    esp_rom_software_reset_system();
    return false;
}

void armCutTimer(uint32_t after_us)
{
    gptimer_config_t config = {};
    config.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    config.direction = GPTIMER_COUNT_UP;
    config.resolution_hz = 1000000;
    gptimer_handle_t timer = nullptr;
    ESP_ERROR_CHECK(gptimer_new_timer(&config, &timer));
    gptimer_event_callbacks_t callbacks = {};
    callbacks.on_alarm = onCut;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(timer, &callbacks, nullptr));
    ESP_ERROR_CHECK(gptimer_enable(timer));
    gptimer_alarm_config_t alarm = {};
    alarm.alarm_count = after_us;
    alarm.reload_count = 0;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(timer, &alarm));
    ESP_ERROR_CHECK(gptimer_start(timer));
}

[[maybe_unused]] const char* stateName(esp_ota_img_states_t state)
{
    switch (state) {
        case ESP_OTA_IMG_NEW: return "new";
        case ESP_OTA_IMG_PENDING_VERIFY: return "pending_verify";
        case ESP_OTA_IMG_VALID: return "valid";
        case ESP_OTA_IMG_INVALID: return "invalid";
        case ESP_OTA_IMG_ABORTED: return "aborted";
        case ESP_OTA_IMG_UNDEFINED: return "undefined";
        default: return "?";
    }
}

const char* resetName(esp_reset_reason_t reason)
{
    switch (reason) {
        case ESP_RST_POWERON: return "poweron";
        case ESP_RST_SW: return "sw";
        case ESP_RST_PANIC: return "panic";
        case ESP_RST_INT_WDT: return "int_wdt";
        case ESP_RST_TASK_WDT: return "task_wdt";
        case ESP_RST_WDT: return "wdt";
        case ESP_RST_BROWNOUT: return "brownout";
        case ESP_RST_USB: return "usb";
        default: return "other";
    }
}

#if FS_MODE == 1

constexpr uint32_t TRIALS = 36;  // after the calibration trials 0 and 1: 2 to 25 cut anywhere, 26 to 36 cut in the tail
constexpr uint32_t ROLLBACK_EVERY = 6;  // trials 6, 12, 18, 24 and 30 boot a bad image
constexpr size_t CHUNK = 4096;

enum Kind : uint32_t
{
    KIND_CALIBRATE = 0,
    KIND_CUT = 1,
    KIND_BAD_REBOOT = 2,  // the new image resets without confirming itself
    KIND_BAD_ABORT = 3,   // the new image aborts (panic) without confirming itself
    KIND_TAIL = 4,        // cut between the start of the image check and the end of the copy
};

struct Persist
{
    uint32_t trial = 0;  // trials completed
    uint32_t kind = 0;
    uint32_t armed = 0;  // 1 while a trial is in progress
    uint32_t src = 0;    // subtype of the slot the trial copied from
    uint32_t cut_us = 0;
    uint32_t t_full_us = 0;
    uint32_t t_end_us = 0;  // when esp_ota_end starts: the image is checked, then the boot slot set
    uint32_t passes = 0;
    uint32_t fails = 0;
};

nvs_handle_t g_nvs;

uint32_t getU32(const char* key, uint32_t fallback)
{
    uint32_t value = fallback;
    (void)nvs_get_u32(g_nvs, key, &value);
    return value;
}

void putU32(const char* key, uint32_t value)
{
    ESP_ERROR_CHECK(nvs_set_u32(g_nvs, key, value));
    ESP_ERROR_CHECK(nvs_commit(g_nvs));
}

Persist load()
{
    Persist p;
    p.trial = getU32("trial", 0);
    p.kind = getU32("kind", 0);
    p.armed = getU32("armed", 0);
    p.src = getU32("src", 0);
    p.cut_us = getU32("cut_us", 0);
    p.t_full_us = getU32("t_full", 0);
    p.t_end_us = getU32("t_end", 0);
    p.passes = getU32("passes", 0);
    p.fails = getU32("fails", 0);
    return p;
}

// Length of the image in a slot, from its header: segments, padding, checksum, appended hash.
size_t imageLength(const esp_partition_t* slot)
{
    uint8_t header[24];
    if (esp_partition_read(slot, 0, header, sizeof header) != ESP_OK || header[0] != 0xE9) {
        return 0;
    }
    size_t pos = sizeof header;
    for (uint8_t i = 0; i < header[1]; ++i) {
        uint8_t seg[8];
        if (esp_partition_read(slot, pos, seg, sizeof seg) != ESP_OK) {
            return 0;
        }
        const uint32_t len = static_cast<uint32_t>(seg[4]) | (static_cast<uint32_t>(seg[5]) << 8) |
                             (static_cast<uint32_t>(seg[6]) << 16) | (static_cast<uint32_t>(seg[7]) << 24);
        pos += sizeof seg + len;
    }
    size_t end = (pos | 15U) + 1U;  // the checksum is the last byte of a 16-byte block
    if (header[23] != 0) {
        end += 32;  // appended SHA-256
    }
    return end;
}

// Copies the running image into `dst`; returns the microseconds it took, 0 on a failure.
uint32_t copyImage(const esp_partition_t* src, const esp_partition_t* dst, size_t length, uint32_t* end_start_us)
{
    static uint8_t buffer[CHUNK];
    const int64_t t0 = esp_timer_get_time();
    esp_ota_handle_t handle = 0;
    if (esp_ota_begin(dst, length, &handle) != ESP_OK) {
        return 0;
    }
    for (size_t offset = 0; offset < length; offset += CHUNK) {
        const size_t n = length - offset < CHUNK ? length - offset : CHUNK;
        if (esp_partition_read(src, offset, buffer, n) != ESP_OK || esp_ota_write(handle, buffer, n) != ESP_OK) {
            return 0;
        }
    }
    *end_start_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    if (esp_ota_end(handle) != ESP_OK || esp_ota_set_boot_partition(dst) != ESP_OK) {
        return 0;
    }
    return static_cast<uint32_t>(esp_timer_get_time() - t0);
}

void runOta()
{
    ESP_ERROR_CHECK(nvs_open("fs", NVS_READWRITE, &g_nvs));
    Persist p = load();
    const esp_partition_t* running = esp_ota_get_running_partition();
    const esp_partition_t* other = esp_ota_get_next_update_partition(nullptr);
    esp_ota_img_states_t state = ESP_OTA_IMG_UNDEFINED;
    (void)esp_ota_get_state_partition(running, &state);
    esp_ota_img_states_t other_state = ESP_OTA_IMG_UNDEFINED;
    (void)esp_ota_get_state_partition(other, &other_state);
    const size_t length = imageLength(running);

    std::printf("BOOT trial=%" PRIu32 " kind=%" PRIu32 " armed=%" PRIu32 " running=%s state=%s other=%s other_state=%s "
                "reset=%s image=%zu pad=%u\n",
                p.trial, p.kind, p.armed, running->label, stateName(state), other->label, stateName(other_state),
                resetName(esp_reset_reason()), length, static_cast<unsigned>(g_pad[0]));

    const bool new_image = p.armed != 0 && p.src != running->subtype;
    if (state == ESP_OTA_IMG_PENDING_VERIFY) {
        if (new_image && (p.kind == KIND_BAD_REBOOT || p.kind == KIND_BAD_ABORT)) {
            std::printf("BAD image on %s: %s without confirming\n", running->label,
                        p.kind == KIND_BAD_REBOOT ? "reset" : "abort");
            delayMs(200);
            if (p.kind == KIND_BAD_REBOOT) {
                esp_restart();
            }
            abort();
        }
        ESP_ERROR_CHECK(esp_ota_mark_app_valid_cancel_rollback());
        std::printf("CONFIRMED %s\n", running->label);
    }

    if (p.armed != 0) {
        bool pass = true;
        const char* what = "";
        if (p.kind == KIND_CUT || p.kind == KIND_TAIL) {
            what = new_image ? "cut after the boot partition was set: booted the new slot"
                             : "cut before the boot partition was set: stayed on the old slot";
        } else if (p.kind == KIND_CALIBRATE) {
            pass = new_image && p.t_full_us != 0;
            what = "full copy and boot of the new slot";
        } else {
            pass = !new_image && other_state == ESP_OTA_IMG_ABORTED;
            what = pass ? "back on the old slot, the bad slot is aborted" : "NOT rolled back";
        }
        ++(pass ? p.passes : p.fails);
        putU32(pass ? "passes" : "fails", pass ? p.passes : p.fails);
        std::printf("TRIAL %" PRIu32 " kind=%" PRIu32 " cut_us=%" PRIu32 " %s: %s\n", p.trial, p.kind, p.cut_us,
                    pass ? "PASS" : "FAIL", what);
        ++p.trial;
        putU32("trial", p.trial);
        putU32("armed", 0);
    }

    if (p.trial > TRIALS) {
        std::printf("SUMMARY trials=%" PRIu32 " pass=%" PRIu32 " fail=%" PRIu32 " t_full_us=%" PRIu32 "\n", p.trial,
                    p.passes, p.fails, p.t_full_us);
        for (;;) {
            delayMs(1000);
        }
    }

    delayMs(1000);
    if (length == 0) {
        std::printf("FATAL cannot read the running image\n");
        for (;;) {
            delayMs(1000);
        }
    }
    uint32_t kind = p.trial <= 25 ? KIND_CUT : KIND_TAIL;
    if (p.trial <= 1) {  // twice: the second copy goes into a slot that already holds an image, which takes longer to erase
        kind = KIND_CALIBRATE;
    } else if (p.trial % ROLLBACK_EVERY == 0) {
        kind = (p.trial / ROLLBACK_EVERY) % 2 != 0 ? KIND_BAD_REBOOT : KIND_BAD_ABORT;
    }
    uint32_t cut_us = 0;
    if (kind == KIND_CUT) {
        const uint32_t span = p.t_full_us + p.t_full_us / 10U;
        cut_us = 1U + esp_random() % span;
    } else if (kind == KIND_TAIL) {
        // From the start of the image check to a little after the copy ends (the restart waits).
        cut_us = p.t_end_us + esp_random() % (p.t_full_us - p.t_end_us + 30000U);
    }
    putU32("kind", kind);
    putU32("src", running->subtype);
    putU32("cut_us", cut_us);
    putU32("armed", 1);
    std::printf("START trial=%" PRIu32 " kind=%" PRIu32 " from=%s to=%s cut_us=%" PRIu32 " of %" PRIu32 "\n", p.trial,
                kind, running->label, other->label, cut_us, p.t_full_us);
    std::fflush(stdout);
    delayMs(100);

    if (kind == KIND_CUT || kind == KIND_TAIL) {
        armCutTimer(cut_us);
    }
    uint32_t end_start_us = 0;
    const uint32_t took = copyImage(running, other, length, &end_start_us);
    if (took == 0) {
        std::printf("FATAL the copy failed\n");
        for (;;) {
            delayMs(1000);
        }
    }
    if (kind == KIND_CALIBRATE) {
        putU32("t_full", took);
        putU32("t_end", end_start_us);
    }
    std::printf("COPIED %" PRIu32 " us (image check from %" PRIu32 " us), restarting\n", took, end_start_us);
    std::fflush(stdout);
    delayMs(100);
    esp_restart();
}

#else  // FS_MODE == 2

constexpr size_t RECORD_BYTES = 64;
constexpr size_t SLOT_COUNT = 1024;  // the 64 KB partition, 16 sectors of 64 records
constexpr size_t SECTOR_BYTES = 4096;
constexpr size_t PER_SECTOR = SECTOR_BYTES / RECORD_BYTES;
constexpr uint32_t RECORD_MAGIC = 0x52455355;  // "RESU"
constexpr uint32_t CUT_TRIALS = 30;
constexpr uint32_t COST_RECORDS = 4000;

struct ResumeRecord
{
    uint32_t magic;
    uint32_t seq;
    int32_t pos_steps[3];
    int32_t e_steps;
    uint32_t file_offset;
    uint32_t layer;
    float hotend_c;
    float bed_c;
    float fan;
    uint32_t reserved[4];
    uint32_t crc;
};
static_assert(sizeof(ResumeRecord) == RECORD_BYTES, "the record is one 64-byte slot");

constexpr uint32_t RTC_MAGIC = 0x5ECC0DE5;
struct RtcState
{
    uint32_t magic;
    uint32_t trial;
    uint32_t last_ack;  // the last sequence whose write returned
    uint32_t passes;
    uint32_t fails;
};
RTC_NOINIT_ATTR RtcState g_rtc;

const esp_partition_t* g_part = nullptr;

uint32_t recordCrc(const ResumeRecord& r)
{
    return esp_rom_crc32_le(0, reinterpret_cast<const uint8_t*>(&r), RECORD_BYTES - sizeof(uint32_t));
}

ResumeRecord makeRecord(uint32_t seq)
{
    ResumeRecord r = {};
    r.magic = RECORD_MAGIC;
    r.seq = seq;
    r.pos_steps[0] = static_cast<int32_t>(seq * 7U);
    r.pos_steps[1] = static_cast<int32_t>(seq * 5U);
    r.pos_steps[2] = static_cast<int32_t>(seq);
    r.e_steps = static_cast<int32_t>(seq * 3U);
    r.file_offset = seq * 64U;
    r.layer = seq / 100U;
    r.hotend_c = 210.0F;
    r.bed_c = 60.0F;
    r.fan = 1.0F;
    r.crc = recordCrc(r);
    return r;
}

// Writes record `seq` into its slot; erases the sector first when the slot opens one.
// Returns the microseconds of the write and, in `erase_us`, of the erase (0 when none).
uint32_t writeRecord(uint32_t seq, uint32_t& erase_us)
{
    const size_t slot = seq % SLOT_COUNT;
    erase_us = 0;
    if (slot % PER_SECTOR == 0) {
        const int64_t t0 = esp_timer_get_time();
        ESP_ERROR_CHECK(esp_partition_erase_range(g_part, (slot / PER_SECTOR) * SECTOR_BYTES, SECTOR_BYTES));
        erase_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    }
    const ResumeRecord r = makeRecord(seq);
    const int64_t t1 = esp_timer_get_time();
    ESP_ERROR_CHECK(esp_partition_write(g_part, slot * RECORD_BYTES, &r, RECORD_BYTES));
    return static_cast<uint32_t>(esp_timer_get_time() - t1);
}

struct Scan
{
    bool any = false;
    uint32_t newest = 0;
    uint32_t valid = 0;
    uint32_t torn = 0;  // slots that are neither erased nor a valid record
    uint32_t scan_us = 0;
};

Scan scanLog()
{
    Scan s;
    const int64_t t0 = esp_timer_get_time();
    static uint8_t sector[SECTOR_BYTES];
    for (size_t k = 0; k < SLOT_COUNT / PER_SECTOR; ++k) {
        ESP_ERROR_CHECK(esp_partition_read(g_part, k * SECTOR_BYTES, sector, SECTOR_BYTES));
        for (size_t j = 0; j < PER_SECTOR; ++j) {
            ResumeRecord r;
            std::memcpy(&r, sector + j * RECORD_BYTES, RECORD_BYTES);
            bool erased = true;
            for (size_t b = 0; b < RECORD_BYTES && erased; ++b) {
                erased = sector[j * RECORD_BYTES + b] == 0xFF;
            }
            if (erased) {
                continue;
            }
            if (r.magic == RECORD_MAGIC && r.crc == recordCrc(r)) {
                ++s.valid;
                if (!s.any || r.seq > s.newest) {
                    s.newest = r.seq;
                    s.any = true;
                }
            } else {
                ++s.torn;
            }
        }
    }
    s.scan_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    return s;
}

uint32_t g_write_us[COST_RECORDS];
uint32_t g_erase_us[COST_RECORDS];

void statsOf(const char* name, uint32_t* values, size_t n)
{
    // Insertion sort is enough for a one-off report of a few thousand values.
    for (size_t i = 1; i < n; ++i) {
        const uint32_t v = values[i];
        size_t j = i;
        while (j > 0 && values[j - 1] > v) {
            values[j] = values[j - 1];
            --j;
        }
        values[j] = v;
    }
    uint64_t sum = 0;
    for (size_t i = 0; i < n; ++i) {
        sum += values[i];
    }
    std::printf("COST %s n=%zu min=%" PRIu32 " mean=%" PRIu64 " median=%" PRIu32 " p99=%" PRIu32 " max=%" PRIu32 " us\n",
                name, n, values[0], sum / n, values[n / 2], values[(n * 99) / 100], values[n - 1]);
}

void runCost()
{
    ESP_ERROR_CHECK(esp_partition_erase_range(g_part, 0, g_part->size));
    size_t writes = 0;
    size_t erases = 0;
    for (uint32_t seq = 0; seq < COST_RECORDS; ++seq) {
        uint32_t erase_us = 0;
        const uint32_t write_us = writeRecord(seq, erase_us);
        g_write_us[writes++] = write_us;
        if (erase_us != 0) {
            g_erase_us[erases++] = erase_us;
        }
    }
    statsOf("record_write_64B", g_write_us, writes);
    statsOf("sector_erase_4KB", g_erase_us, erases);

    // The same record through NVS, for comparison: the page swap shows in the maximum.
    nvs_handle_t nvs;
    ESP_ERROR_CHECK(nvs_open("rs", NVS_READWRITE, &nvs));
    constexpr size_t NVS_RUNS = 2000;
    for (size_t i = 0; i < NVS_RUNS; ++i) {
        const ResumeRecord r = makeRecord(static_cast<uint32_t>(i));
        const int64_t t0 = esp_timer_get_time();
        ESP_ERROR_CHECK(nvs_set_blob(nvs, "rec", &r, RECORD_BYTES));
        ESP_ERROR_CHECK(nvs_commit(nvs));
        g_write_us[i] = static_cast<uint32_t>(esp_timer_get_time() - t0);
    }
    statsOf("nvs_set_blob_64B_commit", g_write_us, NVS_RUNS);
    nvs_close(nvs);

    const Scan s = scanLog();
    std::printf("COST scan of the whole log: %" PRIu32 " us, newest seq %" PRIu32 ", valid %" PRIu32 ", torn %" PRIu32 "\n",
                s.scan_us, s.newest, s.valid, s.torn);
}

void runResume()
{
    g_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, static_cast<esp_partition_subtype_t>(0x40), "resume");
    if (g_part == nullptr) {
        std::printf("FATAL no resume partition\n");
        for (;;) {
            delayMs(1000);
        }
    }
    const esp_reset_reason_t reason = esp_reset_reason();
    if (g_rtc.magic != RTC_MAGIC || reason == ESP_RST_POWERON) {
        std::printf("BOOT first, reset=%s\n", resetName(reason));
        delayMs(500);
        runCost();
        g_rtc = RtcState{RTC_MAGIC, 0, 0, 0, 0};
        ESP_ERROR_CHECK(esp_partition_erase_range(g_part, 0, g_part->size));
    } else {
        const Scan s = scanLog();
        // The write that was in flight may or may not have landed: the newest valid record is the
        // last acknowledged one or the one after it, and nothing acknowledged is lost.
        const bool pass = s.any && s.newest >= g_rtc.last_ack && s.newest <= g_rtc.last_ack + 1U;
        ++(pass ? g_rtc.passes : g_rtc.fails);
        std::printf("TRIAL %" PRIu32 " %s: acked %" PRIu32 " newest %" PRIu32 " valid %" PRIu32 " torn %" PRIu32
                    " scan %" PRIu32 " us reset=%s\n",
                    g_rtc.trial, pass ? "PASS" : "FAIL", g_rtc.last_ack, s.newest, s.valid, s.torn, s.scan_us,
                    resetName(reason));
        ++g_rtc.trial;
        if (g_rtc.trial >= CUT_TRIALS) {
            std::printf("SUMMARY trials=%" PRIu32 " pass=%" PRIu32 " fail=%" PRIu32 "\n", g_rtc.trial, g_rtc.passes,
                        g_rtc.fails);
            for (;;) {
                delayMs(1000);
            }
        }
        if (!pass) {
            // Do not write over evidence: carry on from the newest valid record anyway.
            g_rtc.last_ack = s.any ? s.newest : 0;
        } else {
            g_rtc.last_ack = s.newest;
        }
    }
    delayMs(200);
    // About 200 writes and three erases take around 200 ms; the cut lands anywhere in them.
    armCutTimer(1U + esp_random() % 250000U);
    for (uint32_t seq = g_rtc.last_ack + 1U;; ++seq) {
        uint32_t erase_us = 0;
        (void)writeRecord(seq, erase_us);
        g_rtc.last_ack = seq;
    }
}

#endif

}  // namespace

extern "C" void app_main()
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    delayMs(1500);  // lets the host open the console after a reset
#if FS_MODE == 1
    runOta();
#else
    runResume();
#endif
    for (;;) {
        delayMs(1000);
    }
}
