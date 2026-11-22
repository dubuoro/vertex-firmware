// Katapult host side, main board (issue #24, question 2). Throwaway. The wire format is D:/katapult/protocol.md and
// scripts/flashtool.py: admin frames on 0x3F0 / 0x3F1, commands to a node on 0x100 + 2 * node and its replies on +1,
// a command split into frames of 8 bytes.
//
// What it does, each step with its time:
//   1. If no bootloader answers within 3 s the application is running: send its reboot request (admin frame 0x02),
//      which puts the toolhead back in Katapult, and go on asking.
//   2. Clear the node ids, query, assign node 128, CONNECT.
//   3. Send the image (tools/make_image_header.py) in blocks of the size CONNECT reports, one acknowledgement per
//      block, then EOF, then read every block back and compare, then COMPLETE (the bootloader resets and jumps).
//   4. Print what the application sends in the next seconds.
// CAN_LINK_KAT_STOP_AFTER=N stops after N acknowledged blocks (an interrupted transfer, from the host side);
// CAN_LINK_KAT_COMPLETE_ANYWAY=1 then sends COMPLETE so that the bootloader tries the partial image.

#include "modes.hpp"

#include "can_link_config.hpp"

#if CAN_LINK_MODE == 9

#include <cinttypes>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include <esp_attr.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "can_node.hpp"

#ifndef CAN_LINK_KAT_STOP_AFTER
#define CAN_LINK_KAT_STOP_AFTER 0
#endif
#ifndef CAN_LINK_KAT_COMPLETE_ANYWAY
#define CAN_LINK_KAT_COMPLETE_ANYWAY 0
#endif

namespace {

#if __has_include("katapult_image.inc")
#include "katapult_image.inc"
#else
constexpr uint32_t IMAGE_LEN = 0;
constexpr uint8_t IMAGE[1] = {0};
#endif

constexpr uint16_t ID_ADMIN = 0x3F0;
constexpr uint16_t ID_ADMIN_RESP = 0x3F1;
constexpr uint8_t CMD_QUERY_UNASSIGNED = 0x00;
constexpr uint8_t CMD_APP_REBOOT = 0x02;  // Klipper's admin command, handled by the image (can_driver.cpp)
constexpr uint8_t CMD_SET_NODEID = 0x11;
constexpr uint8_t CMD_CLEAR_NODEID = 0x12;
constexpr uint8_t RESP_NEED_NODEID = 0x20;
// flashtool.py CANBUS_NODEID_OFFSET: the first node id it hands out.
constexpr uint8_t NODE_ID = 128;
constexpr uint16_t ID_NODE = static_cast<uint16_t>(NODE_ID * 2 + 0x100);
constexpr uint16_t ID_REPLY = ID_NODE + 1;

constexpr uint8_t BTL_CONNECT = 0x11;
constexpr uint8_t BTL_SEND_BLOCK = 0x12;
constexpr uint8_t BTL_EOF = 0x13;
constexpr uint8_t BTL_REQUEST_BLOCK = 0x14;
constexpr uint8_t BTL_COMPLETE = 0x15;
constexpr uint8_t BTL_GET_CANBUS_ID = 0x16;
constexpr uint8_t REPLY_ACK = 0xA0;
constexpr uint8_t REPLY_NACK = 0xF1;
constexpr uint8_t REPLY_ERROR = 0xF2;
constexpr uint8_t REPLY_BUSY = 0xF3;

struct Logged {
    can_node::RxFrame f;
    int64_t us;
};
constexpr uint32_t RING = 256;
Logged g_ring[RING];
volatile uint32_t g_head = 0;  // written by the interrupt
uint32_t g_tail = 0;
volatile uint32_t g_dropped = 0;

void IRAM_ATTR onRx(const can_node::RxFrame& f)
{
    const uint32_t h = g_head;
    if (h - g_tail >= RING) {
        g_dropped = g_dropped + 1U;
        return;
    }
    g_ring[h % RING] = {f, esp_timer_get_time()};
    g_head = h + 1U;
}

// Same CRC as klipper's msgproto.py and flashtool.py crc16_ccitt.
uint16_t crc16(const uint8_t* p, uint32_t n)
{
    uint32_t crc = 0xFFFF;
    for (uint32_t i = 0; i < n; ++i) {
        uint32_t d = p[i] ^ (crc & 0xFFU);
        d ^= (d & 0x0FU) << 4;
        crc = ((d << 8) | (crc >> 8)) ^ (d >> 4) ^ (d << 3);
        crc &= 0xFFFFU;
    }
    return static_cast<uint16_t>(crc);
}

double seconds(int64_t us) { return static_cast<double>(us) / 1e6; }

bool submitWait(uint16_t id, const uint8_t* data, uint8_t dlc)
{
    for (uint32_t i = 0; i < 400; ++i) {
        if (can_node::submit(id, data, dlc)) {
            return true;
        }
        vTaskDelay(1);
    }
    return false;
}

// One command to the node: 01 88 <cmd> <words> <payload> <crc16 le> 99 03, in frames of 8 bytes.
bool sendCommand(uint8_t cmd, const uint8_t* payload, uint32_t payload_len)
{
    uint8_t pkt[96];
    if (payload_len > 80 || payload_len % 4 != 0) {
        return false;
    }
    pkt[0] = 0x01;
    pkt[1] = 0x88;
    pkt[2] = cmd;
    pkt[3] = static_cast<uint8_t>(payload_len / 4);
    std::memcpy(&pkt[4], payload, payload_len);
    const uint16_t c = crc16(&pkt[2], 2 + payload_len);
    pkt[4 + payload_len] = static_cast<uint8_t>(c & 0xFFU);
    pkt[5 + payload_len] = static_cast<uint8_t>(c >> 8);
    pkt[6 + payload_len] = 0x99;
    pkt[7 + payload_len] = 0x03;
    const uint32_t total = 8 + payload_len;
    for (uint32_t off = 0; off < total; off += 8) {
        const uint8_t n = static_cast<uint8_t>(total - off < 8 ? total - off : 8);
        if (!submitWait(ID_NODE, &pkt[off], n)) {
            return false;
        }
    }
    return true;
}

struct Reply {
    uint8_t cmd;
    uint32_t payload_len;
    uint8_t payload[96];
};

// Print a frame that is not part of a reply.
void printFrame(const Logged& l)
{
    std::printf("%9.3f s  rx id 0x%03X dlc %u:", seconds(l.us), l.f.id, l.f.dlc);
    for (uint8_t i = 0; i < l.f.dlc; ++i) {
        std::printf(" %02X", l.f.data[i]);
    }
    std::printf("\n");
}

// Throw away what is queued, printing it.
void flush()
{
    while (g_tail != g_head) {
        printFrame(g_ring[g_tail % RING]);
        ++g_tail;
    }
}

void waitAndPrint(uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t += 10) {
        vTaskDelay(pdMS_TO_TICKS(10));
        flush();
    }
}

// Collect the frames of one reply from the node (identifier ID_REPLY) until the trailer, check the CRC.
bool readReply(Reply* r, uint32_t timeout_ms)
{
    uint8_t buf[128];
    uint32_t pos = 0;
    const int64_t end = esp_timer_get_time() + static_cast<int64_t>(timeout_ms) * 1000;
    while (esp_timer_get_time() < end) {
        if (g_tail == g_head) {
            vTaskDelay(1);
            continue;
        }
        const Logged& l = g_ring[g_tail % RING];
        ++g_tail;
        if (l.f.id != ID_REPLY) {
            printFrame(l);
            continue;
        }
        if (pos + l.f.dlc > sizeof buf) {
            return false;
        }
        std::memcpy(&buf[pos], l.f.data, l.f.dlc);
        pos += l.f.dlc;
        if (pos >= 4) {
            const uint32_t words = buf[3];
            const uint32_t total = 4 + words * 4 + 4;
            if (buf[0] != 0x01 || buf[1] != 0x88 || total > sizeof buf) {
                return false;
            }
            if (pos >= total) {
                const uint16_t c = crc16(&buf[2], 2 + words * 4);
                const uint16_t got = static_cast<uint16_t>(buf[4 + words * 4] | (buf[5 + words * 4] << 8));
                if (c != got || buf[total - 2] != 0x99 || buf[total - 1] != 0x03) {
                    return false;
                }
                r->cmd = buf[2];
                r->payload_len = words * 4;
                std::memcpy(r->payload, &buf[4], words * 4);
                return true;
            }
        }
    }
    return false;
}

uint32_t le32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

// Send a command and read its acknowledgement; retries on NACK and BUSY. Returns true on an ACK.
bool transact(uint8_t cmd, const uint8_t* payload, uint32_t len, Reply* r, uint32_t timeout_ms, uint32_t* retries)
{
    for (uint32_t attempt = 0; attempt < 5; ++attempt) {
        while (g_tail != g_head) {
            ++g_tail;  // stale frames
        }
        if (!sendCommand(cmd, payload, len)) {
            return false;
        }
        if (!readReply(r, timeout_ms)) {
            ++*retries;
            continue;
        }
        if (r->cmd == REPLY_ACK) {
            return true;
        }
        if (r->cmd == REPLY_ERROR) {
            return false;
        }
        ++*retries;  // NACK or BUSY
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    return false;
}

// Query until a bootloader answers; returns its first reply. If nothing answers in 3 s, ask the application to reboot.
bool findBootloader(can_node::RxFrame* reply)
{
    const uint8_t clear[1] = {CMD_CLEAR_NODEID};
    submitWait(ID_ADMIN, clear, 1);
    waitAndPrint(100);
    bool asked_reboot = false;
    for (uint32_t i = 0; i < 40; ++i) {
        const uint8_t q[1] = {CMD_QUERY_UNASSIGNED};
        submitWait(ID_ADMIN, q, 1);
        for (uint32_t t = 0; t < 500; t += 10) {
            vTaskDelay(pdMS_TO_TICKS(10));
            while (g_tail != g_head) {
                const Logged& l = g_ring[g_tail % RING];
                ++g_tail;
                if (l.f.id == ID_ADMIN_RESP && l.f.dlc >= 7 && l.f.data[0] == RESP_NEED_NODEID) {
                    printFrame(l);
                    *reply = l.f;
                    return true;
                }
                printFrame(l);
            }
        }
        if (i == 5 && !asked_reboot) {
            std::printf("KAT no bootloader in 3 s: asking the application to reboot into it\n");
            const uint8_t reboot[7] = {CMD_APP_REBOOT, 0, 0, 0, 0, 0, 0};
            submitWait(ID_ADMIN, reboot, sizeof reboot);
            asked_reboot = true;
        }
    }
    return false;
}

void updateImage(uint32_t start_address, uint32_t block_size)
{
    if (IMAGE_LEN == 0) {
        std::printf("KAT no image built in: connect only\n");
        return;
    }
    if (block_size == 0 || block_size > 64 || 4 + block_size > 80) {
        std::printf("KAT block size %" PRIu32 " not handled\n", block_size);
        return;
    }
    const uint32_t blocks = (IMAGE_LEN + block_size - 1) / block_size;
    std::printf("KAT image %" PRIu32 " bytes, %" PRIu32 " blocks of %" PRIu32 " from 0x%08" PRIX32 "\n", IMAGE_LEN, blocks, block_size, start_address);

    uint32_t retries = 0;
    const int64_t t0 = esp_timer_get_time();
    int64_t slowest = 0;
    uint32_t slowest_block = 0;
    uint32_t sent = 0;
    for (uint32_t b = 0; b < blocks; ++b) {
        if (CAN_LINK_KAT_STOP_AFTER != 0 && b == CAN_LINK_KAT_STOP_AFTER) {
            std::printf("KAT stopped after %" PRIu32 " blocks (interrupted transfer)\n", b);
            return;
        }
        uint8_t payload[4 + 64] = {};
        const uint32_t addr = start_address + b * block_size;
        payload[0] = static_cast<uint8_t>(addr & 0xFFU);
        payload[1] = static_cast<uint8_t>((addr >> 8) & 0xFFU);
        payload[2] = static_cast<uint8_t>((addr >> 16) & 0xFFU);
        payload[3] = static_cast<uint8_t>(addr >> 24);
        std::memset(&payload[4], 0xFF, block_size);
        const uint32_t n = IMAGE_LEN - b * block_size < block_size ? IMAGE_LEN - b * block_size : block_size;
        std::memcpy(&payload[4], &IMAGE[b * block_size], n);
        Reply r{};
        const int64_t s = esp_timer_get_time();
        if (!transact(BTL_SEND_BLOCK, payload, 4 + block_size, &r, 200, &retries) || le32(r.payload) != BTL_SEND_BLOCK || le32(&r.payload[4]) != addr) {
            std::printf("KAT block %" PRIu32 " at 0x%08" PRIX32 " failed (reply cmd 0x%02X, retries %" PRIu32 ")\n", b, addr, r.cmd, retries);
            return;
        }
        const int64_t d = esp_timer_get_time() - s;
        if (d > slowest) {
            slowest = d;
            slowest_block = b;
        }
        ++sent;
    }
    const int64_t t1 = esp_timer_get_time();
    std::printf("KAT %" PRIu32 " blocks acknowledged in %.1f ms (retries %" PRIu32 "; slowest block %" PRIu32 " took %.2f ms)\n", sent,
                static_cast<double>(t1 - t0) / 1e3, retries, slowest_block, static_cast<double>(slowest) / 1e3);

    Reply r{};
    if (!transact(BTL_EOF, nullptr, 0, &r, 500, &retries) || le32(r.payload) != BTL_EOF) {
        std::printf("KAT EOF failed (reply cmd 0x%02X)\n", r.cmd);
        return;
    }
    std::printf("KAT EOF acknowledged, pages written %" PRIu32 "\n", le32(&r.payload[4]));

    uint32_t mismatches = 0;
    const int64_t v0 = esp_timer_get_time();
    for (uint32_t b = 0; b < blocks; ++b) {
        const uint32_t addr = start_address + b * block_size;
        uint8_t payload[4] = {static_cast<uint8_t>(addr & 0xFFU), static_cast<uint8_t>((addr >> 8) & 0xFFU), static_cast<uint8_t>((addr >> 16) & 0xFFU),
                              static_cast<uint8_t>(addr >> 24)};
        if (!transact(BTL_REQUEST_BLOCK, payload, 4, &r, 200, &retries) || r.payload_len < 8 + block_size) {
            std::printf("KAT read of block %" PRIu32 " failed\n", b);
            ++mismatches;
            continue;
        }
        uint8_t expect[64];
        std::memset(expect, 0xFF, sizeof expect);
        const uint32_t n = IMAGE_LEN - b * block_size < block_size ? IMAGE_LEN - b * block_size : block_size;
        std::memcpy(expect, &IMAGE[b * block_size], n);
        if (std::memcmp(&r.payload[8], expect, block_size) != 0) {
            std::printf("KAT block %" PRIu32 " differs\n", b);
            ++mismatches;
        }
    }
    std::printf("KAT verify: %" PRIu32 " blocks read back in %.1f ms, %" PRIu32 " mismatches\n", blocks, static_cast<double>(esp_timer_get_time() - v0) / 1e3,
                mismatches);
}

}  // namespace

namespace modes {

void runKatapult()
{
    can_node::Hooks hooks{onRx, nullptr};
    ESP_ERROR_CHECK(can_node::init(hooks));
    std::printf("KAT host: image %" PRIu32 " bytes built in, stop after %d blocks, complete anyway %d\n", IMAGE_LEN, CAN_LINK_KAT_STOP_AFTER,
                CAN_LINK_KAT_COMPLETE_ANYWAY);

    can_node::RxFrame reply{};
    if (!findBootloader(&reply)) {
        std::printf("KAT no bootloader answered (frames dropped %" PRIu32 ")\n", g_dropped);
    } else {
        std::printf("KAT node: uuid %02x%02x%02x%02x%02x%02x, application byte 0x%02X (0x11 is Katapult)\n", reply.data[1], reply.data[2], reply.data[3],
                    reply.data[4], reply.data[5], reply.data[6], reply.dlc > 7 ? reply.data[7] : 0);
        const uint8_t set[8] = {CMD_SET_NODEID, reply.data[1], reply.data[2], reply.data[3], reply.data[4], reply.data[5], reply.data[6], NODE_ID};
        submitWait(ID_ADMIN, set, sizeof set);
        waitAndPrint(100);

        uint32_t retries = 0;
        Reply r{};
        if (!transact(BTL_CONNECT, nullptr, 0, &r, 500, &retries) || r.payload_len < 16) {
            std::printf("KAT CONNECT failed\n");
        } else {
            const uint32_t proto = le32(&r.payload[4]);
            const uint32_t start = le32(&r.payload[8]);
            const uint32_t block = le32(&r.payload[12]);
            std::printf("KAT connected: protocol 0x%08" PRIX32 ", application at 0x%08" PRIX32 ", block %" PRIu32 " bytes, mcu %s\n", proto, start, block,
                        reinterpret_cast<const char*>(&r.payload[16]));
            updateImage(start, block);
            if (CAN_LINK_KAT_STOP_AFTER == 0 || CAN_LINK_KAT_COMPLETE_ANYWAY != 0) {
                Reply c{};
                const bool ok = transact(BTL_COMPLETE, nullptr, 0, &c, 500, &retries);
                std::printf("KAT COMPLETE %s: the bootloader resets and jumps to the application\n", ok ? "acknowledged" : "not acknowledged");
            }
        }
    }

    std::printf("KAT listening for what the application sends\n");
    for (uint32_t s = 0;; ++s) {
        waitAndPrint(1000);
        if (s < 10 || s % 10 == 0) {
            const can_node::Info info = can_node::info();
            std::printf("KAT idle %us state %s tec %u rec %u dropped %" PRIu32 "\n", static_cast<unsigned>(s), can_node::stateName(info.state), info.tec,
                        info.rec, g_dropped);
        }
        can_node::serviceBusOff(100);
    }
}

}  // namespace modes

#else

namespace modes {
void runKatapult() {}
}  // namespace modes

#endif
