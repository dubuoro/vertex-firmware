#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

#include "vertex/core/assertion.hpp"
#include "vertex/hal/ICanBus.hpp"

// The wire of Katapult, the bootloader of the toolhead (update section 3): admin frames, and
// commands to a node, each of them a packet split into frames of 8 bytes. A packet is
// 01 88, the command, the payload length in words, the payload, the CRC, 99 03.
namespace vertex::proto::katapult
{

constexpr uint32_t ID_ADMIN = 0x3F0;
constexpr uint32_t ID_ADMIN_REPLY = 0x3F1;
// The first node id that the tools of Katapult hand out; there is one toolhead.
constexpr uint8_t NODE_ID = 128;
constexpr uint32_t ID_NODE = 0x100 + 2 * NODE_ID;
constexpr uint32_t ID_REPLY = ID_NODE + 1;

constexpr uint8_t ADMIN_QUERY_UNASSIGNED = 0x00;
constexpr uint8_t ADMIN_SET_NODE_ID = 0x11;
constexpr uint8_t ADMIN_CLEAR_NODE_ID = 0x12;
constexpr uint8_t ADMIN_NEED_NODE_ID = 0x20;
constexpr uint8_t UUID_BYTES = 6;

constexpr uint8_t CMD_CONNECT = 0x11;
constexpr uint8_t CMD_SEND_BLOCK = 0x12;
constexpr uint8_t CMD_EOF = 0x13;
constexpr uint8_t CMD_REQUEST_BLOCK = 0x14;
constexpr uint8_t CMD_COMPLETE = 0x15;

constexpr uint8_t REPLY_ACK = 0xA0;
constexpr uint8_t REPLY_NACK = 0xF1;
constexpr uint8_t REPLY_ERROR = 0xF2;
constexpr uint8_t REPLY_BUSY = 0xF3;

constexpr uint32_t BLOCK_BYTES = 64;
// An address and a block.
constexpr size_t MAX_COMMAND_PAYLOAD = 4 + BLOCK_BYTES;
// The longest reply is a block read back: the command, the address and the block.
constexpr size_t MAX_REPLY_PAYLOAD = 8 + BLOCK_BYTES;
constexpr size_t OVERHEAD_BYTES = 8;

inline uint32_t le32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) | (static_cast<uint32_t>(p[3]) << 24U);
}

inline void putLe32(uint8_t* p, uint32_t value)
{
    for (uint32_t i = 0; i < 4; ++i) {
        p[i] = static_cast<uint8_t>((value >> (8U * i)) & 0xFFU);
    }
}

// The CRC of Klipper's messages, which Katapult takes.
inline uint16_t crc16(const uint8_t* p, size_t n)
{
    uint32_t crc = 0xFFFF;
    for (size_t i = 0; i < n; ++i) {
        uint32_t d = p[i] ^ (crc & 0xFFU);
        d ^= (d & 0x0FU) << 4U;
        crc = ((d << 8U) | (crc >> 8U)) ^ (d >> 4U) ^ (d << 3U);
        crc &= 0xFFFFU;
    }
    return static_cast<uint16_t>(crc);
}

struct Packet
{
    uint8_t bytes[MAX_COMMAND_PAYLOAD + OVERHEAD_BYTES] = {};
    size_t size = 0;

    uint32_t frames() const { return static_cast<uint32_t>((size + 7) / 8); }
    hal::CanFrame frame(uint32_t index) const
    {
        VERTEX_ASSERT(index < frames());
        const size_t at = index * 8U;
        const size_t left = size - at;
        hal::CanFrame f;
        f.id = ID_NODE;
        f.dlc = static_cast<uint8_t>(left < 8 ? left : 8);
        std::memcpy(f.data.data(), &bytes[at], f.dlc);
        return f;
    }
};

inline Packet makeCommand(uint8_t command, const uint8_t* payload, size_t length)
{
    VERTEX_ASSERT(length <= MAX_COMMAND_PAYLOAD && length % 4 == 0);
    Packet p;
    p.bytes[0] = 0x01;
    p.bytes[1] = 0x88;
    p.bytes[2] = command;
    p.bytes[3] = static_cast<uint8_t>(length / 4);
    if (length != 0) {
        std::memcpy(&p.bytes[4], payload, length);
    }
    const uint16_t crc = crc16(&p.bytes[2], 2 + length);
    p.bytes[4 + length] = static_cast<uint8_t>(crc & 0xFFU);
    p.bytes[5 + length] = static_cast<uint8_t>(crc >> 8U);
    p.bytes[6 + length] = 0x99;
    p.bytes[7 + length] = 0x03;
    p.size = length + OVERHEAD_BYTES;
    return p;
}

enum class Reply : uint8_t {
    Incomplete,
    Done,
    Bad,
};

// Puts the frames of one reply together. After Done or Bad it takes nothing until reset().
class ReplyReader
{
  public:
    void reset() { size_ = 0; }

    Reply push(const hal::CanFrame& frame)
    {
        if (frame.dlc > sizeof bytes_ - size_) {
            return Reply::Bad;
        }
        std::memcpy(&bytes_[size_], frame.data.data(), frame.dlc);
        size_ += frame.dlc;
        if (size_ < 4) {
            return Reply::Incomplete;
        }
        const size_t payload = length();
        const size_t total = payload + OVERHEAD_BYTES;
        if (bytes_[0] != 0x01 || bytes_[1] != 0x88 || total > sizeof bytes_) {
            return Reply::Bad;
        }
        if (size_ < total) {
            return Reply::Incomplete;
        }
        const uint16_t got =
            static_cast<uint16_t>(bytes_[4 + payload] | (bytes_[5 + payload] << 8U));
        const bool whole = got == crc16(&bytes_[2], 2 + payload) && bytes_[total - 2] == 0x99 &&
                           bytes_[total - 1] == 0x03;
        return whole ? Reply::Done : Reply::Bad;
    }

    // Of a reply that is Done.
    uint8_t command() const { return bytes_[2]; }
    size_t length() const { return static_cast<size_t>(bytes_[3]) * 4U; }
    const uint8_t* payload() const { return &bytes_[4]; }

  private:
    uint8_t bytes_[MAX_REPLY_PAYLOAD + OVERHEAD_BYTES] = {};
    size_t size_ = 0;
};

} // namespace vertex::proto::katapult
