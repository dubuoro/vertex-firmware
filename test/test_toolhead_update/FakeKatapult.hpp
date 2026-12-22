#pragma once

// The bootloader of the toolhead on the virtual bus, as far as the host side sees it (update
// section 3, ADR 0010): it takes the node id, parses the commands out of the frames, holds the
// flash, and is deaf while a command is cut short. The faults are set by the test.
#include <cstdint>
#include <cstring>

#include "vertex/hal/ICanBus.hpp"
#include "vertex/proto/Katapult.hpp"
#include "vertex/proto/Messages.hpp"

namespace vertex::test
{

namespace kat = vertex::proto::katapult;

class FakeKatapult
{
  public:
    static constexpr uint32_t FLASH_BASE = 0x08000000;
    static constexpr uint32_t FLASH_BYTES = 0x20000;
    static constexpr uint32_t LAUNCH = 0x08002000;
    static constexpr uint32_t APPLICATION = LAUNCH + 0x800;

    explicit FakeKatapult(hal::ICanBus& bus) : bus_(bus) { std::memset(flash_, 0xFF, FLASH_BYTES); }

    // Faults.
    bool present = true; // false: nothing on the bus answers
    bool in_bootloader = false;
    uint32_t dies_after = 0;   // commands answered before the toolhead goes silent; 0: never
    uint32_t drop_replies = 0; // the next replies lost
    uint32_t nacks = 0;        // the next commands refused with a NACK
    uint8_t error_on = 0;      // the command answered with a command error
    uint8_t mute_on = 0;       // the command carried out and its reply lost
    bool corrupt_read = false; // every block read back differs
    uint32_t launch = LAUNCH;  // what CONNECT reports

    // What happened.
    uint32_t commands = 0;
    uint32_t writes = 0;
    uint32_t first_write = 0;
    uint32_t last_write = 0;
    bool completed = false;
    uint32_t periodic = 0;                   // SYNC and HELLO of the main board seen
    size_t pending() const { return size_; } // bytes of a command not yet whole

    const uint8_t* at(uint32_t address) const { return &flash_[address - FLASH_BASE]; }
    // Bytes left by a command that its sender cut short.
    void leaveHalfCommand()
    {
        const uint8_t half[12] = {0x01, 0x88, 0x12, 0x11, 0, 0x28, 0, 0x08, 1, 2, 3, 4};
        std::memcpy(buffer_, half, sizeof half);
        size_ = sizeof half;
    }
    // A toolhead that died is power cycled: it starts in the bootloader when it has no
    // application.
    void powerCycle()
    {
        dies_after = 0;
        present = true;
        assigned_ = false;
        size_ = 0;
        deaf_ = false;
        in_bootloader = !applicationValid();
        completed = false;
    }
    bool applicationValid() const
    {
        const uint32_t word = kat::le32(at(LAUNCH));
        return word != 0 && word != 0xFFFFFFFFU;
    }

    void poll()
    {
        hal::CanFrame frame;
        while (bus_.receive(frame)) {
            if (frame.id == static_cast<uint32_t>(proto::MessageId::Sync) ||
                frame.id == static_cast<uint32_t>(proto::MessageId::HelloMain)) {
                ++periodic;
            }
            if (!present) {
                continue;
            }
            if (!in_bootloader) {
                if (proto::classify(frame) == proto::MessageType::BootRequest) {
                    in_bootloader = true;
                    assigned_ = false;
                }
            } else if (frame.id == kat::ID_ADMIN) {
                admin(frame);
            } else if (frame.id == kat::ID_NODE && assigned_) {
                node(frame);
            }
        }
    }

  private:
    void admin(const hal::CanFrame& frame)
    {
        if (frame.data[0] == kat::ADMIN_CLEAR_NODE_ID) {
            assigned_ = false;
        } else if (frame.data[0] == kat::ADMIN_QUERY_UNASSIGNED && !assigned_) {
            hal::CanFrame reply;
            reply.id = kat::ID_ADMIN_REPLY;
            reply.dlc = 8;
            reply.data = {kat::ADMIN_NEED_NODE_ID, 1, 2, 3, 4, 5, 6, 0x11};
            (void)bus_.send(reply);
        } else if (frame.data[0] == kat::ADMIN_SET_NODE_ID && frame.dlc == 8 &&
                   frame.data[1] == 1 && frame.data[6] == 6 && frame.data[7] == kat::NODE_ID) {
            assigned_ = true;
        }
    }

    void node(const hal::CanFrame& frame)
    {
        for (uint8_t i = 0; i < frame.dlc; ++i) {
            // A message that does not parse is found again at every pass, by its own first byte,
            // and nothing behind it is read until the power is cut (command.c, phase 0 report).
            if (deaf_ || (size_ == 0 && frame.data[i] != 0x01)) {
                continue;
            }
            buffer_[size_++] = frame.data[i];
            if (size_ < 4) {
                continue;
            }
            const size_t payload = static_cast<size_t>(buffer_[3]) * 4U;
            const size_t total = payload + kat::OVERHEAD_BYTES;
            if (total > sizeof buffer_) {
                deaf_ = true;
            } else if (size_ == total) {
                size_ = 0;
                const uint16_t crc = kat::crc16(&buffer_[2], 2 + payload);
                if (buffer_[1] != 0x88 || buffer_[4 + payload] != (crc & 0xFFU) ||
                    buffer_[5 + payload] != (crc >> 8U) || buffer_[total - 1] != 0x03) {
                    deaf_ = true;
                } else {
                    execute(buffer_[2], &buffer_[4], payload);
                }
            }
        }
    }

    void execute(uint8_t command, const uint8_t* payload, size_t length)
    {
        ++commands;
        if (dies_after != 0 && commands > dies_after) {
            present = false;
            return;
        }
        if (nacks != 0) {
            --nacks;
            reply(kat::REPLY_NACK, nullptr, 0);
            return;
        }
        if (command == error_on) {
            reply(kat::REPLY_ERROR, nullptr, 0);
            return;
        }
        uint8_t out[kat::MAX_REPLY_PAYLOAD] = {};
        kat::putLe32(out, command);
        size_t size = 4;
        if (command == kat::CMD_CONNECT) {
            kat::putLe32(&out[4], 0x00010100);
            kat::putLe32(&out[8], launch);
            kat::putLe32(&out[12], kat::BLOCK_BYTES);
            std::memcpy(&out[16], "stm32g0b1xx", 12);
            size = 28;
        } else if (command == kat::CMD_SEND_BLOCK && length == 4 + kat::BLOCK_BYTES) {
            const uint32_t address = kat::le32(payload);
            std::memcpy(&flash_[address - FLASH_BASE], &payload[4], kat::BLOCK_BYTES);
            first_write = writes == 0 ? address : first_write;
            last_write = address;
            ++writes;
            kat::putLe32(&out[4], address);
            size = 8;
        } else if (command == kat::CMD_REQUEST_BLOCK && length == 4) {
            const uint32_t address = kat::le32(payload);
            kat::putLe32(&out[4], address);
            std::memcpy(&out[8], at(address), kat::BLOCK_BYTES);
            if (corrupt_read) {
                out[8] = static_cast<uint8_t>(out[8] ^ 1U);
            }
            size = 8 + kat::BLOCK_BYTES;
        } else if (command == kat::CMD_EOF) {
            kat::putLe32(&out[4], 1);
            size = 8;
        }
        if (command != mute_on) {
            reply(kat::REPLY_ACK, out, size);
        }
        if (command == kat::CMD_COMPLETE) {
            completed = true;
            in_bootloader = !applicationValid();
            assigned_ = false;
        }
    }

    // A reply is a packet as a command is, on the next identifier.
    void reply(uint8_t status, const uint8_t* payload, size_t length)
    {
        if (drop_replies != 0) {
            --drop_replies;
            return;
        }
        uint8_t bytes[kat::MAX_REPLY_PAYLOAD + kat::OVERHEAD_BYTES] = {0x01, 0x88, status};
        bytes[3] = static_cast<uint8_t>(length / 4);
        if (length != 0) {
            std::memcpy(&bytes[4], payload, length);
        }
        const uint16_t crc = kat::crc16(&bytes[2], 2 + length);
        bytes[4 + length] = static_cast<uint8_t>(crc & 0xFFU);
        bytes[5 + length] = static_cast<uint8_t>(crc >> 8U);
        bytes[6 + length] = 0x99;
        bytes[7 + length] = 0x03;
        const size_t total = length + kat::OVERHEAD_BYTES;
        for (size_t at = 0; at < total; at += 8) {
            hal::CanFrame f;
            f.id = kat::ID_REPLY;
            f.dlc = static_cast<uint8_t>(total - at < 8 ? total - at : 8);
            std::memcpy(f.data.data(), &bytes[at], f.dlc);
            (void)bus_.send(f);
        }
    }

    hal::ICanBus& bus_;
    uint8_t flash_[FLASH_BYTES] = {};
    uint8_t buffer_[kat::MAX_COMMAND_PAYLOAD + kat::OVERHEAD_BYTES] = {};
    size_t size_ = 0;
    bool assigned_ = false;
    bool deaf_ = false;
};

} // namespace vertex::test
