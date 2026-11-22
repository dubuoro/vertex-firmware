#pragma once

#include <cstddef>
#include <cstdint>

namespace vertex::storage
{

// CRC-32 (IEEE 802.3, reflected, as zlib). Bit by bit: no table in flash or RAM, and a blob is a
// few hundred bytes that is read at boot and written while the machine is stopped.
constexpr uint32_t crc32(const uint8_t* data, size_t size)
{
    uint32_t crc = 0xFFFF'FFFFU;
    for (size_t i = 0; i < size; ++i) {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (crc & 1U) != 0 ? (crc >> 1U) ^ 0xEDB8'8320U : crc >> 1U;
        }
    }
    return ~crc;
}

} // namespace vertex::storage
