// Versioned persisted blob (issue #25, question 3): header with version, payload size and CRC,
// then the payload of that version. Version N+1 code reads a blob of version N by migrating it
// step by step, and refuses a newer or damaged one with a status. Host code, throwaway.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace vertex::spike
{

enum class BlobStatus : uint8_t
{
    Ok,
    Corrupt,      // CRC does not match
    BadSize,      // payload size is not the size of that version
    TooNew,       // written by a newer firmware: refused, not guessed
    Unknown,      // version 0 or a gap
};

struct BlobHeader
{
    uint16_t version;
    uint16_t payload_size;
    uint32_t crc;  // over the payload
};
static_assert(sizeof(BlobHeader) == 8, "wire header");

// Version 1: the first calibration blob.
struct ConfigV1
{
    int32_t steps_per_mm_x100[3];
    float max_accel;
};
static_assert(sizeof(ConfigV1) == 16, "persisted layout, version 1");

// Version 2 appends two fields; every v1 field keeps its offset.
struct ConfigV2
{
    int32_t steps_per_mm_x100[3];
    float max_accel;
    float junction_dev;
    uint32_t flags;
};
static_assert(sizeof(ConfigV2) == 24, "persisted layout, version 2");
static_assert(offsetof(ConfigV2, max_accel) == offsetof(ConfigV1, max_accel), "v1 fields keep their place");

using Config = ConfigV2;  // what the running firmware uses
constexpr uint16_t CURRENT_VERSION = 2;
constexpr float DEFAULT_JUNCTION_DEV = 0.05F;  // what a v1 blob gets for the field it lacks

inline uint32_t crc32(const uint8_t* data, size_t n)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (size_t i = 0; i < n; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1U) ^ (0xEDB88320U & (0U - (crc & 1U)));
        }
    }
    return ~crc;
}

/// Serialises `config` as the current version into `out` (header then payload); returns its size.
inline size_t writeBlob(const Config& config, uint8_t* out)
{
    BlobHeader header{CURRENT_VERSION, static_cast<uint16_t>(sizeof(Config)), 0};
    header.crc = crc32(reinterpret_cast<const uint8_t*>(&config), sizeof config);
    std::memcpy(out, &header, sizeof header);
    std::memcpy(out + sizeof header, &config, sizeof config);
    return sizeof header + sizeof config;
}

/// Reads a blob of any version up to the current one into `config`.
inline BlobStatus readBlob(const uint8_t* in, size_t n, Config& config)
{
    BlobHeader header;
    if (n < sizeof header) {
        return BlobStatus::BadSize;
    }
    std::memcpy(&header, in, sizeof header);
    if (header.version == 0) {
        return BlobStatus::Unknown;
    }
    if (header.version > CURRENT_VERSION) {
        return BlobStatus::TooNew;
    }
    const size_t expected = header.version == 1 ? sizeof(ConfigV1) : sizeof(ConfigV2);
    if (header.payload_size != expected || n < sizeof header + expected) {
        return BlobStatus::BadSize;
    }
    const uint8_t* payload = in + sizeof header;
    if (crc32(payload, expected) != header.crc) {
        return BlobStatus::Corrupt;
    }
    if (header.version == 1) {
        ConfigV1 old;
        std::memcpy(&old, payload, sizeof old);
        std::memcpy(config.steps_per_mm_x100, old.steps_per_mm_x100, sizeof old.steps_per_mm_x100);
        config.max_accel = old.max_accel;
        config.junction_dev = DEFAULT_JUNCTION_DEV;
        config.flags = 0;
    } else {
        std::memcpy(&config, payload, sizeof config);
    }
    return BlobStatus::Ok;
}

}  // namespace vertex::spike
