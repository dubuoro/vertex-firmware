#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/storage/Crc32.hpp"

namespace vertex::storage
{

// The persisted form of MachineConfig (configuration §2): little-endian fields one after the other,
// never the struct itself, whose padding and layout are the compiler's. A blob is
//   magic u32 | format_version u16 | payload_size u16 | sequence u32 | payload | crc32 u32
// with the CRC over every byte before it. Two copies are kept and the newer valid one is used, so a
// power cut during a write leaves the other copy whole.
constexpr uint32_t BLOB_MAGIC = 0x4358'5456U; // "VTXC"
constexpr uint16_t FORMAT_VERSION = 5;
constexpr size_t HEADER_SIZE = 12;
constexpr size_t AXIS_BYTES = 37;
constexpr size_t HEATER_BYTES = 20;
constexpr size_t PAYLOAD_SIZE = core::AXIS_COUNT * AXIS_BYTES + 2 * HEATER_BYTES + 34;
constexpr size_t BLOB_SIZE = HEADER_SIZE + PAYLOAD_SIZE + 4;

using BlobBytes = std::array<uint8_t, BLOB_SIZE>;

static_assert(PAYLOAD_SIZE == 185 && BLOB_SIZE == 201,
              "a change of the layout is a new FORMAT_VERSION");

namespace detail
{

struct Writer
{
    uint8_t* p;
    void u8(uint8_t v) { *p++ = v; }
    void u16(uint16_t v)
    {
        u8(static_cast<uint8_t>(v & 0xFFU));
        u8(static_cast<uint8_t>(v >> 8U));
    }
    void u32(uint32_t v)
    {
        u16(static_cast<uint16_t>(v & 0xFFFFU));
        u16(static_cast<uint16_t>(v >> 16U));
    }
    void f32(float v)
    {
        uint32_t bits = 0;
        std::memcpy(&bits, &v, sizeof bits);
        u32(bits);
    }
};

struct Reader
{
    const uint8_t* p;
    uint8_t u8() { return *p++; }
    uint16_t u16()
    {
        const uint16_t lo = u8();
        return static_cast<uint16_t>(lo | static_cast<uint16_t>(u8() << 8U));
    }
    uint32_t u32()
    {
        const uint32_t lo = u16();
        return lo | (static_cast<uint32_t>(u16()) << 16U);
    }
    float f32()
    {
        const uint32_t bits = u32();
        float v = 0.0F;
        std::memcpy(&v, &bits, sizeof v);
        return v;
    }
};

inline void putHeater(Writer& w, const core::HeaterConfig& h)
{
    w.f32(h.thermistor_beta);
    w.f32(h.thermistor_r25_ohm);
    w.f32(h.pid_kp);
    w.f32(h.pid_ki);
    w.f32(h.pid_kd);
}

inline core::HeaterConfig getHeater(Reader& r)
{
    core::HeaterConfig h = {};
    h.thermistor_beta = r.f32();
    h.thermistor_r25_ohm = r.f32();
    h.pid_kp = r.f32();
    h.pid_ki = r.f32();
    h.pid_kd = r.f32();
    return h;
}

} // namespace detail

// Writes the payload and returns the number of bytes written (PAYLOAD_SIZE).
inline size_t encodePayload(const core::MachineConfig& c, uint8_t* out)
{
    detail::Writer w{out};
    for (const core::AxisConfig& a : c.axes) {
        w.f32(a.steps_per_mm);
        w.u8(a.invert_direction ? 1U : 0U);
        w.f32(a.min_mm);
        w.f32(a.max_mm);
        w.f32(a.max_speed_mm_s);
        w.f32(a.max_accel_mm_s2);
        w.u16(a.run_current_ma);
        w.u16(a.hold_current_ma);
        w.f32(a.homing_fast_mm_s);
        w.f32(a.homing_slow_mm_s);
        w.f32(a.homing_retract_mm);
    }
    detail::putHeater(w, c.bed);
    w.f32(c.bed_max_temp_c);
    detail::putHeater(w, c.hotend);
    w.f32(c.extruder_steps_per_mm);
    w.u16(c.extruder_run_current_ma);
    w.u16(c.extruder_hold_current_ma);
    w.f32(c.extruder_max_speed_mm_s);
    w.f32(c.extruder_max_accel_mm_s2);
    w.f32(c.extruder_max_jump_mm_s);
    w.f32(c.pressure_advance_max_s);
    w.f32(c.part_fan_min_duty);
    w.u16(c.part_fan_kick_ms);
    return static_cast<size_t>(w.p - out);
}

inline void decodePayload(const uint8_t* in, core::MachineConfig& c)
{
    detail::Reader r{in};
    for (core::AxisConfig& a : c.axes) {
        a.steps_per_mm = r.f32();
        a.invert_direction = r.u8() != 0;
        a.min_mm = r.f32();
        a.max_mm = r.f32();
        a.max_speed_mm_s = r.f32();
        a.max_accel_mm_s2 = r.f32();
        a.run_current_ma = r.u16();
        a.hold_current_ma = r.u16();
        a.homing_fast_mm_s = r.f32();
        a.homing_slow_mm_s = r.f32();
        a.homing_retract_mm = r.f32();
    }
    c.bed = detail::getHeater(r);
    c.bed_max_temp_c = r.f32();
    c.hotend = detail::getHeater(r);
    c.extruder_steps_per_mm = r.f32();
    c.extruder_run_current_ma = r.u16();
    c.extruder_hold_current_ma = r.u16();
    c.extruder_max_speed_mm_s = r.f32();
    c.extruder_max_accel_mm_s2 = r.f32();
    c.extruder_max_jump_mm_s = r.f32();
    c.pressure_advance_max_s = r.f32();
    c.part_fan_min_duty = r.f32();
    c.part_fan_kick_ms = r.u16();
}

inline BlobBytes writeBlob(const core::MachineConfig& config, uint32_t sequence)
{
    BlobBytes blob = {};
    detail::Writer w{blob.data()};
    w.u32(BLOB_MAGIC);
    w.u16(FORMAT_VERSION);
    w.u16(static_cast<uint16_t>(PAYLOAD_SIZE));
    w.u32(sequence);
    w.p += encodePayload(config, w.p);
    w.u32(crc32(blob.data(), BLOB_SIZE - 4));
    return blob;
}

// Refuses a blob that is not ours, of another format, of another size or damaged, each with its own
// status. The version is checked before the size and the CRC: another version may lay the bytes out
// differently. Whether the values are in range is the validation of the composition root.
[[nodiscard]] inline core::Status readBlob(const BlobBytes& blob, core::MachineConfig& out,
                                           uint32_t& sequence)
{
    detail::Reader r{blob.data()};
    if (r.u32() != BLOB_MAGIC) {
        return core::Status::BlobMagic;
    }
    if (r.u16() != FORMAT_VERSION) {
        return core::Status::BlobVersion;
    }
    if (r.u16() != PAYLOAD_SIZE) {
        return core::Status::BlobSize;
    }
    const uint32_t seq = r.u32();
    detail::Reader tail{blob.data() + BLOB_SIZE - 4};
    if (tail.u32() != crc32(blob.data(), BLOB_SIZE - 4)) {
        return core::Status::BlobCrc;
    }
    decodePayload(blob.data() + HEADER_SIZE, out);
    sequence = seq;
    return core::Status::Ok;
}

// The newer valid of two copies; `which` is its index. The next write goes to the other copy with
// sequence + 1, so the copy in use is never the one being overwritten. The sequence compares
// across a wrap. With no valid copy the result is BlobVersion if a copy was of another format
// (a newer firmware wrote it) and NoValidCopy otherwise.
[[nodiscard]] inline core::Status chooseCopy(const BlobBytes& a, const BlobBytes& b,
                                             core::MachineConfig& out, uint32_t& sequence,
                                             int& which)
{
    core::MachineConfig ca = {};
    core::MachineConfig cb = {};
    uint32_t sa = 0;
    uint32_t sb = 0;
    const core::Status ra = readBlob(a, ca, sa);
    const core::Status rb = readBlob(b, cb, sb);
    const bool a_ok = ra == core::Status::Ok;
    const bool b_ok = rb == core::Status::Ok;
    if (!a_ok && !b_ok) {
        return (ra == core::Status::BlobVersion || rb == core::Status::BlobVersion)
                   ? core::Status::BlobVersion
                   : core::Status::NoValidCopy;
    }
    const bool use_b = b_ok && (!a_ok || static_cast<int32_t>(sb - sa) > 0);
    out = use_b ? cb : ca;
    sequence = use_b ? sb : sa;
    which = use_b ? 1 : 0;
    return core::Status::Ok;
}

} // namespace vertex::storage
