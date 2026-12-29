#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"
#include "vertex/motion/BedMesh.hpp"
#include "vertex/storage/MachineConfigBlob.hpp"

namespace vertex::app
{

// The stored form of the bed mesh and of the Z offset (storage §9), as that of the configuration:
//   magic u32 | format_version u16 | payload_size u16 | sequence u32 | payload | crc32 u32
// The offsets are always the whole table. A mesh of no points is the record that there is none: it
// is newer than the copy it replaces, which would otherwise come back.
constexpr uint32_t MESH_MAGIC = 0x4D58'5456U; // "VTXM"
constexpr uint16_t MESH_VERSION = 2;
constexpr size_t MESH_PAYLOAD =
    2 + 5 * 4 + 4 * motion::BedMesh::MAX_POINTS * motion::BedMesh::MAX_POINTS;
constexpr size_t MESH_BLOB = storage::HEADER_SIZE + MESH_PAYLOAD + 4;

static_assert(MESH_PAYLOAD == 218 && MESH_BLOB == 234,
              "a change of the layout is a new MESH_VERSION");

// The Z offset, in use or saved, is within this on each side.
constexpr float MAX_Z_OFFSET_MM = 1.0F;

using MeshBytes = std::array<uint8_t, MESH_BLOB>;

inline MeshBytes writeMesh(const motion::BedMesh& mesh, float z_offset_mm, uint32_t sequence)
{
    MeshBytes blob = {};
    storage::detail::Writer w{blob.data()};
    w.u32(MESH_MAGIC);
    w.u16(MESH_VERSION);
    w.u16(static_cast<uint16_t>(MESH_PAYLOAD));
    w.u32(sequence);
    for (uint8_t side = 0; side < 2; ++side) {
        w.u8(mesh.points[side]);
        w.f32(mesh.min_mm[side]);
        w.f32(mesh.max_mm[side]);
    }
    for (const auto& row : mesh.offset_mm) {
        for (const float mm : row) {
            w.f32(mm);
        }
    }
    w.f32(z_offset_mm);
    w.u32(storage::crc32(blob.data(), MESH_BLOB - 4));
    return blob;
}

// A copy that is whole: `out` is a valid mesh, or one of no points.
[[nodiscard]] inline core::Status readMesh(const MeshBytes& blob, motion::BedMesh& out,
                                           float& z_offset_mm, uint32_t& sequence)
{
    storage::detail::Reader r{blob.data()};
    if (r.u32() != MESH_MAGIC) {
        return core::Status::BlobMagic;
    }
    if (r.u16() != MESH_VERSION) {
        return core::Status::BlobVersion;
    }
    if (r.u16() != MESH_PAYLOAD) {
        return core::Status::BlobSize;
    }
    const uint32_t seq = r.u32();
    storage::detail::Reader tail{blob.data() + MESH_BLOB - 4};
    if (tail.u32() != storage::crc32(blob.data(), MESH_BLOB - 4)) {
        return core::Status::BlobCrc;
    }
    motion::BedMesh mesh;
    for (uint8_t side = 0; side < 2; ++side) {
        mesh.points[side] = r.u8();
        mesh.min_mm[side] = r.f32();
        mesh.max_mm[side] = r.f32();
    }
    for (auto& row : mesh.offset_mm) {
        for (float& mm : row) {
            mm = r.f32();
        }
    }
    const float offset = r.f32();
    const bool none = mesh.points[0] == 0 && mesh.points[1] == 0;
    if ((!none && !mesh.valid()) || !(std::fabs(offset) <= MAX_Z_OFFSET_MM)) {
        return core::Status::Rejected;
    }
    out = mesh;
    z_offset_mm = offset;
    sequence = seq;
    return core::Status::Ok;
}

} // namespace vertex::app
