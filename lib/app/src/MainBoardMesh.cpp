// The one mesh of the board, in use or not, and the offset of Z: kept in flash together (#334,
// #335, bed-mesh §4 and §5).
#include <cmath>
#include <cstring>

#include "vertex/app/MainBoard.hpp"
#include "vertex/app/MeshBlob.hpp"
#include "vertex/app/fixed_text.hpp"

namespace vertex::app
{

MainBoard::MeshInfo MainBoard::meshInfo() const
{
    return {has_mesh_ ? &meshes_[mesh_slot_] : nullptr,
            mesh_active_,
            mesh_unsaved_,
            has_tuned_[BED] || has_tuned_[HOTEND],
            z_offset_mm_ - z_saved_mm_,
            z_to_save_mm_ != z_saved_mm_,
            mesh_revision_};
}

// The newer whole copy. None is no fault: the board prints without a mesh, and says so if there
// was something to read.
void MainBoard::loadMesh()
{
    bool spoiled = false;
    bool found = false;
    for (uint8_t copy = 0; copy < hal::BLOB_COPY_COUNT; ++copy) {
        MeshBytes bytes{};
        if (ports_.mesh_store.read(copy, bytes.data(), bytes.size()) != core::Status::Ok) {
            notify("// bed mesh: no storage");
            return;
        }
        motion::BedMesh mesh;
        float z_offset = 0.0F;
        uint32_t sequence = 0;
        if (readMesh(bytes, mesh, z_offset, sequence) != core::Status::Ok) {
            bool erased = true;
            for (const uint8_t byte : bytes) {
                erased = erased && byte == 0xFF;
            }
            spoiled = spoiled || !erased;
        } else if (!found || static_cast<int32_t>(sequence - mesh_sequence_) > 0) {
            found = true;
            meshes_[mesh_slot_] = mesh;
            z_offset_mm_ = z_offset;
            mesh_sequence_ = sequence;
            mesh_copy_ = copy;
        }
    }
    has_mesh_ = found && meshes_[mesh_slot_].valid();
    mesh_stored_ = has_mesh_;
    z_saved_mm_ = z_offset_mm_;
    z_to_save_mm_ = z_offset_mm_;
    ports_.motion.setZOffset(z_offset_mm_);
    if (z_offset_mm_ != 0.0F) {
        tellZOffset("// z offset: ", z_offset_mm_);
    }
    if (has_mesh_) {
        mesh_active_ = ports_.motion.setMesh(&meshes_[mesh_slot_]) == core::Status::Ok;
        ++mesh_revision_;
        notify(mesh_active_ ? "// bed mesh: loaded" : "// bed mesh: not in use");
    } else if (!found && spoiled) {
        notify("// bed mesh: the stored one is not valid");
    }
}

// Z does not move: the next line that names an axis takes it to its place.
core::Status MainBoard::useMesh(bool on)
{
    if (ports_.latch.tripped() || state_ != core::TopState::Idle) {
        return core::Status::Rejected;
    }
    if (on && !has_mesh_) {
        return core::Status::NoMesh;
    }
    const core::Status set = ports_.motion.setMesh(on ? &meshes_[mesh_slot_] : nullptr);
    if (set == core::Status::Ok) {
        mesh_active_ = on;
        ++mesh_revision_;
    }
    return set;
}

core::Status MainBoard::removeMesh()
{
    if (!has_mesh_) {
        return core::Status::NoMesh;
    }
    const core::Status off = useMesh(false);
    if (off == core::Status::Ok) {
        has_mesh_ = false;
        mesh_unsaved_ = mesh_stored_;
    }
    return off;
}

void MainBoard::tellZOffset(const char* text, float mm)
{
    char line[80];
    *writeFixed(add(line, text), mm, 3) = '\0';
    notify(line);
}

// SET_GCODE_OFFSET. The value of the line is over the saved offset, as the web interface shows it.
// During a job the moves of the file take it, and none is added; at rest MOVE=1 goes there.
core::Status MainBoard::setZOffset(const gcode::Command& command)
{
    if (ports_.latch.tripped()) {
        return core::Status::Rejected;
    }
    const float before = z_offset_mm_;
    const float to = (command.adjust ? before : z_saved_mm_) + command.value_mm[2];
    // The room is for the sums of small steps, which do not end on the limit itself.
    if (!(std::fabs(to) <= MAX_Z_OFFSET_MM + 0.0005F)) {
        return core::Status::TravelLimitsRange;
    }
    const bool go = command.move && (!jobActive() || reply_ == &job_);
    // Moves are of the motor until then, and one would take off the offset that Z has.
    if (go && facets_.homed_mask != (1U << core::AXIS_COUNT) - 1U) {
        return core::Status::NotHomed;
    }
    z_offset_mm_ = std::fmin(std::fmax(to, -MAX_Z_OFFSET_MM), MAX_Z_OFFSET_MM);
    ports_.motion.setZOffset(z_offset_mm_);
    if (!go) {
        return core::Status::Ok;
    }
    gcode::Command move;
    move.type = gcode::CommandType::Move;
    move.axis_mask = 1U << 2U;
    move.value_mm[2] = position_mm_[2];
    move.has_feed = true;
    move.feed_mm_min = 300.0F;
    const core::Status status = startMove(move);
    if (status != core::Status::Ok) {
        z_offset_mm_ = before; // a refused line changes nothing
        ports_.motion.setZOffset(before);
    }
    return status;
}

// Z_OFFSET_APPLY_ENDSTOP, which the save button of the web interface sends before SAVE_CONFIG.
core::Status MainBoard::keepZOffset()
{
    z_to_save_mm_ = z_offset_mm_;
    ++mesh_revision_;
    tellZOffset("// z offset to save: ", z_to_save_mm_);
    return core::Status::Ok;
}

// SAVE_CONFIG. The mesh and the offset are in use already, so they
// need no reset, and are saved with the heaters on.
core::Status MainBoard::save()
{
    if (!mesh_unsaved_ && z_to_save_mm_ == z_saved_mm_) {
        return saveConfig();
    }
    const core::Status mesh = saveMesh();
    if (mesh != core::Status::Ok || (!has_tuned_[BED] && !has_tuned_[HOTEND])) {
        return mesh;
    }
    if (hotend_c_ != 0 || bed_.target() > 0.0F) {
        reply("// gains not saved: turn the heaters off first");
        return core::Status::Ok;
    }
    return saveConfig();
}

// A write suspends both cores. The gate of the bed is low for all of it, so nothing is left heating
// with no one to watch it, and the claim that the bed holds is given back for as long (ADR 0041).
core::Status MainBoard::saveMesh()
{
    if (ports_.latch.tripped() || state_ != core::TopState::Idle || jobActive() || updating() ||
        holding_ || ports_.steps.running()) {
        return core::Status::Rejected;
    }
    const MeshBytes blob = writeMesh(has_mesh_ ? meshes_[mesh_slot_] : motion::BedMesh{},
                                     z_to_save_mm_, mesh_sequence_ + 1U);
    MeshBytes back{};
    const uint8_t target = static_cast<uint8_t>(1U - mesh_copy_);
    ports_.bed_heater.off(); // BedHeater sets it again at its next sample
    const bool claimed = motion_claimed_;
    if (claimed) {
        ports_.interlock.releaseMotion();
        motion_claimed_ = false;
    }
    const core::Status status = writeCopy(ports_.mesh_flash, ports_.mesh_store, target, blob.data(),
                                          back.data(), blob.size());
    if (claimed && claimMotion() != core::Status::Ok) {
        dropHeatTargets(); // another write is under way, which the bed must not heat through
    }
    if (status == core::Status::Ok) {
        mesh_copy_ = target;
        ++mesh_sequence_;
        mesh_stored_ = has_mesh_;
        mesh_unsaved_ = false;
        if (z_to_save_mm_ != z_saved_mm_) {
            z_saved_mm_ = z_to_save_mm_;
            tellZOffset("// z offset saved: ", z_saved_mm_);
        }
        ++mesh_revision_;
    }
    return status;
}

// The copy in use is never written: a save that fails, or a power cut in it, leaves it whole.
core::Status MainBoard::writeCopy(storage::FlashGate& flash, hal::IBlobStore& store, uint8_t copy,
                                  const uint8_t* blob, uint8_t* back, size_t size)
{
    core::Status status = flash.erase(copy);
    if (status == core::Status::Ok) {
        status = flash.write(copy * static_cast<uint32_t>(hal::FLASH_SECTOR_BYTES), blob, size);
    }
    if (status == core::Status::Ok) {
        status = store.read(copy, back, size);
    }
    if (status == core::Status::Rejected) {
        return status; // another holds the flash
    }
    if (status != core::Status::Ok || std::memcmp(back, blob, size) != 0) {
        // What could not be verified must not be the newer copy at the next boot.
        (void)flash.erase(copy);
        return core::Status::IoError;
    }
    return core::Status::Ok;
}

} // namespace vertex::app
