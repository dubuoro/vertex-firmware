#include "vertex/app/MeshProbe.hpp"

#include <cmath>

namespace vertex::app
{

namespace
{

static_assert(gcode::MESH_MIN_POINTS == motion::BedMesh::MIN_POINTS &&
              gcode::MESH_MAX_POINTS == motion::BedMesh::MAX_POINTS);

constexpr float SLACK_MM = 0.0005F; // of float: 1.0 less 0.2 is a step of 0.2

float along(const motion::BedMesh& mesh, uint8_t side, uint8_t index)
{
    return mesh.min_mm[side] + (mesh.max_mm[side] - mesh.min_mm[side]) * static_cast<float>(index) /
                                   static_cast<float>(mesh.points[side] - 1);
}

} // namespace

bool MeshProbe::begin(motion::BedMesh& mesh, const core::MachineConfig& config,
                      const uint8_t (&points)[2])
{
    mesh = motion::BedMesh{};
    for (uint8_t side = 0; side < 2; ++side) {
        mesh.min_mm[side] = config.axes[side].min_mm + INSET_MM;
        mesh.max_mm[side] = config.axes[side].max_mm - INSET_MM;
        mesh.points[side] = points[side];
    }
    mesh_ = &mesh;
    done_ = 0;
    arrive();
    return mesh.valid() && config.axes[2].max_mm >= TRAVEL_Z_MM + BOB_MM;
}

void MeshProbe::arrive()
{
    z_ = TRAVEL_Z_MM;
    tried_count_ = 0;
}

void MeshProbe::remember(float mm)
{
    uint8_t at = tried_count_;
    for (uint8_t i = 0; i < tried_count_; ++i) {
        if (std::fabs(tried_[i] - mm) <= SLACK_MM) {
            return;
        }
        if (tried_count_ == TRIED &&
            (at == TRIED || std::fabs(tried_[i] - mm) > std::fabs(tried_[at] - mm))) {
            at = i;
        }
    }
    tried_[at] = mm;
    tried_count_ = tried_count_ < TRIED ? static_cast<uint8_t>(tried_count_ + 1U) : TRIED;
}

bool MeshProbe::lower(float& mm) const
{
    bool found = false;
    for (uint8_t i = 0; i < tried_count_; ++i) {
        if (tried_[i] < z_ - SLACK_MM && (!found || tried_[i] > mm)) {
            mm = tried_[i];
            found = true;
        }
    }
    return found;
}

bool MeshProbe::upper(float& mm) const
{
    bool found = false;
    for (uint8_t i = 0; i < tried_count_; ++i) {
        if (tried_[i] > z_ + SLACK_MM && (!found || tried_[i] < mm)) {
            mm = tried_[i];
            found = true;
        }
    }
    return found;
}

// Every other row is taken backwards, so that no travel crosses the bed.
uint8_t MeshProbe::column() const
{
    const uint8_t at = static_cast<uint8_t>(done_ % mesh_->points[0]);
    return row() % 2 == 0 ? at : static_cast<uint8_t>(mesh_->points[0] - 1U - at);
}

float MeshProbe::x() const
{
    return along(*mesh_, 0, column());
}

float MeshProbe::y() const
{
    return along(*mesh_, 1, row());
}

MeshProbe::Test MeshProbe::test(const gcode::Command& command)
{
    using gcode::Bisect;
    float to = z_ + command.value_mm[2];
    if (command.bisect == Bisect::Down || command.bisect == Bisect::DownAll) {
        to = z_ - MAX_DOWN_MM;
        float tried = 0.0F;
        if (lower(tried)) {
            const float half = command.bisect == Bisect::Down ? 0.5F : 1.0F;
            const float near = z_ + (tried - z_) * half;
            to = near > to ? near : to;
        }
    } else if (command.bisect == Bisect::Up || command.bisect == Bisect::UpAll) {
        to = z_ + MAX_DOWN_MM;
        float tried = 0.0F;
        if (upper(tried)) {
            const float half = command.bisect == Bisect::Up ? 0.5F : 1.0F;
            const float near = z_ + (tried - z_) * half;
            to = near < to ? near : to;
        }
    }
    if (!(to >= LOWEST_MM - SLACK_MM && to <= TRAVEL_Z_MM + SLACK_MM)) {
        return Test::OutOfRange;
    }
    if (to < NEAR_MM - SLACK_MM && z_ - to > MAX_DOWN_MM + SLACK_MM) {
        return Test::TooFarDown;
    }
    remember(z_);
    z_ = to;
    return Test::Move;
}

bool MeshProbe::accept()
{
    constexpr float MOST_MM = motion::BedMesh::MAX_OFFSET_MM;
    if (z_ > MOST_MM + SLACK_MM) {
        return false;
    }
    // Float may leave it a hair past what a mesh takes, on either side.
    const float under = z_ < MOST_MM ? z_ : MOST_MM;
    mesh_->offset_mm[row()][column()] = under > LOWEST_MM ? under : LOWEST_MM;
    return true;
}

bool MeshProbe::next()
{
    ++done_;
    if (done_ == count()) {
        return false;
    }
    arrive();
    return true;
}

} // namespace vertex::app
