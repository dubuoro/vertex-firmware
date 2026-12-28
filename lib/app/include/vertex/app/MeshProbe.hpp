#pragma once

#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/gcode/Parser.hpp"
#include "vertex/motion/BedMesh.hpp"

namespace vertex::app
{

// The points of a mesh probed by hand, one after the other, and the heights tried at the present
// one (#333). It knows nothing of the motion module's stream: the state task makes the moves.
class MeshProbe
{
  public:
    static constexpr float TRAVEL_Z_MM = 5.0F; // between the points, and the highest one tried
    static constexpr float BOB_MM = 0.5F;      // a height above is passed by this and come back to
    static constexpr float INSET_MM = 20.0F;   // of the outer points from the ends of the travel
    static constexpr float LOWEST_MM = -motion::BedMesh::MAX_OFFSET_MM;
    // Near the bed one line lowers the nozzle by this at most: a button of 1 mm would drive it in.
    static constexpr float NEAR_MM = 1.0F;
    static constexpr float MAX_DOWN_MM = 0.2F;

    enum class Test : uint8_t { Move, TooFarDown, OutOfRange };

    // The points go to `mesh`, which must outlive the probing. False when the travel has no room.
    [[nodiscard]] bool begin(motion::BedMesh& mesh, const core::MachineConfig& config,
                             const uint8_t (&points)[2]);
    float x() const;
    float y() const;
    float z() const { return z_; }
    // Where the height asked for by a TESTZ is. With Move the caller goes there, and it is z() now.
    Test test(const gcode::Command& command);
    // Keeps the height of the present point. False when it is over what a mesh holds.
    [[nodiscard]] bool accept();
    // Goes on to the next point; false when that was the last one.
    [[nodiscard]] bool next();
    uint16_t point() const { return static_cast<uint16_t>(done_ + 1U); }
    uint16_t count() const { return static_cast<uint16_t>(mesh_->points[0] * mesh_->points[1]); }

    // The nearest heights tried under and over the present one, which `mm` takes.
    bool lower(float& mm) const;
    bool upper(float& mm) const;

  private:
    uint8_t row() const { return static_cast<uint8_t>(done_ / mesh_->points[0]); }
    uint8_t column() const;
    void arrive();
    void remember(float mm);

    motion::BedMesh* mesh_ = nullptr;
    uint8_t done_ = 0;
    float z_ = 0.0F;
    // Those tried at this point, in no order. Full, the farthest one is forgotten.
    static constexpr uint8_t TRIED = 32;
    float tried_[TRIED] = {};
    uint8_t tried_count_ = 0;
};

} // namespace vertex::app
