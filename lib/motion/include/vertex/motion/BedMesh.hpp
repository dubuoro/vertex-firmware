#pragma once

#include <cstdint>

namespace vertex::motion
{

// How far the bed is from Z zero at a grid of points, mm, and the correction of Z between them
// (ADR 0040).
struct BedMesh
{
    static constexpr uint8_t MIN_POINTS = 2;
    static constexpr uint8_t MAX_POINTS = 7;
    static constexpr float MAX_OFFSET_MM = 1.0F;
    // The correction is whole at Z zero and gone from here up.
    static constexpr float FADE_END_MM = 10.0F;

    float min_mm[2] = {}; // X and Y of the first point
    float max_mm[2] = {}; // and of the last one
    uint8_t points[2] = {};
    float offset_mm[MAX_POINTS][MAX_POINTS] = {}; // [y][x]

    bool valid() const;
    // The bicubic surface through the points. Outside them, that of the nearest edge.
    float offset(float x_mm, float y_mm) const;
    // The Z of the motor for a Z asked for, and back.
    float toMotor(float x_mm, float y_mm, float z_mm) const;
    float fromMotor(float x_mm, float y_mm, float motor_mm) const;
};

} // namespace vertex::motion
