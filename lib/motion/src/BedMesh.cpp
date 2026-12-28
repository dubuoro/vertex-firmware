#include "vertex/motion/BedMesh.hpp"

#include <cmath>

namespace vertex::motion
{

namespace
{

// A place along one side of the grid: the point before it and the fraction to the next one.
struct Cell
{
    uint8_t index;
    float t;
};

Cell cellAt(float mm, float min_mm, float max_mm, uint8_t points)
{
    const float last = static_cast<float>(points - 1);
    float at = (mm - min_mm) / (max_mm - min_mm) * last;
    at = at > 0.0F ? at : 0.0F;
    at = at < last ? at : last;
    uint8_t index = static_cast<uint8_t>(at);
    index = index < points - 1 ? index : static_cast<uint8_t>(points - 2);
    return {index, at - static_cast<float>(index)};
}

// Catmull-Rom between p[i] and p[i + 1]. The point missing past an edge is the one that carries
// the line on, so a tilted plane stays a plane.
float curve(const float (&p)[BedMesh::MAX_POINTS], uint8_t points, Cell cell)
{
    const uint8_t i = cell.index;
    const float b = p[i];
    const float c = p[i + 1];
    const float a = i > 0 ? p[i - 1] : 2.0F * b - c;
    const float d = i + 2 < points ? p[i + 2] : 2.0F * c - b;
    const float t = cell.t;
    return b + 0.5F * t *
                   ((c - a) +
                    t * ((2.0F * a - 5.0F * b + 4.0F * c - d) + t * (3.0F * (b - c) + d - a)));
}

} // namespace

bool BedMesh::valid() const
{
    for (uint8_t side = 0; side < 2; ++side) {
        if (points[side] < MIN_POINTS || points[side] > MAX_POINTS ||
            !std::isfinite(min_mm[side]) || !std::isfinite(max_mm[side]) ||
            !(max_mm[side] > min_mm[side])) {
            return false;
        }
    }
    for (uint8_t y = 0; y < points[1]; ++y) {
        for (uint8_t x = 0; x < points[0]; ++x) {
            if (!(std::fabs(offset_mm[y][x]) <= MAX_OFFSET_MM)) {
                return false;
            }
        }
    }
    return true;
}

float BedMesh::offset(float x_mm, float y_mm) const
{
    const Cell x = cellAt(x_mm, min_mm[0], max_mm[0], points[0]);
    const Cell y = cellAt(y_mm, min_mm[1], max_mm[1], points[1]);
    float column[MAX_POINTS] = {};
    for (uint8_t row = 0; row < points[1]; ++row) {
        column[row] = curve(offset_mm[row], points[0], x);
    }
    return curve(column, points[1], y);
}

float BedMesh::toMotor(float x_mm, float y_mm, float z_mm) const
{
    if (z_mm >= FADE_END_MM) {
        return z_mm;
    }
    const float whole = offset(x_mm, y_mm);
    return z_mm + (z_mm > 0.0F ? whole * (1.0F - z_mm / FADE_END_MM) : whole);
}

float BedMesh::fromMotor(float x_mm, float y_mm, float motor_mm) const
{
    if (motor_mm >= FADE_END_MM) {
        return motor_mm;
    }
    const float whole = offset(x_mm, y_mm);
    const float left = motor_mm - whole;
    return left > 0.0F ? left / (1.0F - whole / FADE_END_MM) : left;
}

} // namespace vertex::motion
