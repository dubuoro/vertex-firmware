// Host test of the bed mesh and of the Z the planner makes of it (motion/BedMesh.hpp, #290, #331).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include <unity.h>

#include "vertex/motion/BedMesh.hpp"
#include "vertex/motion/Planner.hpp"

using namespace vertex;
using core::Status;
using motion::BedMesh;
using motion::Planner;

void setUp() {}
void tearDown() {}

namespace
{

constexpr float Z_STEPS = 400.0F;
constexpr float XY_STEPS = 80.0F;
constexpr float HOLD = NAN;

motion::Block queue[Planner::CAPACITY]; // static: 256 blocks
Planner planner{queue};
motion::Block plain_queue[Planner::CAPACITY];
Planner plain{plain_queue};

core::MachineConfig config()
{
    core::MachineConfig c{};
    for (core::AxisConfig& a : c.axes) {
        a.steps_per_mm = XY_STEPS;
        a.max_speed_mm_s = 250.0F;
        a.max_accel_mm_s2 = 4000.0F;
    }
    c.axes[2].steps_per_mm = Z_STEPS;
    c.axes[2].max_mm = 220.0F;
    c.axes[2].max_speed_mm_s = 50.0F;
    c.axes[2].max_accel_mm_s2 = 500.0F;
    c.extruder_steps_per_mm = 400.0F;
    c.extruder_max_speed_mm_s = 30.0F;
    c.extruder_max_accel_mm_s2 = 1000.0F;
    c.extruder_max_jump_mm_s = 5.0F;
    return c;
}

BedMesh grid(uint8_t points)
{
    BedMesh m;
    m.min_mm[0] = 25.0F;
    m.min_mm[1] = 25.0F;
    m.max_mm[0] = 195.0F;
    m.max_mm[1] = 185.0F;
    m.points[0] = points;
    m.points[1] = points;
    return m;
}

// A bed 0.4 mm from its lowest to its highest point, as the one probed on the machine.
BedMesh warped(uint8_t points)
{
    BedMesh m = grid(points);
    for (uint8_t y = 0; y < points; ++y) {
        for (uint8_t x = 0; x < points; ++x) {
            const float u = static_cast<float>(x) / static_cast<float>(points - 1);
            const float v = static_cast<float>(y) / static_cast<float>(points - 1);
            m.offset_mm[y][x] = 0.2F * std::sin(3.0F * u + 0.5F) * std::cos(2.5F * v);
        }
    }
    return m;
}

Status add(Planner& p, float x, float y, float z, float e = 0.0F)
{
    const float target[core::AXIS_COUNT] = {x, y, z};
    return p.addMove(target, e, 100.0F);
}

struct Walk
{
    int32_t at[motion::LANES] = {};
    float worst_steps = 0.0F;
    uint32_t blocks = 0;

    float mm(uint8_t axis) const
    {
        return static_cast<float>(at[axis]) / (axis == 2 ? Z_STEPS : XY_STEPS);
    }
};

// Plays what is queued. With a mesh, compares the Z of the straight blocks with the surface at
// `z_mm`, at 16 places along each.
void play(Planner& p, Walk& w, const BedMesh* mesh = nullptr, float z_mm = 0.0F)
{
    motion::PlannedBlock pb;
    while (p.pop(pb)) {
        const Walk from = w;
        for (uint8_t a = 0; a < motion::LANES; ++a) {
            w.at[a] += pb.block.steps[a];
        }
        ++w.blocks;
        for (uint32_t i = 0; mesh != nullptr && i <= 16; ++i) {
            const float u = static_cast<float>(i) / 16.0F;
            const float x = from.mm(0) + u * (w.mm(0) - from.mm(0));
            const float y = from.mm(1) + u * (w.mm(1) - from.mm(1));
            const float z = from.mm(2) + u * (w.mm(2) - from.mm(2));
            const float error = std::fabs(z - mesh->toMotor(x, y, z_mm)) * Z_STEPS;
            w.worst_steps = error > w.worst_steps ? error : w.worst_steps;
        }
        p.release(1);
    }
}

} // namespace

void test_the_surface_goes_through_its_points()
{
    for (uint8_t points = BedMesh::MIN_POINTS; points <= BedMesh::MAX_POINTS; ++points) {
        const BedMesh m = warped(points);
        TEST_ASSERT_TRUE(m.valid());
        const float last = static_cast<float>(points - 1);
        for (uint8_t y = 0; y < points; ++y) {
            for (uint8_t x = 0; x < points; ++x) {
                TEST_ASSERT_FLOAT_WITHIN(1.0e-5F, m.offset_mm[y][x],
                                         m.offset(25.0F + 170.0F * static_cast<float>(x) / last,
                                                  25.0F + 160.0F * static_cast<float>(y) / last));
            }
        }
    }
}

void test_a_tilted_plane_stays_a_plane()
{
    BedMesh m = grid(4);
    const auto plane = [](float x, float y) { return 0.002F * x - 0.001F * y; };
    for (uint8_t y = 0; y < 4; ++y) {
        for (uint8_t x = 0; x < 4; ++x) {
            m.offset_mm[y][x] = plane(25.0F + 170.0F * static_cast<float>(x) / 3.0F,
                                      25.0F + 160.0F * static_cast<float>(y) / 3.0F);
        }
    }
    for (float x = 25.0F; x <= 195.0F; x += 8.5F) {
        for (float y = 25.0F; y <= 185.0F; y += 8.0F) {
            TEST_ASSERT_FLOAT_WITHIN(1.0e-5F, plane(x, y), m.offset(x, y));
        }
    }
}

// Halfway between the middle points of a side the curve is (-a + 9b + 9c - d) / 16, not the line.
void test_the_surface_is_bicubic()
{
    BedMesh m = grid(4);
    for (uint8_t y = 0; y < 4; ++y) {
        m.offset_mm[y][1] = 0.16F;
        m.offset_mm[y][2] = 0.16F;
    }
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5F, 0.18F, m.offset(110.0F, 105.0F));
}

void test_outside_the_points_the_nearest_edge_counts()
{
    const BedMesh m = warped(4);
    TEST_ASSERT_EQUAL_FLOAT(m.offset(25.0F, 100.0F), m.offset(0.0F, 100.0F));
    TEST_ASSERT_EQUAL_FLOAT(m.offset(195.0F, 185.0F), m.offset(200.0F, 200.0F));
}

void test_a_mesh_out_of_range_is_not_valid()
{
    const BedMesh good = warped(4);
    BedMesh m = good;
    m.points[0] = 1;
    TEST_ASSERT_FALSE(m.valid());
    m = good;
    m.points[1] = BedMesh::MAX_POINTS + 1;
    TEST_ASSERT_FALSE(m.valid());
    m = good;
    m.max_mm[0] = m.min_mm[0];
    TEST_ASSERT_FALSE(m.valid());
    m = good;
    m.offset_mm[3][3] = -1.01F;
    TEST_ASSERT_FALSE(m.valid());
    m.offset_mm[3][3] = NAN;
    TEST_ASSERT_FALSE(m.valid());
}

void test_the_correction_fades_with_height()
{
    const BedMesh m = warped(4);
    const float whole = m.offset(100.0F, 60.0F);
    TEST_ASSERT_TRUE(std::fabs(whole) > 0.01F);
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5F, whole, m.toMotor(100.0F, 60.0F, 0.0F));
    TEST_ASSERT_FLOAT_WITHIN(1.0e-5F, 5.0F + 0.5F * whole, m.toMotor(100.0F, 60.0F, 5.0F));
    TEST_ASSERT_EQUAL_FLOAT(10.0F, m.toMotor(100.0F, 60.0F, 10.0F));
    TEST_ASSERT_EQUAL_FLOAT(150.0F, m.toMotor(100.0F, 60.0F, 150.0F));
}

void test_the_z_asked_for_comes_back_from_the_motor()
{
    BedMesh m = grid(2);
    for (const float offset : {-1.0F, -0.3F, 0.0F, 0.3F, 1.0F}) {
        m.offset_mm[0][0] = m.offset_mm[0][1] = m.offset_mm[1][0] = m.offset_mm[1][1] = offset;
        for (float z = 0.0F; z <= 12.0F; z += 0.25F) {
            TEST_ASSERT_FLOAT_WITHIN(1.0e-4F, z,
                                     m.fromMotor(80.0F, 80.0F, m.toMotor(80.0F, 80.0F, z)));
        }
    }
}

// The exit criterion: Z within one step of the surface along the path; X, Y and E as without it.
void test_z_follows_the_surface_and_the_rest_is_unchanged()
{
    for (const uint8_t points : {uint8_t{4}, uint8_t{7}}) {
        const BedMesh mesh = warped(points);
        for (const float z : {0.2F, 5.0F, 12.0F}) {
            planner.init(config());
            plain.init(config());
            planner.setMesh(&mesh);
            Walk with;
            Walk without;
            TEST_ASSERT_EQUAL(Status::Ok, add(planner, 25.0F, 25.0F, z));
            TEST_ASSERT_EQUAL(Status::Ok, add(plain, 25.0F, 25.0F, z));
            play(planner, with);
            play(plain, without);
            const float path[][2] = {{195.0F, 185.0F}, {195.0F, 25.0F}, {25.0F, 185.0F},
                                     {110.3F, 77.7F},  {110.4F, 77.7F}, {200.0F, 0.0F}};
            for (const auto& p : path) {
                TEST_ASSERT_EQUAL(Status::Ok, add(planner, p[0], p[1], z, 1.234F));
                TEST_ASSERT_EQUAL(Status::Ok, add(plain, p[0], p[1], z, 1.234F));
                play(planner, with, &mesh, z);
                play(plain, without);
                TEST_ASSERT_EQUAL_INT32(without.at[0], with.at[0]);
                TEST_ASSERT_EQUAL_INT32(without.at[1], with.at[1]);
                TEST_ASSERT_EQUAL_INT32(without.at[motion::E_LANE], with.at[motion::E_LANE]);
            }
            char text[64];
            std::snprintf(text, sizeof text, "%u points, Z %.1f: worst %.3f steps",
                          static_cast<unsigned>(points), static_cast<double>(z),
                          static_cast<double>(with.worst_steps));
            TEST_MESSAGE(text);
            TEST_ASSERT_TRUE_MESSAGE(with.worst_steps <= 1.0F, text);
        }
    }
}

// Between the ends of a block Z is a line: past what a bed is, the surface curves away from it.
void test_a_bed_that_alternates_at_every_point_is_followed_less_closely()
{
    BedMesh mesh = grid(7);
    for (uint8_t y = 0; y < 7; ++y) {
        for (uint8_t x = 0; x < 7; ++x) {
            mesh.offset_mm[y][x] = (x + y) % 2 == 0 ? 0.2F : -0.2F;
        }
    }
    planner.init(config());
    planner.setMesh(&mesh);
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 25.0F, 25.0F, 0.0F));
    play(planner, w);
    for (float y = 25.0F; y <= 185.0F; y += 10.0F) {
        TEST_ASSERT_EQUAL(Status::Ok, add(planner, w.mm(0) < 100.0F ? 195.0F : 25.0F, y, 0.0F));
        play(planner, w, &mesh, 0.0F);
    }
    char text[48];
    std::snprintf(text, sizeof text, "worst %.3f steps", static_cast<double>(w.worst_steps));
    TEST_MESSAGE(text);
    TEST_ASSERT_TRUE_MESSAGE(w.worst_steps < 4.0F, text); // 0.01 mm
}

void test_a_line_that_names_no_axis_leaves_z_alone()
{
    const BedMesh mesh = warped(4);
    planner.init(config());
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 100.0F, 60.0F, 0.2F));
    planner.setMesh(&mesh);
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, HOLD, HOLD, HOLD, 1.0F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(80, w.at[2]);
    // The next one that names an axis takes Z to the surface.
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 101.0F, HOLD, HOLD));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(std::lround(mesh.toMotor(101.0F, 60.0F, 0.2F) * Z_STEPS), w.at[2]);
}

// A homing moves its axis alone: Z stays where the motor is, and what was asked of it is kept.
void test_a_raw_move_is_not_corrected_and_holds_the_motor()
{
    const BedMesh mesh = warped(4);
    planner.init(config());
    planner.setMesh(&mesh);
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 100.0F, 60.0F, 0.2F));
    play(planner, w);
    const int32_t z = w.at[2];
    const float leg[core::AXIS_COUNT] = {0.0F, HOLD, HOLD};
    TEST_ASSERT_EQUAL(Status::Ok, planner.addMove(leg, 0.0F, 50.0F, true));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(z, w.at[2]);
    TEST_ASSERT_EQUAL_FLOAT(0.2F, planner.positionMm(2));
    const float down[core::AXIS_COUNT] = {HOLD, HOLD, 0.5F};
    TEST_ASSERT_EQUAL(Status::Ok, planner.addMove(down, 0.0F, 5.0F, true));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(200, w.at[2]);
}

// Where a cancelled move stopped, in the Z asked for: the next moves go on from there exactly.
void test_a_dropped_move_leaves_the_z_asked_for()
{
    const BedMesh mesh = warped(4);
    planner.init(config());
    planner.setMesh(&mesh);
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 30.0F, 30.0F, 0.2F));
    play(planner, w);
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 180.0F, 170.0F, 4.0F));
    motion::PlannedBlock pb;
    for (uint32_t i = 0; i < 10; ++i) {
        TEST_ASSERT_TRUE(planner.pop(pb));
        for (uint8_t a = 0; a < motion::LANES; ++a) {
            w.at[a] += pb.block.steps[a];
        }
    }
    planner.drop();
    const float z = planner.positionMm(2);
    TEST_ASSERT_FLOAT_WITHIN(1.0F / Z_STEPS, w.mm(2), mesh.toMotor(w.mm(0), w.mm(1), z));
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 60.0F, 60.0F, 0.2F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(std::lround(mesh.toMotor(60.0F, 60.0F, 0.2F) * Z_STEPS), w.at[2]);
}

void test_a_dropped_raw_move_leaves_the_z_of_the_motor()
{
    const BedMesh mesh = warped(4);
    planner.init(config());
    planner.setMesh(&mesh);
    const float up[core::AXIS_COUNT] = {HOLD, HOLD, 2.0F};
    TEST_ASSERT_EQUAL(Status::Ok, planner.addMove(up, 0.0F, 5.0F, true));
    motion::PlannedBlock pb;
    TEST_ASSERT_TRUE(planner.pop(pb));
    planner.drop();
    TEST_ASSERT_EQUAL_FLOAT(2.0F, planner.positionMm(2));
}

// The steps are those of the move added at the first try.
void test_a_move_refused_for_room_is_the_same_when_it_is_taken()
{
    const BedMesh mesh = warped(4);
    planner.init(config());
    planner.setMesh(&mesh);
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 30.0F, 30.0F, 0.2F));
    play(planner, w);
    for (uint32_t i = 0; i < Planner::CAPACITY - 5; ++i) {
        TEST_ASSERT_EQUAL(Status::Ok, add(planner, i % 2 == 0 ? 31.0F : 30.0F, 30.0F, 0.2F));
    }
    TEST_ASSERT_EQUAL(Status::Rejected, add(planner, 180.0F, 170.0F, 1.0F));
    play(planner, w);
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 180.0F, 170.0F, 1.0F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(std::lround(mesh.toMotor(180.0F, 170.0F, 1.0F) * Z_STEPS), w.at[2]);
}

// With no mesh, X, Y and E stay as they are and Z reaches the offset along the line (#335).
void test_an_offset_is_spread_along_the_next_move()
{
    planner.init(config());
    plain.init(config());
    planner.setZOffset(0.1F);
    for (Planner* p : {&planner, &plain}) {
        TEST_ASSERT_EQUAL(Status::Ok, add(*p, 99.0F, 0.0F, 0.0F, 4.0F));
    }
    motion::PlannedBlock pb;
    motion::PlannedBlock flat;
    int32_t z = 0;
    while (planner.pop(pb)) {
        TEST_ASSERT_TRUE(plain.pop(flat));
        TEST_ASSERT_EQUAL_INT32(2, pb.block.steps[2]); // 40 steps in 20 blocks
        TEST_ASSERT_EQUAL_INT32(flat.block.steps[0], pb.block.steps[0]);
        TEST_ASSERT_EQUAL_INT32(flat.block.steps[3], pb.block.steps[3]);
        z += pb.block.steps[2];
        planner.release(1);
        plain.release(1);
    }
    TEST_ASSERT_EQUAL_INT32(40, z);
    TEST_ASSERT_EQUAL_FLOAT(0.0F, planner.positionMm(2));
}

void test_an_offset_adds_to_the_mesh_and_does_not_fade()
{
    const BedMesh mesh = warped(4);
    planner.init(config());
    planner.setMesh(&mesh);
    planner.setZOffset(-0.3F);
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 100.0F, 60.0F, 0.2F));
    play(planner, w);
    TEST_ASSERT_FLOAT_WITHIN(0.0026F, mesh.toMotor(100.0F, 60.0F, 0.2F) - 0.3F, w.mm(2));
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 100.0F, 60.0F, 50.0F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(19880, w.at[2]);
    TEST_ASSERT_EQUAL_FLOAT(50.0F, planner.positionMm(2));
}

void test_an_offset_does_not_take_the_motor_past_the_top()
{
    planner.init(config());
    planner.setZOffset(0.5F);
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, HOLD, HOLD, 220.0F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(88000, w.at[2]);
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, HOLD, HOLD, 219.0F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(87800, w.at[2]);
}

void test_a_raw_move_takes_no_offset_and_the_next_one_does()
{
    planner.init(config());
    planner.setZOffset(0.1F);
    Walk w;
    const float target[core::AXIS_COUNT] = {HOLD, HOLD, 5.0F};
    TEST_ASSERT_EQUAL(Status::Ok, planner.addMove(target, 0.0F, 10.0F, true));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(2000, w.at[2]);
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 10.0F, HOLD, HOLD));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(2040, w.at[2]);
    // A line of E alone names no axis, and moves none.
    planner.setZOffset(0.2F);
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, HOLD, HOLD, HOLD, 1.0F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(2040, w.at[2]);
}

// The homing of X moves raw and holds Z, which keeps its offset: the next line must not take it off
// and put it back on the way.
void test_a_raw_move_of_x_keeps_the_offset_that_z_has()
{
    const BedMesh mesh = grid(4); // flat: Z has nowhere to go
    planner.init(config());
    planner.setMesh(&mesh);
    planner.setZOffset(0.2F);
    Walk w;
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 100.0F, 60.0F, 0.2F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(160, w.at[2]);
    const float home[core::AXIS_COUNT] = {0.0F, HOLD, HOLD};
    TEST_ASSERT_EQUAL(Status::Ok, planner.addMove(home, 0.0F, 25.0F, true));
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 200.0F, HOLD, HOLD));
    motion::PlannedBlock pb;
    while (planner.pop(pb)) {
        TEST_ASSERT_EQUAL_INT32(0, pb.block.steps[2]);
        planner.release(1);
    }
}

// What is dropped may hold a part of a new offset: the next move still ends at its place.
void test_a_drop_with_an_offset_leads_to_the_right_z()
{
    const BedMesh mesh = warped(4);
    for (const BedMesh* m : {static_cast<const BedMesh*>(nullptr), &mesh}) {
        planner.init(config());
        planner.setMesh(m);
        Walk w;
        TEST_ASSERT_EQUAL(Status::Ok, add(planner, 30.0F, 60.0F, 1.0F));
        play(planner, w);
        planner.setZOffset(0.4F);
        TEST_ASSERT_EQUAL(Status::Ok, add(planner, 130.0F, 60.0F, 1.0F));
        motion::PlannedBlock pb;
        for (int i = 0; i < 5; ++i) {
            TEST_ASSERT_TRUE(planner.pop(pb));
            for (uint8_t a = 0; a < motion::LANES; ++a) {
                w.at[a] += pb.block.steps[a];
            }
            planner.release(1);
        }
        planner.drop();
        TEST_ASSERT_EQUAL(Status::Ok, add(planner, 130.0F, 60.0F, 1.0F));
        play(planner, w);
        const float surface = m == nullptr ? 1.0F : m->toMotor(130.0F, 60.0F, 1.0F);
        TEST_ASSERT_FLOAT_WITHIN(0.0026F, surface + 0.4F, w.mm(2));
    }
}

void test_z_does_not_drift_over_many_moves()
{
    const BedMesh mesh = warped(7);
    planner.init(config());
    planner.setMesh(&mesh);
    Walk w;
    for (uint32_t i = 0; i < 4000; ++i) {
        const float a = static_cast<float>(i) * 0.05F;
        TEST_ASSERT_EQUAL(Status::Ok, add(planner, 110.0F + 60.0F * std::cos(a),
                                          105.0F + 60.0F * std::sin(a), 0.2F, 0.01F));
        play(planner, w);
    }
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 100.0F, 60.0F, 0.2F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(std::lround(mesh.toMotor(100.0F, 60.0F, 0.2F) * Z_STEPS), w.at[2]);
    planner.setMesh(nullptr);
    TEST_ASSERT_EQUAL(Status::Ok, add(planner, 101.0F, 60.0F, 0.2F));
    play(planner, w);
    TEST_ASSERT_EQUAL_INT32(80, w.at[2]);
}

int main(int, char**)
{
    UNITY_BEGIN();
    RUN_TEST(test_the_surface_goes_through_its_points);
    RUN_TEST(test_a_tilted_plane_stays_a_plane);
    RUN_TEST(test_the_surface_is_bicubic);
    RUN_TEST(test_outside_the_points_the_nearest_edge_counts);
    RUN_TEST(test_a_mesh_out_of_range_is_not_valid);
    RUN_TEST(test_the_correction_fades_with_height);
    RUN_TEST(test_the_z_asked_for_comes_back_from_the_motor);
    RUN_TEST(test_z_follows_the_surface_and_the_rest_is_unchanged);
    RUN_TEST(test_a_bed_that_alternates_at_every_point_is_followed_less_closely);
    RUN_TEST(test_a_line_that_names_no_axis_leaves_z_alone);
    RUN_TEST(test_a_raw_move_is_not_corrected_and_holds_the_motor);
    RUN_TEST(test_a_dropped_move_leaves_the_z_asked_for);
    RUN_TEST(test_a_dropped_raw_move_leaves_the_z_of_the_motor);
    RUN_TEST(test_a_move_refused_for_room_is_the_same_when_it_is_taken);
    RUN_TEST(test_z_does_not_drift_over_many_moves);
    RUN_TEST(test_an_offset_is_spread_along_the_next_move);
    RUN_TEST(test_an_offset_adds_to_the_mesh_and_does_not_fade);
    RUN_TEST(test_an_offset_does_not_take_the_motor_past_the_top);
    RUN_TEST(test_a_raw_move_takes_no_offset_and_the_next_one_does);
    RUN_TEST(test_a_raw_move_of_x_keeps_the_offset_that_z_has);
    RUN_TEST(test_a_drop_with_an_offset_leads_to_the_right_z);
    return UNITY_END();
}
