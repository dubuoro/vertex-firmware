// L3 host model (issue #19, question 3): how extruder steps could reach the toolhead.
//
// A is timestamped batches: the main board turns the planned step times into segments
// (interval, change of interval per step, count) of one 8-byte frame each, and the toolhead
// replays them in integer arithmetic against its mapped clock. B is rate updates: the main board
// sends the mean rate of each interval and the toolhead integrates it, with a periodic
// reconciliation of its phase.
//
// **It is a model, not a measurement.** Time is the ideal one: the map between the two clocks is
// not modelled (the error of the map, measured in L2, adds to every result below), and neither
// are interrupt latency, the queue depth of the toolhead or lost frames. The bus load uses the
// frame time implied by the saturation run of L1 (7,009 frames/s). It uses double because it is
// host code outside the firmware images (the spikes are exempt from rule 4, see the report).
//
//   g++ -std=c++17 -O2 -Wall -Wextra -Wconversion sim/l3_sim.cpp -o l3_sim
//   l3_sim [steps_per_s]...        (default 6500 13000 26000)
//   l3_sim --emit out.hpp [steps_per_s] [tick_hz]   the segments of three profiles as tables for the
//        toolhead (targets/stm32g0/l3_tables.hpp at 2 MHz, shared/l3_tables_us.hpp at 1 MHz), tolerance 5 us
//
// Exit status is 0 when the self-checks hold: A decoded from the frame fields alone gives the
// steps it was asked for, every field fits its width, and B emits every step.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

namespace {

double TICKS_PER_S = 2.0e6;  // one tick is 0.5 us (time.md section 1); --emit can set another
constexpr double FRAME_US = 1.0e6 / 7009.0;  // L1 saturation: 7,009 frames/s of 8 bytes
constexpr double SKEW = 24.2e-6;             // toolhead clock against main, measured in L2

// Frame of A: interval 28 bits (16.12 fixed point, ticks), add s16 (2^-16 tick per step),
// count 12 bits, 8 bits of flags (direction, end). An anchor frame carries the 32-bit tick of a
// virtual previous step instead.
constexpr int PF = 16;                          // fraction bits of the phase and of add
constexpr int IF = 12;                          // fraction bits of the interval field
constexpr int64_t PUN = int64_t{1} << PF;       // one tick in phase units
constexpr int64_t MAX_INTERVAL = 65535;         // ticks, integer part of the interval field
constexpr int64_t MIN_INTERVAL = 4;             // ticks (2 us between steps; an assumption)
constexpr int64_t ADD_MAX = 32767;
constexpr int COUNT_MAX = 4095;
constexpr double ANCHOR_S = 0.1;                // an anchor at least this often, for resync

struct Piece {
    double t0, t1, v0, v1;  // seconds, steps per second
};
using Profile = std::vector<Piece>;

int64_t rnd(double x)
{
    return static_cast<int64_t>(std::llround(x));
}

// Step times in ticks (real valued) of a rate that is linear in each piece.
std::vector<double> stepTicks(const Profile& prof)
{
    std::vector<double> out;
    double e0 = 0.0;
    int64_t n = 1;
    for (const Piece& p : prof) {
        const double d = p.t1 - p.t0;
        if (d <= 0.0) {
            continue;
        }
        const double a = (p.v1 - p.v0) / d;
        const double e1 = e0 + p.v0 * d + 0.5 * a * d * d;
        while (static_cast<double>(n) <= e1) {
            const double x = static_cast<double>(n) - e0;
            const double tau = 2.0 * x / (p.v0 + std::sqrt(std::max(0.0, p.v0 * p.v0 + 2.0 * a * x)));
            out.push_back((p.t0 + tau) * TICKS_PER_S);
            ++n;
        }
        e0 = e1;
    }
    return out;
}

// Position in steps at time t.
struct Position {
    const Profile& prof;
    std::vector<double> start;  // position at the start of each piece
    explicit Position(const Profile& p) : prof(p)
    {
        double e = 0.0;
        for (const Piece& q : prof) {
            start.push_back(e);
            e += q.v0 * (q.t1 - q.t0) + 0.5 * (q.v1 - q.v0) * (q.t1 - q.t0);
        }
        total = e;
    }
    double at(double t) const
    {
        for (size_t k = 0; k < prof.size(); ++k) {
            const Piece& q = prof[k];
            if (t <= q.t1 || k + 1 == prof.size()) {
                const double tt = std::min(std::max(t, q.t0), q.t1);
                const double d = q.t1 - q.t0;
                const double a = d > 0.0 ? (q.v1 - q.v0) / d : 0.0;
                return start[k] + q.v0 * (tt - q.t0) + 0.5 * a * (tt - q.t0) * (tt - q.t0);
            }
        }
        return total;
    }
    double total = 0.0;
};

// ---------------------------------------------------------------- A: timestamped segments

struct Frame {
    bool anchor;
    int64_t p;         // anchor: phase of the virtual previous step, in 2^-16 ticks
    int64_t interval;  // segment: 16.12 fixed point
    int64_t add;       // segment: s16, 2^-16 tick per step
    int count;         // segment
};

struct AResult {
    std::vector<Frame> frames;
    std::vector<int64_t> played;  // tick of each step as the toolhead plays it
    int anchors = 0;
    int segments = 0;
    bool failed = false;
};

// Replay of one segment from phase P; shared by the encoder and the decoder.
bool replay(int64_t& P, int64_t interval, int64_t add, int count, std::vector<int64_t>* out)
{
    int64_t acc = interval << (PF - IF);
    for (int j = 0; j < count; ++j) {
        if (acc < MIN_INTERVAL * PUN || acc >= (MAX_INTERVAL + 1) * PUN) {
            return false;
        }
        P += acc;
        if (out != nullptr) {
            out->push_back((P + PUN / 2) >> PF);
        }
        acc += add;
    }
    return true;
}

AResult encodeA(const std::vector<double>& tt, double tol_ticks)
{
    AResult r;
    const size_t N = tt.size();
    int64_t P = 0;
    bool have = false;
    double last_anchor = -1e18;
    size_t i = 0;
    while (i < N) {
        const int64_t tgt = rnd(tt[i] * static_cast<double>(PUN));
        const double d_first = std::min(
            std::max(i > 0 ? tt[i] - tt[i - 1] : (N > 1 ? tt[1] - tt[0] : 1000.0), static_cast<double>(MIN_INTERVAL)),
            static_cast<double>(MAX_INTERVAL));
        const bool anchor = !have || tgt - P > MAX_INTERVAL * PUN || tgt - P < MIN_INTERVAL * PUN ||
                            tt[i] - last_anchor >= ANCHOR_S * TICKS_PER_S;
        if (anchor) {
            P = tgt - (rnd(d_first * static_cast<double>(int64_t{1} << IF)) << (PF - IF));
            last_anchor = tt[i];
            have = true;
            r.frames.push_back({true, P, 0, 0, 0});
            ++r.anchors;
        }
        const int64_t interval = rnd(static_cast<double>(tgt - P) / static_cast<double>(int64_t{1} << (PF - IF)));
        const double i0 = static_cast<double>(interval << (PF - IF));

        auto addFor = [&](int m) -> int64_t {
            if (m < 2) {
                return 0;
            }
            const double posm = tt[i + static_cast<size_t>(m) - 1] * static_cast<double>(PUN) - static_cast<double>(P);
            const double a = (posm - static_cast<double>(m) * i0) / (static_cast<double>(m) * (m - 1) / 2.0);
            return std::min(std::max(rnd(a), -ADD_MAX), ADD_MAX);
        };
        auto feasible = [&](int m) -> bool {
            const int64_t add = addFor(m);
            std::vector<int64_t> played;
            int64_t Q = P;
            if (!replay(Q, interval, add, m, &played)) {
                return false;
            }
            for (int j = 0; j < m; ++j) {
                if (std::fabs(static_cast<double>(played[static_cast<size_t>(j)]) - tt[i + static_cast<size_t>(j)]) > tol_ticks) {
                    return false;
                }
            }
            return true;
        };

        const int maxm = static_cast<int>(std::min<size_t>(COUNT_MAX, N - i));
        if (!feasible(1)) {
            r.failed = true;
            return r;
        }
        int lo = 1;
        int hi = 2;
        while (hi <= maxm && feasible(hi)) {
            lo = hi;
            hi *= 2;
        }
        hi = std::min(hi, maxm + 1);
        while (hi - lo > 1) {
            const int mid = (lo + hi) / 2;
            if (feasible(mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        const int64_t add = addFor(lo);
        r.frames.push_back({false, 0, interval, add, lo});
        ++r.segments;
        replay(P, interval, add, lo, &r.played);
        i += static_cast<size_t>(lo);
    }
    return r;
}

// Decode from the frame fields alone, with the widths checked.
bool decodeA(const AResult& r, std::vector<int64_t>& out)
{
    int64_t P = 0;
    for (const Frame& f : r.frames) {
        if (f.anchor) {
            P = f.p;
            continue;
        }
        if (f.interval < 0 || f.interval >= (int64_t{1} << 28) || f.add < -ADD_MAX || f.add > ADD_MAX || f.count < 1 ||
            f.count > COUNT_MAX) {
            return false;
        }
        if (!replay(P, f.interval, f.add, f.count, &out)) {
            return false;
        }
    }
    return true;
}

// ---------------------------------------------------------------- B: rate updates

struct BResult {
    double max_err_us = 0.0;       // every step
    double max_fast_err_us = 0.0;  // steps closer than twice the design interval: "at the design rate"
    size_t steps = 0;
};

BResult modelB(const Profile& prof, const Position& pos, const std::vector<double>& tt, double tu_s, double tr_s,
               double design_rate)
{
    BResult r;
    const double tend = prof.back().t1;
    const int kr = std::max(1, static_cast<int>(std::lround(tr_s / tu_s)));
    double X = 0.0;
    size_t n = 1;  // next step, one-based
    for (int k = 0; static_cast<double>(k) * tu_s < tend; ++k) {
        const double t0 = static_cast<double>(k) * tu_s;
        const double mean = (pos.at(t0 + tu_s) - pos.at(t0)) / tu_s;
        const double rate = std::round(mean * 256.0) / 256.0 * (1.0 + SKEW);
        while (n <= tt.size() && (X >= static_cast<double>(n) || (rate > 0.0 && X + rate * tu_s >= static_cast<double>(n)))) {
            const double t = X >= static_cast<double>(n) ? t0 : t0 + (static_cast<double>(n) - X) / rate;
            const double err = (static_cast<double>(rnd(t * TICKS_PER_S)) - tt[n - 1]) * 0.5;
            r.max_err_us = std::max(r.max_err_us, std::fabs(err));
            if (n >= 2 && tt[n - 1] - tt[n - 2] <= 2.0 * TICKS_PER_S / design_rate) {
                r.max_fast_err_us = std::max(r.max_fast_err_us, std::fabs(err));
            }
            ++n;
        }
        X += rate * tu_s;
        if ((k + 1) % kr == 0) {
            X = std::round(pos.at(t0 + tu_s) * 256.0) / 256.0;
        }
    }
    r.steps = n - 1;
    return r;
}

// ---------------------------------------------------------------- profiles

Profile trapezoid(double R, double accel_s, double cruise_s)
{
    return {{0, accel_s, 0, R}, {accel_s, accel_s + cruise_s, R, R}, {accel_s + cruise_s, 2 * accel_s + cruise_s, R, 0}};
}

Profile pressureAdvance(double R)
{
    // Trapezoid to 0.8 R with a kick of +/-0.2 R while it accelerates and decelerates: the rate
    // jumps at the start and the end of each ramp.
    const double a = 0.3;
    const double c = 5.0;
    return {{0, a, 0.2 * R, R}, {a, a + c, 0.8 * R, 0.8 * R}, {a + c, 2 * a + c, 0.6 * R, 0}};
}

Profile stopAndGo(double R)
{
    return {{0, 1, R, R}, {1, 1.1, R, 0}, {1.1, 2.1, 0, 0}, {2.1, 2.2, 0, R}, {2.2, 3.2, R, R}};
}

Profile modulated(double R)
{
    Profile p;
    const double dt = 0.0005;
    for (int k = 0; k < 4000; ++k) {
        const double t0 = k * dt;
        const double t1 = (k + 1) * dt;
        p.push_back({t0, t1, R * (1.0 + 0.1 * std::sin(2 * 3.14159265358979 * 50.0 * t0)),
                     R * (1.0 + 0.1 * std::sin(2 * 3.14159265358979 * 50.0 * t1))});
    }
    return p;
}

struct Case {
    const char* name;
    Profile prof;
};

}  // namespace

// The segments of a profile as a C++ table for the toolhead playback of the bench (L3 step 2).
void emitTable(std::FILE* out, const char* name, const Profile& prof, double tol_ticks)
{
    const std::vector<double> tt = stepTicks(prof);
    const AResult a = encodeA(tt, tol_ticks);
    if (a.failed) {
        std::fprintf(stderr, "encoding %s failed\n", name);
        std::exit(1);
    }
    std::fprintf(out, "// %s: %zu steps in %zu frames (%d anchors)\ninline constexpr Seg %s[] = {\n", name, tt.size(), a.frames.size(),
                 a.anchors, name);
    for (const Frame& f : a.frames) {
        std::fprintf(out, "    {%lldLL, %lluu, %d, %du},\n", static_cast<long long>(f.anchor ? f.p : 0),
                     static_cast<unsigned long long>(f.anchor ? 0 : f.interval), static_cast<int>(f.anchor ? 0 : f.add),
                     f.anchor ? 0 : f.count);
    }
    std::fprintf(out, "};\ninline constexpr unsigned %s_STEPS = %zuu;\n\n", name, tt.size());
}

int emitHeader(const char* path, double R)
{
    const double tol = 5.0e-6 * TICKS_PER_S;  // 5 us in ticks
    std::FILE* out = std::fopen(path, "wb");
    if (out == nullptr) {
        std::fprintf(stderr, "cannot write %s\n", path);
        return 1;
    }
    std::fprintf(out,
                 "// Generated by sim/l3_sim.cpp --emit (rate %.0f steps/s, %.0f ticks/s, tolerance 5 us); do not edit.\n"
                 "// One Seg per frame of option A: an anchor (count 0) carries the phase p, a segment the interval\n"
                 "// (16.12 ticks), the add (2^-16 tick per step) and the count.\n#pragma once\n\n"
                 "#include \"l3_segment.hpp\"\n\nnamespace l3 {\n\n",
                 R, TICKS_PER_S);
    emitTable(out, "CONSTANT", Profile{{0, 3, R, R}}, tol);
    emitTable(out, "PRESSURE_ADVANCE", pressureAdvance(R), tol);
    emitTable(out, "RIPPLE", modulated(R), tol);
    std::fprintf(out, "}  // namespace l3\n");
    std::fclose(out);
    return 0;
}

int main(int argc, char** argv)
{
    if (argc >= 3 && std::string(argv[1]) == "--emit") {
        if (argc >= 5) {
            TICKS_PER_S = std::atof(argv[4]);
        }
        return emitHeader(argv[2], argc >= 4 ? std::atof(argv[3]) : 13000.0);
    }
    std::vector<double> rates;
    for (int a = 1; a < argc; ++a) {
        rates.push_back(std::atof(argv[a]));
    }
    if (rates.empty()) {
        rates = {6500.0, 13000.0, 26000.0};
    }
    const double tols[] = {2.0, 10.0, 50.0};     // ticks: 1, 5 and 25 us
    const double tus[] = {0.001, 0.005};         // B update period
    bool ok = true;
    double worst_load = 0.0;

    std::printf("Frame time %.1f us (L1 saturation). Error is the largest step-time error against the plan, in us,\n"
                "before the error of the clock map (about 4.9 us peak to peak in L2). fps = frames per second.\n"
                "A: segments, tolerance 1 / 5 / 25 us (a greedy encoder, so the frames are an upper bound and not\n"
                "monotonic in the tolerance). B: rate every 1 / 5 ms, phase reconciled every 100 ms; errors for every\n"
                "step and for the steps at more than half the design rate.\n",
                FRAME_US);
    for (const double R : rates) {
        const std::vector<Case> cases = {{"constant", {{0, 10, R, R}}},
                                         {"trapezoid", trapezoid(R, 0.3, 5.0)},
                                         {"pressure advance", pressureAdvance(R)},
                                         {"stop and go", stopAndGo(R)},
                                         {"slow (R/50)", {{0, 10, R / 50, R / 50}}},
                                         {"modulated 10% 50 Hz", modulated(R)}};
        std::printf("\nrate %.0f steps/s\n%-20s %7s | %-17s | %-17s | %-17s | %-21s | %-21s\n", R, "profile", "steps", "A 1 us fps/err",
                    "A 5 us fps/err", "A 25 us fps/err", "B 1 ms all/fast/fps", "B 5 ms all/fast/fps");
        for (const Case& c : cases) {
            const std::vector<double> tt = stepTicks(c.prof);
            const Position pos(c.prof);
            const double dur = c.prof.back().t1;
            std::printf("%-20s %7zu |", c.name, tt.size());
            for (const double tol : tols) {
                const AResult a = encodeA(tt, tol);
                std::vector<int64_t> dec;
                if (a.failed || a.played.size() != tt.size() || !decodeA(a, dec) || dec != a.played) {
                    std::printf(" %-17s |", "FAILED");
                    ok = false;
                    continue;
                }
                double maxe = 0.0;
                for (size_t k = 0; k < tt.size(); ++k) {
                    maxe = std::max(maxe, std::fabs(static_cast<double>(a.played[k]) - tt[k]) * 0.5);
                }
                const double fps = static_cast<double>(a.frames.size()) / dur;
                worst_load = std::max(worst_load, fps * FRAME_US * 1e-6);
                std::printf(" %7.0f %8.2f   |", fps, maxe);
            }
            for (const double tu : tus) {
                const BResult b = modelB(c.prof, pos, tt, tu, 0.1, R);
                if (b.steps != tt.size()) {
                    ok = false;
                }
                std::printf(" %7.1f %7.1f %4.0f |", b.max_err_us, b.max_fast_err_us, 1.0 / tu + 10.0);
            }
            std::printf("\n");
        }
    }
    std::printf("\nWorst bus load of A over the cases above: %.1f%% (criterion 3 proposes at most 50%%).\n", worst_load * 100.0);
    std::printf("%s\n", ok ? "self-checks: OK" : "self-checks: FAILED");
    return ok ? 0 : 1;
}
