#include "harness.h"

#include <cmath>
#include <cstdlib>

namespace vertex::spike
{

Decoded decodeStream(const uint8_t* data, size_t n)
{
    Decoded d;
    bool high[AXES] = {};
    bool dir[AXES] = {};
    bool dir_changed[AXES] = {};
    Tick rise[AXES] = {};
    bool rose[AXES] = {};
    Tick dir_change_tick[AXES] = {};
    for (size_t i = 0; i < n; ++i) {
        const uint8_t byte = data[i];
        for (int a = 0; a < AXES; ++a) {
            const bool st = ((byte >> static_cast<unsigned>(a)) & 1U) != 0;
            const bool dr = ((byte >> static_cast<unsigned>(DIR_SHIFT + a)) & 1U) != 0;
            if (dr != dir[a]) {
                if (rose[a] && i < rise[a] + PULSE_TICKS + DIR_HOLD_TICKS) {
                    ++d.dir_hold_violations;
                }
                dir[a] = dr;
                dir_changed[a] = true;
                dir_change_tick[a] = i;
            }
            if (st && !high[a]) {
                if (dir_changed[a] && i - dir_change_tick[a] < DIR_SETUP_TICKS) {
                    ++d.dir_setup_violations;
                }
                if (rose[a]) {
                    const uint64_t gap = i - rise[a];
                    if (gap < d.min_gap_ticks) {
                        d.min_gap_ticks = static_cast<uint32_t>(gap);
                    }
                }
                d.edges[a].push_back(i);
                d.pos[a] += dr ? 1 : -1;
                rise[a] = i;
                rose[a] = true;
                if (i > d.last_edge_any) {
                    d.last_edge_any = i;
                }
            } else if (!st && high[a]) {
                if (i - rise[a] != PULSE_TICKS) {
                    ++d.bad_width;
                }
            }
            high[a] = st;
        }
    }
    for (int a = 0; a < AXES; ++a) {
        d.ends_high = d.ends_high || high[a];
    }
    return d;
}

double idealDurationTicks(const PartTiming& p)
{
    const Profile& pr = p.prof;
    const double a = static_cast<double>(pr.a);
    const double ta = (static_cast<double>(pr.v_pk) - static_cast<double>(pr.v_in)) / a;
    const double td = (static_cast<double>(pr.v_pk) - static_cast<double>(pr.v_out)) / a;
    const double tc = pr.d_cru > 0.0F ? static_cast<double>(pr.d_cru) / static_cast<double>(pr.v_pk)
                                      : 0.0;
    return (ta + tc + td) * static_cast<double>(TICK_HZ);
}

double idealStepRel(const PartTiming& p, int axis, int32_t k)
{
    const Profile& pr = p.prof;
    const double f = static_cast<double>(TICK_HZ);
    const double a = static_cast<double>(pr.a);
    const double vi = static_cast<double>(pr.v_in);
    const double vp = static_cast<double>(pr.v_pk);
    const double vo = static_cast<double>(pr.v_out);
    const double ta = (vp - vi) / a;
    const double td = (vp - vo) / a;
    const double tc = pr.d_cru > 0.0F ? static_cast<double>(pr.d_cru) / vp : 0.0;
    const double s_a = vi * ta + 0.5 * a * ta * ta;
    const double s_c = vp * tc;
    const double s_d = vp * td - 0.5 * a * td * td;
    const double total = s_a + s_c + s_d;
    double w = (static_cast<double>(k) - static_cast<double>(p.kb[axis])) /
               static_cast<double>(p.m[axis]);
    w = w < 0.0 ? 0.0 : (w > 1.0 ? 1.0 : w);
    const double s = w * total;
    double t;
    if (s <= s_a) {
        t = 2.0 * s / (vi + std::sqrt(vi * vi + 2.0 * a * s));
    } else if (s <= s_a + s_c) {
        t = ta + (s - s_a) / vp;
    } else {
        const double se = total - s;
        const double te = 2.0 * se / (vo + std::sqrt(vo * vo + 2.0 * a * se));
        t = ta + tc + td - te;
    }
    return t * f;
}

IdealEdges buildIdeal(const PartTiming* parts, size_t n)
{
    IdealEdges out;
    double cum = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const PartTiming& p = parts[i];
        const double model_start =
            static_cast<double>(p.start_tick) + static_cast<double>(p.frac_q) / 4294967296.0;
        if (i == 0 || p.start_tick != parts[i - 1].end_tick) {
            cum = model_start;
        }
        const double drift = model_start - cum;
        out.drift_end = drift;
        if (std::fabs(drift) > out.drift_max) {
            out.drift_max = std::fabs(drift);
        }
        for (int a = 0; a < AXES; ++a) {
            for (int32_t k = p.k_first[a] + 1; k <= p.k_last[a]; ++k) {
                const double rel = idealStepRel(p, a, k);
                out.t[a].push_back(cum + rel);
                out.loc[a].push_back(model_start + rel);
            }
        }
        cum += idealDurationTicks(p);
    }
    return out;
}

EdgeError compareEdges(const Decoded& d, const IdealEdges& ideal)
{
    EdgeError e;
    for (int a = 0; a < AXES; ++a) {
        if (d.edges[a].size() != ideal.t[a].size()) {
            e.counts_equal = false;
            continue;
        }
        for (size_t i = 0; i < d.edges[a].size(); ++i) {
            const double dec = static_cast<double>(d.edges[a][i]);
            const double abs_err = std::fabs(dec - ideal.t[a][i]);
            const double loc_err = std::fabs(dec - ideal.loc[a][i]);
            const double rnd_err = std::fabs(dec - std::floor(ideal.loc[a][i] + 0.5));
            if (abs_err > e.worst_abs) {
                e.worst_abs = abs_err;
            }
            if (loc_err > e.worst_local) {
                e.worst_local = loc_err;
            }
            if (rnd_err > e.worst_round) {
                e.worst_round = rnd_err;
            }
            ++e.counted;
        }
    }
    return e;
}

void PartLog::hook(void* ctx, const PartTiming& p)
{
    PartLog* log = static_cast<PartLog*>(ctx);
    if (log->n < CAP) {
        log->parts[log->n] = p;
    }
    ++log->n;
}

}  // namespace vertex::spike

namespace vertex::spike
{

namespace
{
MotionModel g_model;
PartTiming g_parts[PartLog::CAP];
PartLog g_log;
}  // namespace

MotionModel& sharedModel()
{
    return g_model;
}
PartTiming* sharedParts()
{
    return g_parts;
}
PartLog& sharedLog()
{
    return g_log;
}

void expectedCounts(const std::vector<Move>& moves, uint64_t edges[AXES], int64_t pos[AXES])
{
    int64_t cur[AXES] = {};
    for (int a = 0; a < AXES; ++a) {
        edges[a] = 0;
        pos[a] = 0;
    }
    for (const Move& m : moves) {
        const float t[AXES] = {m.x, m.y, m.z};
        bool any = false;
        int64_t tgt[AXES];
        for (int a = 0; a < AXES; ++a) {
            tgt[a] = std::lround(t[a] * STEPS_PER_MM);
            any = any || tgt[a] != cur[a];
        }
        if (!any) {
            continue;
        }
        for (int a = 0; a < AXES; ++a) {
            const int64_t d = tgt[a] - cur[a];
            edges[a] += static_cast<uint64_t>(d < 0 ? -d : d);
            cur[a] = tgt[a];
        }
    }
    for (int a = 0; a < AXES; ++a) {
        pos[a] = cur[a];
    }
}

RunOut runScenario(const ModelConfig& cfg, const std::vector<Move>& moves)
{
    MotionModel& m = g_model;
    m.init(cfg);
    g_log.n = 0;
    g_log.parts = g_parts;
    m.generator.setPartHook(&PartLog::hook, &g_log);
    size_t next = 0;
    auto feed = [&]() {
        while (next < moves.size()) {
            const Move& mv = moves[next];
            const float t[AXES] = {mv.x, mv.y, mv.z};
            const Status st = m.planner.addMove(t, mv.e, mv.feed);
            if (st == Status::QueueFull) {
                break;
            }
            ++next;
        }
    };
    RunOut out;
    feed();
    m.prime();
    size_t buffers = 0;
    while (buffers < 100000) {
        if (next >= moves.size() && m.generator.idle()) {
            out.finished = true;
            break;
        }
        m.step();
        ++buffers;
        feed();
    }
    out.buffers = buffers;
    out.d = decodeStream(m.sink.record(), m.sink.recordedBytes());
    const size_t np = g_log.n < PartLog::CAP ? g_log.n : PartLog::CAP;
    const IdealEdges ideal = buildIdeal(g_parts, np);
    out.err = compareEdges(out.d, ideal);
    out.parts = g_log.n;
    expectedCounts(moves, out.expected_edges, out.expected_pos);
    out.late = m.generator.lateSteps();
    out.spacing = m.generator.spacingViolations();
    out.dir_viol = m.generator.dirSetupViolations();
    out.ops = m.generator.ops();
    out.planner_ops = m.planner.ops();
    return out;
}

namespace
{
void addE(std::vector<Move>& v, float e_per_mm)
{
    float px = 0.0F;
    float py = 0.0F;
    float pz = 0.0F;
    float e = 0.0F;
    for (Move& m : v) {
        const float dx = m.x - px;
        const float dy = m.y - py;
        const float dz = m.z - pz;
        e += e_per_mm * std::sqrt(dx * dx + dy * dy + dz * dz);
        m.e = e;
        px = m.x;
        py = m.y;
        pz = m.z;
    }
}
}  // namespace

std::vector<Move> pathSquare(float side, float feed)
{
    std::vector<Move> v;
    v.push_back(Move{side, 0.0F, 0.0F, 0.0F, feed});
    v.push_back(Move{side, side, 0.0F, 0.0F, feed});
    v.push_back(Move{0.0F, side, 0.0F, 0.0F, feed});
    v.push_back(Move{0.0F, 0.0F, 0.0F, 0.0F, feed});
    addE(v, 0.04F);
    return v;
}

std::vector<Move> pathCircle(float radius, int segments, float feed)
{
    std::vector<Move> v;
    const double pi = 3.14159265358979323846;
    for (int i = 1; i <= segments; ++i) {
        const double th = -pi / 2.0 + 2.0 * pi * i / segments;
        v.push_back(Move{static_cast<float>(static_cast<double>(radius) * std::cos(th)),
                         static_cast<float>(static_cast<double>(radius) * (1.0 + std::sin(th))),
                         0.0F, 0.0F, feed});
    }
    addE(v, 0.04F);
    return v;
}

std::vector<Move> pathCurve(int segments, float seg_mm, float amplitude, float feed)
{
    std::vector<Move> v;
    for (int i = 1; i <= segments; ++i) {
        const double x = static_cast<double>(seg_mm) * i;
        v.push_back(Move{static_cast<float>(x),
                         static_cast<float>(static_cast<double>(amplitude) * std::sin(x / 5.0)),
                         0.0F, 0.0F, feed});
    }
    addE(v, 0.04F);
    return v;
}

std::vector<Move> pathLong(float length, float feed)
{
    std::vector<Move> v;
    v.push_back(Move{length, 0.0F, 0.0F, 0.0F, feed});
    addE(v, 0.04F);
    return v;
}

std::vector<Move> pathComposite(float feed)
{
    std::vector<Move> v;
    const double pi = 3.14159265358979323846;
    v.push_back(Move{60.0F, 0.0F, 0.0F, 0.0F, feed});
    v.push_back(Move{60.0F, 40.0F, 0.0F, 0.0F, feed});
    for (int i = 1; i <= 24; ++i) {
        const double th = pi / 2.0 * i / 24.0;
        v.push_back(Move{static_cast<float>(40.0 + 20.0 * std::cos(th)),
                         static_cast<float>(40.0 + 20.0 * std::sin(th)), 0.0F, 0.0F, feed});
    }
    v.push_back(Move{10.0F, 55.0F, 2.0F, 0.0F, feed});
    v.push_back(Move{10.0F, 10.0F, 2.0F, 0.0F, feed});
    v.push_back(Move{0.0F, 0.0F, 0.0F, 0.0F, feed});
    addE(v, 0.04F);
    return v;
}

}  // namespace vertex::spike
