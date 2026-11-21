// Host check of shared/l3_plan.hpp against the tables the bench plays (L3a, issue #19).
// Throwaway.
//
//   g++ -std=c++17 -O2 -Wall -Wextra -Wconversion -Ishared sim/l3_plan_check.cpp -o l3_plan_check
//
// Exit status 0 when, for each table, the replay gives the table's step count and strictly
// increasing ticks that end where the profile ends, and the tick at which each frame is needed
// never goes backwards.

#include <cstdio>
#include <vector>

#include "l3_plan.hpp"
#include "l3_tables_us.hpp"

namespace {

bool check(const char* name, const l3::Seg* t, unsigned n, unsigned steps, double duration_s)
{
    bool ok = true;
    int64_t prev = -1;
    unsigned count = 0;
    int64_t last = 0;
    l3::forEachStep(t, n, [&](uint32_t step, int64_t tick) {
        ok = ok && tick > prev && step == count + 1U;
        prev = tick;
        count = step;
        last = tick;
    });
    ok = ok && count == steps && last > static_cast<int64_t>((duration_s - 0.1) * 1e6) && last <= static_cast<int64_t>((duration_s + 0.1) * 1e6);

    std::vector<int64_t> need(n);
    const unsigned frames = l3::frameNeededTicks(t, n, need.data());
    ok = ok && frames == n;
    for (unsigned i = 1; i < n && frames == n; ++i) {
        ok = ok && need[i] >= need[i - 1];
    }
    std::printf("%-18s %7u steps (table %u), last step %.3f s, %u frames: %s\n", name, count, steps, static_cast<double>(last) * 1e-6, n,
                ok ? "ok" : "FAILED");
    return ok;
}

}  // namespace

int main()
{
    bool ok = true;
    ok = check("CONSTANT", l3::CONSTANT, sizeof(l3::CONSTANT) / sizeof(l3::Seg), l3::CONSTANT_STEPS, 3.0) && ok;
    ok = check("PRESSURE_ADVANCE", l3::PRESSURE_ADVANCE, sizeof(l3::PRESSURE_ADVANCE) / sizeof(l3::Seg), l3::PRESSURE_ADVANCE_STEPS, 5.6) && ok;
    ok = check("RIPPLE", l3::RIPPLE, sizeof(l3::RIPPLE) / sizeof(l3::Seg), l3::RIPPLE_STEPS, 2.0) && ok;
    std::printf("%s\n", ok ? "self-checks: OK" : "self-checks: FAILED");
    return ok ? 0 : 1;
}
