// Host simulation of the L2 estimator against a synthetic clock pair. It checks the
// arithmetic (no overflow, convergence, wrap handling), NOT the hardware: the noise and the
// rate are made-up inputs, and no number printed here is a measurement.
//
// Build and run (any host C++17 compiler):
//   g++ -std=c++17 -Wall -Wextra -Wconversion -DCAN_LINK_MODE=2 -I../shared estimator_sim.cpp -o estimator_sim
//   (CAN_LINK_MODE only satisfies the config header's check; the estimator does not depend on it.)
//   ./estimator_sim [period_ms] [skew_ppm] [noise_us] [seconds]
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "can_link_config.hpp"
#include "link_stats.hpp"
#include "sync_estimator.hpp"

namespace {
uint32_t g_rng = 12345;
double uniform()  // host only: the repository's no-double rule is for firmware
{
    g_rng = g_rng * 1664525U + 1013904223U;
    return static_cast<double>(g_rng >> 8) / static_cast<double>(1U << 24);
}
}  // namespace

int main(int argc, char** argv)
{
    using namespace can_link;
    const int period_ms = argc > 1 ? std::atoi(argv[1]) : 100;
    const double skew_ppm = argc > 2 ? std::atof(argv[2]) : 37.0;
    const double noise_us = argc > 3 ? std::atof(argv[3]) : 1.0;
    const int seconds = argc > 4 ? std::atoi(argv[4]) : 600;

    SyncEstimator est({L2_ALPHA_DIV, L2_BETA_DIV, L2_LOCK_PAIRS, L2_LOCK_RESIDUAL_NS, L2_OUTLIER_NS, L2_SYNC_BIAS_NS});
    // True relation: main = (local * (1 + skew)) + start offset (several minutes, to exercise
    // 64-bit handling), local starts at an arbitrary value near the 32-bit wrap.
    const double start_off_us = 1234567.0 * 1000.0;
    const double local0_us = 4294967296.0 - 30e6;  // wraps 30 s into the run
    double max_err_us = 0, sum_err = 0;
    int n_err = 0;
    int64_t last_local_ext = 0;
    int64_t last_shared_ext = 0;
    for (int64_t k = 1; k * period_ms <= seconds * 1000LL; ++k) {
        const double true_local = local0_us + static_cast<double>(k * period_ms) * 1000.0;
        const double main_time = (true_local - local0_us) * (1.0 + skew_ppm * 1e-6) + start_off_us;
        // Measured stamps carry a fixed latency and a random jitter, quantised to 1 us.
        const double local_meas = std::floor(true_local + 0.7 + (uniform() - 0.5) * noise_us);
        const double main_meas = std::floor(main_time + 3.0 + (uniform() - 0.5) * noise_us);
        const uint32_t local32 = static_cast<uint32_t>(static_cast<uint64_t>(local_meas) & 0xFFFFFFFFULL);
        const uint32_t main32 = static_cast<uint32_t>(static_cast<uint64_t>(main_meas) & 0xFFFFFFFFULL);
        const int64_t local_ext = extend32(local32, last_local_ext == 0 ? static_cast<int64_t>(local0_us) : last_local_ext);
        const int64_t shared_ext = extend32(main32, last_shared_ext == 0 ? static_cast<int64_t>(main_meas) : last_shared_ext);
        last_local_ext = local_ext;
        last_shared_ext = shared_ext;
        est.update(local_ext, shared_ext);
        if (k > 100 && est.valid()) {
            // Prediction error for the next marker: where does the estimator think main time
            // 10 ms from now sits, against the truth.
            const double probe_local = true_local + 5000.0;
            const double probe_main = (probe_local - local0_us) * (1.0 + skew_ppm * 1e-6) + start_off_us;
            const int64_t predicted_local = est.sharedToLocalUs(static_cast<int64_t>(std::floor(probe_main)));
            const double err = static_cast<double>(predicted_local) - std::floor(probe_local);
            if (std::fabs(err) > max_err_us) max_err_us = std::fabs(err);
            sum_err += err;
            ++n_err;
        }
        if (k == 10 || k == 100 || k * period_ms % 60000 == 0)
            std::printf("t=%6.1fs n=%u skew=%8lld ppb (true %8.0f) resid=%6lld ns mean_abs=%6lld ns locked=%d\n",
                        static_cast<double>(k * period_ms) / 1000.0, est.pairsUsed(), static_cast<long long>(est.skewPpb()),
                        skew_ppm * 1000.0, static_cast<long long>(est.lastResidualNs()),
                        static_cast<long long>(est.meanAbsResidualNs()), est.locked() ? 1 : 0);
    }
    std::printf("period %d ms, true skew %.1f ppm, input noise %.1f us p-p\n", period_ms, skew_ppm, noise_us);
    std::printf("marker prediction error after warm-up (us): mean %.3f, max abs %.0f over %d probes\n",
                n_err ? sum_err / n_err : 0.0, max_err_us, n_err);

    // SeqTracker cases.
    SeqTracker t;
    for (uint32_t s : {5U, 6U, 7U, 10U, 10U, 9U, 11U, 12U}) t.onFrame(s);
    std::printf("tracker: received=%u lost=%u gaps=%u dup=%u ooo=%u (expect received 6, lost 2, gaps 1, dup 1, ooo 1)\n", t.received, t.lost,
                t.gap_events, t.duplicates, t.out_of_order);
    // 5,6,7 ok; 10: gap of 2 (lost 2, received); 10 again: dup; 9: ooo; 11, 12 ok -> received 6.
    return (t.lost == 2 && t.gap_events == 1 && t.duplicates == 1 && t.out_of_order == 1 && t.received == 6) ? 0 : 1;
}
