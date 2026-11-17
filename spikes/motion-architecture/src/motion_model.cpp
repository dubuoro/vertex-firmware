#include "motion_model.h"

namespace vertex::spike
{

void MotionModel::init(const ModelConfig& config)
{
    planner.init(config.planner);
    generator.init(&planner, config.mode);
    generator.setPauseDecel(config.pause_decel);
    generator.setPauseAtBoundary(config.pause_at_boundary);
    sink.init(config.ring_depth);
}

void MotionModel::refill()
{
    while (sink.hasRoom()) {
        generator.fill(tmp_, BUF_BYTES);
        sink.commit(tmp_, BUF_BYTES);
    }
}

void MotionModel::prime()
{
    refill();
}

void MotionModel::step()
{
    sink.finishOne();
    refill();
}

void MotionModel::run(size_t buffers)
{
    for (size_t i = 0; i < buffers; ++i) {
        step();
    }
}

bool MotionModel::runUntilIdle(size_t max_buffers)
{
    for (size_t i = 0; i < max_buffers; ++i) {
        if (generator.idle()) {
            return true;
        }
        step();
    }
    return generator.idle();
}

Tick MotionModel::abort(Tick at_tick)
{
    const Tick cut = sink.abortAt(at_tick);
    generator.abortAll(cut);
    return cut;
}

Tick MotionModel::restartAfterAbort()
{
    const Tick start = sink.restart();
    generator.restart(start);
    // The planner's position is where the machine stopped, not the last target queued. It is
    // the stream count because the stream starts at the planner's origin. The extruder is not
    // in the stream, so its position stays at the last queued target (#53).
    int32_t pos[AXES];
    for (int a = 0; a < AXES; ++a) {
        pos[a] = static_cast<int32_t>(sink.totalCounts().pos[a]);
    }
    planner.setPositionSteps(pos);
    return start;
}

}  // namespace vertex::spike
