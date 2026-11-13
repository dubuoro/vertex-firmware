#include "motion_model.h"

namespace vertex::spike
{

void MotionModel::init(const ModelConfig& config)
{
    planner.init(config.planner);
    generator.init(&planner, config.mode);
    generator.setPauseDecel(config.pause_decel);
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
    generator.abortAll();
    generator.restart(cut);
    return cut;
}

}  // namespace vertex::spike
