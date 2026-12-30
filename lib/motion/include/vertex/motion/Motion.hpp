#pragma once

#include <atomic>
#include <cstdint>

#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/RamCode.hpp"
#include "vertex/core/SpscRing.hpp"
#include "vertex/core/Status.hpp"
#include "vertex/hal/IStepOutput.hpp"
#include "vertex/motion/EAdvance.hpp"
#include "vertex/motion/IExtrusionSink.hpp"
#include "vertex/motion/PartTiming.hpp"
#include "vertex/motion/Planner.hpp"
#include "vertex/motion/StepLanes.hpp"

namespace vertex::motion
{

// The step stream of queued moves, shared by three contexts (ADR 0002, ADR 0007):
//   - the state context submits moves and restarts;
//   - the motion context, service(), plans them and prepares the parts in float;
//   - the step interrupt, fill(), writes the pulses of the prepared parts with integers only.
// Single-producer, single-consumer rings carry everything between them.
//
// A pause cuts the stream a few buffers ahead of the one being written: the interrupt puts out the
// parts prepared before up to that tick only, and the motion context prepares the brake from there.

enum class PauseState : uint8_t { None, Braking, Held };

class Motion
{
  public:
    static constexpr uint32_t REQUESTS = 32;  // moves waiting for the motion context
    static constexpr uint32_t PARTS = 64;     // prepared parts waiting for the interrupt
    static constexpr uint32_t CUT_FILLS = 4;  // buffers between the one being written and a cut
    static constexpr uint32_t BRAKE_ROOM = 8; // parts kept free for the brake
    // Parts with E that wait for the sink. It may take nothing during a brake, which is at most all
    // that the planner holds.
    static constexpr uint32_t E_PARTS = PARTS - BRAKE_ROOM + Planner::CAPACITY;
    static constexpr uint32_t E_BATCH = 32; // steps of E in one push

    // The E steps of a part still to be handed to the sink: those under `limit`, from k_next on.
    struct EPart
    {
        PartTiming timing;
        int32_t k_next;
        uint64_t limit;
        bool smooth;
    };
    // What only the motion context touches, never the step interrupt, so that a board may keep it
    // in slower memory (#302).
    struct Store
    {
        Block queue[Planner::CAPACITY];
        EPart e_parts[E_PARTS];
    };
    explicit Motion(Store& store) : planner_(store.queue), e_parts_(store.e_parts) {}

    // Before the other contexts run. The position is zero. With no sink, E is planned and dropped.
    void init(const core::MachineConfig& config, IExtrusionSink* sink = nullptr);

    // State context. A move to an absolute position, mm (NaN holds an axis), feeding `e_delta_mm`
    // of filament. A `raw` move takes no correction of the mesh. Rejected when the queue is full.
    [[nodiscard]] core::Status submit(const float target_mm[core::AXIS_COUNT], float e_delta_mm,
                                      float feed_mm_s, bool raw = false);
    // State context. The mesh that corrects the moves submitted after, or none. Rejected unless
    // idle(), so that no drop can lose it. It must be valid(), and stay as it is until idle() is
    // true again after another has been set.
    [[nodiscard]] core::Status setMesh(const BedMesh* mesh);
    // State context. The offset of Z, mm. It passes the moves still queued here, and acts from the
    // next one that the planner takes (#335).
    void setZOffset(float mm) { z_offset_mm_.store(mm); }
    // State context. The job limits, for the moves submitted after; zero leaves one as it is.
    [[nodiscard]] core::Status setLimits(float velocity_mm_s, float accel_mm_s2);
    // State context. The pressure advance, s, for the moves submitted after; 0 is none.
    [[nodiscard]] core::Status setPressureAdvance(float seconds);
    // State context. The duty of the part cooler, 0 to 255, for the moves submitted after.
    [[nodiscard]] core::Status setFan(uint8_t duty);
    // Any context. The duty of the part cooler now: that of the move the stream is in, or the
    // last one asked with nothing left to play.
    uint8_t fan() const { return fan_.load(std::memory_order_relaxed); }
    // State context, with the output stopped only. The axes of `mask` are at these positions, mm,
    // for the moves submitted after. No step is put out. A `raw` Z is that of the motor, not the
    // one asked for.
    [[nodiscard]] core::Status setPosition(const float mm[core::AXIS_COUNT], uint8_t mask,
                                           bool raw = false);
    // State context, with the output stopped only. Queued after the moves already submitted:
    // drops what was not put out and starts the stream again at tick 0. The position is kept.
    void restart();
    // A part is prepared and no pause is waiting to be carried out: the output can be started.
    bool ready() const;
    // State context. Brakes along the path and holds the rest; nothing when braking or held.
    // State context. Whether submit() would be refused for want of room.
    bool full() const;
    void pause();
    // State context. Plays what is held, from rest. Rejected unless the state is Held.
    [[nodiscard]] core::Status resume();
    // State context. Drops what is held and the moves queued behind it. Rejected unless the state
    // is Held; done when dropping() is false, and then droppedAt() says where the axes stopped.
    [[nodiscard]] core::Status drop();
    bool dropping() const { return dropping_.load(std::memory_order_acquire); }
    float droppedAt(uint8_t axis) const { return dropped_mm_[axis]; }
    // Held from the moment the brake has left the parts; None again if it left nothing to hold.
    PauseState pauseState() const { return pause_state_.load(); }
    // From the request to the end of the last brake, 0 before one.
    uint32_t lastPauseTicks() const { return last_pause_ticks_.load(); }
    // State context. The STEP pulses written into buffers since the last call, per axis, each +1
    // or -1 by the DIR level its part asks for, to compare with what the pins did (#368, #369). Up
    // to a ring ahead of them until the machine is at rest, and for good after an abort (homing,
    // probing, stop): the unplayed pulses stay counted.
    void takeSteps(int32_t (&out)[core::AXIS_COUNT]);
    // Nothing queued or held, and the last pulse has reached the pins.
    bool idle() const;
    // The stream ran past a part that ends moving before the next one was prepared.
    bool starved() const;

    // Motion context. To be called after each fill and at least once a millisecond.
    void service();
    // The passes of service(): the state context watches it to see that the planner runs (#26).
    uint32_t passes() const { return passes_.load(std::memory_order_acquire); }

    // Step interrupt: fills one buffer of STEP_BUFFER_BYTES.
    // ISR-SAFE
    VERTEX_RAM_CODE void fill(uint8_t* buffer);
    hal::StepFiller filler() { return {&fillThunk, this}; }

  private:
    struct Request
    {
        float target_mm[core::AXIS_COUNT];
        float e_delta_mm;
        float feed_mm_s;
        bool restart;
        uint8_t set_mask; // not 0: target_mm is where these axes are, and there is no move
        bool limits;      // the job limits, and no move
        float velocity_mm_s;
        float accel_mm_s2;
        bool advance; // the pressure advance, and no move
        float advance_s;
        bool fan; // the duty of the part cooler, and no move
        uint8_t fan_duty;
        bool raw;
        bool set_mesh; // the mesh, and no move
        const BedMesh* mesh;
    };
    // The part itself from the motion context; the cursors are the interrupt's once published.
    struct Prepared
    {
        PartTiming timing;
        int32_t k_next[core::AXIS_COUNT];
        uint64_t next_tick[core::AXIS_COUNT];
        uint32_t epoch;
    };
    struct DirEvent
    {
        uint64_t tick;
        uint32_t epoch;
        uint8_t level;
    };
    // What the motion context keeps of a part to set it up again at a cut, in step with the popped
    // blocks of the planner.
    struct Issued
    {
        uint64_t start_tick;
        int64_t frac_q;
        uint64_t end_tick;
        float v_in;
        float v_out;
        uint64_t dir_tick[core::AXIS_COUNT];
        uint8_t dir_level[core::AXIS_COUNT];
        uint8_t dir_mask;
    };

    // ISR-SAFE
    VERTEX_RAM_CODE static void fillThunk(void* self, uint8_t* buffer);
    void resetStream();
    bool restartQueued();
    void takeRequests();
    bool prepare(); // one part of the next block; false when the planner has none
    void scheduleDir(const Prepared& part, Issued& issued);
    Issued& issued(uint32_t i) { return issued_[(issued_head_ + i) % PARTS]; }
    void releaseIssued();
    void publishFan(uint8_t duty);
    void followFan();
    void cut();
    void finishBrake();
    EPart& ePart(uint32_t i) { return e_parts_[(e_head_ + i) % E_PARTS]; }
    void emitE();
    bool smoothPartWaits(); // a part of a job with an advance, not followed yet
    void emitSmooth(uint64_t horizon);
    bool eOver() const;
    void endERun();

    Planner planner_;
    core::SpscRing<Request, 2 * REQUESTS> requests_; // room for a restart behind a full queue
    core::SpscRing<Prepared, PARTS> parts_;
    core::SpscRing<DirEvent, PARTS> dir_events_[core::AXIS_COUNT]; // at most one per part

    std::atomic<uint32_t> passes_{0};   // one writer: the motion context
    std::atomic<uint32_t> restarts_{0}; // queued and not yet done
    std::atomic<bool> planning_{false}; // the planner holds blocks
    std::atomic<bool> starved_{false};
    std::atomic<float> z_offset_mm_{0.0F}; // one writer: the state context
    std::atomic<bool> e_pending_{false};   // E steps not yet taken by the sink
    std::atomic<uint32_t> fills_{0};       // buffers filled or being filled since the restart
    std::atomic<uint32_t> quiet_fills_{0}; // the last ones without a pulse
    std::atomic<uint32_t> steps_[core::AXIS_COUNT] = {}; // one writer: the step interrupt
    uint32_t steps_taken_[core::AXIS_COUNT] = {};        // the state context's

    std::atomic<uint8_t> fan_{0}; // one writer: the motion context

    // The pause: asked by the state context, carried out by the motion context.
    std::atomic<PauseState> pause_state_{PauseState::None};
    // Both requests in one word, taken at once: a pause is never seen without the resume asked
    // before it.
    static constexpr uint32_t ASK_PAUSE = 1;
    static constexpr uint32_t ASK_RESUME = 2;
    static constexpr uint32_t ASK_DROP = 4;
    std::atomic<bool> dropping_{false};
    float dropped_mm_[core::AXIS_COUNT] = {}; // written before dropping_ is released
    std::atomic<uint32_t> asked_{0};
    std::atomic<bool> cutting_{false}; // from the request to the cut being made
    std::atomic<uint32_t> request_fill_{0};
    std::atomic<uint32_t> last_pause_ticks_{0};
    // Read by the interrupt: items of an earlier epoch stop at the start of buffer cut_fill_.
    std::atomic<uint32_t> cut_epoch_{0};
    std::atomic<uint32_t> cut_fill_{0};

    // Motion context.
    Prepared scratch_{};
    uint64_t cursor_tick_ = 0;
    int64_t cursor_frac_q_ = 0;
    uint64_t last_start_ = 0; // of the last part prepared
    uint64_t axis_free_tick_[core::AXIS_COUNT] = {};
    uint8_t plan_dir_[core::AXIS_COUNT] = {};
    bool invert_[core::AXIS_COUNT] = {};
    Issued issued_[PARTS] = {};
    uint32_t issued_head_ = 0;
    uint32_t issued_count_ = 0;
    float released_v_out_ = 0.0F;
    uint8_t released_dir_[core::AXIS_COUNT] = {};
    uint32_t epoch_ = 0;
    bool braking_ = false;
    IExtrusionSink* sink_ = nullptr;
    // The duty of the last part prepared, which is published when the stream reaches its start.
    uint8_t fan_tag_ = 0;
    uint8_t fan_before_ = 0; // the one before it, for a pause that cuts that part off
    uint64_t fan_tick_ = 0;
    bool fan_waits_ = false;
    EPart (&e_parts_)[E_PARTS];
    uint32_t e_head_ = 0;
    uint32_t e_count_ = 0;
    bool e_run_ = false; // the sink has steps of a run that is not ended
    // E with a pressure advance: from the first part of a job that has one to the end of the run,
    // the steps are those of the smoothed profile and not of the parts.
    EAdvance advance_;
    bool e_smooth_ = false;
    uint64_t e_from_ = 0;  // where the smoothed steps take over from those of the parts
    uint64_t e_time_ = 0;  // of the last sample of the profile
    float e_value_ = 0.0F; // there, in steps past e_sent_
    int32_t e_sent_ = 0;   // the net steps the sink took since the restart
    uint64_t e_last_ = 0;  // the tick of the last one
    uint32_t e_gap_ = 0;   // the least between two, ticks

    // Step interrupt.
    uint8_t fill_dir_[core::AXIS_COUNT] = {};
    uint32_t carry_[core::AXIS_COUNT] = {};
    uint64_t next_allowed_[core::AXIS_COUNT] = {}; // the earliest next pulse
};

} // namespace vertex::motion
