#pragma once

#include <cstdint>

#include "vertex/core/Tick.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/proto/Katapult.hpp"

namespace vertex::app
{

// The image of the toolhead that the main board carries, linked behind the launch stub.
struct ToolheadImage
{
    const uint8_t* data = nullptr;
    uint32_t size = 0;
};

enum class UpdateStep : uint8_t {
    Idle,
    Enter, // asking the toolhead into its bootloader
    Connect,
    Erase, // the launch stub
    Write,
    Verify,
    Commit, // the stub, and COMPLETE
    Done,
    Failed,
};

enum class UpdateError : uint8_t {
    None,
    NoBootloader, // nothing answered as a bootloader
    NoReply,      // a command unanswered after its retries
    Refused,      // a command error from the bootloader
    Layout,       // not the launch address, the block or the size that the image was built for
    Verify,       // a block read back different
    Stopped,
};

// The host side of Katapult, in the order of update section 3. It never waits: each poll() sends
// what the controller takes and looks at the time, and receive() is given every frame that
// arrives while it is active.
class ToolheadUpdate
{
  public:
    ToolheadUpdate(hal::ICanBus& can, const hal::ITickSource& clock) : can_(can), clock_(clock) {}

    // `image` outlives the update.
    void start(const ToolheadImage& image);
    // Ends the update between two commands: a command cut short leaves the bootloader deaf.
    void stop() { stop_ = true; }
    void receive(const hal::CanFrame& frame);
    void poll();

    bool active() const
    {
        return step_ != UpdateStep::Idle && step_ != UpdateStep::Done &&
               step_ != UpdateStep::Failed;
    }
    UpdateStep step() const { return step_; }
    UpdateError error() const { return error_; }

  private:
    // The commands to the node, in order.
    enum class Op : uint8_t { Connect, Erase, Write, Eof, Verify, Stub, StubCheck, Complete };
    enum class Phase : uint8_t { Enter, Zeros, Command };

    void fail(UpdateError error);
    void pollEnter(core::Tick now);
    void pollZeros(core::Tick now);
    void pollCommand(core::Tick now);
    void begin(Op op);
    void send();
    void retry(core::Tick now);
    void acknowledged();
    void block(uint32_t index, uint8_t (&out)[proto::katapult::BLOCK_BYTES]) const;
    uint32_t address() const; // of the block of the command under way

    hal::ICanBus& can_;
    const hal::ITickSource& clock_;
    ToolheadImage image_{};
    UpdateStep step_ = UpdateStep::Idle;
    UpdateError error_ = UpdateError::None;
    Phase phase_ = Phase::Enter;
    Op op_ = Op::Connect;
    proto::katapult::Packet packet_{};
    proto::katapult::ReplyReader reader_{};
    uint32_t launch_ = 0;
    uint32_t index_ = 0; // of the block of Write and Verify
    uint32_t sent_ = 0;  // frames of the packet, or of the zeros, that the controller took
    uint8_t attempts_ = 0;
    bool stop_ = false;
    core::Tick deadline_{}; // of the phase Enter or of the attempt under way
    core::Tick next_query_{};
    core::Tick next_request_{};
};

} // namespace vertex::app
