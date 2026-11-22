#pragma once

// Host fakes of the hal seams (conventions §11: a fake no more forgiving than the hardware is a
// bug in the fake, so each states the rule of its contract that it enforces). Header only, fixed
// storage, no heap. Each fake has a control side for the test (advance, inject, inspect) that the
// interface does not have.
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

#include "vertex/core/assertion.hpp"
#include "vertex/hal/IBlobStore.hpp"
#include "vertex/hal/IBoardReset.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/IDriverEnable.hpp"
#include "vertex/hal/IStepOutput.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/hal/IWatchdog.hpp"

namespace vertex::host
{

class FakeTickSource final : public hal::ITickSource
{
  public:
    core::Tick now() const override { return now_; }
    void advance(core::Ticks by) { now_ = now_ + by; }

  private:
    core::Tick now_{};
};

// A frame queue of fixed depth, one per receiving node.
class CanQueue
{
  public:
    static constexpr size_t DEPTH = 16;

    bool push(const hal::CanFrame& frame)
    {
        if (count_ == DEPTH) {
            return false;
        }
        frames_[(head_ + count_) % DEPTH] = frame;
        ++count_;
        return true;
    }
    bool pop(hal::CanFrame& out)
    {
        if (count_ == 0) {
            return false;
        }
        out = frames_[head_];
        head_ = (head_ + 1) % DEPTH;
        --count_;
        return true;
    }

  private:
    std::array<hal::CanFrame, DEPTH> frames_{};
    size_t head_ = 0;
    size_t count_ = 0;
};

// Two nodes on one wire: what one sends the other receives, in order. A node does not see its
// own frames, unlike the TWAI controller's read-back (hardware §1.3), which is the driver's
// business and not the contract's.
class VirtualCanBus
{
  public:
    class Node final : public hal::ICanBus
    {
      public:
        core::Status send(const hal::CanFrame& frame) override
        {
            VERTEX_ASSERT(frame.dlc <= 8);
            if (state_ == hal::CanBusState::BusOff) {
                return core::Status::BusOff;
            }
            return peer_->rx_.push(frame) ? core::Status::Ok : core::Status::TxFull;
        }
        bool receive(hal::CanFrame& out) override { return rx_.pop(out); }
        hal::CanBusState state() const override { return state_; }
        core::Status recover() override
        {
            if (state_ == hal::CanBusState::BusOff) {
                state_ = hal::CanBusState::Active;
            }
            return core::Status::Ok;
        }

        void forceState(hal::CanBusState state) { state_ = state; }

      private:
        friend class VirtualCanBus;
        Node* peer_ = nullptr;
        CanQueue rx_;
        hal::CanBusState state_ = hal::CanBusState::Active;
    };

    VirtualCanBus()
    {
        a_.peer_ = &b_;
        b_.peer_ = &a_;
    }
    Node& a() { return a_; }
    Node& b() { return b_; }

  private:
    Node a_;
    Node b_;
};

class FakeDriverEnable final : public hal::IDriverEnable
{
  public:
    void enable() override { enabled_ = true; }
    void disable() override { enabled_ = false; }
    bool enabled() const override { return enabled_; }

  private:
    bool enabled_ = false; // disabled from reset
};

// The watchdog counts on the fake clock; expired() is what would be a reset on hardware.
class FakeWatchdog final : public hal::IWatchdog
{
  public:
    explicit FakeWatchdog(const hal::ITickSource& clock) : clock_(clock) {}

    core::Status start(core::Ticks timeout) override
    {
        VERTEX_ASSERT(timeout.count() != 0);
        if (started_) {
            return core::Status::AlreadyStarted;
        }
        started_ = true;
        timeout_ = timeout;
        last_feed_ = clock_.now();
        return core::Status::Ok;
    }
    void feed() override { last_feed_ = clock_.now(); }

    bool expired() const { return started_ && !(clock_.now() - last_feed_ < timeout_); }

  private:
    const hal::ITickSource& clock_;
    bool started_ = false;
    core::Ticks timeout_{};
    core::Tick last_feed_{};
};

class FakeBoardReset final : public hal::IBoardReset
{
  public:
    void reset() override { ++count_; }
    uint32_t count() const { return count_; }

  private:
    uint32_t count_ = 0;
};

// advance() stands for the DMA finishing buffers. The last buffer filled is kept for the test.
class FakeStepOutput final : public hal::IStepOutput
{
  public:
    core::Status start(hal::IStepFiller& filler) override
    {
        if (filler_ != nullptr) {
            return core::Status::Rejected;
        }
        filler_ = &filler;
        for (size_t i = 0; i < hal::STEP_BUFFER_COUNT; ++i) {
            filler.fill(last_buffer_.data());
        }
        return core::Status::Ok;
    }
    void abort() override { filler_ = nullptr; }
    bool running() const override { return filler_ != nullptr; }

    // `count` buffers leave the output and each is refilled.
    void advance(size_t count)
    {
        for (size_t i = 0; i < count && filler_ != nullptr; ++i) {
            filler_->fill(last_buffer_.data());
        }
    }
    const std::array<uint8_t, hal::STEP_BUFFER_BYTES>& lastBuffer() const { return last_buffer_; }

  private:
    hal::IStepFiller* filler_ = nullptr;
    std::array<uint8_t, hal::STEP_BUFFER_BYTES> last_buffer_{};
};

class FakeBlobStore final : public hal::IBlobStore
{
  public:
    static constexpr size_t COPY_BYTES = 256;

    FakeBlobStore()
    {
        for (auto& copy : copies_) {
            copy.fill(0xFF); // erased flash
        }
    }
    core::Status read(uint8_t copy, uint8_t* out, size_t size) override
    {
        VERTEX_ASSERT(copy < hal::BLOB_COPY_COUNT);
        VERTEX_ASSERT(size <= COPY_BYTES);
        if (fail_reads_) {
            return core::Status::IoError;
        }
        std::memcpy(out, copies_[copy].data(), size);
        return core::Status::Ok;
    }

    void load(uint8_t copy, const uint8_t* bytes, size_t size)
    {
        VERTEX_ASSERT(copy < hal::BLOB_COPY_COUNT && size <= COPY_BYTES);
        std::memcpy(copies_[copy].data(), bytes, size);
    }
    void failReads(bool fail) { fail_reads_ = fail; }

  private:
    std::array<std::array<uint8_t, COPY_BYTES>, hal::BLOB_COPY_COUNT> copies_{};
    bool fail_reads_ = false;
};

} // namespace vertex::host
