#pragma once

// Host fakes of the hal seams (conventions §11: a fake no more forgiving than the hardware is a
// bug in the fake, so each states the rule of its contract that it enforces). Header only, fixed
// storage, no heap. Each fake has a control side for the test (advance, inject, inspect) that the
// interface does not have.
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "vertex/core/EstopLatch.hpp"
#include "vertex/core/MachineConfig.hpp"
#include "vertex/core/assertion.hpp"
#include "vertex/hal/IBlobStore.hpp"
#include "vertex/hal/IBoardReset.hpp"
#include "vertex/hal/IBootloader.hpp"
#include "vertex/hal/ICanBus.hpp"
#include "vertex/hal/ICardStore.hpp"
#include "vertex/hal/IConsole.hpp"
#include "vertex/hal/IDriverBus.hpp"
#include "vertex/hal/IDriverEnable.hpp"
#include "vertex/hal/IEndStops.hpp"
#include "vertex/hal/IFan.hpp"
#include "vertex/hal/IFlash.hpp"
#include "vertex/hal/IHeater.hpp"
#include "vertex/hal/IHeaterSensor.hpp"
#include "vertex/hal/IJobFile.hpp"
#include "vertex/hal/IStepOutput.hpp"
#include "vertex/hal/IStepTimer.hpp"
#include "vertex/hal/ITickSource.hpp"
#include "vertex/hal/IWatchdog.hpp"
#include "vertex/motion/StepLanes.hpp"
#include "vertex/proto/Tmc2209.hpp"

namespace vertex::host
{

class FakeTickSource final : public hal::ITickSource
{
  public:
    core::Tick now() const override
    {
        ++reads_;
        return now_;
    }
    uint32_t reads() const { return reads_; }
    void advance(core::Ticks by) { now_ = now_ + by; }

  private:
    core::Tick now_{};
    mutable uint32_t reads_ = 0;
};

// A frame queue of fixed depth, one per receiving node.
class CanQueue
{
  public:
    static constexpr size_t DEPTH = 16;

    bool push(const hal::CanFrame& frame)
    {
        if (count_ == DEPTH) {
            ++dropped_;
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

    uint32_t dropped() const { return dropped_; }

  private:
    uint32_t dropped_ = 0;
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
            if (lose_next_) {
                lose_next_ = false;
                state_ = hal::CanBusState::BusOff;
                return core::Status::Ok;
            }
            if (cut_) {
                if (held_count_ == held_.size()) {
                    return core::Status::TxFull;
                }
                if (frame.stamp_tx) {
                    stamped_ = false;
                    for (size_t i = 0; i < held_count_; ++i) {
                        held_[i].stamp_tx = false; // only the last one asked for is stamped
                    }
                }
                held_[held_count_++] = frame;
                return core::Status::Ok;
            }
            return deliver(frame) ? core::Status::Ok : core::Status::TxFull;
        }
        bool receive(hal::CanFrame& out) override { return rx_.pop(out); }
        hal::CanBusState state() const override { return state_; }
        uint32_t droppedFrames() const override { return rx_.dropped(); }
        core::Status recover() override
        {
            if (state_ == hal::CanBusState::BusOff && !slow_recovery_) {
                state_ = hal::CanBusState::Active;
            }
            return core::Status::Ok;
        }

        bool takeTxTick(uint32_t& tick) override
        {
            const bool had = stamped_;
            stamped_ = false;
            tick = had ? tx_tick_ : tick;
            return had;
        }

        // Test side: every frame this node puts on the other.
        std::function<void(const hal::CanFrame&)> on_delivered;

        // The clock of the board this node is on, for the stamps. Without one they read 0.
        void setClock(const hal::ITickSource& clock) { clock_ = &clock; }
        void forceState(hal::CanBusState state) { state_ = state; }
        // A controller that stays bus-off after recover() until the test says it is back.
        void setSlowRecovery(bool slow) { slow_recovery_ = slow; }
        // The next frame is accepted and then lost on the wire, with the node going bus-off.
        void loseNextFrame() { lose_next_ = true; }

      private:
        friend class VirtualCanBus;
        static uint32_t tickOf(const hal::ITickSource* clock)
        {
            return clock == nullptr ? 0U : static_cast<uint32_t>(clock->now().count());
        }
        // Onto the peer: the transmit-done of this node and the reception of the other.
        bool deliver(hal::CanFrame frame)
        {
            frame.rx_tick = tickOf(peer_->clock_);
            if (!peer_->rx_.push(frame)) {
                return false;
            }
            if (on_delivered) {
                on_delivered(frame);
            }
            if (frame.stamp_tx) {
                stamped_ = true;
                tx_tick_ = tickOf(clock_);
            }
            return true;
        }
        const hal::ITickSource* clock_ = nullptr;
        uint32_t tx_tick_ = 0;
        bool stamped_ = false;
        Node* peer_ = nullptr;
        CanQueue rx_;
        hal::CanBusState state_ = hal::CanBusState::Active;
        bool slow_recovery_ = false;
        bool lose_next_ = false;
        bool cut_ = false;
        std::array<hal::CanFrame, 8> held_{}; // the transmit queue of the main board
        size_t held_count_ = 0;
    };

    VirtualCanBus()
    {
        a_.peer_ = &b_;
        b_.peer_ = &a_;
    }
    Node& a() { return a_; }
    Node& b() { return b_; }

    // The wires open: nothing arrives, and each node keeps what it was given.
    void cut() { a_.cut_ = b_.cut_ = true; }
    void restore()
    {
        for (Node* node : {&a_, &b_}) {
            node->cut_ = false;
            for (size_t i = 0; i < node->held_count_; ++i) {
                (void)node->deliver(node->held_[i]);
            }
            node->held_count_ = 0;
        }
    }

  private:
    Node a_;
    Node b_;
};

class FakeDriverEnable final : public hal::IDriverEnable
{
  public:
    void enable() override
    {
        enabled_ = true;
        ++enables_;
    }
    void disable() override { enabled_ = false; }
    bool enabled() const override { return enabled_; }
    // How many times the drivers were enabled, even if they were disabled again since.
    uint32_t enables() const { return enables_; }

  private:
    bool enabled_ = false; // disabled from reset
    uint32_t enables_ = 0;
};

// The thermistor reads what the test sets: about 26 degC unless told otherwise.
class FakeHeaterSensor final : public hal::IHeaterSensor
{
  public:
    core::Status read(uint16_t& out) override
    {
        if (fail) {
            return core::Status::IoError;
        }
        out = count;
        return core::Status::Ok;
    }
    uint16_t count = 3900;
    bool fail = false;
};

class FakeHeater final : public hal::IHeater
{
  public:
    void set(bool on) override { on_ = on; }
    void off() override { on_ = false; }
    bool on() const override { return on_; }

  private:
    bool on_ = false; // off from reset
};

class FakeFan final : public hal::IFan
{
  public:
    void set(uint8_t duty) override { duty_ = duty; }
    uint8_t duty() const override { return duty_; }

  private:
    uint8_t duty_ = 0; // off from reset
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

class FakeBootloader final : public hal::IBootloader
{
  public:
    void enter() override { ++count_; }
    uint32_t count() const { return count_; }

  private:
    uint32_t count_ = 0;
};

// advance() stands for the DMA finishing buffers. The last buffer filled is kept for the test, and
// the rising edges of the bits in `watch` are counted over every buffer filled, across buffer
// boundaries: the steps of an axis.
// Sees every byte the pins would send, in order: what the machine behind them is made of.
class PinObserver
{
  public:
    virtual void onPins(uint8_t byte) = 0;

  protected:
    ~PinObserver() = default;
};

class FakeStepOutput final : public hal::IStepOutput
{
  public:
    core::Status start(hal::StepFiller filler) override
    {
        if (filler_.fn != nullptr) {
            return core::Status::Rejected;
        }
        if (stop_latch_ != nullptr) {
            // A stop from another context lands during the start (IStepOutput contract: an abort
            // that comes in cancels the start, which then returns Rejected).
            stop_latch_->trip(core::EstopReason::Remote);
            if (stop_cancels_) {
                return core::Status::Rejected;
            }
        }
        if (during_start && during_start()) {
            return core::Status::Rejected; // an abort came in during the start
        }
        filler_ = filler;
        start_tick_ = clock_ != nullptr ? clock_->now() : core::Tick{};
        previous_ = 0;
        oldest_ = 0;
        fifo_ = {};
        for (auto& buffer : ring_) {
            filler.fn(filler.context, buffer.data());
        }
        return core::Status::Ok;
    }
    void abort() override { filler_ = {}; }
    core::Tick startTick() const override { return start_tick_; }
    void setClock(const hal::ITickSource& clock) { clock_ = &clock; }
    bool running() const override
    {
        if (during_running && filler_.fn != nullptr) {
            during_running();
        }
        return filler_.fn != nullptr;
    }
    // Test side: an interrupt that lands inside start() or running(). during_start returns whether
    // it aborted the output.
    std::function<bool()> during_start;
    std::function<void()> during_running;

    // The DMA finishes `count` buffers and each is refilled. The pins run a buffer behind it, as
    // behind the FIFO of the hardware, and what they have not sent when the output stops is lost.
    void advance(size_t count)
    {
        for (size_t i = 0; i < count && filler_.fn != nullptr; ++i) {
            send(fifo_);
            if (filler_.fn == nullptr) {
                return; // an observer aborted the output while the pins were sending
            }
            fifo_ = ring_[oldest_];
            filler_.fn(filler_.context, ring_[oldest_].data());
            oldest_ = (oldest_ + 1) % hal::STEP_BUFFER_COUNT;
        }
    }
    void watch(uint8_t bits) { watch_ = bits; }
    void observe(PinObserver* observer) { observer_ = observer; }
    uint32_t edges() const { return edges_; }
    // The next start() trips `latch` with Remote, as an e-stop frame from the other board does.
    // With `cancels` the start returns Rejected; without it the stop came before the output looked,
    // and the start goes on.
    void stopDuringStart(core::EstopLatch& latch, bool cancels)
    {
        stop_latch_ = &latch;
        stop_cancels_ = cancels;
    }

  private:
    using Buffer = std::array<uint8_t, hal::STEP_BUFFER_BYTES>;

    void send(const Buffer& buffer)
    {
        for (const uint8_t byte : buffer) {
            if (observer_ != nullptr) {
                observer_->onPins(byte);
                if (filler_.fn == nullptr) {
                    return; // the observer aborted the output: the rest is not sent
                }
            }
            const uint8_t now = static_cast<uint8_t>(byte & watch_);
            edges_ +=
                static_cast<uint32_t>(__builtin_popcount(static_cast<unsigned>(now & ~previous_)));
            previous_ = now;
        }
    }

    const hal::ITickSource* clock_ = nullptr;
    core::Tick start_tick_{};
    PinObserver* observer_ = nullptr;
    core::EstopLatch* stop_latch_ = nullptr;
    bool stop_cancels_ = false;
    hal::StepFiller filler_;
    std::array<Buffer, hal::STEP_BUFFER_COUNT> ring_{};
    Buffer fifo_{};
    size_t oldest_ = 0;
    uint8_t watch_ = 0;
    uint8_t previous_ = 0;
    uint32_t edges_ = 0;
};

// The minimum switches of a machine whose axes are moved by the pulses that reach the pins. Each
// rising edge of STEP moves its axis one step in the direction of DIR (high is positive), and a
// switch is pressed while its axis is at or below the edge, in steps. The test places the axes; the
// firmware does not know where they are. An armed stop aborts the output `latency` ticks after the
// edge, as an interrupt does a little after the pin changes.
class FakeEndStops final : public hal::IEndStops, public PinObserver
{
  public:
    explicit FakeEndStops(FakeStepOutput& steps) : steps_(steps) { steps.observe(this); }

    // Test side.
    void place(uint8_t axis, int64_t steps_from_edge) { at_[axis] = steps_from_edge; }
    int64_t at(uint8_t axis) const { return at_[axis]; }
    void wire(bool wired) { wired_ = wired; }
    void setLatency(uint32_t ticks) { latency_ = ticks; }
    // The edge of the armed switch, at a moment the test chooses. False when nothing is armed.
    bool fire()
    {
        if (armed_ == NONE) {
            return false;
        }
        fired_ = true;
        ++fires_[armed_];
        armed_ = NONE;
        pending_ = false;
        steps_.abort();
        return true;
    }
    bool fire_at_arm = false; // as the board does for a switch already pressed
    uint32_t fires(uint8_t axis) const { return fires_[axis]; }

    bool available() const override { return wired_; }
    bool pressed(uint8_t axis) const override { return at_[axis] <= 0; }
    void arm(uint8_t axis) override
    {
        armed_ = axis;
        fired_ = false;
        pending_ = false;
        if (fire_at_arm) {
            fire_at_arm = false;
            (void)fire();
        }
    }
    void disarm() override
    {
        armed_ = NONE;
        pending_ = false;
    }
    bool fired() const override { return fired_; }

    void onPins(uint8_t byte) override
    {
        for (uint8_t a = 0; a < core::AXIS_COUNT; ++a) {
            const bool step = (byte & motion::stepLane(a)) != 0;
            if (step && !step_[a]) {
                at_[a] += (byte & motion::dirLane(a)) != 0 ? 1 : -1;
            }
            step_[a] = step;
        }
        if (armed_ == NONE) {
            return;
        }
        if (!pending_ && pressed(armed_)) {
            pending_ = true;
            countdown_ = latency_;
        }
        if (pending_ && countdown_-- == 0) {
            fired_ = true;
            ++fires_[armed_];
            armed_ = NONE;
            pending_ = false;
            steps_.abort();
        }
    }

  private:
    static constexpr uint8_t NONE = 0xFF;

    FakeStepOutput& steps_;
    int64_t at_[core::AXIS_COUNT] = {};
    bool step_[core::AXIS_COUNT] = {};
    uint32_t fires_[core::AXIS_COUNT] = {};
    uint32_t latency_ = 0;
    uint32_t countdown_ = 0;
    uint8_t armed_ = NONE;
    bool pending_ = false;
    bool fired_ = false;
    bool wired_ = true;
};

// Lines in, lines out, in fixed storage: the oldest output is overwritten when the sink is full,
// like a console that drops text rather than block (IConsole contract).
class FakeConsole final : public hal::IConsole
{
  public:
    static constexpr size_t LINE = 96;
    static constexpr size_t LINES = 8;

    bool readLine(char* out, size_t capacity) override
    {
        if (in_count_ == 0) {
            return false;
        }
        const char* text = in_[in_head_].data();
        in_head_ = (in_head_ + 1) % LINES;
        --in_count_;
        const size_t length = std::strlen(text);
        if (length + 1 > capacity) {
            return readLine(out, capacity); // too long: dropped whole, the next one is read
        }
        std::memcpy(out, text, length + 1);
        return true;
    }
    void writeLine(const char* text) override
    {
        ++answers_;
        std::strncpy(out_[(out_head_ + out_count_) % LINES].data(), text, LINE - 1);
        out_[(out_head_ + out_count_) % LINES][LINE - 1] = '\0';
        if (out_count_ < LINES) {
            ++out_count_;
        } else {
            out_head_ = (out_head_ + 1) % LINES;
        }
    }

    void type(const char* text)
    {
        VERTEX_ASSERT(in_count_ < LINES && std::strlen(text) < LINE);
        std::strcpy(in_[(in_head_ + in_count_) % LINES].data(), text);
        ++in_count_;
    }
    size_t outputCount() const { return out_count_; }
    // The oldest line not yet taken, for a reader that follows the output.
    bool takeOutput(char* out, size_t capacity)
    {
        if (out_count_ == 0) {
            return false;
        }
        std::snprintf(out, capacity, "%s", out_[out_head_].data());
        out_head_ = (out_head_ + 1) % LINES;
        --out_count_;
        return true;
    }
    // Every line ever written, which the ring of eight does not keep counting.
    size_t answers() const { return answers_; }
    // The newest line written, or "" if none.
    const char* lastOutput() const
    {
        return out_count_ == 0 ? "" : out_[(out_head_ + out_count_ - 1) % LINES].data();
    }

    // Whether any of the lines still held contains `text`.
    bool wrote(const char* text) const
    {
        for (size_t i = 0; i < out_count_; ++i) {
            if (std::strstr(out_[(out_head_ + i) % LINES].data(), text) != nullptr) {
                return true;
            }
        }
        return false;
    }

  private:
    std::array<std::array<char, LINE>, LINES> in_{};
    std::array<std::array<char, LINE>, LINES> out_{};
    size_t in_head_ = 0, in_count_ = 0, out_head_ = 0, out_count_ = 0, answers_ = 0;
};

// The two copies, readable as the store and writable as the flash under them (sector = copy).
class FakeBlobStore final : public hal::IBlobStore, public hal::IFlash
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

    core::Status erase(uint32_t sector) override
    {
        VERTEX_ASSERT(sector < hal::BLOB_COPY_COUNT);
        look_();
        if (fail_writes_) {
            return core::Status::IoError;
        }
        copies_[sector].fill(0xFF);
        return core::Status::Ok;
    }
    core::Status write(uint32_t offset, const uint8_t* data, size_t size) override
    {
        const size_t copy = offset / hal::FLASH_SECTOR_BYTES;
        const size_t at = offset % hal::FLASH_SECTOR_BYTES;
        VERTEX_ASSERT(copy < hal::BLOB_COPY_COUNT && at + size <= COPY_BYTES);
        look_();
        if (fail_writes_) {
            return core::Status::IoError;
        }
        std::memcpy(copies_[copy].data() + at, data, size);
        return core::Status::Ok;
    }
    void failWrites(bool fail) { fail_writes_ = fail; }
    // Called as an erase or a write begins, to look at what is on meanwhile.
    void onWrite(std::function<void()> look) { look_ = std::move(look); }

  private:
    std::array<std::array<uint8_t, COPY_BYTES>, hal::BLOB_COPY_COUNT> copies_{};
    bool fail_reads_ = false;
    bool fail_writes_ = false;
    std::function<void()> look_ = [] {};
};

// Three TMC2209 on one wire, addresses 0 to 2, starting in the microstep that the pins gave on the
// board (X 1/8, Y 1/32, Z 1/64: phase 0 report, experiment 7A). It answers a read and applies a
// write only if the CRC is right, counts the accepted writes in IFCNT, and does not answer an
// address it does not have, like the driver.
class FakeTmc2209Bus final : public hal::IDriverBus
{
  public:
    static constexpr size_t DRIVERS = 3;

    FakeTmc2209Bus()
    {
        for (size_t i = 0; i < DRIVERS; ++i) {
            powerCycle(i);
        }
    }

    // The registers as after a power-on: the microstep of the pins, and GSTAT.reset set.
    void powerCycle(size_t address)
    {
        const uint32_t mres[DRIVERS] = {5, 3, 2};
        gconf_[address] = 0x141;
        chopconf_[address] = (0x1000'0053U & ~proto::tmc2209::CHOPCONF_MRES_MASK) |
                             (mres[address] << proto::tmc2209::CHOPCONF_MRES_SHIFT);
        ihold_irun_[address] = 0;
        ifcnt_[address] = 0;
        gstat_[address] = 1;
    }
    void setDrvStatus(size_t address, uint32_t value) { drv_status_[address] = value; }
    // A stop from another task or an interrupt that lands inside the next transfer.
    core::EstopLatch* trips = nullptr;
    uint32_t transfers = 0;
    // GSTAT.drv_err: the driver shut itself down.
    void fault(size_t address) { gstat_[address] |= 2U; }

    core::Status transfer(const uint8_t* request, size_t request_length, uint8_t* reply,
                          size_t reply_length) override
    {
        namespace t = proto::tmc2209;
        ++transfers;
        if (trips != nullptr) {
            trips->trip(core::EstopReason::Console);
        }
        if (trip_ != nullptr) {
            trip_->trip(core::EstopReason::Remote);
        }
        if (failing_ != 0) {
            --failing_;
            return core::Status::IoError;
        }
        if (request_length == 4 && reply_length == 8 && request[3] == t::crc8(request, 3) &&
            request[0] == t::SYNC && request[1] < DRIVERS) {
            const uint8_t address = request[1];
            if (silent_ == address) {
                return core::Status::IoError;
            }
            uint32_t value = 0;
            switch (request[2]) {
            case t::REG_GCONF:
                value = gconf_[address];
                break;
            case t::REG_GSTAT:
                value = gstat_[address];
                break;
            case t::REG_CHOPCONF:
                value = chopconf_[address];
                break;
            case t::REG_IFCNT:
                value = ifcnt_[address];
                break;
            case t::REG_DRV_STATUS:
                value = drv_status_[address];
                break;
            default:
                break; // IHOLD_IRUN is write-only
            }
            reply[0] = t::SYNC;
            reply[1] = t::MASTER_ADDRESS;
            reply[2] = request[2];
            reply[3] = static_cast<uint8_t>(value >> 24U);
            reply[4] = static_cast<uint8_t>(value >> 16U);
            reply[5] = static_cast<uint8_t>(value >> 8U);
            reply[6] = static_cast<uint8_t>(value);
            reply[7] = t::crc8(reply, 7);
            return core::Status::Ok;
        }
        if (request_length == 8 && reply_length == 0) {
            if (request[7] == t::crc8(request, 7) && request[0] == t::SYNC &&
                request[1] < DRIVERS && !ignore_writes_ && silent_ != request[1]) {
                apply(request[1], static_cast<uint8_t>(request[2] & 0x7FU),
                      (static_cast<uint32_t>(request[3]) << 24U) |
                          (static_cast<uint32_t>(request[4]) << 16U) |
                          (static_cast<uint32_t>(request[5]) << 8U) | request[6]);
            }
            return core::Status::Ok; // a write has no reply: a refused one is only seen in IFCNT
        }
        return core::Status::IoError;
    }

    uint32_t gconf(size_t address) const { return gconf_[address]; }
    uint32_t chopconf(size_t address) const { return chopconf_[address]; }
    uint32_t ihold_irun(size_t address) const { return ihold_irun_[address]; }
    uint32_t ifcnt(size_t address) const { return ifcnt_[address]; }
    uint32_t mres(size_t address) const
    {
        return (chopconf_[address] & proto::tmc2209::CHOPCONF_MRES_MASK) >>
               proto::tmc2209::CHOPCONF_MRES_SHIFT;
    }
    void ignoreWrites(bool ignore) { ignore_writes_ = ignore; }
    void silence(size_t address) { silent_ = address; }
    // Line noise: the next `count` transfers fail, whoever they are for.
    void failTransfers(uint32_t count) { failing_ = count; }
    // An e-stop that arrives from an interrupt while the caller waits for the reply.
    void tripOnTransfer(core::EstopLatch& latch) { trip_ = &latch; }

  private:
    void apply(size_t address, uint8_t reg, uint32_t value)
    {
        namespace t = proto::tmc2209;
        if (reg == t::REG_GSTAT) {
            gstat_[address] &= ~value; // write one to clear
        } else if (reg == t::REG_GCONF) {
            gconf_[address] = value;
        } else if (reg == t::REG_CHOPCONF) {
            chopconf_[address] = value;
        } else if (reg == t::REG_IHOLD_IRUN) {
            ihold_irun_[address] = value;
        }
        ifcnt_[address] = (ifcnt_[address] + 1U) & 0xFFU;
    }

    std::array<uint32_t, DRIVERS> gconf_{}, chopconf_{}, ihold_irun_{}, ifcnt_{}, gstat_{},
        drv_status_{};
    bool ignore_writes_ = false;
    uint32_t failing_ = 0;
    core::EstopLatch* trip_ = nullptr;
    size_t silent_ = DRIVERS; // none
};

// The step timer of the toolhead: runUntil() is the interrupt, the earliest of the two first.
class FakeStepTimer final : public hal::IStepTimer
{
  public:
    void attach(hal::IStepClient& client) override { client_ = &client; }
    void step(const hal::StepAt& at) override
    {
        if (during_step) {
            during_step();
        }
        step_ = at;
        stepping_ = true;
        if (after_step) {
            after_step();
        }
    }
    void stopSteps() override { stepping_ = false; }
    void setDeadline(uint32_t tick) override
    {
        deadline_ = tick;
        timing_ = true;
    }
    void clearDeadline() override { timing_ = false; }

    void runUntil(uint32_t now)
    {
        for (;;) {
            const bool step = stepping_ && !ahead(step_.tick, now);
            const bool late = timing_ && !ahead(deadline_, now);
            if (late && (!step || !ahead(deadline_, step_.tick))) {
                timing_ = false;
                client_->deadline();
            } else if (step) {
                stepping_ = false;
                if (!client_->mayStep()) {
                    continue;
                }
                made.push_back(step_);
                hal::StepAt next;
                if (client_->nextStep(step_.tick, next)) {
                    step_ = next;
                    stepping_ = true;
                }
            } else {
                return;
            }
        }
    }

    std::vector<hal::StepAt> made;
    std::function<void()> during_step; // an interrupt that lands before step() arms
    std::function<void()> after_step;  // and one that lands once it has armed

  private:
    static bool ahead(uint32_t a, uint32_t b) { return static_cast<int32_t>(a - b) > 0; }

    hal::IStepClient* client_ = nullptr;
    hal::StepAt step_;
    uint32_t deadline_ = 0;
    bool stepping_ = false;
    bool timing_ = false;
};

// A file of the card held in memory: it is read `chunk` bytes at a time, has nothing buffered while
// `waiting`, and fails at the byte `fail_at`.
class FakeJobFile final : public hal::IJobFile
{
  public:
    std::string content;
    std::string path;
    size_t chunk = 64;
    size_t fail_at = SIZE_MAX;
    bool waiting = false;
    bool is_open = false;

    void open(const char* name) override
    {
        path = name;
        at_ = 0;
        is_open = true;
    }
    Read read(char* out, size_t capacity, size_t& got) override
    {
        got = 0;
        if (!is_open || at_ >= fail_at) {
            return Read::Error;
        }
        if (waiting) {
            return Read::Wait;
        }
        if (at_ == content.size()) {
            return Read::End;
        }
        for (; got < capacity && got < chunk && at_ < content.size() && at_ < fail_at; ++got) {
            out[got] = content[at_++];
        }
        return Read::Data;
    }
    void close() override { is_open = false; }
    uint32_t size() const override { return static_cast<uint32_t>(content.size()); }

  private:
    size_t at_ = 0;
};

// A card as maps of its paths. `folders` holds no root.
class FakeCardStore final : public hal::ICardStore
{
  public:
    std::map<std::string, std::string> files;
    std::set<std::string> folders;
    std::string temporary;
    bool writing = false;
    bool fail_write = false;
    bool fail_read = false;
    int fail_after = -1;              // entries of a folder that are read before the card fails
    int reads = 0;                    // of readAt()
    uint32_t modified = 0;            // of every file and folder
    std::string stuck;                // a path that is not removed
    std::function<void()> on_removed; // after each thing removed
    uint64_t total = 1000;
    uint64_t free = 500;

    core::Status openDir(const char* path) override
    {
        listed_.clear();
        at_ = 0;
        const std::string dir = path;
        if (!dir.empty() && folders.count(dir) == 0) {
            return core::Status::IoError;
        }
        const std::string prefix = dir.empty() ? "" : dir + "/";
        const auto add = [this, &prefix](const std::string& name, size_t size, bool folder) {
            if (name.compare(0, prefix.size(), prefix) != 0 ||
                name.find('/', prefix.size()) != std::string::npos) {
                return;
            }
            hal::CardEntry entry{};
            std::snprintf(entry.name, sizeof entry.name, "%s", name.c_str() + prefix.size());
            entry.size = static_cast<uint32_t>(size);
            entry.folder = folder;
            entry.modified = modified;
            listed_.push_back(entry);
        };
        for (const auto& folder : folders) {
            add(folder, 0, true);
        }
        for (const auto& file : files) {
            add(file.first, file.second.size(), false);
        }
        return core::Status::Ok;
    }
    bool nextEntry(hal::CardEntry& out) override
    {
        if (at_ == listed_.size() || static_cast<int>(at_) == fail_after) {
            return false;
        }
        out = listed_[at_++];
        return true;
    }
    core::Status closeDir() override
    {
        const bool failed = static_cast<int>(at_) == fail_after;
        return failed ? core::Status::IoError : core::Status::Ok;
    }
    core::Status makeDir(const char* path) override
    {
        return folders.insert(path).second ? core::Status::Ok : core::Status::IoError;
    }
    core::Status find(const char* path, hal::CardEntry& out) override
    {
        out = {};
        const auto file = files.find(path);
        out.folder = folders.count(path) != 0;
        out.modified = modified;
        out.size = file != files.end() ? static_cast<uint32_t>(file->second.size()) : 0U;
        return out.folder || file != files.end() ? core::Status::Ok : core::Status::IoError;
    }
    core::Status remove(const char* path) override
    {
        const std::string inside = std::string(path) + "/";
        const auto held = [&inside](const std::string& name) {
            return name.compare(0, inside.size(), inside) == 0;
        };
        for (const auto& folder : folders) {
            if (held(folder)) {
                return core::Status::IoError;
            }
        }
        for (const auto& file : files) {
            if (held(file.first)) {
                return core::Status::IoError;
            }
        }
        if (stuck == path || files.erase(path) + folders.erase(path) == 0) {
            return core::Status::IoError;
        }
        if (on_removed) {
            on_removed();
        }
        return core::Status::Ok;
    }
    // As FAT, it moves a folder into itself without a word.
    core::Status rename(const char* from, const char* to) override
    {
        const std::string old = from;
        hal::CardEntry entry{};
        const std::string name = to;
        const size_t slash = name.rfind('/');
        if (find(from, entry) != core::Status::Ok || find(to, entry) == core::Status::Ok ||
            (slash != std::string::npos && folders.count(name.substr(0, slash)) == 0)) {
            return core::Status::IoError;
        }
        const auto moved = [&old, &name](const std::string& path) {
            const bool taken = path == old || path.compare(0, old.size() + 1, old + "/") == 0;
            return taken ? name + path.substr(old.size()) : path;
        };
        std::map<std::string, std::string> new_files;
        for (const auto& file : files) {
            new_files[moved(file.first)] = file.second;
        }
        std::set<std::string> new_folders;
        for (const auto& folder : folders) {
            new_folders.insert(moved(folder));
        }
        files = new_files;
        folders = new_folders;
        return core::Status::Ok;
    }
    core::Status create() override
    {
        temporary.clear();
        writing = true;
        return core::Status::Ok;
    }
    core::Status write(const uint8_t* data, size_t length) override
    {
        if (!writing || fail_write) {
            return core::Status::IoError;
        }
        temporary.append(reinterpret_cast<const char*>(data), length);
        return core::Status::Ok;
    }
    core::Status save(const char* path, const char* /*temporary*/, const uint8_t* data,
                      size_t length) override
    {
        if (fail_write) {
            return core::Status::IoError;
        }
        files[path].assign(reinterpret_cast<const char*>(data), length);
        return core::Status::Ok;
    }
    core::Status commit(const char* path) override
    {
        const std::string name = path;
        const size_t slash = name.rfind('/');
        if (!writing || folders.count(name) != 0 ||
            (slash != std::string::npos && folders.count(name.substr(0, slash)) == 0)) {
            return core::Status::IoError;
        }
        files[name] = temporary;
        writing = false;
        return core::Status::Ok;
    }
    void discard() override
    {
        temporary.clear();
        writing = false;
    }
    core::Status readAt(const char* path, uint32_t offset, uint8_t* out, size_t capacity,
                        size_t& got) override
    {
        ++reads;
        got = 0;
        const auto file = files.find(path);
        if (file == files.end() || fail_read) {
            return core::Status::IoError;
        }
        if (offset < file->second.size()) {
            got = file->second.copy(reinterpret_cast<char*>(out), capacity, offset);
        }
        return core::Status::Ok;
    }
    core::Status openFile(const char* path, uint32_t& size) override
    {
        const auto file = files.find(path);
        if (file == files.end()) {
            return core::Status::IoError;
        }
        reading_ = file->second;
        size = static_cast<uint32_t>(reading_.size());
        return core::Status::Ok;
    }
    core::Status readFile(uint8_t* out, size_t capacity, size_t& got) override
    {
        got = reading_.copy(reinterpret_cast<char*>(out), capacity);
        reading_.erase(0, got);
        return core::Status::Ok;
    }
    void closeFile() override { reading_.clear(); }
    core::Status space(uint64_t& all, uint64_t& left) override
    {
        all = total;
        left = free;
        return core::Status::Ok;
    }

  private:
    std::vector<hal::CardEntry> listed_;
    size_t at_ = 0;
    std::string reading_; // what is left of the file being read
};

} // namespace vertex::host
