#include "vertex/app/ToolheadUpdate.hpp"

#include <cstring>

#include "vertex/proto/Messages.hpp"

namespace vertex::app
{

namespace kat = proto::katapult;

namespace
{

// Where the bootloader starts the application, and the page of the launch stub ahead of the image
// (update section 1).
constexpr uint32_t LAUNCH_ADDRESS = 0x08002000;
constexpr uint32_t STUB_SPAN = 0x800;
constexpr uint32_t FLASH_END = 0x08020000;
constexpr uint32_t STUB_BYTES = 8; // the initial stack pointer and the reset handler

// The toolhead answered as a bootloader about 0.1 s after the request (#24).
constexpr core::Ticks ENTER_TIMEOUT{10'000'000}; // 5 s
constexpr core::Ticks QUERY_PERIOD{200'000};     // 100 ms
constexpr core::Ticks REQUEST_PERIOD{2'000'000}; // 1 s
constexpr core::Ticks NODE_ID_SETTLE{200'000};   // 100 ms, for the id to be taken
constexpr core::Ticks STALL_TIMEOUT{10'000'000}; // 5 s without a frame of a half-sent command
constexpr core::Ticks REPLY_TIMEOUT{1'000'000};  // 500 ms; a page erase takes 25 ms
constexpr uint8_t ATTEMPTS = 5;

hal::CanFrame admin(uint8_t command)
{
    hal::CanFrame f;
    f.id = kat::ID_ADMIN;
    f.dlc = 1;
    f.data[0] = command;
    return f;
}

} // namespace

void ToolheadUpdate::start(const ToolheadImage& image)
{
    image_ = image;
    step_ = UpdateStep::Enter;
    error_ = UpdateError::None;
    phase_ = Phase::Enter;
    stop_ = false;
    const core::Tick now = clock_.now();
    deadline_ = now + ENTER_TIMEOUT;
    next_query_ = now;
    next_request_ = now;
}

void ToolheadUpdate::fail(UpdateError error)
{
    step_ = UpdateStep::Failed;
    error_ = error;
}

void ToolheadUpdate::poll()
{
    if (!active()) {
        return;
    }
    const core::Tick now = clock_.now();
    switch (phase_) {
    case Phase::Enter:
        pollEnter(now);
        break;
    case Phase::Settle:
        pollSettle(now);
        break;
    case Phase::Command:
        pollCommand(now);
        break;
    }
}

// The application takes the request and resets; a bootloader takes the query. Which of the two
// runs is not known, so both are asked until one answers.
void ToolheadUpdate::pollEnter(core::Tick now)
{
    if (stop_) {
        fail(UpdateError::Stopped);
        return;
    }
    if (!(now < deadline_)) {
        fail(UpdateError::NoBootloader);
        return;
    }
    if (!(now < next_request_) && can_.send(proto::makeBootRequest()) == core::Status::Ok) {
        next_request_ = now + REQUEST_PERIOD;
    }
    if (!(now < next_query_) && can_.send(admin(kat::ADMIN_CLEAR_NODE_ID)) == core::Status::Ok &&
        can_.send(admin(kat::ADMIN_QUERY_UNASSIGNED)) == core::Status::Ok) {
        next_query_ = now + QUERY_PERIOD;
    }
}

void ToolheadUpdate::pollSettle(core::Tick now)
{
    if (stop_) {
        fail(UpdateError::Stopped);
        return;
    }
    if (!(now < deadline_)) {
        phase_ = Phase::Command;
        begin(Op::Connect);
    }
}

// A command half out is finished and nothing else: cut short or started again, the bootloader is
// deaf until its power is cut (update section 4). It is given up only when no frame has been taken
// for long, so that a dead bus does not hold the board.
void ToolheadUpdate::pollCommand(core::Tick now)
{
    const bool half = sent_ != 0 && sent_ != packet_.frames();
    if (stop_ && !half) {
        fail(UpdateError::Stopped);
        return;
    }
    if (!(now < deadline_)) {
        if (half) {
            fail(UpdateError::NoReply);
        } else {
            retry(now);
        }
        return;
    }
    send(now);
}

void ToolheadUpdate::send(core::Tick now)
{
    while (sent_ < packet_.frames() && can_.send(packet_.frame(sent_)) == core::Status::Ok) {
        ++sent_;
        deadline_ = now + (sent_ == packet_.frames() ? REPLY_TIMEOUT : STALL_TIMEOUT);
    }
}

void ToolheadUpdate::retry(core::Tick now)
{
    if (++attempts_ >= ATTEMPTS) {
        // The bootloader jumps after acknowledging COMPLETE: a lost reply cannot be asked for
        // again, and the stub was already read back. The handshake tells whether it started.
        if (op_ == Op::Complete) {
            step_ = UpdateStep::Done;
            return;
        }
        fail(UpdateError::NoReply);
        return;
    }
    reader_.reset();
    sent_ = 0;
    deadline_ = now + REPLY_TIMEOUT;
}

uint32_t ToolheadUpdate::address() const
{
    switch (op_) {
    case Op::Write:
    case Op::Verify:
        return launch_ + STUB_SPAN + index_ * kat::BLOCK_BYTES;
    default:
        return launch_;
    }
}

// The block of the image, the last one filled with what erased flash reads.
void ToolheadUpdate::block(uint32_t index, uint8_t (&out)[kat::BLOCK_BYTES]) const
{
    std::memset(out, 0xFF, sizeof out);
    const uint32_t at = index * kat::BLOCK_BYTES;
    const uint32_t left = image_.size - at;
    std::memcpy(out, &image_.data[at], left < kat::BLOCK_BYTES ? left : kat::BLOCK_BYTES);
}

void ToolheadUpdate::begin(Op op)
{
    op_ = op;
    uint8_t payload[kat::MAX_COMMAND_PAYLOAD] = {};
    size_t length = 0;
    uint8_t command = kat::CMD_CONNECT;
    uint8_t data[kat::BLOCK_BYTES];
    std::memset(data, 0xFF, sizeof data);
    switch (op) {
    case Op::Connect:
        step_ = UpdateStep::Connect;
        break;
    case Op::Erase:
        // A block of 0xFF at the launch address erases its page: from here the bootloader has no
        // application to jump to.
        step_ = UpdateStep::Erase;
        command = kat::CMD_SEND_BLOCK;
        break;
    case Op::Write:
        step_ = UpdateStep::Write;
        command = kat::CMD_SEND_BLOCK;
        block(index_, data);
        break;
    case Op::Eof:
        command = kat::CMD_EOF;
        break;
    case Op::Verify:
        step_ = UpdateStep::Verify;
        command = kat::CMD_REQUEST_BLOCK;
        break;
    case Op::Stub:
        step_ = UpdateStep::Commit;
        command = kat::CMD_SEND_BLOCK;
        std::memcpy(data, image_.data, STUB_BYTES);
        break;
    case Op::StubCheck:
        command = kat::CMD_REQUEST_BLOCK;
        break;
    case Op::Complete:
        command = kat::CMD_COMPLETE;
        break;
    }
    if (command == kat::CMD_SEND_BLOCK) {
        kat::putLe32(payload, address());
        std::memcpy(&payload[4], data, sizeof data);
        length = 4 + sizeof data;
    } else if (command == kat::CMD_REQUEST_BLOCK) {
        kat::putLe32(payload, address());
        length = 4;
    }
    packet_ = kat::makeCommand(command, payload, length);
    reader_.reset();
    sent_ = 0;
    attempts_ = 0;
    deadline_ = clock_.now() + REPLY_TIMEOUT;
}

void ToolheadUpdate::receive(const hal::CanFrame& frame)
{
    if (!active()) {
        return;
    }
    if (phase_ == Phase::Enter) {
        if (frame.id == kat::ID_ADMIN_REPLY && frame.dlc >= 1 + kat::UUID_BYTES &&
            frame.data[0] == kat::ADMIN_NEED_NODE_ID) {
            hal::CanFrame set;
            set.id = kat::ID_ADMIN;
            set.dlc = 8;
            set.data[0] = kat::ADMIN_SET_NODE_ID;
            std::memcpy(&set.data[1], &frame.data[1], kat::UUID_BYTES);
            set.data[7] = kat::NODE_ID;
            if (can_.send(set) == core::Status::Ok) {
                phase_ = Phase::Settle;
                deadline_ = clock_.now() + NODE_ID_SETTLE;
            }
        }
        return;
    }
    // A reply to a command comes after the whole of it.
    if (phase_ != Phase::Command || frame.id != kat::ID_REPLY || sent_ != packet_.frames()) {
        return;
    }
    const kat::Reply reply = reader_.push(frame);
    if (reply == kat::Reply::Incomplete) {
        return;
    }
    if (reply == kat::Reply::Bad) {
        reader_.reset(); // the time limit sends the command again
        return;
    }
    if (reader_.command() == kat::REPLY_ERROR) {
        fail(UpdateError::Refused);
    } else if (reader_.command() == kat::REPLY_ACK) {
        acknowledged();
    } else {
        retry(clock_.now()); // NACK or busy
    }
}

void ToolheadUpdate::acknowledged()
{
    const uint8_t* const payload = reader_.payload();
    const size_t length = reader_.length();
    const uint8_t command = packet_.bytes[2];
    const bool block_reply = command == kat::CMD_SEND_BLOCK || command == kat::CMD_REQUEST_BLOCK;
    // The late answer of an attempt that was given up names another command or another block.
    if (length < 4 || kat::le32(payload) != command ||
        (block_reply && (length < 8 || kat::le32(&payload[4]) != address()))) {
        reader_.reset();
        return;
    }
    const uint32_t blocks = (image_.size + kat::BLOCK_BYTES - 1) / kat::BLOCK_BYTES;
    uint8_t expected[kat::BLOCK_BYTES];
    switch (op_) {
    case Op::Connect:
        if (length < 16 || kat::le32(&payload[8]) != LAUNCH_ADDRESS ||
            kat::le32(&payload[12]) != kat::BLOCK_BYTES || image_.size < STUB_BYTES ||
            image_.size > FLASH_END - LAUNCH_ADDRESS - STUB_SPAN) {
            fail(UpdateError::Layout);
            return;
        }
        launch_ = LAUNCH_ADDRESS;
        begin(Op::Erase);
        break;
    case Op::Erase:
        index_ = 0;
        begin(Op::Write);
        break;
    case Op::Write:
        ++index_;
        begin(index_ < blocks ? Op::Write : Op::Eof);
        break;
    case Op::Eof:
        index_ = 0;
        begin(Op::Verify);
        break;
    case Op::Verify:
        block(index_, expected);
        if (length < 8 + kat::BLOCK_BYTES ||
            std::memcmp(&payload[8], expected, sizeof expected) != 0) {
            fail(UpdateError::Verify);
            return;
        }
        ++index_;
        begin(index_ < blocks ? Op::Verify : Op::Stub);
        break;
    case Op::Stub:
        begin(Op::StubCheck);
        break;
    case Op::StubCheck:
        std::memset(expected, 0xFF, sizeof expected);
        std::memcpy(expected, image_.data, STUB_BYTES);
        if (length < 8 + kat::BLOCK_BYTES ||
            std::memcmp(&payload[8], expected, sizeof expected) != 0) {
            fail(UpdateError::Verify);
            return;
        }
        begin(Op::Complete);
        break;
    case Op::Complete:
        step_ = UpdateStep::Done;
        break;
    }
}

} // namespace vertex::app
