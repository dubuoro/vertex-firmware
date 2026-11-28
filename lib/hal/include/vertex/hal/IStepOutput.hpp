#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/core/Status.hpp"

namespace vertex::hal
{

// The ring of ADR 0002: 64 buffers of 1 KB, one byte per 0.5 us tick, in internal RAM.
constexpr size_t STEP_BUFFER_BYTES = 1024;
constexpr size_t STEP_BUFFER_COUNT = 64;
// How many fills in a row, the one with the last pulse first, before that pulse has left the pins:
// the ring, the buffer then being sent and the FIFO behind it, which holds less than a buffer
// (phase 0 report, experiment 4).
constexpr size_t STEP_DRAIN_FILLS = STEP_BUFFER_COUNT + 2;

// What fills a buffer. Called in the end-of-buffer interrupt, so it follows the rules of
// interrupt-reachable code (conventions §6). `buffer` holds exactly STEP_BUFFER_BYTES.
class IStepFiller
{
  public:
    virtual void fill(uint8_t* buffer) = 0;

  protected:
    ~IStepFiller() = default;
};

// Contract: start() fills every buffer once before the first byte leaves, then calls fill() once
// for each buffer the output finishes, in order; the pins run behind (STEP_DRAIN_FILLS). abort()
// stops the output with STEP low, loses what the pins have not sent, makes no further fill() call,
// is idempotent and callable from an interrupt (the e-stop). Called from a task it returns with no
// fill() running; from an interrupt one in progress may still end. After abort() start() may be
// called again. start() while running returns Status::Rejected.
class IStepOutput
{
  public:
    [[nodiscard]] virtual core::Status start(IStepFiller& filler) = 0;
    virtual void abort() = 0;
    virtual bool running() const = 0;

  protected:
    ~IStepOutput() = default;
};

} // namespace vertex::hal
