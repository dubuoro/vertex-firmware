#pragma once

#include <cstdint>
#include <type_traits>

namespace vertex::core
{

// Time as integer ticks of 0.5 us (time §1, §2). An absolute time and a duration are distinct
// types, so adding two absolute times does not compile.

// A duration: 32 bits, at most about 35.8 minutes at 2 MHz.
class Ticks
{
  public:
    constexpr Ticks() = default;
    constexpr explicit Ticks(uint32_t count) : count_(count) {}

    constexpr uint32_t count() const { return count_; }

    friend constexpr Ticks operator+(Ticks a, Ticks b) { return Ticks(a.count_ + b.count_); }
    friend constexpr bool operator==(Ticks a, Ticks b) { return a.count_ == b.count_; }
    friend constexpr bool operator<(Ticks a, Ticks b) { return a.count_ < b.count_; }

  private:
    uint32_t count_ = 0;
};

// An absolute time: 64 bits, no wrap in practice (292,271 years).
class Tick
{
  public:
    constexpr Tick() = default;
    constexpr explicit Tick(uint64_t count) : count_(count) {}

    constexpr uint64_t count() const { return count_; }

    friend constexpr Tick operator+(Tick t, Ticks d) { return Tick(t.count_ + d.count()); }
    // The later time first: a difference beyond the duration cap does not fit in Ticks.
    friend constexpr Ticks operator-(Tick later, Tick earlier)
    {
        return Ticks(static_cast<uint32_t>(later.count_ - earlier.count_));
    }
    friend constexpr bool operator==(Tick a, Tick b) { return a.count_ == b.count_; }
    friend constexpr bool operator<(Tick a, Tick b) { return a.count_ < b.count_; }

  private:
    uint64_t count_ = 0;
};

static_assert(sizeof(Ticks) == sizeof(uint32_t) && sizeof(Tick) == sizeof(uint64_t),
              "the strong types cost nothing");
static_assert(std::is_trivially_copyable_v<Ticks> && std::is_trivially_copyable_v<Tick>);
static_assert(std::is_standard_layout_v<Ticks> && std::is_standard_layout_v<Tick>);

} // namespace vertex::core
