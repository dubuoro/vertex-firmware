#include "vertex/web/Bridge.hpp"

#include <cstring>

namespace vertex::web
{

namespace
{

void copyLine(char* out, size_t capacity, const char* line)
{
    size_t length = 0;
    while (length + 1 < capacity && line[length] != '\0') {
        ++length;
    }
    std::memcpy(out, line, length);
    out[length] = '\0';
}

} // namespace

void Bridge::read(Snapshot& out)
{
    if ((flight_.load(std::memory_order_relaxed) & FRESH) != 0) {
        read_ = flight_.exchange(read_, std::memory_order_acq_rel) & 3U;
    }
    out = snapshots_[read_];
}

bool Bridge::due(core::Tick now, core::JobState job)
{
    job_.store(job != core::JobState::None, std::memory_order_release);
    if (job == told_ && now < due_at_) {
        return false;
    }
    told_ = job;
    due_at_ = now + PERIOD;
    return true;
}

void Bridge::publish(const Snapshot& snapshot)
{
    snapshots_[write_] = snapshot;
    write_ = flight_.exchange(static_cast<uint8_t>(write_ | FRESH), std::memory_order_acq_rel) & 3U;
}

bool Bridge::submit(const char* line)
{
    Line item;
    copyLine(item.text, sizeof item.text, line);
    return lines_.push(item);
}

bool Bridge::start(const char* path)
{
    Path item;
    copyLine(item.text, sizeof item.text, path);
    return starts_.push(item);
}

bool Bridge::readStart(char (&path)[gcode::PATH_CAPACITY])
{
    Path item;
    if (!starts_.pop(item)) {
        return false;
    }
    copyLine(path, sizeof path, item.text);
    return true;
}

bool Bridge::readLine(char* out, size_t capacity)
{
    Line item;
    if (!lines_.pop(item)) {
        return false;
    }
    copyLine(out, capacity, item.text);
    return true;
}

void Bridge::writeLine(const char* text)
{
    Line item;
    copyLine(item.text, sizeof item.text, text);
    (void)answers_.push(item); // a full ring counts it: lost()
    due_at_ = {};
}

bool Bridge::answer(char* out, size_t capacity)
{
    Line item;
    if (!answers_.pop(item)) {
        return false;
    }
    copyLine(out, capacity, item.text);
    return true;
}

} // namespace vertex::web
