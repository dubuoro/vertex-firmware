#pragma once

#include <cstddef>
#include <cstdint>

#include "vertex/web/Session.hpp"

namespace vertex::web
{

// Which connection, named by a number the sockets give, holds each place of the session.
class Clients
{
  public:
    struct Opened
    {
        uint8_t place;
        int evicted; // the connection that gave its place up, to be closed; -1 for none
    };

    // A free place, or else that of the client connected the longest, which a lost network may
    // have left behind. `id` holds no place when this is called.
    Opened open(int id)
    {
        uint8_t place = 0;
        for (uint8_t i = 0; i < Session::CLIENTS; ++i) {
            if (id_[i] < 0) {
                place = i;
                break;
            }
            if (since_[i] < since_[place]) {
                place = i;
            }
        }
        const Opened opened{place, id_[place]};
        id_[place] = id;
        since_[place] = ++order_;
        failed_[place] = false;
        return opened;
    }

    // The place it held, now free, or -1.
    int close(int id)
    {
        const int place = find(id);
        if (place >= 0) {
            id_[place] = -1;
        }
        return place;
    }

    int find(int id) const
    {
        for (uint8_t i = 0; i < Session::CLIENTS; ++i) {
            if (id_[i] == id) {
                return i;
            }
        }
        return -1;
    }

    // Where to send to a place; -1 for one that is free or has failed.
    int target(uint8_t place) const { return failed_[place] ? -1 : id_[place]; }
    // Nothing more is sent to it: each try could wait. It keeps its place until it is closed.
    void fail(uint8_t place) { failed_[place] = true; }

  private:
    static_assert(Session::CLIENTS == 2, "id_ starts with one -1 for each place");
    int id_[Session::CLIENTS] = {-1, -1};
    uint32_t since_[Session::CLIENTS] = {};
    uint32_t order_ = 0;
    bool failed_[Session::CLIENTS] = {};
};

// Hands `length` bytes to a socket that does not block. `send` returns how many it took, 0 when it
// is full and less than 0 on an error; `wait` lets time pass and is false once there is no more.
// False leaves a message cut short, so the connection has to be closed.
template <typename Send, typename Wait>
bool sendWhole(const char* data, size_t length, Send send, Wait wait)
{
    while (length != 0) {
        const int took = send(data, length);
        if (took < 0 || (took == 0 && !wait())) {
            return false;
        }
        data += took;
        length -= static_cast<size_t>(took);
    }
    return true;
}

} // namespace vertex::web
