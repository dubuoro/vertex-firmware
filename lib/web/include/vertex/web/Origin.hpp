#pragma once

#include <cstdint>
#include <cstring>

#include "vertex/web/Json.hpp"

namespace vertex::web
{

// Whether a WebSocket with this Origin is accepted: none, which no browser sends, or the address of
// the board itself, so that a page of another site cannot move the machine. `address` is in memory
// order, the order of the dotted form; 0 before there is one.
inline bool originAllowed(const char* origin, uint32_t address)
{
    if (origin[0] == '\0') {
        return true;
    }
    if (address == 0) {
        return false;
    }
    uint8_t part[4];
    std::memcpy(part, &address, sizeof part);
    char own[sizeof "http://255.255.255.255:80"];
    Writer out(own, sizeof own);
    out.raw("http://");
    for (uint8_t i = 0; i < 4; ++i) {
        if (i != 0) {
            out.raw(".");
        }
        out.integer(part[i]);
    }
    if (std::strcmp(origin, own) == 0) {
        return true;
    }
    out.raw(":80");
    return std::strcmp(origin, own) == 0;
}

} // namespace vertex::web
