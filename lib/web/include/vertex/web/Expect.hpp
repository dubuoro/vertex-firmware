#pragma once

#include <cstddef>
#include <cstdint>

namespace vertex::web
{

// Finds, in the bytes of the requests as they are read, a client that holds the body back until it
// is told to go on (`Expect: 100-continue`). One request is read at a time. Bytes that are not
// headers do no harm: a client takes a 100 it did not ask for (RFC 9110 §15.2).
class Expect
{
  public:
    // A new connection, whose id may be that of one that was closed.
    void begin(int id)
    {
        id_ = id;
        matched_ = 0;
        expects_ = false;
    }

    // True when the client is to be told now: its headers end with these bytes. With some of the
    // body behind them it is not waiting.
    bool feed(int id, const char* data, size_t length)
    {
        if (id != id_) {
            begin(id); // the request before this one was cut short
        }
        bool ended = false;
        for (size_t i = 0; i < length; ++i) {
            ended = take(data[i]) && i + 1 == length;
        }
        return ended;
    }

  private:
    static constexpr char HEADER[] = "expect:100-continue";
    static constexpr uint8_t NAME = 7; // up to the colon
    static constexpr uint8_t WHOLE = sizeof HEADER - 1;
    static constexpr uint8_t OTHER = UINT8_MAX; // a line that is not the header

    // True at the end of the headers of a client that waits.
    bool take(char c)
    {
        if (c == '\n') {
            const bool told = matched_ == 0 && expects_;
            expects_ = matched_ == WHOLE || (matched_ != 0 && expects_);
            matched_ = 0;
            return told;
        }
        if (matched_ == OTHER || c == '\r' ||
            ((c == ' ' || c == '\t') && (matched_ == NAME || matched_ == WHOLE))) {
            return false;
        }
        const char lower = c >= 'A' && c <= 'Z' ? static_cast<char>(c + ('a' - 'A')) : c;
        matched_ = matched_ < WHOLE && lower == HEADER[matched_]
                       ? static_cast<uint8_t>(matched_ + 1)
                       : OTHER;
        return false;
    }

    int id_ = -1;
    uint8_t matched_ = 0; // characters of HEADER this line has so far
    bool expects_ = false;
};

} // namespace vertex::web
