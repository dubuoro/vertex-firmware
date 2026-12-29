#pragma once

#include <cstddef>

namespace vertex::web
{

// The `mainsail` namespace of Moonraker's database: one JSON object kept as its text and edited in
// place by dotted key (storage §10). It knows no card and no socket.
class Settings
{
  public:
    static constexpr size_t CAPACITY = 32768; // of the document on the board
    static constexpr size_t ENVELOPE = 1024; // of an answer: a key of 127 written in escapes, an id
    static constexpr size_t KEY = 128;

    // `document` holds the object. `answer` is for a whole one sent to a client, which does not fit
    // the answers of the session.
    Settings(char* document, size_t capacity, char* answer, size_t answer_capacity);

    // Takes the text of a stored file; what is not one whole object is taken as an empty one.
    void load(const char* text, size_t length);
    // The value at `key`, as written, or the whole object for ""; null when it is not there.
    const char* find(const char* key, size_t& length) const;
    // Makes the objects on the way. False, with nothing changed, for a bad key or no room.
    [[nodiscard]] bool set(const char* key, const char* value, size_t length);
    // False when there is nothing at `key`.
    [[nodiscard]] bool remove(const char* key);

    const char* data() const { return document_; }
    size_t size() const { return size_; }
    char* answer() const { return answer_; }
    size_t answerCapacity() const { return answer_capacity_; }

  private:
    char* document_;
    size_t capacity_;
    char* answer_;
    size_t answer_capacity_;
    size_t size_ = 0;
};

} // namespace vertex::web
