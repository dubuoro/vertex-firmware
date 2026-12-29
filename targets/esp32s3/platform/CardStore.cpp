#include "CardStore.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_heap_caps.h"
#include "esp_vfs_fat.h"

namespace vertex::platform
{
namespace
{

constexpr char MOUNT[] = "/sd";
constexpr char TEMPORARY[] = "/sd/.upload.part";

// `path` from the root of the card, as ESP-IDF names it; false when it does not fit.
bool onMount(char* out, size_t capacity, const char* path)
{
    const int length =
        std::snprintf(out, capacity, "%s%s%s", MOUNT, path[0] == '\0' ? "" : "/", path);
    return length > 0 && static_cast<size_t>(length) < capacity;
}

} // namespace

core::Status CardStore::init()
{
    block_ = static_cast<uint8_t*>(heap_caps_malloc(BLOCK, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    return block_ != nullptr ? core::Status::Ok : core::Status::IoError;
}

core::Status CardStore::openDir(const char* path)
{
    (void)closeDir();
    if (!onMount(listed_, sizeof listed_, path)) {
        return core::Status::IoError;
    }
    dir_ = ::opendir(listed_);
    return dir_ != nullptr ? core::Status::Ok : core::Status::IoError;
}

bool CardStore::nextEntry(hal::CardEntry& out)
{
    while (dir_ != nullptr) {
        // A failed read and the end of the folder are both null: only the first sets errno.
        errno = 0;
        const dirent* entry = ::readdir(dir_);
        if (entry == nullptr) {
            failed_ = errno != 0;
            break;
        }
        const size_t length = std::strlen(entry->d_name);
        if (length >= sizeof out.name) {
            continue;
        }
        std::memcpy(out.name, entry->d_name, length + 1U);
        char path[PATH];
        struct stat info{};
        const int made = std::snprintf(path, sizeof path, "%s/%s", listed_, out.name);
        if (made <= 0 || static_cast<size_t>(made) >= sizeof path || ::stat(path, &info) != 0) {
            continue;
        }
        out.folder = entry->d_type == DT_DIR;
        out.size = out.folder ? 0U : static_cast<uint32_t>(info.st_size);
        out.modified = info.st_mtime > 0 ? static_cast<uint32_t>(info.st_mtime) : 0U;
        return true;
    }
    return false;
}

core::Status CardStore::closeDir()
{
    if (dir_ != nullptr) {
        (void)::closedir(dir_);
        dir_ = nullptr;
    }
    const bool failed = failed_;
    failed_ = false;
    return failed ? core::Status::IoError : core::Status::Ok;
}

core::Status CardStore::makeDir(const char* path)
{
    char full[PATH];
    return onMount(full, sizeof full, path) && ::mkdir(full, 0777) == 0 ? core::Status::Ok
                                                                        : core::Status::IoError;
}

core::Status CardStore::find(const char* path, hal::CardEntry& out)
{
    out = {};
    char full[PATH];
    struct stat info{};
    if (!onMount(full, sizeof full, path) || ::stat(full, &info) != 0) {
        return core::Status::IoError;
    }
    out.folder = S_ISDIR(info.st_mode);
    out.size = out.folder ? 0U : static_cast<uint32_t>(info.st_size);
    out.modified = info.st_mtime > 0 ? static_cast<uint32_t>(info.st_mtime) : 0U;
    return core::Status::Ok;
}

core::Status CardStore::remove(const char* path)
{
    // The unlink of FatFS takes an empty folder too.
    char full[PATH];
    return onMount(full, sizeof full, path) && ::unlink(full) == 0 ? core::Status::Ok
                                                                   : core::Status::IoError;
}

core::Status CardStore::rename(const char* from, const char* to)
{
    char old[PATH];
    char full[PATH];
    return onMount(old, sizeof old, from) && onMount(full, sizeof full, to) &&
                   ::rename(old, full) == 0
               ? core::Status::Ok
               : core::Status::IoError;
}

core::Status CardStore::create()
{
    discard();
    if (block_ == nullptr) {
        return core::Status::IoError;
    }
    file_ = ::open(TEMPORARY, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    return file_ >= 0 ? core::Status::Ok : core::Status::IoError;
}

bool CardStore::flush()
{
    const bool written = held_ == 0 || ::write(file_, block_, held_) == static_cast<ssize_t>(held_);
    held_ = 0;
    return written;
}

core::Status CardStore::write(const uint8_t* data, size_t length)
{
    if (file_ < 0) {
        return core::Status::IoError;
    }
    while (length != 0) {
        const size_t room = BLOCK - held_;
        const size_t taken = length < room ? length : room;
        std::memcpy(block_ + held_, data, taken);
        held_ += taken;
        data += taken;
        length -= taken;
        if (held_ == BLOCK && !flush()) {
            return core::Status::IoError;
        }
    }
    return core::Status::Ok;
}

core::Status CardStore::commit(const char* path)
{
    char full[PATH];
    if (file_ < 0 || !onMount(full, sizeof full, path)) {
        discard();
        return core::Status::IoError;
    }
    const bool written = flush();
    const bool closed = ::close(file_) == 0;
    file_ = -1;
    // FAT renames over no file, and its unlink would take an empty folder too.
    struct stat info{};
    const bool folder = ::stat(full, &info) == 0 && S_ISDIR(info.st_mode);
    if (written && closed && !folder) {
        (void)::unlink(full);
        if (::rename(TEMPORARY, full) == 0) {
            return core::Status::Ok;
        }
    }
    discard();
    return core::Status::IoError;
}

core::Status CardStore::save(const char* path, const char* temporary, const uint8_t* data,
                             size_t length)
{
    char full[PATH];
    char part[PATH];
    if (block_ == nullptr || !onMount(full, sizeof full, path) ||
        !onMount(part, sizeof part, temporary)) {
        return core::Status::IoError;
    }
    // block_ holds what an upload under way has not yet written, as in readAt().
    if (file_ >= 0 && !flush()) {
        discard();
    }
    const int file = ::open(part, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (file < 0) {
        return core::Status::IoError;
    }
    bool written = true;
    while (written && length != 0) {
        const size_t piece = length < BLOCK ? length : BLOCK;
        std::memcpy(block_, data, piece);
        written = ::write(file, block_, piece) == static_cast<ssize_t>(piece);
        data += piece;
        length -= piece;
    }
    if (::close(file) != 0 || !written) {
        (void)::unlink(part);
        return core::Status::IoError;
    }
    (void)::unlink(full); // FAT renames over no file
    return ::rename(part, full) == 0 ? core::Status::Ok : core::Status::IoError;
}

void CardStore::discard()
{
    if (file_ >= 0) {
        (void)::close(file_);
        file_ = -1;
    }
    held_ = 0;
    (void)::unlink(TEMPORARY);
}

core::Status CardStore::readAt(const char* path, uint32_t offset, uint8_t* out, size_t capacity,
                               size_t& got)
{
    got = 0;
    char full[PATH];
    if (block_ == nullptr || !onMount(full, sizeof full, path)) {
        return core::Status::IoError;
    }
    // An upload that lost a part must fail: without its file, its next write and commit() do.
    if (file_ >= 0 && !flush()) {
        discard();
    }
    const int file = ::open(full, O_RDONLY);
    if (file < 0) {
        return core::Status::IoError;
    }
    const bool there = ::lseek(file, static_cast<off_t>(offset), SEEK_SET) >= 0;
    const ssize_t read = there ? ::read(file, block_, capacity < BLOCK ? capacity : BLOCK) : -1;
    (void)::close(file);
    if (read < 0) {
        return core::Status::IoError;
    }
    got = static_cast<size_t>(read);
    std::memcpy(out, block_, got);
    return core::Status::Ok;
}

core::Status CardStore::openFile(const char* path, uint32_t& size)
{
    closeFile();
    char full[PATH];
    struct stat info{};
    if (block_ == nullptr || !onMount(full, sizeof full, path)) {
        return core::Status::IoError;
    }
    read_ = ::open(full, O_RDONLY);
    if (read_ < 0 || ::fstat(read_, &info) != 0) {
        closeFile();
        return core::Status::IoError;
    }
    size = static_cast<uint32_t>(info.st_size);
    return core::Status::Ok;
}

core::Status CardStore::readFile(uint8_t* out, size_t capacity, size_t& got)
{
    got = 0;
    const ssize_t read =
        read_ < 0 ? -1 : ::read(read_, block_, capacity < BLOCK ? capacity : BLOCK);
    if (read < 0) {
        return core::Status::IoError;
    }
    got = static_cast<size_t>(read);
    std::memcpy(out, block_, got);
    return core::Status::Ok;
}

void CardStore::closeFile()
{
    if (read_ >= 0) {
        (void)::close(read_);
        read_ = -1;
    }
}

core::Status CardStore::space(uint64_t& total, uint64_t& free)
{
    return esp_vfs_fat_info(MOUNT, &total, &free) == ESP_OK ? core::Status::Ok
                                                            : core::Status::IoError;
}

} // namespace vertex::platform
