#include "vertex/web/CardFiles.hpp"

#include <cstring>

#include "vertex/gcode/Parser.hpp"
#include "vertex/web/Json.hpp"

namespace vertex::web
{

namespace
{

void writeError(char* reply, size_t size, const char* id, int code, const char* message)
{
    Writer out(reply, size);
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(id);
    out.raw(",\"error\":{\"code\":");
    out.integer(static_cast<unsigned>(code));
    out.raw(",\"message\":");
    out.text(message);
    out.raw("}}");
}

// The path on the card of "gcodes" or "gcodes/x"; null when it names nothing under that root.
const char* onCard(const char* path)
{
    if (std::strncmp(path, "gcodes", 6) != 0 || (path[6] != '\0' && path[6] != '/')) {
        return nullptr;
    }
    const char* rest = path[6] == '\0' ? path + 6 : path + 7;
    return rest[0] == '\0' || gcode::validPath(rest) ? rest : nullptr;
}

// The folders, or the files, of `path` as the members of a list.
bool writeEntries(Writer& out, hal::ICardStore& card, const char* path, bool folders)
{
    if (card.openDir(path) != core::Status::Ok) {
        return false;
    }
    hal::CardEntry entry{};
    bool first = true;
    while (card.nextEntry(entry)) {
        // A name longer than a path of the web could not be asked for.
        if (entry.folder != folders || entry.name[0] == '.' ||
            std::strlen(entry.name) >= gcode::PATH_CAPACITY) {
            continue;
        }
        out.raw(first ? "{" : ",{");
        first = false;
        out.raw(folders ? "\"dirname\":" : "\"filename\":");
        out.text(entry.name);
        out.raw(",\"modified\":");
        out.integer(entry.modified);
        out.raw(",\"size\":");
        out.integer(entry.size);
        out.raw(",\"permissions\":\"rw\"}");
    }
    card.closeDir();
    return true;
}

void list(hal::ICardStore& card, const FileCall& call, const char* path, char* reply, size_t size)
{
    uint64_t total = 0;
    uint64_t free = 0;
    Writer out(reply, size);
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(call.id);
    out.raw(",\"result\":{\"dirs\":[");
    bool read = writeEntries(out, card, path, true);
    out.raw("],\"files\":[");
    read =
        read && writeEntries(out, card, path, false) && card.space(total, free) == core::Status::Ok;
    out.raw("],\"disk_usage\":{\"total\":");
    out.wide(total);
    out.raw(",\"used\":");
    out.wide(total - free);
    out.raw(",\"free\":");
    out.wide(free);
    out.raw("},\"root_info\":{\"name\":\"gcodes\",\"permissions\":\"rw\"}}}");
    if (!read) {
        writeError(reply, size, call.id, 400, "folder not read");
    } else if (!out.ok()) {
        writeError(reply, size, call.id, 400, "folder too large");
    }
}

// The last part of a path. One that starts with a point is not listed.
const char* nameOf(const char* path)
{
    const char* slash = std::strrchr(path, '/');
    return slash == nullptr ? path : slash + 1;
}

bool listed(const char* path)
{
    const char first = nameOf(path)[0];
    return first != '\0' && first != '.';
}

// Whether FAT reads each part of the path as it is written: it drops an empty part, and the points
// and spaces that end one.
bool plain(const char* path)
{
    char before = '/';
    for (const char* p = path;; ++p) {
        if ((*p == '/' || *p == '\0') && (before == '/' || before == '.' || before == ' ')) {
            return false;
        }
        if (*p == '\0') {
            return true;
        }
        before = *p;
    }
}

char lower(char c)
{
    return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : c;
}

// -1 when it is none.
int hexDigit(char c)
{
    const char l = lower(c);
    return c >= '0' && c <= '9' ? c - '0' : (l >= 'a' && l <= 'f' ? l - 'a' + 10 : -1);
}

// Whether `path` is inside `folder`, for a card that takes no notice of the case.
// Any two bytes outside ASCII are taken for the same letter: that refuses a rare move between names
// that differ by an accent alone, where the other mistake loses the folder.
// shortcut: a folder named by its short alias (NAME~1) is not recognised; to be done by the cluster
// of the folder if a client ever sends one.
bool inside(const char* folder, const char* path)
{
    const auto same = [](char a, char b) {
        return lower(a) == lower(b) || ((a & 0x80) != 0 && (b & 0x80) != 0);
    };
    while (*folder != '\0' && same(*folder, *path)) {
        ++folder;
        ++path;
    }
    return *folder == '\0' && *path == '/';
}

// Deletes `path` and all it holds, null when it did and why not otherwise. `changed` tells whether
// anything is gone.
const char* deleteTree(hal::ICardStore& card, const char* path, const std::atomic<bool>& job_active,
                       bool& changed)
{
    // A card written by a PC holds paths longer than those of the web.
    char at[gcode::PATH_CAPACITY + sizeof(hal::CardEntry::name)];
    const size_t top = std::strlen(path);
    size_t length = top;
    std::memcpy(at, path, top + 1);
    const auto toParent = [&at, &length] {
        while (at[--length] != '/') {
        }
        at[length] = '\0';
    };
    for (;;) {
        if (card.openDir(at) != core::Status::Ok) {
            return "folder not deleted";
        }
        hal::CardEntry entry{};
        bool deeper = false;
        while (!deeper && card.nextEntry(entry)) {
            const size_t size = std::strlen(entry.name);
            if (job_active.load(std::memory_order_acquire) || length + size + 2 > sizeof at) {
                card.closeDir();
                return "folder not deleted";
            }
            at[length] = '/';
            std::memcpy(at + length + 1, entry.name, size + 1);
            length += size + 1;
            deeper = entry.folder;
            if (!deeper) {
                if (card.remove(at) != core::Status::Ok) {
                    card.closeDir();
                    return "folder not deleted";
                }
                changed = true;
                toParent();
            }
        }
        card.closeDir();
        if (deeper) {
            continue;
        }
        if (card.remove(at) != core::Status::Ok) {
            return "folder not deleted";
        }
        changed = true;
        if (length == top) {
            return nullptr;
        }
        toParent();
    }
}

} // namespace

bool downloadPath(const char* uri, char (&out)[gcode::PATH_CAPACITY])
{
    constexpr char ROOT[] = "/server/files/gcodes/";
    constexpr size_t ROOT_LENGTH = sizeof ROOT - 1U;
    if (std::strncmp(uri, ROOT, ROOT_LENGTH) != 0) {
        return false;
    }
    size_t length = 0;
    for (const char* p = uri + ROOT_LENGTH; *p != '\0' && *p != '?'; ++p) {
        int c = static_cast<unsigned char>(*p);
        if (c == '%') {
            const int high = hexDigit(p[1]);
            const int low = high < 0 ? -1 : hexDigit(p[2]);
            if (low < 0) {
                return false;
            }
            c = high * 16 + low;
            p += 2;
        }
        if (c == 0 || length + 1U >= sizeof out) {
            return false;
        }
        out[length++] = static_cast<char>(c);
    }
    out[length] = '\0';
    return gcode::validPath(out) && listed(out);
}

void writeFileChange(Writer& out, const char* action, const char* path, uint32_t size,
                     const char* source)
{
    out.raw("\"item\":{\"path\":");
    out.text(path);
    out.raw(",\"root\":\"gcodes\",\"modified\":0,\"size\":");
    out.integer(size);
    out.raw(",\"permissions\":\"rw\"}");
    if (source != nullptr) {
        out.raw(",\"source_item\":{\"path\":");
        out.text(source);
        out.raw(",\"root\":\"gcodes\"}");
    }
    out.raw(",\"action\":");
    out.text(action);
}

void writeFileNotice(char* out, size_t capacity, const char* action, const char* path,
                     uint32_t size, const char* source)
{
    Writer notice(out, capacity);
    notice.raw("{\"jsonrpc\":\"2.0\",\"method\":\"notify_filelist_changed\",\"params\":[{");
    writeFileChange(notice, action, path, size, source);
    notice.raw("}]}");
}

void runFileCall(hal::ICardStore& card, const FileCall& call, const std::atomic<bool>& job_active,
                 char* reply, size_t reply_size, char* notice, size_t notice_size)
{
    notice[0] = '\0';
    const auto refuse = [&](int code, const char* message) {
        writeError(reply, reply_size, call.id, code, message);
    };
    const char* path = onCard(call.path);
    if (path == nullptr) {
        refuse(400, "bad path");
        return;
    }
    if (call.kind == FileCall::Kind::List) {
        list(card, call, path, reply, reply_size);
        return;
    }
    if (job_active.load(std::memory_order_acquire)) {
        refuse(403, "a job is running");
        return;
    }
    hal::CardEntry entry{};
    const bool making = call.kind == FileCall::Kind::MakeDir;
    if (!listed(path) || (!making && card.find(path, entry) != core::Status::Ok)) {
        refuse(400, making ? "folder not made" : "not found");
        return;
    }
    const char* action = "create_dir";
    const char* source = nullptr;
    switch (call.kind) {
    case FileCall::Kind::List:
        break;
    case FileCall::Kind::MakeDir:
        if (card.makeDir(path) != core::Status::Ok) {
            refuse(400, "folder not made");
            return;
        }
        break;
    case FileCall::Kind::DeleteFile:
        if (entry.folder || card.remove(path) != core::Status::Ok) {
            refuse(400, "file not deleted");
            return;
        }
        action = "delete_file";
        entry.size = 0;
        break;
    case FileCall::Kind::DeleteDir: {
        bool changed = false;
        const char* error =
            entry.folder ? deleteTree(card, path, job_active, changed) : "not a folder";
        if (error != nullptr) {
            const bool job = job_active.load(std::memory_order_acquire);
            refuse(job ? 403 : 400, job ? "a job is running" : error);
            // Told as a folder that appears, the clients read it again.
            if (changed) {
                writeFileNotice(notice, notice_size, "create_dir", path, 0);
            }
            return;
        }
        action = "delete_dir";
        break;
    }
    case FileCall::Kind::Move: {
        const char* dest = onCard(call.dest);
        if (dest == nullptr || !listed(dest) || !plain(path) || !plain(dest)) {
            refuse(400, "bad path");
            return;
        }
        if (entry.folder && inside(path, dest)) {
            refuse(400, "a folder does not go into itself");
            return;
        }
        if (card.rename(path, dest) != core::Status::Ok) {
            refuse(400, "not moved: the name may be taken");
            return;
        }
        action = entry.folder ? "move_dir" : "move_file";
        source = path;
        path = dest;
        break;
    }
    }
    Writer out(reply, reply_size);
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(call.id);
    out.raw(",\"result\":{");
    writeFileChange(out, action, path, entry.size, source);
    out.raw("}}");
    writeFileNotice(notice, notice_size, action, path, entry.size, source);
}

} // namespace vertex::web
