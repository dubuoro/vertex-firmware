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
        if (entry.folder != folders || entry.name[0] == '.') {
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

} // namespace

void writeFileChange(Writer& out, const char* action, const char* path, uint32_t size)
{
    out.raw("\"item\":{\"path\":");
    out.text(path);
    out.raw(",\"root\":\"gcodes\",\"modified\":0,\"size\":");
    out.integer(size);
    out.raw(",\"permissions\":\"rw\"},\"action\":");
    out.text(action);
}

void writeFileNotice(char* out, size_t capacity, const char* action, const char* path,
                     uint32_t size)
{
    Writer notice(out, capacity);
    notice.raw("{\"jsonrpc\":\"2.0\",\"method\":\"notify_filelist_changed\",\"params\":[{");
    writeFileChange(notice, action, path, size);
    notice.raw("}]}");
}

void runFileCall(hal::ICardStore& card, const FileCall& call, bool job_active, char* reply,
                 size_t reply_size, char* notice, size_t notice_size)
{
    notice[0] = '\0';
    const char* path = onCard(call.path);
    if (path == nullptr) {
        writeError(reply, reply_size, call.id, 400, "bad path");
        return;
    }
    if (call.kind == FileCall::Kind::List) {
        list(card, call, path, reply, reply_size);
        return;
    }
    if (job_active) {
        writeError(reply, reply_size, call.id, 403, "a job is running");
        return;
    }
    // A name that starts with a point is not listed.
    const char* slash = std::strrchr(path, '/');
    const char* name = slash == nullptr ? path : slash + 1;
    if (path[0] == '\0' || name[0] == '.' || card.makeDir(path) != core::Status::Ok) {
        writeError(reply, reply_size, call.id, 400, "folder not made");
        return;
    }
    Writer out(reply, reply_size);
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(call.id);
    out.raw(",\"result\":{");
    writeFileChange(out, "create_dir", path, 0);
    out.raw("}}");
    writeFileNotice(notice, notice_size, "create_dir", path, 0);
}

} // namespace vertex::web
