#include "vertex/web/CardFiles.hpp"

#include <cstring>

#include "vertex/gcode/Parser.hpp"
#include "vertex/web/Catalog.hpp"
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

constexpr char PICTURES[] = "/.thumbs/";

// Names that start with a point: neither listed, downloaded nor uploaded.
constexpr char SETTINGS[] = ".mainsail.json";
constexpr char SETTINGS_PART[] = ".mainsail.tmp";

void writePicture(Writer& out, const CatalogEntry& entry, const Picture& picture, bool large,
                  bool as_icon)
{
    out.raw("{\"width\":");
    out.integer(as_icon ? 48U : picture.width);
    out.raw(",\"height\":");
    out.integer(as_icon ? 48U : picture.height);
    out.raw(",\"size\":");
    out.integer(picture.bytes);
    out.raw(",\"relative_path\":\".thumbs/");
    out.integer(entry.id);
    out.raw(large ? "l" : "s");
    out.raw(picture.jpg ? ".jpg\"}" : ".png\"}");
}

void writePictures(Writer& out, const CatalogEntry& entry)
{
    const Metadata& data = entry.data;
    const bool large = data.large.length != 0;
    const bool small = data.small.length != 0;
    if (!large && !small) {
        return;
    }
    out.raw(",\"thumbnails\":[");
    // Mainsail takes its icon from a picture of 30 to 64 pixels alone, which many files do not
    // have: the large one is offered as one too, and the browser reduces it.
    writePicture(out, entry, small ? data.small : data.large, !small, !small);
    if (large) {
        out.raw(",");
        writePicture(out, entry, data.large, true, false);
    }
    out.raw("]");
}

void writeName(Writer& out, const char* name)
{
    out.raw(",\"");
    out.raw(name);
    out.raw("\":");
}

// What the slicer says, as members that follow others.
void writeMetadata(Writer& out, const CatalogEntry& entry, bool settings)
{
    const Metadata& data = entry.data;
    if (data.estimate_s != 0) {
        writeName(out, "estimated_time");
        out.integer(data.estimate_s);
    }
    writePictures(out, entry);
    if (!settings) {
        return;
    }
    for (size_t i = 0; i < NUMBER_COUNT; ++i) {
        if (data.numbers[i] != 0.0F) {
            writeName(out, NUMBERS[i].name);
            out.number(data.numbers[i]);
        }
    }
    const auto text = [&out](const char* name, const char* value) {
        if (value[0] != '\0') {
            writeName(out, name);
            out.text(value);
        }
    };
    for (size_t i = 0; i < TEXT_COUNT; ++i) {
        text(TEXTS[i].name, data.texts[i]);
    }
    text("slicer", data.slicer);
    text("slicer_version", data.version);
    if (data.colour[0] != '\0') {
        writeName(out, "filament_colors");
        out.raw("[");
        out.text(data.colour);
        out.raw("]");
    }
}

// The path of `name` in `folder`; false when it does not fit.
bool join(char (&out)[gcode::PATH_CAPACITY], const char* folder, const char* name)
{
    size_t length = std::strlen(folder);
    const size_t size = std::strlen(name) + 1;
    if (length + 1 + size > sizeof out + (length == 0 ? 1U : 0U)) {
        return false;
    }
    std::memcpy(out, folder, length);
    if (length != 0) {
        out[length++] = '/';
    }
    std::memcpy(out + length, name, size);
    return true;
}

// The folders, or the files, of `path` as the members of a list. With a catalog, the files say what
// it knows, and those it does not are entered.
bool writeEntries(Writer& out, hal::ICardStore& card, Catalog* catalog, const char* path,
                  bool folders, bool settings)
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
        out.raw(",\"permissions\":\"rw\"");
        char full[gcode::PATH_CAPACITY];
        if (catalog != nullptr && !folders && join(full, path, entry.name)) {
            const CatalogEntry* known = catalog->enter(full, entry.size, entry.modified);
            if (known != nullptr) {
                writeMetadata(out, *known, settings);
            }
        }
        out.raw("}");
    }
    return card.closeDir() == core::Status::Ok;
}

void list(hal::ICardStore& card, Catalog* catalog, const FileCall& call, const char* path,
          char* reply, size_t size, bool settings = true)
{
    uint64_t total = 0;
    uint64_t free = 0;
    Writer out(reply, size);
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(call.id);
    out.raw(",\"result\":{\"dirs\":[");
    bool read = writeEntries(out, card, nullptr, path, true, false);
    out.raw("],\"files\":[");
    read = read && writeEntries(out, card, catalog, path, false, settings) &&
           card.space(total, free) == core::Status::Ok;
    out.raw("],\"disk_usage\":{\"total\":");
    out.wide(total);
    out.raw(",\"used\":");
    out.wide(total - free);
    out.raw(",\"free\":");
    out.wide(free);
    out.raw("},\"root_info\":{\"name\":\"gcodes\",\"permissions\":\"rw\"}}}");
    if (!read) {
        writeError(reply, size, call.id, 400, "folder not read");
    } else if (!out.ok() && catalog != nullptr && settings) {
        list(card, catalog, call, path, reply, size, false);
    } else if (!out.ok() && catalog != nullptr) {
        list(card, nullptr, call, path, reply, size); // the names alone may fit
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

// -1 when it is none.
int hexDigit(char c)
{
    const char l = foldCase(c);
    return c >= '0' && c <= '9' ? c - '0' : (l >= 'a' && l <= 'f' ? l - 'a' + 10 : -1);
}

// Answers with what a file is and what its slicer says, reading it when that is not known.
void describe(hal::ICardStore& card, Catalog& catalog, const FileCall& call, const char* path,
              char* reply, size_t size)
{
    hal::CardEntry file{};
    if (!listed(path) || card.find(path, file) != core::Status::Ok || file.folder) {
        writeError(reply, size, call.id, 400, "not found");
        return;
    }
    if (call.kind == FileCall::Kind::Metascan) {
        catalog.drop(path);
    }
    CatalogEntry* entry = catalog.enter(path, file.size, file.modified);
    if (entry != nullptr && !entry->known && !catalog.read(card, *entry)) {
        entry = nullptr;
    }
    Writer out(reply, size);
    out.raw("{\"jsonrpc\":\"2.0\",\"id\":");
    out.raw(call.id);
    out.raw(",\"result\":{\"filename\":");
    out.text(path);
    out.raw(",\"size\":");
    out.integer(file.size);
    out.raw(",\"modified\":");
    out.integer(file.modified);
    if (entry != nullptr) {
        writeMetadata(out, *entry, true);
    }
    out.raw("}}");
}

// Whether `path` is inside `folder`, for a card that takes no notice of the case.
// Any two bytes outside ASCII are taken for the same letter: that refuses a rare move between names
// that differ by an accent alone, where the other mistake loses the folder.
// shortcut: a folder named by its short alias (NAME~1) is not recognised; to be done by the cluster
// of the folder if a client ever sends one.
bool inside(const char* folder, const char* path)
{
    const auto same = [](char a, char b) {
        return foldCase(a) == foldCase(b) || ((a & 0x80) != 0 && (b & 0x80) != 0);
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
                (void)card.closeDir();
                return "folder not deleted";
            }
            at[length] = '/';
            std::memcpy(at + length + 1, entry.name, size + 1);
            length += size + 1;
            deeper = entry.folder;
            if (!deeper) {
                if (card.remove(at) != core::Status::Ok) {
                    (void)card.closeDir();
                    return "folder not deleted";
                }
                changed = true;
                toParent();
            }
        }
        if (card.closeDir() != core::Status::Ok) {
            return "folder not deleted";
        }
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
                     uint32_t modified, const char* source)
{
    out.raw("\"item\":{\"path\":");
    out.text(path);
    out.raw(",\"root\":\"gcodes\",\"modified\":");
    out.integer(modified);
    out.raw(",\"size\":");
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
                     uint32_t size, uint32_t modified, const char* source)
{
    Writer notice(out, capacity);
    notice.raw("{\"jsonrpc\":\"2.0\",\"method\":\"notify_filelist_changed\",\"params\":[{");
    writeFileChange(notice, action, path, size, modified, source);
    notice.raw("}]}");
}

bool readNextFile(hal::ICardStore& card, Catalog& catalog, char* notice, size_t notice_size)
{
    notice[0] = '\0';
    CatalogEntry* entry = catalog.unknown();
    if (entry == nullptr) {
        return false;
    }
    if (!catalog.read(card, *entry)) {
        return true;
    }
    if (entry->data.found) {
        writeFileNotice(notice, notice_size, "modify_file", entry->path, entry->size,
                        entry->modified);
    }
    return true;
}

size_t readSettings(hal::ICardStore& card, char* out, size_t capacity)
{
    // The temporary one is what a save cut between its two last steps left.
    const char* const paths[] = {SETTINGS, SETTINGS_PART};
    for (const char* path : paths) {
        hal::CardEntry file{};
        if (card.find(path, file) != core::Status::Ok || file.size > capacity) {
            continue;
        }
        size_t length = 0;
        size_t got = 1;
        while (got != 0 && length < file.size) {
            if (card.readAt(path, static_cast<uint32_t>(length),
                            reinterpret_cast<uint8_t*>(out) + length, file.size - length,
                            got) != core::Status::Ok) {
                return 0;
            }
            length += got;
        }
        if (path == SETTINGS_PART) {
            (void)card.rename(SETTINGS_PART, SETTINGS); // the next save empties the temporary one
        }
        return length;
    }
    return 0;
}

bool isPicture(const char* uri)
{
    return std::strstr(uri, PICTURES) != nullptr;
}

bool findPicture(const char* uri, const Catalog& catalog, PicturePlace& out)
{
    const char* p = std::strstr(uri, PICTURES);
    if (p == nullptr) {
        return false;
    }
    p += sizeof PICTURES - 1U;
    uint32_t id = 0;
    for (int digits = 0; *p >= '0' && *p <= '9' && digits < 9; ++digits) {
        id = id * 10 + static_cast<uint32_t>(*p++ - '0');
    }
    const CatalogEntry* entry = catalog.byId(id);
    if (entry == nullptr || (*p != 's' && *p != 'l') || p[1] != '.') {
        return false;
    }
    out.picture = *p == 's' ? entry->data.small : entry->data.large;
    std::memcpy(out.path, entry->path, sizeof out.path);
    return out.picture.length != 0;
}

void runFileCall(hal::ICardStore& card, Catalog& catalog, const FileCall& call,
                 const std::atomic<bool>& job_active, char* reply, size_t reply_size, char* notice,
                 size_t notice_size)
{
    notice[0] = '\0';
    const auto refuse = [&](int code, const char* message) {
        writeError(reply, reply_size, call.id, code, message);
    };
    if (call.kind == FileCall::Kind::Save) {
        const bool saved =
            card.save(SETTINGS, SETTINGS_PART, reinterpret_cast<const uint8_t*>(call.data),
                      call.length) == core::Status::Ok;
        Writer out(reply, reply_size);
        out.raw(saved ? "ok" : "failed");
        return;
    }
    const char* path = onCard(call.path);
    if (path == nullptr) {
        refuse(400, "bad path");
        return;
    }
    if (call.kind == FileCall::Kind::List) {
        list(card, &catalog, call, path, reply, reply_size);
        return;
    }
    if (call.kind == FileCall::Kind::Metadata || call.kind == FileCall::Kind::Metascan) {
        describe(card, catalog, call, path, reply, reply_size);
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
    case FileCall::Kind::Metadata:
    case FileCall::Kind::Metascan:
    case FileCall::Kind::Save:
        break;
    case FileCall::Kind::MakeDir:
        if (card.makeDir(path) != core::Status::Ok) {
            refuse(400, "folder not made");
            return;
        }
        (void)card.find(path, entry); // for its date
        break;
    case FileCall::Kind::DeleteFile:
        if (entry.folder || card.remove(path) != core::Status::Ok) {
            refuse(400, "file not deleted");
            return;
        }
        catalog.drop(path);
        action = "delete_file";
        entry.size = 0;
        break;
    case FileCall::Kind::DeleteDir: {
        bool changed = false;
        const char* error =
            entry.folder ? deleteTree(card, path, job_active, changed) : "not a folder";
        if (changed) {
            catalog.drop(path);
        }
        if (error != nullptr) {
            const bool job = job_active.load(std::memory_order_acquire);
            refuse(job ? 403 : 400, job ? "a job is running" : error);
            // Told as a folder that appears, the clients read it again.
            if (changed) {
                writeFileNotice(notice, notice_size, "create_dir", path, 0, entry.modified);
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
        catalog.move(path, dest);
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
    writeFileChange(out, action, path, entry.size, entry.modified, source);
    out.raw("}}");
    writeFileNotice(notice, notice_size, action, path, entry.size, entry.modified, source);
}

} // namespace vertex::web
