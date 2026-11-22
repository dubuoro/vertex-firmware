// Host test of the versioned blob (issue #25, question 3). Exit code 0 when every case holds.
#include <cstdio>

#include "config_blob.hpp"

using namespace vertex::spike;

namespace
{
int g_bad = 0;

void check(bool ok, const char* what)
{
    std::printf("blob: %-70s %s\n", what, ok ? "ok" : "FAILED");
    g_bad += ok ? 0 : 1;
}

// A blob as firmware version 1 wrote it: header with version 1 and the ConfigV1 payload.
size_t writeV1(const ConfigV1& old, uint8_t* out)
{
    BlobHeader header{1, static_cast<uint16_t>(sizeof old), 0};
    header.crc = crc32(reinterpret_cast<const uint8_t*>(&old), sizeof old);
    std::memcpy(out, &header, sizeof header);
    std::memcpy(out + sizeof header, &old, sizeof old);
    return sizeof header + sizeof old;
}
}  // namespace

int main()
{
    uint8_t buffer[64];
    Config out{};

    const ConfigV1 v1{{8000, 8000, 40000}, 3000.0F};
    size_t n = writeV1(v1, buffer);
    check(readBlob(buffer, n, out) == BlobStatus::Ok, "a version 1 blob is read by version 2 code");
    check(out.steps_per_mm_x100[2] == 40000 && out.max_accel == 3000.0F, "its fields keep their values");
    check(out.junction_dev == DEFAULT_JUNCTION_DEV && out.flags == 0, "the fields it lacks get their defaults");

    const Config v2{{8000, 8000, 40000}, 5000.0F, 0.08F, 3U};
    n = writeBlob(v2, buffer);
    check(readBlob(buffer, n, out) == BlobStatus::Ok && out.junction_dev == 0.08F && out.flags == 3U,
          "a version 2 blob round-trips");

    uint8_t damaged[64];
    std::memcpy(damaged, buffer, n);
    damaged[sizeof(BlobHeader) + 5] ^= 0x10U;
    check(readBlob(damaged, n, out) == BlobStatus::Corrupt, "one flipped bit is refused as corrupt");

    std::memcpy(damaged, buffer, n);
    damaged[0] = 3;  // version 3, written by a newer firmware
    check(readBlob(damaged, n, out) == BlobStatus::TooNew, "a newer version is refused, not guessed");

    std::memcpy(damaged, buffer, n);
    damaged[0] = 0;
    check(readBlob(damaged, n, out) == BlobStatus::Unknown, "version 0 is refused");

    check(readBlob(buffer, 5, out) == BlobStatus::BadSize, "a blob shorter than its header is refused");
    check(readBlob(buffer, sizeof(BlobHeader) + 4, out) == BlobStatus::BadSize, "a truncated payload is refused");

    std::memcpy(damaged, buffer, n);
    damaged[2] = 16;  // payload size of version 1 under a version 2 header
    check(readBlob(damaged, n, out) == BlobStatus::BadSize, "a size that does not match the version is refused");

    std::printf("blob: %d failure(s)\n", g_bad);
    return g_bad == 0 ? 0 : 1;
}
