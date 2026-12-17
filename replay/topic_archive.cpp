#include "topic_archive.hpp"
#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#ifdef REPLAY_HAVE_ZLIB
#include <zlib.h>
#endif

namespace ekf2_replay {
namespace fs = std::filesystem;
namespace {
// Single-disk ZIP with fixed ASCII member names, deterministic dates and no extra fields.
#ifdef REPLAY_HAVE_ZLIB
constexpr uint16_t method = 8; // DEFLATE
#else
constexpr uint16_t method = 0; // STORE keeps the standalone executable dependency-free.
#endif

void put16(std::ostream &out, uint16_t v)
{
    out.put(static_cast<char>(v));
    out.put(static_cast<char>(v >> 8));
}

void put32(std::ostream &out, uint32_t v)
{
    put16(out, static_cast<uint16_t>(v));
    put16(out, static_cast<uint16_t>(v >> 16));
}

uint32_t checked(uint64_t value)
{
    if (value >= std::numeric_limits<uint32_t>::max()) {
        throw std::runtime_error("Detailed output exceeds the 4 GiB ZIP32 limit.");
    }
    return static_cast<uint32_t>(value);
}

struct Member {
    std::string name;
    uint32_t offset, size{}, packed{}, checksum{};

    void header(std::ostream &out, bool central) const
    {
        put32(out, central ? 0x02014b50 : 0x04034b50);
        if (central) {
            put16(out, 20); // version made by
        }
        put16(out, 20);
        put16(out, 0);
        put16(out, method);
        put16(out, 0);
        put16(out, 33); // 1980-01-01
        put32(out, checksum);
        put32(out, packed);
        put32(out, size);
        put16(out, static_cast<uint16_t>(name.size()));
        put16(out, 0);
        if (central) {
            put16(out, 0);
            put16(out, 0);
            put16(out, 0);
            put32(out, 0);
            put32(out, offset);
        }
        out << name;
    }
};

#ifdef REPLAY_HAVE_ZLIB
struct Deflater {
    z_stream stream{};
    Deflater()
    {
        if (deflateInit2(&stream, Z_DEFAULT_COMPRESSION, Z_DEFLATED, -MAX_WBITS, 8, Z_DEFAULT_STRATEGY) != Z_OK) {
            throw std::runtime_error("Cannot initialize ZIP compression");
        }
    }
    ~Deflater() { deflateEnd(&stream); }
};
#else
constexpr auto crc_table()
{
    std::array<uint32_t, 256> table{};
    for (uint32_t i = 0; i < table.size(); ++i) {
        auto v = i;
        for (int j = 0; j < 8; ++j) {
            v = (v >> 1) ^ ((v & 1) ? 0xedb88320u : 0u);
        }
        table[i] = v;
    }
    return table;
}
#endif

void append(std::ostream &out, const fs::path &path, Member &entry)
{
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        throw std::runtime_error("Cannot read " + path.u8string());
    }
    entry.size = checked(fs::file_size(path));
    entry.header(out, false);
    const auto start = out.tellp();
    std::array<unsigned char, 65536> buffer;
#ifdef REPLAY_HAVE_ZLIB
    Deflater deflater;
    auto &z = deflater.stream;
    std::array<unsigned char, 65536> encoded;
#else
    static constexpr auto table = crc_table();
    uint32_t crc = 0xffffffffu;
#endif
    uint64_t consumed = 0;
    do {
        in.read(reinterpret_cast<char *>(buffer.data()), buffer.size());
        const auto n = static_cast<unsigned>(in.gcount());
        consumed += n;
        if (in.bad() || (in.fail() && !in.eof())) {
            throw std::runtime_error("Cannot read topic " + entry.name);
        }
#ifdef REPLAY_HAVE_ZLIB
        entry.checksum = crc32(entry.checksum, buffer.data(), n);
        z.next_in = buffer.data();
        z.avail_in = n;
        int result;
        do {
            z.next_out = encoded.data();
            z.avail_out = static_cast<uInt>(encoded.size());
            result = deflate(&z, in.eof() ? Z_FINISH : Z_NO_FLUSH);
            if (result != Z_OK && result != Z_STREAM_END) {
                throw std::runtime_error("Cannot compress topic " + entry.name);
            }
            out.write(reinterpret_cast<char *>(encoded.data()), encoded.size() - z.avail_out);
        } while (z.avail_in || (in.eof() && result != Z_STREAM_END));
#else
        for (unsigned i = 0; i < n; ++i) {
            crc = table[(crc ^ buffer[i]) & 255] ^ (crc >> 8);
        }
        entry.checksum = ~crc;
        out.write(reinterpret_cast<char *>(buffer.data()), n);
#endif
    } while (!in.eof());
    if (consumed != entry.size) {
        throw std::runtime_error("Unexpected size for " + entry.name);
    }
    const auto end = out.tellp();
    entry.packed = checked(end - start);
    out.seekp(entry.offset);
    entry.header(out, false);
    out.seekp(end);
}
}

TopicArchive::TopicArchive(const fs::path &output) : output_(fs::absolute(output))
{
    fs::create_directories(output_.parent_path());
    for (unsigned i = 0;; ++i) {
        spool_ = output_.parent_path() / (".ekf2-topics-" + std::to_string(i));
        if (fs::create_directory(spool_)) {
            break;
        }
    }
}

TopicArchive::~TopicArchive()
{
    std::error_code ignored;
    for (auto &[name, stream] : files_) {
        stream.exceptions(std::ios::goodbit);
        if (stream.is_open()) {
            stream.close();
        }
        fs::remove(spool_ / name, ignored);
    }
    fs::remove(spool_ / "output.zip", ignored);
    fs::remove(spool_, ignored);
}

std::ostream &TopicArchive::file(const std::string &name, bool &first)
{
    auto [it, created] = files_.try_emplace(name);
    first = created;
    auto &stream = it->second;
    if (created) {
        // Names are internal constants. Never use an input record as a path.
        const auto path = spool_ / name;
        stream.exceptions(std::ios::badbit | std::ios::failbit);
        stream.open(path, std::ios::binary);
    }
    return stream;
}

void TopicArchive::finish()
{
    const auto pending = spool_ / "output.zip";
    std::ofstream out;
    out.exceptions(std::ios::badbit | std::ios::failbit);
    out.open(pending, std::ios::binary);
    std::vector<Member> entries;
    for (auto &[name, stream] : files_) {
        stream.close();
        entries.push_back({name, checked(out.tellp())});
        append(out, spool_ / name, entries.back());
    }
    const auto start = checked(out.tellp());
    for (const auto &entry : entries) {
        entry.header(out, true);
    }
    const auto length = checked(out.tellp()) - start;
    put32(out, 0x06054b50);
    put32(out, 0);
    put16(out, static_cast<uint16_t>(entries.size()));
    put16(out, static_cast<uint16_t>(entries.size()));
    put32(out, length);
    put32(out, start);
    put16(out, 0);
    out.close();
    fs::rename(pending, output_);
}
}
