#include "Recording.h"

#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <string_view>

namespace ydlidar::test {

namespace {

constexpr std::string_view MAGIC       = std::string_view("YDLRAW1\0", 8);
constexpr std::size_t      HEADER_SIZE = 8 + 4 + 8;
constexpr std::size_t      RECORD_HEAD = 8 + 4;

/**
 * @brief Reads an unsigned little-endian integer of N bytes.
 */
template <typename T, std::size_t N>
T readLe(const std::vector<std::uint8_t> &data, std::size_t offset) {
    T value = 0;

    for (std::size_t i = 0; i < N; ++i) {
        value |= static_cast<T>(data[offset + i]) << (8 * i);
    }

    return value;
}

}  // namespace

Recording::Recording(const std::filesystem::path &path) {
    std::ifstream file(path, std::ios::binary);

    if (!file) {
        throw std::invalid_argument("Cannot open recording " + path.string());
    }

    const std::vector<std::uint8_t> data((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

    if (data.size() < HEADER_SIZE || std::string_view(reinterpret_cast<const char *>(data.data()), MAGIC.size()) != MAGIC) {
        throw std::invalid_argument("Not a YDLRAW1 recording: " + path.string());
    }

    _baudrate          = readLe<std::uint32_t, 4>(data, MAGIC.size());
    std::size_t offset = HEADER_SIZE;

    while (offset < data.size()) {
        if (offset + RECORD_HEAD > data.size()) {
            throw std::invalid_argument("Truncated record header in " + path.string());
        }

        RecordedChunk chunk;
        chunk.offsetNs           = readLe<std::uint64_t, 8>(data, offset);
        const std::size_t length = readLe<std::uint32_t, 4>(data, offset + 8);
        offset += RECORD_HEAD;

        if (offset + length > data.size()) {
            throw std::invalid_argument("Truncated record data in " + path.string());
        }

        chunk.bytes.assign(data.begin() + static_cast<std::ptrdiff_t>(offset),
                           data.begin() + static_cast<std::ptrdiff_t>(offset + length));
        offset += length;
        _chunks.push_back(std::move(chunk));
    }

    if (_chunks.empty()) {
        throw std::invalid_argument("Empty recording " + path.string());
    }
}

const std::vector<RecordedChunk> &Recording::chunks(void) const {
    return _chunks;
}

std::uint32_t Recording::baudrate(void) const {
    return _baudrate;
}

std::uint64_t Recording::durationNs(void) const {
    return _chunks.back().offsetNs;
}

std::size_t Recording::totalBytes(void) const {
    std::size_t total = 0;

    for (const auto &chunk : _chunks) {
        total += chunk.bytes.size();
    }

    return total;
}

}  // namespace ydlidar::test
