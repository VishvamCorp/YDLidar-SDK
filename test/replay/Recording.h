#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace ydlidar::test {

/**
 * @brief One read of a recorded serial stream.
 */
struct RecordedChunk {
    /** @brief Arrival time of the read, nanoseconds since the port was opened. */
    std::uint64_t offsetNs = 0;
    /** @brief The bytes the read returned. */
    std::vector<std::uint8_t> bytes;
};

/**
 * @brief A raw lidar recording in the YDLRAW1 format.
 *
 * Layout (little-endian): "YDLRAW1\0", u32 baud rate, u64 start CLOCK_REALTIME ns, then per read
 * u64 ns since open (CLOCK_MONOTONIC), u32 length, bytes. Written by ydlr_record.py.
 */
class Recording {
  public:
    /**
     * @brief Loads a recording.
     * @param path File to read.
     * @throw std::invalid_argument if the file cannot be read or is not a valid YDLRAW1 recording.
     */
    explicit Recording(const std::filesystem::path &path);

    /** @brief The reads in the order they arrived. */
    const std::vector<RecordedChunk> &chunks(void) const;

    /** @brief Baud rate the recording was made at. */
    std::uint32_t baudrate(void) const;

    /** @brief Arrival time of the last read, nanoseconds since open. */
    std::uint64_t durationNs(void) const;

    /** @brief Sum of all bytes. */
    std::size_t totalBytes(void) const;

  private:
    std::vector<RecordedChunk> _chunks;
    std::uint32_t              _baudrate = 0;
};

}  // namespace ydlidar::test
