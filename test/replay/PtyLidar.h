#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include "Recording.h"

namespace ydlidar::test {

/**
 * @brief A fake serial lidar on a pseudo-terminal that plays back a recording.
 *
 * The SDK opens portPath() like a real port. The moment it does (inotify IN_OPEN on the slave
 * device), playback starts and every recorded read is written to the master at its recorded
 * offset: the same as the X2, whose motor starts when the port is opened (DTR). Playback stops
 * when the SDK closes the port or the recording ends; the next open starts it over from the
 * beginning (spin-up included), as a reconnect to the X2 does. Whatever the SDK writes
 * (commands) is collected.
 */
class PtyLidar {
  public:
    /**
     * @brief Creates the pseudo-terminal; the slave is set raw at the recording's baud rate.
     * @param recording Stream to play back; must outlive this object.
     * @throw std::runtime_error if the pseudo-terminal or the inotify watch cannot be set up.
     */
    explicit PtyLidar(const Recording &recording);

    ~PtyLidar();

    PtyLidar(const PtyLidar &)            = delete;
    PtyLidar &operator=(const PtyLidar &) = delete;

    /** @brief Path of the slave device to pass to the SDK as the serial port. */
    const std::string &portPath(void) const;

    /** @brief Starts the playback thread; it waits for the SDK to open the port. */
    void start(void);

    /** @brief Stops the playback thread. */
    void stop(void);

    /** @brief Bytes written to the SDK so far. */
    std::size_t bytesSent(void) const;

    /** @brief Opens of the slave seen while the thread ran. */
    std::size_t opensSeen(void) const;

    /** @brief True once the whole recording has been played (by any playback). */
    bool finished(void) const;

    /** @brief True once a playback is over: the recording was played or the port was closed. */
    bool playbackOver(void) const;

    /** @brief Everything the SDK wrote to the port. */
    std::vector<std::uint8_t> bytesReceived(void) const;

    /** @brief CPU time of the playback thread so far, seconds (0 when it is not running). */
    double threadCpuSeconds(void);

  private:
    void run(std::stop_token stopToken);
    void drainMaster(void);
    void writeAll(const std::vector<std::uint8_t> &bytes);

    const Recording          &_recording;
    int                       _master  = -1;
    int                       _inotify = -1;
    std::string               _slavePath;
    std::jthread              _thread;
    std::atomic<std::size_t>  _bytesSent {0};
    std::atomic<std::size_t>  _opens {0};
    std::atomic<bool>         _finished {false};
    std::atomic<bool>         _over {false};
    mutable std::mutex        _rxMutex;
    std::vector<std::uint8_t> _rx;
};

}  // namespace ydlidar::test
