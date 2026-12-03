#include "PtyLidar.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <stdexcept>

#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <time.h>
#include <sys/inotify.h>
#include <termios.h>
#include <unistd.h>

namespace ydlidar::test {

namespace {

using Clock = std::chrono::steady_clock;

constexpr auto IDLE_POLL = std::chrono::milliseconds(50);

std::runtime_error systemError(const std::string &what) {
    return std::runtime_error(what + ": " + std::strerror(errno));
}

speed_t toSpeed(std::uint32_t baudrate) {
    switch (baudrate) {
        case 115200:
            return B115200;

        case 230400:
            return B230400;

        case 460800:
            return B460800;

        default:
            throw std::invalid_argument("Unsupported baud rate " + std::to_string(baudrate));
    }
}

}  // namespace

PtyLidar::PtyLidar(const Recording &recording) : _recording(recording) {
    _master = ::posix_openpt(O_RDWR | O_NOCTTY | O_CLOEXEC);

    if (_master < 0 || ::grantpt(_master) != 0 || ::unlockpt(_master) != 0) {
        throw systemError("posix_openpt");
    }

    std::array<char, 128> name {};

    if (::ptsname_r(_master, name.data(), name.size()) != 0) {
        throw systemError("ptsname_r");
    }

    _slavePath = name.data();

    // Raw at the recording's speed before the SDK sees it, so no byte is ever cooked.
    const int slave = ::open(_slavePath.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);

    if (slave < 0) {
        throw systemError("open " + _slavePath);
    }

    termios tio {};
    ::tcgetattr(slave, &tio);
    ::cfmakeraw(&tio);
    ::cfsetspeed(&tio, toSpeed(recording.baudrate()));
    tio.c_cflag |= CLOCAL | CREAD;
    ::tcsetattr(slave, TCSANOW, &tio);
    ::close(slave);

    _inotify = ::inotify_init1(IN_NONBLOCK | IN_CLOEXEC);

    if (_inotify < 0 || ::inotify_add_watch(_inotify, _slavePath.c_str(), IN_OPEN | IN_CLOSE) < 0) {
        throw systemError("inotify " + _slavePath);
    }
}

PtyLidar::~PtyLidar() {
    stop();

    if (_inotify >= 0) {
        ::close(_inotify);
    }

    if (_master >= 0) {
        ::close(_master);
    }
}

const std::string &PtyLidar::portPath(void) const {
    return _slavePath;
}

void PtyLidar::start(void) {
    if (_thread.joinable()) {
        throw std::logic_error("PtyLidar already started");
    }

    _thread = std::jthread([this](std::stop_token stopToken) {
        run(stopToken);
    });
}

void PtyLidar::stop(void) {
    if (_thread.joinable()) {
        _thread.request_stop();
        _thread.join();
    }
}

std::size_t PtyLidar::bytesSent(void) const {
    return _bytesSent.load();
}

std::size_t PtyLidar::opensSeen(void) const {
    return _opens.load();
}

bool PtyLidar::finished(void) const {
    return _finished.load();
}

bool PtyLidar::playbackOver(void) const {
    return _over.load();
}

std::vector<std::uint8_t> PtyLidar::bytesReceived(void) const {
    std::lock_guard<std::mutex> lock(_rxMutex);
    return _rx;
}

double PtyLidar::threadCpuSeconds(void) {
    clockid_t clock {};

    if (!_thread.joinable() || ::pthread_getcpuclockid(_thread.native_handle(), &clock) != 0) {
        return 0.0;
    }

    timespec ts {};
    ::clock_gettime(clock, &ts);
    return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

void PtyLidar::drainMaster(void) {
    std::array<std::uint8_t, 4096> buffer {};
    const ssize_t                  n = ::read(_master, buffer.data(), buffer.size());

    if (n > 0) {
        std::lock_guard<std::mutex> lock(_rxMutex);
        _rx.insert(_rx.end(), buffer.begin(), buffer.begin() + n);
    }
}

void PtyLidar::writeAll(const std::vector<std::uint8_t> &bytes) {
    std::size_t done = 0;

    while (done < bytes.size()) {
        const ssize_t n = ::write(_master, bytes.data() + done, bytes.size() - done);

        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }

            return;  // slave gone: the playback loop notices the close
        }

        done += static_cast<std::size_t>(n);
    }

    _bytesSent += done;
}

void PtyLidar::run(std::stop_token stopToken) {
    const auto &chunks    = _recording.chunks();
    bool        streaming = false;
    std::size_t next      = 0;
    auto        start     = Clock::now();

    while (!stopToken.stop_requested()) {
        auto wait = std::chrono::duration_cast<std::chrono::nanoseconds>(IDLE_POLL);

        if (streaming) {
            const auto due = start + std::chrono::nanoseconds(chunks[next].offsetNs);
            wait           = std::clamp(std::chrono::duration_cast<std::chrono::nanoseconds>(due - Clock::now()),
                                        std::chrono::nanoseconds(0), wait);
        }

        // The master reports POLLHUP while no slave is open: watch it only during playback.
        std::array<pollfd, 2> fds {{{_inotify, POLLIN, 0}, {_master, POLLIN, 0}}};
        const timespec        timeout {static_cast<time_t>(wait.count() / 1000000000),
                                static_cast<long>(wait.count() % 1000000000)};
        const int             ready = ::ppoll(fds.data(), streaming ? 2 : 1, &timeout, nullptr);

        if (ready < 0 && errno != EINTR) {
            return;
        }

        if (fds[0].revents & POLLIN) {
            alignas(inotify_event) std::array<char, 4096> events {};
            const ssize_t                                 n = ::read(_inotify, events.data(), events.size());

            for (ssize_t pos = 0; pos < n;) {
                const auto *event = reinterpret_cast<const inotify_event *>(events.data() + pos);

                if ((event->mask & IN_OPEN) != 0U) {
                    ++_opens;

                    // Every open starts the recording over, as the X2 restarts its motor (DTR) and its stream.
                    if (!streaming) {
                        streaming = true;
                        next      = 0;
                        start     = Clock::now();
                    }
                }

                if ((event->mask & IN_CLOSE) != 0U && streaming) {
                    streaming = false;
                    _over     = true;
                }

                pos += static_cast<ssize_t>(sizeof(inotify_event) + event->len);
            }
        }

        if (streaming && (fds[1].revents & POLLIN) != 0) {
            drainMaster();
        }

        while (streaming && next < chunks.size() && Clock::now() >= start + std::chrono::nanoseconds(chunks[next].offsetNs)) {
            writeAll(chunks[next].bytes);
            ++next;
        }

        if (streaming && next == chunks.size()) {
            streaming = false;
            _finished = true;
            _over     = true;
        }
    }
}

}  // namespace ydlidar::test
