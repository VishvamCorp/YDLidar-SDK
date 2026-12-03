#include "Replay.h"

#include <bit>
#include <chrono>
#include <cmath>
#include <format>
#include <fstream>
#include <istream>
#include <mutex>
#include <ostream>
#include <regex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <algorithm>
#include <ctime>

#include "CYdLidar.h"
#include "core/math/angles.h"
#include "PtyLidar.h"
#include "Recording.h"

namespace ydlidar::test {

namespace {

constexpr std::string_view GOLDEN_MAGIC = "# ydlidar replay golden v1";

/** @brief Golden scans a replayed scan may skip before it counts as a mismatch. */
constexpr std::size_t MAX_SKIP = 3;

std::mutex                logMutex;
std::vector<std::string> *logSink = nullptr;

void captureLog(ydlidar::core::Log::Facility facility, const std::string &message) {
    (void)facility;
    std::lock_guard<std::mutex> lock(logMutex);

    if (logSink != nullptr) {
        logSink->push_back(message);
    }
}

/**
 * @brief Parses a float written by std::format("{:a}"), which leaves out the "0x" prefix.
 * @throw std::invalid_argument if the text is not a hexadecimal float.
 */
float parseHexFloat(const std::string &text) {
    const bool        negative = !text.empty() && text.front() == '-';
    const std::string prefixed = (negative ? "-0x" : "0x") + text.substr(negative ? 1 : 0);
    char             *end      = nullptr;
    const float       value    = std::strtof(prefixed.c_str(), &end);

    if (end == nullptr || *end != '\0') {
        throw std::invalid_argument("Not a hexadecimal float: " + text);
    }

    return value;
}

std::uint64_t fnv1a(std::uint64_t hash, std::uint32_t value) {
    for (int i = 0; i < 4; ++i) {
        hash ^= (value >> (8 * i)) & 0xFFU;
        hash *= 0x100000001B3ULL;
    }

    return hash;
}

/**
 * @brief Sets the options the ROS node sets, with the values of the Restocking robot's lidar.yaml.
 */
void configureRestockingX2(CYdLidar &lidar, const std::string &port, bool fixedResolution, int fixedSize) {
    const std::string ignore = "-121.4,-69.5,-56.5,-46.5";
    lidar.setlidaropt(LidarPropSerialPort, port.c_str(), static_cast<int>(port.size()));
    lidar.setlidaropt(LidarPropIgnoreArray, ignore.c_str(), static_cast<int>(ignore.size()));

    int intValue = 115200;
    lidar.setlidaropt(LidarPropSerialBaudrate, &intValue, sizeof(int));
    intValue = TYPE_TRIANGLE;
    lidar.setlidaropt(LidarPropLidarType, &intValue, sizeof(int));
    intValue = YDLIDAR_TYPE_SERIAL;
    lidar.setlidaropt(LidarPropDeviceType, &intValue, sizeof(int));
    intValue = 3;
    lidar.setlidaropt(LidarPropSampleRate, &intValue, sizeof(int));
    intValue = 4;
    lidar.setlidaropt(LidarPropAbnormalCheckCount, &intValue, sizeof(int));
    intValue = 0;
    lidar.setlidaropt(LidarPropIntenstiyBit, &intValue, sizeof(int));

    if (!lidar.setlidaropt(LidarPropFixedSize, &fixedSize, sizeof(int))) {
        throw std::invalid_argument("Fixed size must be 0 or at least 2");
    }

    bool boolValue = fixedResolution;
    lidar.setlidaropt(LidarPropFixedResolution, &boolValue, sizeof(bool));
    boolValue = false;
    lidar.setlidaropt(LidarPropReversion, &boolValue, sizeof(bool));
    boolValue = true;
    lidar.setlidaropt(LidarPropInverted, &boolValue, sizeof(bool));
    boolValue = true;
    lidar.setlidaropt(LidarPropAutoReconnect, &boolValue, sizeof(bool));
    boolValue = true;
    lidar.setlidaropt(LidarPropSingleChannel, &boolValue, sizeof(bool));
    boolValue = false;
    lidar.setlidaropt(LidarPropIntenstiy, &boolValue, sizeof(bool));
    boolValue = true;
    lidar.setlidaropt(LidarPropSupportMotorDtrCtrl, &boolValue, sizeof(bool));
    lidar.setEnableDebug(false);

    float floatValue = 180.0F;
    lidar.setlidaropt(LidarPropMaxAngle, &floatValue, sizeof(float));
    floatValue = -180.0F;
    lidar.setlidaropt(LidarPropMinAngle, &floatValue, sizeof(float));
    floatValue = 12.0F;
    lidar.setlidaropt(LidarPropMaxRange, &floatValue, sizeof(float));
    floatValue = 0.1F;
    lidar.setlidaropt(LidarPropMinRange, &floatValue, sizeof(float));
    floatValue = 11.0F;
    lidar.setlidaropt(LidarPropScanFrequency, &floatValue, sizeof(float));
}

/**
 * @brief Cells of the node's LaserScan (ydlidar_ros2_node.cpp): lround((max - min) / increment) + 1.
 */
int nodeCells(float minAngle, float maxAngle, float increment) {
    return static_cast<int>(std::lround((maxAngle - minAngle) / increment)) + 1;
}

/**
 * @brief Cell the node puts a point into (ydlidar_ros2_node.cpp): the nearest one.
 */
int nodeCell(float angle, float minAngle, float increment) {
    return static_cast<int>(std::lround((angle - minAngle) / increment));
}

/**
 * @brief Describes a scan the way the golden file stores it; the bins follow ydlidar_ros2_node.cpp.
 */
ScanRecord describe(const LaserScan &scan) {
    ScanRecord record;
    record.size           = scan.size;
    record.points         = scan.points.size();
    record.angleIncrement = scan.config.angle_increment;
    record.minAngle       = scan.config.min_angle;
    record.maxAngle       = scan.config.max_angle;

    const int bins = nodeCells(scan.config.min_angle, scan.config.max_angle, scan.config.angle_increment);
    record.bins    = bins > 0 ? static_cast<std::size_t>(bins) : 0;

    std::set<int> filled;
    std::uint64_t hash = 0xCBF29CE484222325ULL;

    for (const auto &point : scan.points) {
        hash = fnv1a(hash, std::bit_cast<std::uint32_t>(point.angle));
        hash = fnv1a(hash, std::bit_cast<std::uint32_t>(point.range));
        hash = fnv1a(hash, std::bit_cast<std::uint32_t>(point.intensity));

        const int index = nodeCell(point.angle, scan.config.min_angle, scan.config.angle_increment);

        if (index >= 0 && index < bins && point.range >= scan.config.min_range) {
            ++record.validPoints;
            filled.insert(index);
        }
    }

    record.filledBins = filled.size();
    record.hash       = hash;
    return record;
}

std::uint64_t cpuNs(clockid_t clock) {
    timespec ts {};
    ::clock_gettime(clock, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<std::uint64_t>(ts.tv_nsec);
}

/**
 * @brief Builds the node's LaserScan ranges for one scan on a grid of `stats.cells` cells
 *        (ydlidar_ros2_node.cpp: nearest cell, range >= range_min), counts what nav2 AMCL would take
 *        from it and how far the cell angle lies from the point's angle (also for the old ceil()).
 */
void evaluateGrid(const LaserScan &scan, GridStats &stats, int amclMaxBeams) {
    const std::uint64_t start = cpuNs(CLOCK_THREAD_CPUTIME_ID);
    const float         inc   = static_cast<float>(ydlidar::core::math::from_degrees(360.0) / static_cast<float>(stats.cells - 1));
    const float         min   = scan.config.min_angle;
    const int           size  = nodeCells(min, scan.config.max_angle, inc);
    std::vector<float>  ranges(static_cast<std::size_t>(std::max(size, 0)), 0.0F);

    for (const auto &point : scan.points) {
        const int index = nodeCell(point.angle, min, inc);

        if (index >= 0 && index < size && point.range >= scan.config.min_range) {
            ++stats.validPoints;

            const double ceilIndex = std::ceil((point.angle - min) / inc);
            stats.errorRoundRad += (min + static_cast<double>(index) * inc) - point.angle;
            stats.errorCeilRad += (min + ceilIndex * inc) - point.angle;
            stats.absErrorRoundRad += std::abs((min + static_cast<double>(index) * inc) - point.angle);
            stats.absErrorCeilRad += std::abs((min + ceilIndex * inc) - point.angle);

            if (ranges[static_cast<std::size_t>(index)] > 0.0F) {
                ++stats.overwritten;
            }

            ranges[static_cast<std::size_t>(index)] = point.range;
        }
    }

    stats.binningCpuNs += cpuNs(CLOCK_THREAD_CPUTIME_ID) - start;
    stats.bins = ranges.size();
    ++stats.scans;

    for (const float range : ranges) {
        if (range <= 0.0F) {
            ++stats.emptyBins;
        }
    }

    // nav2_amcl LikelihoodFieldModel: step = (count - 1) / (max_beams - 1); a range <= range_min becomes
    // range_max, and range_max beams are skipped.
    const int step = std::max(1, (size - 1) / (amclMaxBeams - 1));

    for (int i = 0; i < size; i += step) {
        ++stats.amclBeams;
        const float range = ranges[static_cast<std::size_t>(i)];

        if (range > scan.config.min_range && range < scan.config.max_range) {
            ++stats.amclValidBeams;
        }
    }
}

}  // namespace

ReplayResult runReplay(const ReplayOptions &options) {
    if (options.seconds <= 0.0) {
        throw std::invalid_argument("Replay seconds must be positive");
    }

    const Recording recording(options.recording);

    if (options.seconds * 1e9 >= static_cast<double>(recording.durationNs())) {
        throw std::invalid_argument("Replay must stop before the recording ends");
    }

    ReplayResult result;
    std::ofstream csv;

    if (!options.pointsCsv.empty()) {
        csv.open(options.pointsCsv);
        csv << "scan,angle,range,intensity\n";
    }

    {
        std::lock_guard<std::mutex> lock(logMutex);
        logSink = &result.log;
    }

    ydlidar::core::Log::Logger::setCallback(captureLog);

    PtyLidar pty(recording);
    pty.start();

    {
        CYdLidar lidar;
        configureRestockingX2(lidar, pty.portPath(), options.fixedResolution, options.fixedSize);
        result.initialized = lidar.initialize();
        result.turnedOn    = result.initialized && lidar.turnOn();

        for (const int cells : options.grids) {
            if (cells < 2) {
                throw std::invalid_argument("A grid needs at least 2 cells");
            }

            GridStats stats;
            stats.cells = cells;
            result.grids.push_back(stats);
        }

        if (result.turnedOn) {
            const auto          wallStart    = std::chrono::steady_clock::now();
            const auto          end          = wallStart + std::chrono::duration<double>(options.seconds);
            const std::uint64_t processStart = cpuNs(CLOCK_PROCESS_CPUTIME_ID);
            const double        feederStart  = pty.threadCpuSeconds();
            std::uint64_t       doProcessNs  = 0;
            LaserScan           scan;

            while (std::chrono::steady_clock::now() < end) {
                const std::uint64_t callStart = cpuNs(CLOCK_THREAD_CPUTIME_ID);
                const bool          ok        = lidar.doProcessSimple(scan);
                doProcessNs += cpuNs(CLOCK_THREAD_CPUTIME_ID) - callStart;

                if (!ok) {
                    continue;
                }

                for (auto &grid : result.grids) {
                    evaluateGrid(scan, grid, options.amclMaxBeams);
                }

                if (csv.is_open()) {
                    for (const auto &point : scan.points) {
                        csv << std::format("{},{:.9g},{:.9g},{:.9g}\n", result.scans.size(), point.angle, point.range,
                                           point.intensity);
                    }
                }

                result.scans.push_back(describe(scan));
            }

            result.cpu.wallS      = std::chrono::duration<double>(std::chrono::steady_clock::now() - wallStart).count();
            result.cpu.processS   = static_cast<double>(cpuNs(CLOCK_PROCESS_CPUTIME_ID) - processStart) * 1e-9;
            result.cpu.feederS    = pty.threadCpuSeconds() - feederStart;
            result.cpu.doProcessS = static_cast<double>(doProcessNs) * 1e-9;

            for (const auto &grid : result.grids) {
                result.cpu.binningS += static_cast<double>(grid.binningCpuNs) * 1e-9;
            }
        }

        lidar.turnOff();
        lidar.disconnecting();
    }

    pty.stop();
    result.bytesSent    = pty.bytesSent();
    result.commandBytes = pty.bytesReceived().size();

    // The logger prints from its own thread: give it a moment, then stop capturing.
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    {
        std::lock_guard<std::mutex> lock(logMutex);
        logSink = nullptr;
    }

    ydlidar::core::Log::Logger::setCallback(nullptr);

    const std::regex measured(R"(Single Fixed Size: (\d+))");
    const std::regex configured(R"(Fixed size (\d+) \(configured\))");

    for (const auto &line : result.log) {
        std::smatch match;

        if (std::regex_search(line, match, measured) || std::regex_search(line, match, configured)) {
            result.fixedSize = std::stoi(match[1].str());
        }
    }

    return result;
}

void writeGolden(std::ostream &out, const ReplayResult &result, const std::string &source) {
    out << GOLDEN_MAGIC << "\n";
    out << "# " << source << "\n";
    out << "# scan: size points angle_increment min_angle max_angle bins valid_points filled_bins hash\n";
    out << "fixed_size " << result.fixedSize << "\n";

    for (const auto &s : result.scans) {
        out << std::format("scan {} {} {:a} {:a} {:a} {} {} {} {:016x}\n", s.size, s.points, s.angleIncrement, s.minAngle,
                           s.maxAngle, s.bins, s.validPoints, s.filledBins, s.hash);
    }
}

ReplayResult readGolden(const std::filesystem::path &path) {
    std::ifstream in(path);

    if (!in) {
        throw std::invalid_argument("Cannot open golden " + path.string());
    }

    std::string line;
    std::getline(in, line);

    if (line != GOLDEN_MAGIC) {
        throw std::invalid_argument("Not a golden file: " + path.string());
    }

    ReplayResult golden;

    while (std::getline(in, line)) {
        if (line.empty() || line.front() == '#') {
            continue;
        }

        std::istringstream fields(line);
        std::string        key;
        fields >> key;

        if (key == "fixed_size") {
            fields >> golden.fixedSize;
        } else if (key == "scan") {
            ScanRecord  s;
            std::string inc;
            std::string minAngle;
            std::string maxAngle;
            std::string hash;
            fields >> s.size >> s.points >> inc >> minAngle >> maxAngle >> s.bins >> s.validPoints >> s.filledBins >> hash;

            if (!fields) {
                throw std::invalid_argument("Malformed golden line: " + line);
            }

            s.angleIncrement = parseHexFloat(inc);
            s.minAngle       = parseHexFloat(minAngle);
            s.maxAngle       = parseHexFloat(maxAngle);
            s.hash           = std::stoull(hash, nullptr, 16);
            golden.scans.push_back(s);
        } else {
            throw std::invalid_argument("Unknown golden line: " + line);
        }
    }

    return golden;
}

GoldenComparison compareWithGolden(const ReplayResult &replay, const ReplayResult &golden) {
    GoldenComparison comparison;
    comparison.fixedSizeMatches = replay.fixedSize == golden.fixedSize;

    if (replay.scans.empty()) {
        return comparison;
    }

    std::size_t next = 0;

    for (std::size_t i = 0; i < replay.scans.size(); ++i) {
        const auto &scan  = replay.scans[i];
        std::size_t limit = comparison.firstGoldenIndex < 0 ? golden.scans.size() : std::min(golden.scans.size(), next + MAX_SKIP + 1);
        bool        found = false;

        for (std::size_t j = next; j < limit; ++j) {
            if (golden.scans[j] == scan) {
                if (comparison.firstGoldenIndex < 0) {
                    comparison.firstGoldenIndex = static_cast<long>(j);
                } else {
                    comparison.skipped += j - next;
                }

                next  = j + 1;
                found = true;
                break;
            }
        }

        if (found) {
            ++comparison.matched;
        } else if (comparison.firstGoldenIndex < 0) {
            // Started earlier than the golden run did: its first revolutions are not in the golden file.
            ++comparison.leadingUnmatched;
        } else {
            ++comparison.mismatched;

            if (comparison.firstMismatch.empty()) {
                comparison.firstMismatch = std::format("replayed scan {} (size {}, points {}, hash {:016x}) not in golden from {}", i,
                                                       scan.size, scan.points, scan.hash, next);
            }
        }
    }

    return comparison;
}

}  // namespace ydlidar::test
