#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <iosfwd>
#include <string>
#include <vector>

class CYdLidar;

namespace ydlidar::test {

/**
 * @brief What one LaserScan of the SDK looked like, without its time stamps.
 */
struct ScanRecord {
    /** @brief LaserScan::size: points of the revolution before fixed resolution trimmed or padded them. */
    int size = 0;
    /** @brief Points handed out (after trimming / padding). */
    std::size_t points = 0;
    float       angleIncrement = 0.0F;
    float       minAngle       = 0.0F;
    float       maxAngle       = 0.0F;
    /** @brief Number of LaserScan bins the ROS node builds: (max - min) / increment + 1. */
    std::size_t bins = 0;
    /** @brief Points the node would write into a bin (range >= range_min, index in range). */
    std::size_t validPoints = 0;
    /** @brief Distinct bins those points fill. */
    std::size_t filledBins = 0;
    /** @brief FNV-1a over the bits of every point's angle, range and intensity. */
    std::uint64_t hash = 0;

    bool operator==(const ScanRecord &) const = default;
};

/**
 * @brief How the scans fill one LaserScan grid of the ROS node, summed over all scans.
 */
struct GridStats {
    /** @brief Requested cells: angle_increment = 360 deg / (cells - 1), as the SDK sets it for fixed resolution. */
    int cells = 0;
    /** @brief Bins the node actually allocates ((max - min) / increment + 1). */
    std::size_t bins = 0;
    std::size_t scans = 0;
    /** @brief Points with a valid range that land inside the grid. */
    std::size_t validPoints = 0;
    /** @brief Valid points that overwrote an earlier point of the same scan in the same bin. */
    std::size_t overwritten = 0;
    /** @brief Bins left without a point. */
    std::size_t emptyBins = 0;
    /** @brief Beams nav2 AMCL takes (every (bins - 1) / (max_beams - 1)-th bin). */
    std::size_t amclBeams = 0;
    /** @brief Of those, beams with a valid range (an empty bin counts as max range and is skipped). */
    std::size_t amclValidBeams = 0;
    /** @brief Sum over valid points of (cell angle - point angle), nearest cell (the node now), rad. */
    double errorRoundRad = 0.0;
    /** @brief The same for ceil() (the node before 2026-12-02), rad. */
    double errorCeilRad = 0.0;
    double absErrorRoundRad = 0.0;
    double absErrorCeilRad  = 0.0;
    /** @brief Thread CPU spent building the grid (allocation, fill, binning), nanoseconds. */
    std::uint64_t binningCpuNs = 0;
};

/**
 * @brief CPU used while scanning (from turnOn() to the end of the run).
 */
struct CpuStats {
    double wallS = 0.0;
    /** @brief Whole process, all threads. */
    double processS = 0.0;
    /** @brief The pseudo-terminal feeder (the fake lidar): not part of the driver. */
    double feederS = 0.0;
    /** @brief Calling thread inside doProcessSimple(). */
    double doProcessS = 0.0;
    /** @brief Calling thread building the grids (the node's share). */
    double binningS = 0.0;
};

/**
 * @brief Result of playing a recording through CYdLidar.
 */
struct ReplayResult {
    /** @brief Fixed size the SDK logged at start-up (measured or configured); -1 if it logged none. */
    int fixedSize = -1;
    bool initialized = false;
    bool turnedOn    = false;
    std::vector<ScanRecord> scans;
    std::vector<std::string> log;
    std::size_t bytesSent     = 0;
    std::size_t commandBytes  = 0;
    std::vector<GridStats> grids;
    CpuStats cpu;
};

/**
 * @brief Options of a replay run.
 */
struct ReplayOptions {
    std::filesystem::path recording;
    /** @brief Seconds of scanning after turnOn(); must be shorter than the recording. */
    double seconds = 20.0;
    /** @brief If set, every point of every scan is written here as CSV (scan, angle, range, intensity). */
    std::filesystem::path pointsCsv;
    /** @brief LidarPropFixedResolution; false hands out every point of the revolution. */
    bool fixedResolution = true;
    /** @brief LidarPropFixedSize: cells of the fixed-resolution scan; 0 lets the SDK measure them (legacy). */
    int fixedSize = 0;
    /** @brief Grids to evaluate each scan on (cell counts); empty evaluates none. */
    std::vector<int> grids;
    /** @brief nav2 AMCL max_beams (restocking_robo_navigation nav2_params.yaml). */
    int amclMaxBeams = 60;
};

/**
 * @brief Plays a recording through CYdLidar configured as the Restocking robot's X2
 *        (restocking_robo_navigation/config/lidar.yaml) and collects the scans.
 * @throw std::invalid_argument on a bad recording or options.
 */
ReplayResult runReplay(const ReplayOptions &options);

/**
 * @brief Sets the options the ROS node sets, with the values of the Restocking robot's lidar.yaml.
 * @param fixedSize LidarPropFixedSize; 0 = measured by the SDK (legacy).
 */
void configureRestockingX2(CYdLidar &lidar, const std::string &port, bool fixedResolution, int fixedSize);

/** @brief Writes a result as golden text. */
void writeGolden(std::ostream &out, const ReplayResult &result, const std::string &source);

/**
 * @brief Reads golden text.
 * @throw std::invalid_argument on a malformed file.
 */
ReplayResult readGolden(const std::filesystem::path &path);

/**
 * @brief How a replay compares with a golden run.
 */
struct GoldenComparison {
    bool        fixedSizeMatches = false;
    /** @brief Index in the golden scans of the first replayed scan; -1 if none matched. */
    long        firstGoldenIndex = -1;
    std::size_t matched          = 0;
    /** @brief Replayed scans before the first match (the replay started earlier than the golden run). */
    std::size_t leadingUnmatched = 0;
    /** @brief Golden scans jumped over (a replayed scan matched a later one). */
    std::size_t skipped          = 0;
    std::size_t mismatched       = 0;
    std::string firstMismatch;
};

/**
 * @brief Matches the replayed scans against the golden ones in order.
 *
 * The first scans after turnOn() depend on start-up timing: the replay may start some revolutions
 * earlier (leadingUnmatched) or later (firstGoldenIndex > 0) than the golden run. From the first match
 * on, each scan must match the next golden scan, at most a few later.
 */
GoldenComparison compareWithGolden(const ReplayResult &replay, const ReplayResult &golden);

}  // namespace ydlidar::test
