/**
 * @file test_replay.cpp
 * @brief Plays the recorded X2 stream through CYdLidar and compares the scans with the golden run.
 */
#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <string>

#include "CYdLidar.h"
#include "Recording.h"
#include "Replay.h"

namespace {

const std::filesystem::path DATA_DIR   = YDLIDAR_TEST_DATA_DIR;
const std::filesystem::path GOLDEN_DIR = YDLIDAR_TEST_GOLDEN_DIR;

}  // namespace

TEST(Recording, LoadsTheX2Recording) {
    const ydlidar::test::Recording recording(DATA_DIR / "x2_static_60s.ydlr");
    EXPECT_EQ(recording.baudrate(), 115200U);
    EXPECT_EQ(recording.chunks().size(), 5272U);
    EXPECT_EQ(recording.totalBytes(), 412072U);
}

TEST(Recording, RejectsAMissingFile) {
    EXPECT_THROW(ydlidar::test::Recording(DATA_DIR / "missing.ydlr"), std::invalid_argument);
}

TEST(Golden, RoundTripsExactly) {
    ydlidar::test::ReplayResult result;
    result.fixedSize = 270;
    result.scans.push_back({274, 270, 0.0233733654F, -3.14159274F, 3.14159274F, 270, 221, 217, 0xD569C0D1F09D2CB0ULL});
    result.scans.push_back({275, 270, 1e-7F, -0.0F, 0.5F, 1, 0, 0, 0ULL});

    const auto path = std::filesystem::temp_directory_path() / "ydlidar_golden_roundtrip.golden";

    {
        std::ofstream out(path);
        ydlidar::test::writeGolden(out, result, "round trip");
    }

    const auto read = ydlidar::test::readGolden(path);
    std::filesystem::remove(path);
    EXPECT_EQ(read.fixedSize, result.fixedSize);
    EXPECT_EQ(read.scans, result.scans);
}

namespace {

/**
 * @brief Plays `seconds` of the 60 s X2 recording with the given fixed size and checks it against a golden run.
 */
ydlidar::test::ReplayResult replayAgainstGolden(int fixedSize, double seconds, const std::string &golden) {
    ydlidar::test::ReplayOptions options;
    options.recording = DATA_DIR / "x2_static_60s.ydlr";
    options.seconds   = seconds;
    options.fixedSize = fixedSize;

    const auto replay   = ydlidar::test::runReplay(options);
    const auto expected = ydlidar::test::readGolden(GOLDEN_DIR / golden);

    EXPECT_TRUE(replay.initialized);
    EXPECT_TRUE(replay.turnedOn);
    EXPECT_GT(replay.scans.size(), static_cast<std::size_t>(seconds * 10.0));

    const auto comparison = ydlidar::test::compareWithGolden(replay, expected);
    EXPECT_TRUE(comparison.fixedSizeMatches) << "replay " << replay.fixedSize << " golden " << expected.fixedSize;
    EXPECT_GE(comparison.firstGoldenIndex, 0);
    EXPECT_LE(comparison.leadingUnmatched, 10U) << "the replay started over a second earlier than the golden run";
    EXPECT_GT(comparison.matched, replay.scans.size() - 11);
    EXPECT_EQ(comparison.mismatched, 0U) << comparison.firstMismatch;
    EXPECT_LE(comparison.skipped, 2U);
    return replay;
}

}  // namespace

TEST(Replay, LegacyMeasuredSizeIsUnchanged) {
    // fixed_size 0: the SDK measures the grid at start-up and trims the revolution to it (270 here).
    const auto replay = replayAgainstGolden(0, 10.0, "x2_static_60s_legacy.golden");
    EXPECT_EQ(replay.fixedSize, 270);
}

TEST(Replay, ConfiguredSizeKeepsEveryPoint) {
    const auto replay = replayAgainstGolden(290, 20.0, "x2_static_60s_fixed290.golden");
    EXPECT_EQ(replay.fixedSize, 290);

    for (const auto &scan : replay.scans) {
        EXPECT_EQ(scan.points, static_cast<std::size_t>(scan.size)) << "a point was trimmed or padded";
        EXPECT_EQ(scan.bins, 290U);
    }
}

TEST(FixedSize, RejectsAGridOfOneCell) {
    CYdLidar lidar;
    int      cells = 1;
    EXPECT_FALSE(lidar.setlidaropt(LidarPropFixedSize, &cells, sizeof(int)));
    cells = -5;
    EXPECT_FALSE(lidar.setlidaropt(LidarPropFixedSize, &cells, sizeof(int)));
    cells = 290;
    EXPECT_TRUE(lidar.setlidaropt(LidarPropFixedSize, &cells, sizeof(int)));

    int read = 0;
    EXPECT_TRUE(lidar.getlidaropt(LidarPropFixedSize, &read, sizeof(int)));
    EXPECT_EQ(read, 290);
}
