/**
 * @file test_triangle_frame_parser.cpp
 * @brief TriangleFrameParser on byte arrays: layouts, checksum, resync, stamps, splits of the stream.
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <span>
#include <vector>

#include "Recording.h"
#include "TriangleFrameParser.h"

using ydlidar::TriangleFrame;
using ydlidar::TriangleFrameFormat;
using ydlidar::TriangleFrameParser;

namespace {

using Bytes = std::vector<std::uint8_t>;

constexpr std::uint64_t HOST_STAMP = 123456789ULL;

/**
 * @brief One sample as the lidar sends it.
 */
struct Sample {
  std::uint16_t dist = 0;
  std::uint16_t quality = 0;
};

enum class Layout {
  Distance,
  IntensityByte,
  Tof
};

void putWord(Bytes &out, std::uint16_t value) {
  out.push_back(static_cast<std::uint8_t>(value & 0xFF));
  out.push_back(static_cast<std::uint8_t>(value >> 8));
}

/**
 * @brief A frame with a correct checksum (computed here independently of the parser).
 * @param ct CT byte (bit 0 = ring start).
 * @param first64 First sample angle, 1/64 deg.
 * @param last64 Last sample angle, 1/64 deg.
 */
Bytes makeFrame(std::uint8_t ct, std::uint16_t first64, std::uint16_t last64, const std::vector<Sample> &samples,
                Layout layout = Layout::Distance) {
  const std::uint16_t firstRaw = static_cast<std::uint16_t>((first64 << 1) | 1);
  const std::uint16_t lastRaw = static_cast<std::uint16_t>((last64 << 1) | 1);
  const std::uint16_t ctCount = static_cast<std::uint16_t>(ct | (samples.size() << 8));
  std::uint16_t checksum = 0x55AA ^ firstRaw ^ ctCount ^ lastRaw;
  Bytes body;

  for (const Sample &sample : samples) {
    if (layout == Layout::Distance) {
      putWord(body, sample.dist);
      checksum ^= sample.dist;
    } else if (layout == Layout::IntensityByte) {
      body.push_back(static_cast<std::uint8_t>(sample.quality));
      putWord(body, sample.dist);
      checksum ^= static_cast<std::uint8_t>(sample.quality);
      checksum ^= sample.dist;
    } else {
      putWord(body, sample.quality);
      putWord(body, sample.dist);
      checksum ^= sample.quality;
      checksum ^= sample.dist;
    }
  }

  Bytes frame = {0xAA, 0x55, ct, static_cast<std::uint8_t>(samples.size())};
  putWord(frame, firstRaw);
  putWord(frame, lastRaw);
  putWord(frame, checksum);
  frame.insert(frame.end(), body.begin(), body.end());
  return frame;
}

/**
 * @brief AA 66 time stamp packet.
 */
Bytes makeStamp(std::uint32_t ms, bool goodChecksum = true) {
  Bytes packet = {0xAA, 0x66, 0x00, static_cast<std::uint8_t>(ms), static_cast<std::uint8_t>(ms >> 8),
                  static_cast<std::uint8_t>(ms >> 16), static_cast<std::uint8_t>(ms >> 24), 0x00};
  std::uint8_t checksum = 0;

  for (std::size_t i = 0; i < packet.size(); ++i) {
    if (i != 2) {
      checksum ^= packet[i];
    }
  }

  packet[2] = goodChecksum ? checksum : static_cast<std::uint8_t>(checksum ^ 0x01);
  return packet;
}

Bytes concat(std::initializer_list<Bytes> parts) {
  Bytes out;

  for (const Bytes &part : parts) {
    out.insert(out.end(), part.begin(), part.end());
  }

  return out;
}

/**
 * @brief Pushes all bytes, collecting every completed frame and OR-ing the notices.
 */
struct Collected {
  std::vector<TriangleFrame> frames;
  TriangleFrameParser::PushResult notices;
};

Collected pushAll(TriangleFrameParser &parser, std::span<const std::uint8_t> bytes, std::size_t chunk = 0) {
  Collected out;
  std::size_t at = 0;

  while (at < bytes.size()) {
    const std::size_t size = chunk == 0 ? bytes.size() - at : std::min(chunk, bytes.size() - at);
    const auto result = parser.push(bytes.subspan(at, size), HOST_STAMP);
    at += result.consumed;
    out.notices.commandAnswerSeen |= result.commandAnswerSeen;
    out.notices.frameHeaderSeen |= result.frameHeaderSeen;
    out.notices.headerErrors += result.headerErrors;
    out.notices.stampChecksumErrors += result.stampChecksumErrors;

    if (result.oversizedCount > 0) {
      out.notices.oversizedCount = result.oversizedCount;
    }

    if (result.frameReady) {
      out.frames.push_back(parser.frame());
    }
  }

  return out;
}

std::uint16_t angleOf(const node_info &node) {
  return static_cast<std::uint16_t>(node.angle >> LIDAR_RESP_ANGLE_SHIFT);
}

}  // namespace

TEST(TriangleFrameParser, DecodesDistanceSamples) {
  TriangleFrameParser parser;
  const Bytes frame = makeFrame(0x00, 10 * 64, 12 * 64, {{1000}, {0}, {2001}});
  const auto collected = pushAll(parser, frame);

  ASSERT_EQ(collected.frames.size(), 1U);
  const TriangleFrame &out = collected.frames[0];
  ASSERT_EQ(out.count, 3U);
  EXPECT_TRUE(out.checksumOk);
  EXPECT_FALSE(out.ringStart);
  EXPECT_EQ(out.rangedNodes, 2);

  EXPECT_EQ(out.nodes[0].dist, 1000);
  EXPECT_EQ(out.nodes[1].dist, 0);
  EXPECT_EQ(out.nodes[2].dist, 2001);
  // Triangle quality without intensity: the distance's two low bits under 0xfc, shifted.
  EXPECT_EQ(out.nodes[0].qual, (0xfc | (1000 & 3)) << 2);
  EXPECT_EQ(out.nodes[2].qual, (0xfc | (2001 & 3)) << 2);

  // Sample 1 has no distance, so no parallax correction: first + interval exactly.
  EXPECT_EQ(angleOf(out.nodes[1]), 11 * 64);
  EXPECT_EQ(out.nodes[1].angle & LIDAR_RESP_CHECKBIT, LIDAR_RESP_CHECKBIT);
  // Samples with a distance get the parallax correction: dist 1000 = 250 mm, beyond the optics' 155.3 mm, so it is
  // negative here: atan(21.8 * (155.3 - 250) / 155.3 / 250) = -3.04 deg = -194 in 1/64 deg.
  EXPECT_EQ(angleOf(out.nodes[0]), 10 * 64 - 194);

  for (const node_info &node : out.view()) {
    EXPECT_EQ(node.sync, NODE_UNSYNC);
    EXPECT_EQ(node.stamp, HOST_STAMP);
    EXPECT_EQ(node.error, 0);
  }

  // First packet after start: index 1, the rest of the packet unindexed.
  EXPECT_EQ(out.nodes[0].index, 1);
  EXPECT_EQ(out.nodes[1].index, 255);
}

TEST(TriangleFrameParser, RingStartCarriesTheScanFrequency) {
  TriangleFrameParser parser;
  const std::uint8_t ct = static_cast<std::uint8_t>((108 << 1) | CT_RingStart);
  const Bytes stream = concat({makeFrame(ct, 0, 0, {{500}}), makeFrame(0x00, 5 * 64, 9 * 64, {{0}, {700}})});
  const auto collected = pushAll(parser, stream);

  ASSERT_EQ(collected.frames.size(), 2U);
  EXPECT_TRUE(collected.frames[0].ringStart);
  EXPECT_EQ(collected.frames[0].nodes[0].sync, NODE_SYNC);
  EXPECT_EQ(collected.frames[0].nodes[0].scanFreq, 108);
  EXPECT_EQ(collected.frames[0].nodes[0].index, 0);
  EXPECT_EQ(collected.frames[1].nodes[1].scanFreq, 108);
  EXPECT_EQ(collected.frames[1].nodes[0].index, 1);
}

TEST(TriangleFrameParser, BadChecksumLatchesThePacketErrorUntilAGoodRingStart) {
  TriangleFrameParser parser;
  Bytes broken = makeFrame(0x00, 64, 3 * 64, {{900}, {950}});
  broken[11] ^= 0x10;
  const Bytes stream = concat({broken, makeFrame(0x00, 4 * 64, 6 * 64, {{900}, {950}}),
                               makeFrame(CT_RingStart, 0, 0, {{800}}), makeFrame(0x00, 64, 3 * 64, {{900}, {950}})});
  const auto collected = pushAll(parser, stream);
  ASSERT_EQ(collected.frames.size(), 4U);

  const TriangleFrame &bad = collected.frames[0];
  EXPECT_FALSE(bad.checksumOk);
  EXPECT_NE(bad.checksumComputed, bad.checksumReceived);
  EXPECT_EQ(bad.rangedNodes, 0);

  for (const node_info &node : bad.view()) {
    EXPECT_EQ(node.sync, NODE_UNSYNC);
    EXPECT_EQ(node.dist, 0);
    EXPECT_EQ(node.angle, LIDAR_RESP_CHECKBIT);
    EXPECT_EQ(node.error, 1);
  }

  // A good packet after it still carries the error...
  EXPECT_TRUE(collected.frames[1].checksumOk);
  EXPECT_EQ(collected.frames[1].nodes[0].error, 1);
  EXPECT_EQ(collected.frames[1].nodes[0].index, 255);
  EXPECT_EQ(collected.frames[1].nodes[0].dist, 900);
  // ...until a good ring start clears it.
  EXPECT_EQ(collected.frames[3].nodes[0].error, 0);
  EXPECT_EQ(collected.frames[3].nodes[0].index, 1);
}

TEST(TriangleFrameParser, ResynchronisesOnRepeatedAndBadSyncBytes) {
  TriangleFrameParser parser;
  const Bytes good = makeFrame(0x00, 64, 2 * 64, {{1200}, {1300}});
  // Garbage, AA AA 55 (the second AA starts the header), then AA 12 (bad second sync byte) before a good frame.
  const Bytes stream = concat({{0x01, 0x02, 0xAA}, good, {0xAA, 0x12}, good});
  const auto collected = pushAll(parser, stream);

  ASSERT_EQ(collected.frames.size(), 2U);
  EXPECT_EQ(collected.notices.headerErrors, 1);
  EXPECT_EQ(collected.frames[0].nodes[0].error, 0);
  // The rejected header latched the packet error.
  EXPECT_EQ(collected.frames[1].nodes[0].error, 1);
  EXPECT_EQ(collected.frames[1].nodes[1].dist, 1300);
}

TEST(TriangleFrameParser, RejectsAHeaderWithoutAngleCheckBit) {
  TriangleFrameParser parser;
  Bytes noCheckBit = makeFrame(0x00, 64, 2 * 64, {{1200}});
  noCheckBit[4] &= 0xFE;
  const auto collected = pushAll(parser, concat({noCheckBit, makeFrame(0x00, 64, 2 * 64, {{1200}})}));

  ASSERT_EQ(collected.frames.size(), 1U);
  EXPECT_EQ(collected.notices.headerErrors, 1);
}

TEST(TriangleFrameParser, DropsAHeaderAnnouncingTooManySamples) {
  TriangleFrameParser parser;
  const Bytes stream = concat({{0xAA, 0x55, 0x00, 0x81}, makeFrame(0x00, 64, 2 * 64, {{1200}})});
  const auto collected = pushAll(parser, stream);

  ASSERT_EQ(collected.frames.size(), 1U);
  EXPECT_EQ(collected.notices.oversizedCount, 0x81);
  EXPECT_EQ(collected.notices.headerErrors, 0);
}

TEST(TriangleFrameParser, ReportsACommandAnswerAndTheNextFrameHeader) {
  TriangleFrameParser parser;
  const auto answer = parser.push(Bytes{0xA5, 0x00, 0x5A}, HOST_STAMP);
  EXPECT_TRUE(answer.commandAnswerSeen);
  EXPECT_FALSE(answer.frameHeaderSeen);

  const auto frame = parser.push(makeFrame(0x00, 64, 64, {{1}}), HOST_STAMP);
  EXPECT_TRUE(frame.frameHeaderSeen);
  EXPECT_FALSE(frame.commandAnswerSeen);
  EXPECT_TRUE(frame.frameReady);
}

TEST(TriangleFrameParser, DeviceStampReplacesTheHostStamp) {
  TriangleFrameParser parser;
  const auto badStamp = pushAll(parser, concat({makeStamp(42, false), makeFrame(0x00, 64, 64, {{10}})}));
  ASSERT_EQ(badStamp.frames.size(), 1U);
  EXPECT_EQ(badStamp.notices.stampChecksumErrors, 1);
  EXPECT_EQ(badStamp.frames[0].nodes[0].stamp, HOST_STAMP);

  const auto goodStamp = pushAll(parser, concat({makeStamp(42), makeFrame(0x00, 64, 64, {{10}})}));
  ASSERT_EQ(goodStamp.frames.size(), 1U);
  EXPECT_EQ(goodStamp.notices.stampChecksumErrors, 0);
  EXPECT_EQ(goodStamp.frames[0].nodes[0].stamp, 42ULL * 1000000ULL);
}

TEST(TriangleFrameParser, DecodesIntensityLayouts) {
  // 3 bytes, 10-bit intensity: the distance's two low bits are the intensity's top bits.
  TriangleFrameParser tenBit(TriangleFrameFormat{.intensities = true, .intensityBit = 10});
  const auto ten = pushAll(tenBit, makeFrame(0x00, 64, 64, {{0x1003, 0x7F}}, Layout::IntensityByte));
  ASSERT_EQ(ten.frames.size(), 1U);
  EXPECT_TRUE(ten.frames[0].checksumOk);
  EXPECT_EQ(ten.frames[0].nodes[0].qual, (3 << 8) | 0x7F);
  EXPECT_EQ(ten.frames[0].nodes[0].dist, 0x1000);
  EXPECT_EQ(ten.frames[0].nodes[0].is, 3);

  // 3 bytes, 8-bit intensity.
  TriangleFrameParser eightBit(TriangleFrameFormat{.intensities = true, .intensityBit = 8});
  const auto eight = pushAll(eightBit, makeFrame(0x00, 64, 64, {{0x1003, 0x7F}}, Layout::IntensityByte));
  ASSERT_EQ(eight.frames.size(), 1U);
  EXPECT_EQ(eight.frames[0].nodes[0].qual, 0x7F);

  // 4 bytes on a TOF lidar: 16-bit intensity, full distance, no parallax correction.
  TriangleFrameParser tof(TriangleFrameFormat{.intensities = true, .lidarType = TYPE_TOF});
  const auto tofFrames = pushAll(tof, makeFrame(0x00, 64, 64, {{0x1003, 0x0456}}, Layout::Tof));
  ASSERT_EQ(tofFrames.frames.size(), 1U);
  EXPECT_TRUE(tofFrames.frames[0].checksumOk);
  EXPECT_EQ(tofFrames.frames[0].nodes[0].qual, 0x0456);
  EXPECT_EQ(tofFrames.frames[0].nodes[0].dist, 0x1003);
  EXPECT_EQ(angleOf(tofFrames.frames[0].nodes[0]), 64);
}

TEST(TriangleFrameParser, FrameAcrossZeroDegrees) {
  TriangleFrameParser parser;
  const auto collected = pushAll(parser, makeFrame(0x00, 350 * 64, 10 * 64, {{0}, {0}, {0}}));

  ASSERT_EQ(collected.frames.size(), 1U);
  EXPECT_EQ(angleOf(collected.frames[0].nodes[0]), 350 * 64);
  // Exactly 360 deg stays 360 (only > 360 wraps), as the old driver did.
  EXPECT_EQ(angleOf(collected.frames[0].nodes[1]), 360 * 64);
  EXPECT_EQ(angleOf(collected.frames[0].nodes[2]), 10 * 64);
}

TEST(TriangleFrameParser, AFrameWithoutSamplesIsComplete) {
  TriangleFrameParser parser;
  const auto collected = pushAll(parser, makeFrame(CT_RingStart, 0, 0, {}));

  ASSERT_EQ(collected.frames.size(), 1U);
  EXPECT_EQ(collected.frames[0].count, 0U);
}

TEST(TriangleFrameParser, BytesWantedNeverReadsPastAFrame) {
  TriangleFrameParser parser;
  const Bytes stream = concat({makeFrame(0x00, 64, 3 * 64, {{1}, {2}, {3}}), makeStamp(7), makeFrame(0x00, 64, 64, {{4}})});
  std::size_t at = 0;
  int frames = 0;

  while (at < stream.size()) {
    const std::size_t wanted = parser.bytesWanted();
    ASSERT_GT(wanted, 0U);
    ASSERT_LE(at + wanted, stream.size()) << "the parser asked for bytes past the end of the stream";
    const auto result = parser.push(std::span<const std::uint8_t>(stream).subspan(at, wanted), HOST_STAMP);
    ASSERT_EQ(result.consumed, wanted);
    at += wanted;
    frames += result.frameReady ? 1 : 0;
  }

  EXPECT_EQ(frames, 2);
  EXPECT_EQ(parser.bytesWanted(), TriangleFrameParser::HEADER_SIZE);
}

TEST(TriangleFrameParser, DropPartialForgetsTheFrameBeingAssembled) {
  TriangleFrameParser parser;
  const Bytes frame = makeFrame(0x00, 64, 64, {{5}, {6}});
  parser.push(std::span<const std::uint8_t>(frame).first(12), HOST_STAMP);
  parser.dropPartial();
  EXPECT_EQ(parser.bytesWanted(), TriangleFrameParser::HEADER_SIZE);

  const auto collected = pushAll(parser, frame);
  ASSERT_EQ(collected.frames.size(), 1U);
  EXPECT_EQ(collected.frames[0].nodes[1].dist, 6);
}

TEST(TriangleFrameParser, RecordedX2StreamDecodesTheSameInAnySplit) {
  // The Restocking X2 recording: as the port delivered it, then byte by byte, then in 7-byte pieces.
  const ydlidar::test::Recording recording(std::filesystem::path(YDLIDAR_TEST_DATA_DIR) / "x2_static_60s.ydlr");
  Bytes stream;

  for (const auto &chunk : recording.chunks()) {
    stream.insert(stream.end(), chunk.bytes.begin(), chunk.bytes.end());
  }

  TriangleFrameParser whole;
  Collected byChunks;

  for (const auto &chunk : recording.chunks()) {
    Collected part = pushAll(whole, chunk.bytes);
    byChunks.frames.insert(byChunks.frames.end(), part.frames.begin(), part.frames.end());
  }

  TriangleFrameParser single;
  TriangleFrameParser seven;
  const Collected byByte = pushAll(single, stream, 1);
  const Collected bySeven = pushAll(seven, stream, 7);

  // ~55 s at 10.9 Hz, 3000 samples/s in frames of up to 40.
  ASSERT_GT(byChunks.frames.size(), 4000U);
  ASSERT_EQ(byByte.frames.size(), byChunks.frames.size());
  ASSERT_EQ(bySeven.frames.size(), byChunks.frames.size());

  std::size_t badChecksums = 0;

  for (std::size_t i = 0; i < byChunks.frames.size(); ++i) {
    const TriangleFrame &a = byChunks.frames[i];
    ASSERT_EQ(a.count, byByte.frames[i].count) << "frame " << i;
    ASSERT_EQ(a.count, bySeven.frames[i].count) << "frame " << i;
    ASSERT_EQ(std::memcmp(a.nodes.data(), byByte.frames[i].nodes.data(), a.count * sizeof(node_info)), 0) << i;
    ASSERT_EQ(std::memcmp(a.nodes.data(), bySeven.frames[i].nodes.data(), a.count * sizeof(node_info)), 0) << i;
    badChecksums += a.checksumOk ? 0 : 1;
  }

  EXPECT_EQ(badChecksums, 0U);
}
