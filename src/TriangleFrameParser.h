#pragma once
/**
 * @file TriangleFrameParser.h
 * @brief Scan frames of the YDLidar triangle protocol (X2, X4, S2, G4, Tmini, SCL...; also the TG serial TOF
 *        lidars that share the frame) from bytes to node_info, without any input/output.
 *
 * A frame: AA 55, CT (bit 0 = ring start, bits 1..7 = scan frequency * 10 on a ring start), sample count, first
 * and last sample angle (bit 0 = check bit, value << 1, 1/64 deg), XOR checksum, then the samples: 2 bytes
 * (distance) without intensity, 3 (intensity byte + distance) with it, 4 (16-bit intensity + distance) on a TOF
 * lidar with intensity. AA 66 starts an 8-byte time stamp packet instead. A5 5A at the place of a frame header is
 * the lidar answering a command.
 *
 * YDlidarDriver used to parse this byte by byte into some twenty member fields; this class is that parser,
 * taken apart from the serial port, with the same output node for node (the replay goldens check it bit for bit).
 */
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include <core/common/ydlidar_def.h>
#include <core/common/ydlidar_protocol.h>

namespace ydlidar {

/**
 * @brief What the layout and the decoding of a frame depend on. Fixed while scanning.
 */
struct TriangleFrameFormat {
  /// Samples carry intensity (3 bytes; 4 on a TOF lidar), else 2 bytes of distance.
  bool intensities = false;
  /// 8: the intensity is the sample's intensity byte; otherwise 10 bits, the top two from the distance's low bits.
  int intensityBit = 10;
  /// LidarTypeID (TYPE_TRIANGLE, TYPE_TOF, TYPE_SCL...).
  int lidarType = TYPE_TRIANGLE;
  /// DriverInterface::YDLIDAR_* model code: selects the angle correction.
  int model = 0;
};

/**
 * @brief One decoded frame.
 */
struct TriangleFrame {
  /// Nodes of the frame, count of them valid.
  std::array<node_info, TRI_PACKMAXNODES> nodes{};
  /// Samples in the frame.
  std::size_t count = 0;
  /// The frame starts a revolution (CT bit 0).
  bool ringStart = false;
  /// The checksum matched. A frame that failed still yields its nodes, unsynced, at distance 0.
  bool checksumOk = false;
  /// Checksum carried by the frame.
  std::uint16_t checksumReceived = 0;
  /// Checksum computed over the frame.
  std::uint16_t checksumComputed = 0;
  /// Nodes with a distance (not 0); the driver's laser-alive count.
  int rangedNodes = 0;

  /**
   * @brief The valid nodes.
   */
  std::span<const node_info> view(void) const {
    return {nodes.data(), count};
  }
};

/**
 * @brief Incremental parser: bytes in (any split), frames out.
 *
 * Feed it at most bytesWanted() bytes at a time and it never reads past the frame being assembled, so a command
 * answer that follows the scan data stays in the port for whoever waits for it. Larger inputs are fine too:
 * push() then stops after a frame and reports how much it took.
 */
class TriangleFrameParser {
 public:
  static constexpr std::size_t HEADER_SIZE = TRI_PACKHEADSIZE;
  static constexpr std::size_t MAX_NODES = TRI_PACKMAXNODES;
  static constexpr std::size_t MAX_SAMPLE_BYTES = 4;
  static constexpr std::size_t MAX_FRAME_SIZE = HEADER_SIZE + MAX_NODES * MAX_SAMPLE_BYTES;
  static constexpr std::size_t STAMP_SIZE = SIZE_STAMPPACKAGE;

  /**
   * @brief What one push() saw besides frames: things the driver logs or turns into its error state.
   */
  struct PushResult {
    /// Bytes of the input taken: all of them, unless a frame was completed before the end.
    std::size_t consumed = 0;
    /// frame() holds a frame completed by this push.
    bool frameReady = false;
    /// A5 5A where a frame header was expected: the lidar answered a command (driver: BlockError).
    bool commandAnswerSeen = false;
    /// AA 55: a frame header (driver: leaves BlockError).
    bool frameHeaderSeen = false;
    /// Frame headers dropped for a bad byte (second sync byte, angle check bits); resync follows.
    int headerErrors = 0;
    /// Sample count of the last header dropped for announcing more than MAX_NODES samples; 0 if none.
    int oversizedCount = 0;
    /// Time stamp packets dropped for a bad checksum.
    int stampChecksumErrors = 0;
    /// Checksum carried by the last dropped stamp packet.
    std::uint8_t stampChecksumReceived = 0;
    /// Checksum computed over the last dropped stamp packet.
    std::uint8_t stampChecksumComputed = 0;
  };

  TriangleFrameParser(void);

  /**
   * @brief Parser for the given format, from a clean state.
   */
  explicit TriangleFrameParser(const TriangleFrameFormat &format);

  /**
   * @brief Sets the format and starts from a clean state (reset()).
   *
   * Sample layout: 4 bytes on a TOF lidar with intensity, 3 on any other with intensity, 2 without.
   */
  void configure(const TriangleFrameFormat &format);

  /**
   * @brief Drops the frame being assembled and what carries over between frames (sample interval of the last
   *        frame, packet index, packet error, scan frequency, device time stamp): as after construction.
   */
  void reset(void);

  /**
   * @brief Drops only the frame being assembled, e.g. after a read timeout: its rest will never come.
   */
  void dropPartial(void);

  /**
   * @brief Bytes still missing from the frame (or stamp packet) being assembled; never more than that.
   */
  std::size_t bytesWanted(void) const;

  /**
   * @brief Takes bytes until they run out or a frame is complete.
   * @param bytes Input; any split of the stream works.
   * @param hostStampNs Host time, ns: the stamp of the nodes of a frame this push completes, unless the lidar
   *        sends stamps of its own (AA 66).
   */
  PushResult push(std::span<const std::uint8_t> bytes, std::uint64_t hostStampNs);

  /**
   * @brief The last completed frame; valid until the next push() completes another.
   */
  const TriangleFrame &frame(void) const;

 private:
  enum class Phase {
    Header,
    Samples,
    Stamp
  };

  enum class AngleCorrection {
    None,
    Octave,
    Scl,
    Triangle
  };

  void acceptHeaderByte(std::uint8_t byte, PushResult &result);
  void trackCommandAnswer(std::uint8_t byte, PushResult &result);
  void rejectHeader(PushResult &result);
  void startSamples(void);
  void finishStamp(PushResult &result);
  void finishFrame(std::uint64_t hostStampNs);
  std::uint16_t computeChecksum(void) const;
  void decodeNode(std::size_t index, bool checksumOk, std::uint64_t hostStampNs, node_info &node);
  std::int32_t correctionFor(std::uint16_t dist) const;
  std::uint16_t rawWord(std::size_t offset) const;

  // Format
  TriangleFrameFormat _format;
  std::size_t _sampleBytes = 2;
  bool _intensityByteSamples = false;
  bool _tofSamples = false;
  bool _triangleType = true;
  AngleCorrection _correction = AngleCorrection::Triangle;

  // Frame being assembled
  Phase _phase = Phase::Header;
  std::size_t _pos = 0;
  std::size_t _frameSize = HEADER_SIZE;
  std::array<std::uint8_t, MAX_FRAME_SIZE> _raw{};
  std::array<std::uint8_t, STAMP_SIZE> _stamp{};
  int _commandAnswerBytes = 0;
  std::uint16_t _firstAngle = 0;
  float _interval = 0.0F;

  // Carried over between frames
  float _lastInterval = 0.0F;
  int _packageIndex = 0;
  bool _packageError = false;
  std::uint8_t _scanFrequency = 0;
  std::uint64_t _deviceStampNs = 0;

  TriangleFrame _frame;
};

}  // namespace ydlidar
