/**
 * @file TriangleFrameParser.cpp
 * @brief Scan frames of the YDLidar triangle protocol, see TriangleFrameParser.h.
 *
 * The arithmetic (types, order of operations, constants) is the old YDlidarDriver's on purpose: the angles must
 * come out bit for bit the same. Do not "clean up" the float expressions without regenerating the replay goldens.
 */
#include "TriangleFrameParser.h"

#include <algorithm>
#include <cmath>
#include <numbers>

#include "core/common/ydlidar_help.h"

namespace ydlidar {

using core::common::isOctaveLidar;
using core::common::isR3Lidar;
using core::common::isSCLLidar;
using core::common::isSCLLidar2;
using core::common::isTminiLidar;
using core::common::isTOFLidar;
using core::common::isTriangleLidar;

namespace {

/// Full circle in the 1/64 deg units of the frame angles.
constexpr int CIRCLE_64 = 23040;

}  // namespace

TriangleFrameParser::TriangleFrameParser(void) {
  configure(TriangleFrameFormat{});
}

TriangleFrameParser::TriangleFrameParser(const TriangleFrameFormat &format) {
  configure(format);
}

void TriangleFrameParser::configure(const TriangleFrameFormat &format) {
  _format = format;
  _triangleType = isTriangleLidar(format.lidarType);
  _tofSamples = format.intensities && isTOFLidar(format.lidarType);
  _intensityByteSamples = format.intensities && !_tofSamples;
  _sampleBytes = _tofSamples ? 4 : (_intensityByteSamples ? 3 : 2);

  if (isOctaveLidar(format.model)) {
    _correction = AngleCorrection::Octave;
  } else if (isSCLLidar(format.lidarType) || isSCLLidar2(format.model)) {
    _correction = AngleCorrection::Scl;
  } else if (_triangleType && !isTminiLidar(format.model) && !isR3Lidar(format.model)) {
    _correction = AngleCorrection::Triangle;
  } else {
    _correction = AngleCorrection::None;
  }

  reset();
}

void TriangleFrameParser::reset(void) {
  dropPartial();
  _lastInterval = 0.0F;
  _packageIndex = 0;
  _packageError = false;
  _scanFrequency = 0;
  _deviceStampNs = 0;
  _frame = TriangleFrame{};
}

void TriangleFrameParser::dropPartial(void) {
  _phase = Phase::Header;
  _pos = 0;
  _frameSize = HEADER_SIZE;
  _commandAnswerBytes = 0;
}

std::size_t TriangleFrameParser::bytesWanted(void) const {
  switch (_phase) {
    case Phase::Header:
      return HEADER_SIZE - _pos;

    case Phase::Samples:
      return _frameSize - _pos;

    case Phase::Stamp:
      return STAMP_SIZE - _pos;
  }

  return 0;
}

const TriangleFrame &TriangleFrameParser::frame(void) const {
  return _frame;
}

TriangleFrameParser::PushResult TriangleFrameParser::push(std::span<const std::uint8_t> bytes,
                                                          std::uint64_t hostStampNs) {
  PushResult result;
  std::size_t at = 0;

  while (at < bytes.size()) {
    if (_phase == Phase::Samples) {
      const std::size_t take = std::min(_frameSize - _pos, bytes.size() - at);
      std::copy_n(bytes.begin() + at, take, _raw.begin() + _pos);
      _pos += take;
      at += take;
    } else if (_phase == Phase::Stamp) {
      _stamp[_pos++] = bytes[at++];

      if (_pos == STAMP_SIZE) {
        finishStamp(result);
      }

      continue;
    } else {
      acceptHeaderByte(bytes[at++], result);
    }

    if (_phase == Phase::Samples && _pos == _frameSize) {
      finishFrame(hostStampNs);
      result.frameReady = true;
      break;
    }
  }

  result.consumed = at;
  return result;
}

void TriangleFrameParser::acceptHeaderByte(std::uint8_t byte, PushResult &result) {
  switch (_pos) {
    case 0:
      if (byte != PH1) {
        trackCommandAnswer(byte, result);
        return;
      }

      break;

    case 1:
      if (byte == PH2) {
        result.frameHeaderSeen = true;
        break;
      }

      // AA AA: the second one may start the header.
      if (byte == PH1) {
        return;
      }

      if (byte == PH3) {
        _stamp[0] = PH1;
        _stamp[1] = PH3;
        _phase = Phase::Stamp;
        _pos = 2;
        return;
      }

      rejectHeader(result);
      return;

    case 3:
      if (byte > MAX_NODES) {
        result.oversizedCount = byte;
        _pos = 0;
        return;
      }

      break;

    case 4:
    case 6:
      if (!(byte & LIDAR_RESP_CHECKBIT)) {
        rejectHeader(result);
        return;
      }

      break;

    default:
      break;
  }

  _raw[_pos++] = byte;

  if (_pos == HEADER_SIZE) {
    startSamples();
  }
}

void TriangleFrameParser::trackCommandAnswer(std::uint8_t byte, PushResult &result) {
  // A5 then (any bytes later, before the next frame header) 5A, as the old driver's checkBlockStatus.
  if (_commandAnswerBytes == 0) {
    if (byte == LIDAR_ANS_SYNC_BYTE1) {
      _commandAnswerBytes = 1;
    }

    return;
  }

  if (byte == LIDAR_ANS_SYNC_BYTE2) {
    result.commandAnswerSeen = true;
    _commandAnswerBytes = 0;
  }
}

void TriangleFrameParser::rejectHeader(PushResult &result) {
  _packageError = true;
  ++result.headerErrors;
  _pos = 0;
}

void TriangleFrameParser::startSamples(void) {
  const std::uint8_t ct = _raw[2];
  const std::uint8_t count = _raw[3];
  _firstAngle = static_cast<std::uint16_t>(rawWord(4) >> 1);
  const std::uint16_t lastAngle = static_cast<std::uint16_t>(rawWord(6) >> 1);

  if ((ct & 0x01) == CT_RingStart) {
    _scanFrequency = static_cast<std::uint8_t>((ct & 0xFE) >> 1);
  }

  // Interval between samples, 1/64 deg; a frame across 0 deg is accepted only from the last quarter into the first,
  // anything else across 0 takes the last frame's interval.
  if (count == 1) {
    _interval = 0;
  } else if (lastAngle < _firstAngle) {
    if ((_firstAngle > 270 * 64) && (lastAngle < 90 * 64)) {
      _interval = (float)((360 * 64 + lastAngle - _firstAngle) / ((count - 1) * 1.0));
      _lastInterval = _interval;
    } else {
      _interval = _lastInterval;
    }
  } else {
    _interval = (float)((lastAngle - _firstAngle) / ((count - 1) * 1.0));
    _lastInterval = _interval;
  }

  _phase = Phase::Samples;
  _frameSize = HEADER_SIZE + count * _sampleBytes;
}

void TriangleFrameParser::finishStamp(PushResult &result) {
  std::uint8_t computed = 0;

  for (std::size_t i = 0; i < STAMP_SIZE; ++i) {
    if (i != 2) {
      computed ^= _stamp[i];
    }
  }

  if (computed == _stamp[2]) {
    const std::uint32_t ms = static_cast<std::uint32_t>(_stamp[3]) | (static_cast<std::uint32_t>(_stamp[4]) << 8) |
                             (static_cast<std::uint32_t>(_stamp[5]) << 16) |
                             (static_cast<std::uint32_t>(_stamp[6]) << 24);
    _deviceStampNs = static_cast<std::uint64_t>(ms) * 1000000;
  } else {
    ++result.stampChecksumErrors;
    result.stampChecksumReceived = _stamp[2];
    result.stampChecksumComputed = computed;
  }

  _phase = Phase::Header;
  _pos = 0;
}

std::uint16_t TriangleFrameParser::rawWord(std::size_t offset) const {
  return static_cast<std::uint16_t>(_raw[offset] | (_raw[offset + 1] << 8));
}

std::uint16_t TriangleFrameParser::computeChecksum(void) const {
  std::uint16_t checksum = PH;
  checksum ^= rawWord(4);

  if (_intensityByteSamples) {
    for (std::size_t offset = HEADER_SIZE; offset + 2 < _frameSize; offset += 3) {
      checksum ^= _raw[offset];
      checksum ^= rawWord(offset + 1);
    }
  } else {
    for (std::size_t offset = HEADER_SIZE; offset + 1 < _frameSize; offset += 2) {
      checksum ^= rawWord(offset);
    }
  }

  checksum ^= rawWord(2);
  checksum ^= rawWord(6);
  return checksum;
}

void TriangleFrameParser::finishFrame(std::uint64_t hostStampNs) {
  _frame.count = _raw[3];
  _frame.ringStart = (_raw[2] & 0x01) == CT_RingStart;
  _frame.checksumReceived = rawWord(8);
  _frame.checksumComputed = computeChecksum();
  _frame.checksumOk = _frame.checksumReceived == _frame.checksumComputed;
  _frame.rangedNodes = 0;

  if (!_frame.checksumOk) {
    _packageError = true;
  }

  for (std::size_t i = 0; i < _frame.count; ++i) {
    decodeNode(i, _frame.checksumOk, hostStampNs, _frame.nodes[i]);
  }

  _phase = Phase::Header;
  _pos = 0;
  _frameSize = HEADER_SIZE;
  _commandAnswerBytes = 0;
}

void TriangleFrameParser::decodeNode(std::size_t index, bool checksumOk, std::uint64_t hostStampNs,
                                     node_info &node) {
  const std::uint8_t ct = _raw[2];
  node = node_info{};
  node.index = 255;
  node.debugInfo = 0xff;
  node.error = (index == 0 && !checksumOk) ? 1 : 0;

  // Packet bookkeeping: index of the packet within the revolution, latched error until a good ring start.
  if ((ct & 0x01) == CT_Normal) {
    node.sync = NODE_UNSYNC;

    if (!_packageError) {
      if (index == 0) {
        ++_packageIndex;
        node.debugInfo = ct >> 1;
        node.index = static_cast<std::uint8_t>(_packageIndex);
      }
    } else {
      node.error = 1;
      node.index = 255;
      _packageIndex = 0xff;
    }
  } else {
    node.sync = NODE_SYNC;
    _packageIndex = 0;

    if (checksumOk) {
      _packageError = false;
      node.index = static_cast<std::uint8_t>(_packageIndex);
      node.debugInfo = ct >> 1;
    }
  }

  node.qual = Node_Default_Quality;
  node.delayTime = 0;
  node.stamp = _deviceStampNs ? _deviceStampNs : hostStampNs;
  node.scanFreq = _scanFrequency;
  node.is = 0;

  if (!checksumOk) {
    node.sync = NODE_UNSYNC;
    node.angle = LIDAR_RESP_CHECKBIT;
    node.dist = 0;
    node.scanFreq = 0;
    return;
  }

  const std::size_t offset = HEADER_SIZE + index * _sampleBytes;

  if (_intensityByteSamples) {
    const std::uint8_t quality = _raw[offset];
    const std::uint16_t distance = rawWord(offset + 1);

    if (_format.intensityBit == 8) {
      node.qual = quality;
    } else {
      node.qual = static_cast<std::uint16_t>(((distance & 0x03) << LIDAR_RESP_ANGLE_SAMPLE_SHIFT) | quality);
    }

    node.dist = distance & 0xfffc;
    node.is = distance & 0x0003;
  } else if (_tofSamples) {
    node.qual = rawWord(offset);
    node.dist = rawWord(offset + 2);
  } else {
    node.dist = rawWord(offset);

    if (_triangleType) {
      node.qual = static_cast<std::uint16_t>(static_cast<std::uint16_t>(0xfc | (node.dist & 0x0003))
                                             << LIDAR_RESP_QUALITY_SHIFT);
    }
  }

  std::int32_t correctAngle = 0;

  if (node.dist != 0) {
    correctAngle = correctionFor(node.dist);
    ++_frame.rangedNodes;
  }

  const float sampleAngle = _interval * static_cast<float>(index);
  const float angle = _firstAngle + sampleAngle + correctAngle;

  if (angle < 0) {
    node.angle = (((std::uint16_t)(angle + CIRCLE_64)) << LIDAR_RESP_ANGLE_SHIFT) + LIDAR_RESP_CHECKBIT;
  } else if (angle > CIRCLE_64) {
    node.angle = (((std::uint16_t)(angle - CIRCLE_64)) << LIDAR_RESP_ANGLE_SHIFT) + LIDAR_RESP_CHECKBIT;
  } else {
    node.angle = (((std::uint16_t)(angle)) << LIDAR_RESP_ANGLE_SHIFT) + LIDAR_RESP_CHECKBIT;
  }
}

std::int32_t TriangleFrameParser::correctionFor(std::uint16_t dist) const {
  // Parallax of the triangulation optics, 1/64 deg. Constants (3.1415 included) as the vendor wrote them.
  switch (_correction) {
    case AngleCorrection::Octave:
      return (std::int32_t)(((std::atan(((21.8 * (155.3 - (dist / 2.0))) / 155.3) / (dist / 2.0))) * 180.0 / 3.1415) *
                            64.0);

    case AngleCorrection::Scl:
      return std::int32_t(std::atan(17.8 / (dist / 4.0)) * 180.0 / std::numbers::pi * 64.0);

    case AngleCorrection::Triangle:
      return (std::int32_t)(((std::atan(((21.8 * (155.3 - (dist / 4.0))) / 155.3) / (dist / 4.0))) * 180.0 / 3.1415) *
                            64.0);

    case AngleCorrection::None:
      break;
  }

  return 0;
}

}  // namespace ydlidar
