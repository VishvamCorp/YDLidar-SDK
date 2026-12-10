//
// The MIT License (MIT)
//
// Copyright (c) 2019-2020 EAIBOT. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//
#include <map>
#include <numeric>
#include <algorithm>
#include <math.h>
#include <functional>
#include "CYdLidar.h"
#include "core/math/angles.h"
#include "core/serial/common.h"
#include "core/common/DriverInterface.h"
#include "core/common/ydlidar_help.h"
#include "core/common/ydlidar_protocol.h"
#include "ydlidar_config.h"
// Only the drivers built into this SDK (CMake YDLIDAR_DRIVER_*).
#if YDLIDAR_HAS_TRIANGLE
#include "YDlidarDriver.h"
#endif
#if YDLIDAR_HAS_ET
#include "ETLidarDriver.h"
#endif
#if YDLIDAR_HAS_GS
#include "GSLidarDriver.h"
#endif
#if YDLIDAR_HAS_SDM
#include "SDMLidarDriver.h"
#endif
#if YDLIDAR_HAS_DTS
#include "DTSLidarDriver.h"
#endif
#if YDLIDAR_HAS_TIA
#include "TiaLidarDriver.h"
#endif

using namespace std;
using namespace impl;
using namespace ydlidar::core;
using namespace ydlidar::core::common;
using namespace ydlidar::core::math;

/*-------------------------------------------------------------
            Constructor
-------------------------------------------------------------*/
CYdLidar::CYdLidar() :
#ifdef DEBUG_LOG
      logger("YDLIDAR", Log::Facility::DEBUG)
#else
      logger("YDLIDAR", Log::Facility::INFO)
#endif
{
  m_SerialPort = "/dev/ydlidar";
  m_SerialBaudrate = 230400;
  m_FixedResolution = false;
  m_Reversion = false;
  m_Inverted = false; //
  m_AutoReconnect = true;
  m_SingleChannel = false;
  m_LidarType = TYPE_TRIANGLE;
  m_MaxAngle = 180.f;
  m_MinAngle = -180.f;
  m_MaxRange = 64.0;
  m_MinRange = 0.01f;
  m_SampleRate = 5;
  m_ScanFrequency = 10;
  m_FixedSize = 720;
  frequencyOffset = 0.4f;
  m_AbnormalCheckCount = 2;
  Major = 0;
  Minjor = 0;
  m_IgnoreArray.clear();
  m_IgnoreString = "";
  m_PointTime = static_cast<int>(1e9 / 5000);
  m_AngleOffset = 0.0f;
  lidar_model = DriverInterface::YDLIDAR_G2B;
  m_Intensity = false;
  m_IntensityBit = 10;
  last_node_time = getTime();
  global_nodes = new node_info[DriverInterface::MAX_SCAN_NODES];
  last_frequency = 0;
  m_FristNodeTime = getTime();
  m_AllNode = 0;
  m_DeviceType = YDLIDAR_TYPE_SERIAL;
  m_SupportMotorDtrCtrl = true;
  m_SupportHearBeat = false;
  m_isAngleOffsetCorrected = false;
  m_field_of_view = 360.f;
  memset(&m_LidarVersion, 0, sizeof(LidarVersion));
  zero_offset_angle_scale = 4.f;
}

/*-------------------------------------------------------------
                    ~CYdLidar
-------------------------------------------------------------*/
CYdLidar::~CYdLidar()
{
  disconnecting();

  if (global_nodes)
  {
    delete[] global_nodes;
    global_nodes = NULL;
  }
}

bool CYdLidar::setlidaropt(int optname, const void *optval, int optlen)
{
  if (optval == NULL)
  {
#if defined(_WIN32)
    SetLastError(EINVAL);
#else
    errno = EINVAL;
#endif
    return false;
  }

  if (optname >= LidarPropFixedResolution)
  {
    if (optlen != sizeof(bool))
    {
#if defined(_WIN32)
      SetLastError(EINVAL);
#else
      errno = EINVAL;
#endif
      return false;
    }
  }
  else if (optname >= LidarPropMaxRange)
  {
    if (optlen != sizeof(float))
    {
#if defined(_WIN32)
      SetLastError(EINVAL);
#else
      errno = EINVAL;
#endif
      return false;
    }
  }
  else if (optname >= LidarPropSerialBaudrate)
  {
    if (optlen != sizeof(int))
    {
#if defined(_WIN32)
      SetLastError(EINVAL);
#else
      errno = EINVAL;
#endif
      return false;
    }
  }
  else
  {
  }

  bool ret = true;

  switch (optname)
  {
  case LidarPropSerialPort:
    m_SerialPort = (const char *)optval;
    break;

  case LidarPropIgnoreArray:
    m_IgnoreString = (const char *)optval;
    m_IgnoreArray = ydlidar::split(m_IgnoreString, ',');
    if (m_IgnoreArray.size() % 2 != 0)
    {
      m_IgnoreArray.clear();
      ret = false;
    }
    break;

  case LidarPropFixedResolution:
    m_FixedResolution = *(bool *)(optval);
    break;

  case LidarPropReversion:
    m_Reversion = *(bool *)(optval);
    break;

  case LidarPropInverted:
    m_Inverted = *(bool *)(optval);
    break;

  case LidarPropAutoReconnect:
    m_AutoReconnect = *(bool *)(optval);
    break;

  case LidarPropSingleChannel:
    m_SingleChannel = *(bool *)(optval);
    break;

  case LidarPropIntenstiy:
    m_Intensity = *(bool *)(optval);
    break;
  case LidarPropIntenstiyBit:
    m_IntensityBit = *(int *)(optval);
    break;

  case LidarPropFixedSize:
  {
    const int cells = *(const int *)(optval);

    // A grid needs two cells at least (angle_increment = fov / (cells - 1)); 0 keeps the legacy measurement.
    if (cells == 0 || cells >= 2)
    {
      m_ConfiguredFixedSize = cells;
    }
    else
    {
      ret = false;
    }

    break;
  }

  case LidarPropSupportMotorDtrCtrl:
    m_SupportMotorDtrCtrl = *(bool *)(optval);
    break;

  case LidarPropSupportHeartBeat:
    m_SupportHearBeat = *(bool *)(optval);
    break;

  case LidarPropMaxRange:
    m_MaxRange = *(float *)(optval);
    break;

  case LidarPropMinRange:
    m_MinRange = *(float *)(optval);
    break;

  case LidarPropMaxAngle:
    m_MaxAngle = *(float *)(optval);
    break;

  case LidarPropMinAngle:
    m_MinAngle = *(float *)(optval);
    break;

  case LidarPropScanFrequency:
    m_ScanFrequency = *(float *)(optval);
    break;

  case LidarPropSerialBaudrate:
    m_SerialBaudrate = *(int *)(optval);
    break;

  case LidarPropLidarType:
    m_LidarType = *(int *)(optval);
    break;

  case LidarPropDeviceType:
    m_DeviceType = *(int *)(optval);
    break;

  case LidarPropSampleRate:
  {
    int sr = *(int*)(optval);
    m_SampleRate = sr;
    break;
  }

  case LidarPropAbnormalCheckCount:
    m_AbnormalCheckCount = *(int *)(optval);
    break;

  default:
    ret = false;
    break;
  }

  return ret;
}

bool CYdLidar::getlidaropt(int optname, void *optval, int optlen)
{
  if (optval == NULL)
  {
#if defined(_WIN32)
    SetLastError(EINVAL);
#else
    errno = EINVAL;
#endif
    return false;
  }

  if (optname >= LidarPropFixedResolution)
  {
    if (optlen != sizeof(bool))
    {
#if defined(_WIN32)
      SetLastError(EINVAL);
#else
      errno = EINVAL;
#endif
      return false;
    }
  }
  else if (optname >= LidarPropMaxRange)
  {
    if (optlen != sizeof(float))
    {
#if defined(_WIN32)
      SetLastError(EINVAL);
#else
      errno = EINVAL;
#endif
      return false;
    }
  }
  else if (optname >= LidarPropSerialBaudrate)
  {
    if (optlen != sizeof(int))
    {
#if defined(_WIN32)
      SetLastError(EINVAL);
#else
      errno = EINVAL;
#endif
      return false;
    }
  }
  else
  {
  }

  bool ret = true;

  switch (optname)
  {
  case LidarPropSerialPort:
    memcpy(optval, m_SerialPort.c_str(), optlen);
    break;

  case LidarPropIgnoreArray:
    memcpy(optval, m_IgnoreString.c_str(), optlen);
    break;

  case LidarPropFixedResolution:
    memcpy(optval, &m_FixedResolution, optlen);
    break;

  case LidarPropReversion:
    memcpy(optval, &m_Reversion, optlen);
    break;

  case LidarPropInverted:
    memcpy(optval, &m_Inverted, optlen);
    break;

  case LidarPropAutoReconnect:
    memcpy(optval, &m_AutoReconnect, optlen);
    break;

  case LidarPropSingleChannel:
    memcpy(optval, &m_SingleChannel, optlen);
    break;

  case LidarPropIntenstiy:
    memcpy(optval, &m_Intensity, optlen);
    break;
  case LidarPropIntenstiyBit:
    memcpy(optval, &m_IntensityBit, optlen);
    break;

  case LidarPropFixedSize:
    memcpy(optval, &m_ConfiguredFixedSize, optlen);
    break;

  case LidarPropSupportMotorDtrCtrl:
    memcpy(optval, &m_SupportMotorDtrCtrl, optlen);
    break;

  case LidarPropSupportHeartBeat:
    memcpy(optval, &m_SupportHearBeat, optlen);
    break;

  case LidarPropMaxRange:
    memcpy(optval, &m_MaxRange, optlen);
    break;

  case LidarPropMinRange:
    memcpy(optval, &m_MinRange, optlen);
    break;

  case LidarPropMaxAngle:
    memcpy(optval, &m_MaxAngle, optlen);
    break;

  case LidarPropMinAngle:
    memcpy(optval, &m_MinAngle, optlen);
    break;

  case LidarPropScanFrequency:
    memcpy(optval, &m_ScanFrequency, optlen);
    break;

  case LidarPropSerialBaudrate:
    memcpy(optval, &m_SerialBaudrate, optlen);
    break;

  case LidarPropLidarType:
    memcpy(optval, &m_LidarType, optlen);
    break;

  case LidarPropDeviceType:
    memcpy(optval, &m_DeviceType, optlen);
    break;

  case LidarPropSampleRate:
  {
    int sr = m_SampleRate;
    memcpy(optval, &sr, optlen);
    break;
  }

  case LidarPropAbnormalCheckCount:
    memcpy(optval, &m_AbnormalCheckCount, optlen);
    break;

  default:
    ret = false;
    break;
  }

  return ret;
}

/*-------------------------------------------------------------
                        initialize
-------------------------------------------------------------*/
bool CYdLidar::initialize()
{
  uint32_t t = getms();
  if (!checkConnect())
  {
    logger.error("Connection failed.");
    return false;
  }

  if (!checkStatus())
  {
    logger.error("Error initializing YDLIDAR check status under [{}] and [{}].",
            m_SerialPort.c_str(), m_SerialBaudrate);
    return false;
  }

  logger.info("Lidar init success, Elapsed time [{}]ms", getms() - t);
  return true;
}

/*-------------------------------------------------------------
                        initialize
-------------------------------------------------------------*/
void CYdLidar::GetLidarVersion(LidarVersion &lv)
{
  memcpy(&lv, &m_LidarVersion, sizeof(LidarVersion));

  std::string sn;
  for (int i = 0; i < SDK_SNLEN; i++)
    sn += char(lv.sn[i] + 48);
  logger.info("Lidar version\n"
        "\tFirmware version: {}.{}.{}\n"
        "\tHardware version: {}\n"
        "\tSerial: {}",
        lv.soft_major,
        lv.soft_minor,
        lv.soft_patch,
        lv.hardware,
        sn);
}

/*-------------------------------------------------------------
                        turnOn
-------------------------------------------------------------*/
bool CYdLidar::turnOn()
{
  if (lidarPtr->isscanning())
    return true;

  uint32_t t = getms();
  // Start scanning
  result_t ret = lidarPtr->startScan();
  if (!IS_OK(ret))
  {
    ret = lidarPtr->startScan();
    if (!IS_OK(ret))
    {
      lidarPtr->stop();
      logger.error("Failed to start scan mode {}", ret);
      return false;
    }
  }
  logger.info("Successed to start scan mode, Elapsed time {} ms", getms() - t);

  t = getms();
  // Calculate sample rate
  if (!checkLidarAbnormal())
  {
    lidarPtr->stop();
    logger.error("Failed to turn on the Lidar, because the lidar is [{}].",
            DriverInterface::DescribeDriverError(lidarPtr->getDriverError()));
    return false;
  }
  logger.info("Successed to check the lidar, Elapsed time {} ms", getms() - t);

  m_field_of_view = 360.f;
  // Network TOF lidar needs to set field of view
  if (isNetTOFLidar(m_LidarType))
  {
    lidarConfig cfg = lidarPtr->getFinishedScanCfg();
    m_field_of_view = cfg.fov_end - cfg.fov_start;
    if (cfg.fov_end - 180 < m_MaxAngle)
    {
      m_MaxAngle = cfg.fov_end - 180;
    }
    if (cfg.fov_start - 180 > m_MinAngle)
    {
      m_MinAngle = cfg.fov_start - 180;
    }
  }

  last_frequency = 0;
  m_FristNodeTime = getTime();
  m_AllNode = 0;
  m_PointTime = lidarPtr->getPointTime();
  lidarPtr->setAutoReconnect(m_AutoReconnect);
  logger.info("Now lidar is scanning...");

  lastStamp = 0;
  // Reset error
  lidarPtr->setDriverError(NoError);
  return true;
}

bool CYdLidar::isScanning() const
{
  return lidarPtr && lidarPtr->isscanning();
}

bool CYdLidar::doProcessSimple(LaserScan &outscan)
{
  // Check if scanning has started
  if (!checkHardware())
  {
    delay(200 / m_ScanFrequency);
    m_AllNode = 0;
    m_FristNodeTime = getTime();
    return false;
  }

  size_t count = ydlidar::YDlidarDriver::MAX_SCAN_NODES;

  // wait Scan data:
  uint64_t tim_scan_start = getTime();
  uint64_t startTs = tim_scan_start;
  // Get one full rotation of scan data from cache
  result_t op_result = lidarPtr->grabScanData(global_nodes, count, 1000);
  uint64_t tim_scan_end = getTime();
  uint64_t endTs = tim_scan_end;
  uint64_t sys_scan_time = tim_scan_end - tim_scan_start; // Time taken to get one rotation of data
  outscan.points.clear();

  // Fill in scan data:
  if (IS_OK(op_result) && count)
  {
    int offsetSize = 0;

    if (isNetTOFLidar(m_LidarType))
    {
      double echo_angle = static_cast<double>(m_field_of_view * 1.0 / count);

      if (echo_angle != 0.0)
      {
        offsetSize = static_cast<int>((360 - m_field_of_view) / echo_angle);
      }
    }

    // Calculate total scan time based on sampling interval calculated from sampling frequency
    uint64_t scan_time = m_PointTime * (count - 1 + offsetSize);
    int timeDiff = static_cast<int>(sys_scan_time - scan_time);

    bool HighPayLoad = false;

    if (global_nodes[0].stamp > 0 &&
        global_nodes[0].stamp < tim_scan_start)
    {
      tim_scan_end = global_nodes[0].stamp;
      HighPayLoad = true;
    }

    tim_scan_end -= m_PointTime;
    tim_scan_end -= global_nodes[0].delayTime;
    tim_scan_start = tim_scan_end - scan_time;

    if (!HighPayLoad && tim_scan_start < startTs)
    {
      tim_scan_start = startTs;
      tim_scan_end = tim_scan_start + scan_time;
    }

    if ((last_node_time + m_PointTime) >= tim_scan_start &&
        (last_node_time + m_PointTime) < endTs - scan_time)
    {
      tim_scan_start = last_node_time + m_PointTime;
      tim_scan_end = tim_scan_start + scan_time;
    }

    if (m_AllNode == 0 && abs(timeDiff) < 10 * 1e6)
    {
      m_FristNodeTime = tim_scan_start;
      m_AllNode += (count + offsetSize);
    }
    else if (m_AllNode != 0)
    {
      m_AllNode += (count + offsetSize);
    }

    last_node_time = tim_scan_end;

    if (m_MaxAngle < m_MinAngle)
    {
      float temp = m_MinAngle;
      m_MinAngle = m_MaxAngle;
      m_MaxAngle = temp;
    }

    size_t all_node_count = count;
    LaserDebug debug = {};

    memset(&debug, 0, sizeof(debug));
    outscan.config.min_angle = math::from_degrees(m_MinAngle);
    outscan.config.max_angle = math::from_degrees(m_MaxAngle);
    // Use time difference between current end point and previous rotation end point as acquisition duration
    if (lastStamp > 0 && global_nodes[count - 1].stamp > 0)
      outscan.config.scan_time = double(global_nodes[count - 1].stamp - lastStamp) / 1e9;
    else
      outscan.config.scan_time = 0;
    lastStamp = global_nodes[count - 1].stamp;
    // Calculate time increment
    if (!ISZERO(outscan.config.scan_time))
      outscan.config.time_increment = outscan.config.scan_time / count;
    else
      outscan.config.time_increment = .0f;
    outscan.config.min_range = m_MinRange;
    outscan.config.max_range = m_MaxRange;
    // Module number
    outscan.moduleNum = global_nodes[0].index;
    // Environment flag
    outscan.envFlag = global_nodes[0].is + (uint16_t(global_nodes[1].is) << 8);
    // Use the acquisition time of the first point in the rotation as the data acquisition time for this rotation
    if (global_nodes[0].stamp > 0)
      outscan.stamp = global_nodes[0].stamp;
    else
      outscan.stamp = 0;

    float scanfrequency = 0.0;

    // If using fixed resolution
    if (m_FixedResolution)
    {
      // A configured count never changes; the measured one is redone at every turnOn() and may differ
      // between starts, which changes the scan length (slam_toolbox then drops every scan).
      if (m_ConfiguredFixedSize > 0)
        all_node_count = m_ConfiguredFixedSize;
      else if (!isGSLidar(m_LidarType))
        all_node_count = m_FixedSize;
    }

    if (isGSLidar(m_LidarType))
      outscan.config.angle_increment = math::from_degrees(0.4); // GS lidar temporarily fixed angle resolution to 0.4 degrees
    else
      outscan.config.angle_increment = math::from_degrees(m_field_of_view) /
        (all_node_count - 1);

    float range = 0.0;
    float intensity = 0.0;
    float angle = 0.0;
    debug.maxIndex = 0;


    // Iterate through one rotation of points
    for (size_t i = 0; i < count; i++)
    {
      const node_info& node = global_nodes[i];

      if (isNetTOFLidar(m_LidarType))
      {
        angle = static_cast<float>(global_nodes[i].angle / 100.0f) +
                m_AngleOffset;
      }
      else
      {
        angle = static_cast<float>((global_nodes[i].angle >>
                                    LIDAR_RESP_ANGLE_SHIFT) /
                                   64.0f) +
                m_AngleOffset;
      }

      if (isOctaveLidar(lidar_model) ||
          isOldVersionTOFLidar(lidar_model, Major, Minjor))
      {
        range = static_cast<float>(global_nodes[i].dist / 2000.f);
      }
      else if (isR3Lidar(lidar_model))
      {
        range = static_cast<float>(global_nodes[i].dist / 40000.f);
      }
      else
      {
        if (isTOFLidar(m_LidarType) ||
          isNetTOFLidar(m_LidarType) ||
          isGSLidar(m_LidarType) ||
          isSDMLidar(m_LidarType) ||
          isDTSLidar(m_LidarType))
        {
          range = static_cast<float>(global_nodes[i].dist / 1000.f);
        }
        else
        {
          range = static_cast<float>(global_nodes[i].dist / 4000.f);
        }
      }

      intensity = static_cast<float>(global_nodes[i].qual);

      angle = math::from_degrees(angle);

      if (global_nodes[i].scanFreq != 0)
      {
        scanfrequency = global_nodes[i].scanFreq / 10.0;

        if (isTOFLidar(m_LidarType)) // TOF lidar rotation speed offset 3Hz
        {
          if (!isOldVersionTOFLidar(lidar_model, Major, Minjor))
          {
            scanfrequency = global_nodes[i].scanFreq / 10.0 + 3.0;
          }
        }
        else if (isTEALidar(lidar_model) ||
          isGSLidar(m_LidarType) ||
          isTIALidar(m_LidarType)) // TEA lidar rotation speed range 10~30, no scaling
        {
          scanfrequency = global_nodes[i].scanFreq;
        }
      }

      // Rotate 180 degrees or not
      if (m_Reversion || isNetTOFLidar(m_LidarType))
      {
        angle = angle + M_PI;
      }

      // Is it counter clockwise
      if (m_Inverted)
      {
        angle = 2 * M_PI - angle;
      }

      angle = math::normalize_angle(angle);

      // ignore angle
      if (isRangeIgnore(angle))
      {
        range = 0.0;
      }

      // Filter points
      if (!isRangeValid(range) ||
        (m_SunNoise && node.is == SUNNOISEINTENSITY) ||
        (m_GlassNoise && node.is == GLASSNOISEINTENSITY))
      {
        range = .0;
      }

      if (angle >= outscan.config.min_angle &&
          angle <= outscan.config.max_angle)
      {
        LaserPoint point;
        point.angle = angle;
        point.range = range;
        point.intensity = intensity;

        outscan.points.push_back(point);
      }

      parsePackageNode(global_nodes[i], debug);
      if (global_nodes[i].error)
      {
        debug.maxIndex = 255;
      }
    } //end for (int i = 0; i < count; i++)

    outscan.size = outscan.points.size(); // Keep original point cloud count

    // With a configured count every point is kept: the consumer bins points by their angle, so trimming
    // only cut the end of the revolution off and padding only repeated the last point.
    if (m_FixedResolution && m_ConfiguredFixedSize == 0)
    {
      // Compare filtered point count with target count
      if (outscan.points.size() > all_node_count)
      {
        // If too many points after filtering, trim to fixed size
        outscan.points.resize(all_node_count);
      }
      else if (outscan.points.size() < all_node_count && !outscan.points.empty())
      {
        // If too few points after filtering, pad with last point
        LaserPoint p = outscan.points.back();
        outscan.points.resize(all_node_count, p);
      }
    }

    // Parse device info from CT information in V2 protocol lidar scan data
    // getDeviceInfoByPackage(debug);
    // Recalculate sample rate
    resample(scanfrequency, count, tim_scan_end, tim_scan_start);

    outscan.scanFreq = scanfrequency;
    outscan.sampleRate = m_SampleRate;

    return true;
  }
  else
  {
    logger.error("{} {}",
      op_result,
      DriverInterface::DescribeDriverError(lidarPtr->getDriverError()));

    m_AllNode = 0;
    m_FristNodeTime = tim_scan_start;
  }

  return false;
}

/*-------------------------------------------------------------
            turnOff
-------------------------------------------------------------*/
bool CYdLidar::turnOff()
{
  if (lidarPtr)
  {
    if (lidarPtr->isscanning())
      logger.info("Now lidar scanning has stopped!");
    lidarPtr->stop();
  }

  return true;
}

/*-------------------------------------------------------------
                    disconnecting
-------------------------------------------------------------*/
void CYdLidar::disconnecting()
{
  if (lidarPtr)
  {
    lidarPtr->disconnect();
  }
}

/*-------------------------------------------------------------
                    getAngleOffset
-------------------------------------------------------------*/
float CYdLidar::getAngleOffset() const
{
  return m_AngleOffset;
}

/*-------------------------------------------------------------
                    isAngleOffsetCorrected
-------------------------------------------------------------*/
bool CYdLidar::isAngleOffsetCorrected() const
{
  return m_isAngleOffsetCorrected;
}

/*-------------------------------------------------------------
                    DescribeError
-------------------------------------------------------------*/
const char *CYdLidar::DescribeError() const
{
  char const *value = "";

  if (lidarPtr)
  {
    return lidarPtr->DescribeError();
  }

  return value;
}

/*-------------------------------------------------------------
                    getDriverError
-------------------------------------------------------------*/
DriverError CYdLidar::getDriverError() const
{
  DriverError er = UnknownError;

  if (lidarPtr)
  {
    return lidarPtr->getDriverError();
  }

  return er;
}

bool CYdLidar::setWorkMode(int mode, uint8_t addr)
{
  if (lidarPtr)
    return (lidarPtr->setWorkMode(mode, addr) == RESULT_OK);
  else
    return false;
}

bool CYdLidar::setMotorEnabled(bool enabled)
{
  // Callable from any thread while another one scans: the driver only takes its command lock for the DTR ioctl,
  // and m_DriverMutex keeps checkConnect() from replacing the driver meanwhile.
  std::lock_guard<std::mutex> lock(m_DriverMutex);
  m_MotorEnabled = enabled;

  if (!lidarPtr)
  {
    return true;
  }

  return lidarPtr->setMotorEnabled(enabled) == RESULT_OK;
}

bool CYdLidar::isMotorEnabled(void) const
{
  return m_MotorEnabled;
}

void CYdLidar::enableSunNoise(bool e)
{
  m_SunNoise = e;
}

void CYdLidar::enableGlassNoise(bool e)
{
  m_GlassNoise = e;
}

bool CYdLidar::getUserVersion(std::string &version)
{
    if (!checkHardware())
    {
        logger.error("Device is not open!");
        return false;
    }

    size_t count = ydlidar::YDlidarDriver::MAX_SCAN_NODES;
    result_t op_result = lidarPtr->grabScanData(global_nodes, count);
    if (IS_OK(op_result) && count > 2)
    {
        uint8_t userVerion = global_nodes[USERVERSIONNDEX].debugInfo;
        version = std::to_string(userVerion & 0xc0) + "." + std::to_string(userVerion & 0x3f);
        return true;
    }

    return false;
}

void CYdLidar::setBottomPriority(bool yes)
{
  m_Bottom = yes;
}

bool CYdLidar::getDeviceInfo(device_info& di, int type)
{
  if (lidarPtr)
    return lidarPtr->getDeviceInfoEx(di, type);

  return false;
}

bool CYdLidar::getDeviceInfo(std::vector<device_info_ex>& dis)
{
  if (lidarPtr)
    return IS_OK(lidarPtr->getDeviceInfo(dis));
  return false;
}

void CYdLidar::setAutoIntensity(bool yes)
{
  m_AutoIntensity = yes;
}

bool CYdLidar::getPitchAngle(float& pitch)
{
    if (lidarPtr)
      return lidarPtr->getPitchAngle(pitch);
    return false;
}

bool CYdLidar::ota()
{
  if (lidarPtr)
    return lidarPtr->ota();
  return false;
}

/*-------------------------------------------------------------
                    isRangeValid
-------------------------------------------------------------*/
bool CYdLidar::isRangeValid(double reading) const
{
  if (reading >= m_MinRange && reading <= m_MaxRange)
  {
    return true;
  }

  return false;
}

/*-------------------------------------------------------------
                    isRangeIgnore
-------------------------------------------------------------*/
bool CYdLidar::isRangeIgnore(double angle) const
{
  bool ret = false;

  for (uint16_t j = 0; j < m_IgnoreArray.size(); j = j + 2)
  {
    if ((math::from_degrees(m_IgnoreArray[j]) <= angle) &&
        (angle <= math::from_degrees(m_IgnoreArray[j + 1])))
    {
      ret = true;
      break;
    }
  }

  return ret;
}

bool CYdLidar::getDeviceInfoByPackage(const LaserDebug &debug)
{
  if (!lidarPtr)
    return false;

  device_info di;
  memset(&di, 0, DEVICEINFOSIZE);

  if (parseLaserDebugInfo(debug, di))
  {
    if (logDeviceInfo(logger, di, EPT_Module))
    {
      std::string serial_number;
      Major = (uint8_t)(di.firmware_version >> 8);
      Minjor = (uint8_t)(di.firmware_version & 0xff);
      m_LidarVersion.hardware = di.hardware_version;
      m_LidarVersion.soft_major = Major;
      m_LidarVersion.soft_minor = Minjor / 10;
      m_LidarVersion.soft_patch = Minjor % 10;
      memcpy(&m_LidarVersion.sn[0], &di.serialnum[0], 16);

      for (int i = 0; i < 16; i++)
      {
        serial_number += std::to_string(di.serialnum[i] & 0xff);
      }

      m_SerialNumber = serial_number;
      // Set module flag
      lidarPtr->setHasDeviceInfo(lidarPtr->getHasDeviceInfo() | EPT_Module);

      return true;
    }
  }

  return false;
}

/*-------------------------------------------------------------
                    resample
-------------------------------------------------------------*/
void CYdLidar::resample(
  int frequency, int count,
  uint64_t tim_scan_end,
  uint64_t tim_scan_start)
{
  // Recalibrate sample rate
  // if( (lidar_model  == DriverInterface::YDLIDAR_TG15)
  //     || (lidar_model  == DriverInterface::YDLIDAR_TG30)
  //     || (lidar_model  == DriverInterface::YDLIDAR_TG50) )
  //   {
  //       m_SampleRate = m_SampleRatebyD1;
  //   }

  if (frequency > 3 && frequency <= 15.7 &&
      (frequency - last_frequency) < 0.05)
  {
    int sample = static_cast<int>((frequency * count + 500) / 1000);

    if (sample != m_SampleRate)
    {
    }
  }

  last_frequency = frequency;
  int realSampleRate = 0;

  if (m_AllNode != 0)
  {
    realSampleRate = 1e9 * m_AllNode / (tim_scan_end - m_FristNodeTime);
    int RateDiff = std::abs(static_cast<int>(realSampleRate - m_SampleRate * 1000));

    if (RateDiff > 1000 ||
        (static_cast<int64_t>(tim_scan_end - m_FristNodeTime) > 10 * 1e9 &&
         RateDiff > 30))
    {
      m_AllNode = 0;
      m_FristNodeTime = tim_scan_start;
    }
  }
}

// Check for abnormality
bool CYdLidar::checkLidarAbnormal()
{
  size_t count = ydlidar::YDlidarDriver::MAX_SCAN_NODES;
  int checkCount = 0; // Check count

  if (m_AbnormalCheckCount < 2)
    m_AbnormalCheckCount = 2;

  result_t ret = RESULT_FAIL;
  std::vector<int> data;

  while (checkCount < m_AbnormalCheckCount)
  {

    // Ensure that the voltage is insufficient or the motor resistance is high,
    //causing an abnormality.
    if (checkCount)
      delay(500);

    float scan_time = 0.0;
    uint64_t start_time = 0;
    uint64_t end_time = 0;
    int checkOneCount = 0;
    ret = RESULT_OK;

    // Single and dual channel lidar, calculate sample rate
    while (checkOneCount < 5 &&
          //  (scan_time < 0.05 || !lidarPtr->getSingleChannel()) &&
           IS_OK(ret))
    {
      checkOneCount ++;
      start_time = getTime();
      count = ydlidar::YDlidarDriver::MAX_SCAN_NODES;
      ret = lidarPtr->grabScanData(global_nodes, count);
      end_time = getTime();
      scan_time = 1.0 * static_cast<int64_t>(end_time - start_time) / 1e9;

      if (IS_OK(ret))
      {
        // Get CT information
        if (!(lidarPtr->getHasDeviceInfo() & EPT_Module))
        {
          LaserDebug debug = {};
          for (size_t i = 0; i < count; ++i)
          {
            parsePackageNode(global_nodes[i], debug);
            if (global_nodes[i].error)
              debug.maxIndex = 255;
          }
          // Parse device info from CT information in V2 protocol lidar scan data
          getDeviceInfoByPackage(debug);
        }

        if (isNetTOFLidar(m_LidarType))
        {
          return IS_OK(ret);
        }

        data.push_back(count);
        if (std::abs(static_cast<int>(data.front() - count)) > 10)
          data.erase(data.begin());

        if (calcSampleRate(count, scan_time))
        {
          // Dual channel lidar can return after calculating sample rate
          if (!lidarPtr->getSingleChannel())
          {
            return IS_OK(ret);
          }
        }
        else
        {
          // Calculate sample rate
          if (scan_time > 0.05 && scan_time < 0.5)
          {
            m_SampleRate = static_cast<int>((count / scan_time + 500) / 1000);
            m_PointTime = 1e9 / (m_SampleRate * 1000);
            lidarPtr->setPointTime(m_PointTime);
          }
        }
      }
    }

    // Single channel lidar calculates the number of points in one rotation for fixed resolution
    if (lidarPtr->getSingleChannel() &&
      data.size() > 1)
    {
      int total = accumulate(data.begin(), data.end(), 0);
      int mean = total / data.size(); // mean value
      m_FixedSize = (static_cast<int>((mean + 5) / 10)) * 10;

      if (m_ConfiguredFixedSize > 0)
        logger.info("Fixed size {} (configured), measured {} points per revolution",
          m_ConfiguredFixedSize, mean);
      else
        logger.info("Single Fixed Size: {}", m_FixedSize);
      logger.info("Sample Rate: {:.02f}K", m_SampleRate);
      return true;
    }

    checkCount ++;
  }

  return IS_OK(ret);
}

/*-------------------------------------------------------------
                    removeExceptionSample
-------------------------------------------------------------*/
inline void removeExceptionSample(std::map<int, int> &smap)
{
  if (smap.size() < 2)
  {
    return;
  }

  std::map<int, int>::iterator last = smap.begin();
  std::map<int, int>::iterator its = smap.begin();

  while (its != smap.end())
  {
    if (last->second > its->second)
    {
      smap.erase(its++);
    }
    else if (last->second < its->second)
    {
      its = smap.erase(last);
      last = its;
      its++;
    }
    else
    {
      its++;
    }
  }
}

/*-------------------------------------------------------------
                    calcSampleRate
-------------------------------------------------------------*/
bool CYdLidar::calcSampleRate(int count, double scan_time)
{
  if (count < 1)
    return false;

  // 1. If lidar supports direct rotation speed acquisition, use acquired speed to calculate sample rate, and set default sample rate to this value
  // 2. If default sample rate is set, determine the number of default sample rate values for current lidar model. If count is 1,
  // use it directly; if not 1, match based on real-time sample rate
  // 3. If no default sample rate is set, use real-time sample rate
  float sr = 0;
  bool ret = false;

  if (global_nodes[0].scanFreq != 0)
  {
    // If rotation speed info is parsed, calculate sample rate based on rotation speed
    double scanfrequency = global_nodes[0].scanFreq / 10.0;
    if (isTOFLidar(m_LidarType) &&
        !isOldVersionTOFLidar(lidar_model, Major, Minjor))
    {
      scanfrequency = global_nodes[0].scanFreq / 10.0 + 3.0;
    }
    sr = static_cast<int>((count * scanfrequency + 500) / 1000);

    if (isSDMLidar(m_LidarType))
    {
      defalutSampleRate.clear(); // SDM lidar calculates sample rate from rotation speed obtained via protocol
      sr = float(count * global_nodes[0].scanFreq) / 1000;
    }
  }
  else
  {
    // If no rotation speed info is parsed, calculate sample rate based on time
    if (scan_time > 0.04 && scan_time < 0.4)
    {
      sr = static_cast<int>((count / scan_time + 500) / 1000);
    }
  }

  size_t size = defalutSampleRate.size();
  if (size)
  {
    if (size == 1)
    {
      sr = defalutSampleRate.front();
      ret = true;
    }
    else
    {
      float d = .0;
      for (size_t i=0; i<size; ++i)
      {
        if (i + 1 < size) // If it's the last
        {
          // Divide by weight 2:8
          d = defalutSampleRate.at(i + 1) - defalutSampleRate.at(i);
          if (float(sr) <= float(defalutSampleRate.at(i) + 0.2 * d))
          {
            sr = defalutSampleRate.at(i);
            break;
          }
        }
        else
        {
          sr = defalutSampleRate.at(i);
        }
      }
      ret = true;
    }
  }
  else
  {
    if (sr > 0)
      SampleRateMap[sr * 1000] ++; // Store by magnifying 1000 times
    if (isValidSampleRate(SampleRateMap))
      ret = true;
  }

  if (ret)
  {
    m_SampleRate = sr;
    m_PointTime = 1e9 / (m_SampleRate * 1000);
    lidarPtr->setPointTime(m_PointTime);
    if (!m_SingleChannel)
      // Increase point count by increasing sample rate value to avoid insufficient calculated points
      m_FixedSize = (m_SampleRate + 0.3) * 1000 / m_ScanFrequency;

    logger.info("Scan Frequency: {:.02f}Hz", m_ScanFrequency);
    // Only where it was computed just above: a single-channel lidar measures it later
    // (checkLidarAbnormal), so this printed the constructor's 720 for it.
    if (!isSDMLidar(m_LidarType) && !m_SingleChannel)
      logger.info("Fixed Size: {}", m_FixedSize);
    logger.info("Sample Rate: {:.02f}K", m_SampleRate);
  }

  return ret;
}

/*-------------------------------------------------------------
                    getDeviceHealth
-------------------------------------------------------------*/
bool CYdLidar::getDeviceHealth()
{
  if (!lidarPtr)
  {
    return false;
  }

  result_t ret;
  device_health healthinfo;
  memset(&healthinfo, 0, sizeof(device_health));
  ret = lidarPtr->getHealth(healthinfo,
    DriverInterface::DEFAULT_TIMEOUT / 2);

  if (IS_OK(ret))
  {
    logger.info("Lidar running correctly! The health status {}",
      healthinfo.status == 0 ? "good" : "bad");

    if (healthinfo.status == 2)
    {
      logger.error("Error, Lidar internal error[0x{:X}] detected. "
            "Please reboot the device to retry.", static_cast<uint32_t>(healthinfo.error_code));
      return false;
    }
    else
    {
      return true;
    }
  }
  else
  {
    logger.error("Error, cannot retrieve Lidar health code {}", ret);
    return false;
  }
}

/*-------------------------------------------------------------
                    getDeviceInfo
-------------------------------------------------------------*/
bool CYdLidar::getDeviceInfo()
{
  if (!lidarPtr)
    return false;

  bool ret = false;
  device_info di;
  memset(&di, 0, sizeof(device_info));
  result_t op_result = lidarPtr->getDeviceInfo(di,
    DriverInterface::DEFAULT_TIMEOUT / 2);
  if (!IS_OK(op_result))
  {
    logger.warning("Fail to get baseplate device information!");
    return false;
  }

  if (!isSupportLidar(di.model))
  {
    logger.error("Current SDK does not support current lidar model [{}]",
      lidarModelToString(di.model).c_str());
    return false;
  }

  // check Lidar Type Config
  if (isTOFLidarByModel(di.model))
  {
    if (!isTOFLidar(m_LidarType))
    {
      logger.error("Incorrect Lidar Type setting...");
      m_LidarType = TYPE_TOF;
      lidarPtr->setLidarType(m_LidarType);
    }
  }
  else
  {
    // if (!isTriangleLidar(m_LidarType) &&
    //     !isNetTOFLidarByModel(devinfo.model) &&
    //     !m_SingleChannel)
    // {
    //   error("Incorrect Lidar Type setting, Reset Type to %d...\n",
    //           TYPE_TRIANGLE);
    //   m_LidarType = TYPE_TRIANGLE;
    //   lidarPtr->setLidarType(m_LidarType);
    // }
  }

  frequencyOffset = 0.4;
  lidar_model = di.model;
  logger.info("Current Lidar Model Code {}", lidar_model);
  // bool intensity = hasIntensity(di.model);
    // intensity = m_Intensity;
      // lidarPtr->setIntensities(intensity);
  // lidarPtr->setIntensityBit(m_IntensityBit);
  defalutSampleRate = getDefaultSampleRate(di.model);

  std::string serial_number;
  ret = true;

  if (logDeviceInfo(logger, di, EPT_Base))
  {
    Major = (uint8_t)(di.firmware_version >> 8);
    Minjor = (uint8_t)(di.firmware_version & 0xff);
    m_LidarVersion.hardware = di.hardware_version;
    m_LidarVersion.soft_major = Major;
    if (isGSLidar(m_LidarType))
    {
      m_LidarVersion.soft_minor = Minjor;
      m_LidarVersion.soft_patch = 0;
    }
    else
    {
      m_LidarVersion.soft_minor = Minjor / 10;
      m_LidarVersion.soft_patch = Minjor % 10;
    }
    memcpy(&m_LidarVersion.sn[0], &di.serialnum[0], SDK_SNLEN);

    for (int i = 0; i < SDK_SNLEN; i++)
    {
      serial_number += std::to_string(di.serialnum[i] & 0xff);
    }

    m_SerialNumber = serial_number;
    zero_offset_angle_scale = lidarZeroOffsetAngleScale(
      di.model, di.firmware_version >> 8, di.firmware_version & 0x00ff);
  }

  // uint32_t t = getms();
  if (hasSampleRate(di.model))
  {
    checkSampleRate();
  }
  else
  {
    if (defalutSampleRate.size())
    {
      m_PointTime = 1e9 / (defalutSampleRate.front() * 1000);
      lidarPtr->setPointTime(m_PointTime);
    }
  }

  // Check rotation speed
  if (hasScanFrequencyCtrl(di.model) ||
    ((isTOFLidar(m_LidarType)) && !m_SingleChannel) ||
      isNetTOFLidar(m_LidarType))
  {
    checkScanFrequency();
  }

  if (isSupportHeartBeat(di.model))
  {
    ret &= checkHeartBeat();

    if (!ret)
    {
      logger.error("Failed to set heartbeat [{}]", m_SupportHearBeat);
    }
  }

  if (hasZeroAngle(di.model))
  {
    ret &= checkCalibrationAngle(serial_number);
  }

  return ret;
}

void CYdLidar::handleSingleChannelDevice()
{
  if (!lidarPtr ||
      lidarPtr->getBottom() ||
      !lidarPtr->getSingleChannel())
  {
    return;
  }

  // Get module device information
  // 1. Single channel lidar needs to get module device info from CT information
  // 2. Dual channel lidar needs to get module device info thrown at startup

  device_info di;
  memset(&di, 0, sizeof(device_info));

  result_t op_result = lidarPtr->getDeviceInfo(di);
  if (!IS_OK(op_result))
  {
    return;
  }

  if (logDeviceInfo(logger, di, EPT_Module))
  {
    m_LidarVersion.hardware = di.hardware_version;
    m_LidarVersion.soft_major = Major;
    m_LidarVersion.soft_minor = Minjor / 10;
    m_LidarVersion.soft_patch = Minjor % 10;
    memcpy(&m_LidarVersion.sn[0], &di.serialnum[0], SDK_SNLEN);
  }

  lidar_model = di.model;
  // defalutSampleRate = getDefaultSampleRate(devinfo.model);

  logger.info("Single channel current sampling rate: {:.02f}K", m_SampleRate);
  return;
}

/*-------------------------------------------------------------
                    checkSampleRate
-------------------------------------------------------------*/
void CYdLidar::checkSampleRate()
{
  sampling_rate _rate = {0};
  int sr = 0;
  int try_count = 0;
  m_FixedSize = 1440;
  result_t ret = lidarPtr->getSamplingRate(_rate);
  if (IS_OK(ret))
  {
    logger.info("Origin sample rate code: {}", _rate.rate);
    if (!isTOFLidarByModel(lidar_model))
    {
      // Non-TG series lidar converts sample rate code to sample rate value
      sr = ConvertUserToLidarSmaple(lidar_model, m_SampleRate, _rate.rate);
      // Non-TG series lidar gets from device info
      while (sr != _rate.rate)
      {
        ret = lidarPtr->setSamplingRate(_rate);
        try_count++;
        if (try_count > 3)
        {
          break;
        }
      }
      sr = ConvertLidarToUserSmaple(lidar_model, _rate.rate);
    }
    else
    {
      // TG series lidar directly gets sample rate value
      sr = ConvertLidarToUserSmaple(lidar_model, _rate.rate);
    }

    m_SampleRate = sr;
    defalutSampleRate.clear();
    defalutSampleRate.push_back(m_SampleRate);
    logger.info("Current sample rate: {:.02f}K", m_SampleRate);
  }
}

bool CYdLidar::checkScanFrequency()
{
  float frequency = 7.4f;
  scan_frequency _scan_frequency;
  float hz = 0.f;
  result_t ans = RESULT_FAIL;

  if (isSupportScanFrequency(lidar_model, m_ScanFrequency))
  {
    // TODO: Why add offset here, needs explanation
    // m_ScanFrequency += frequencyOffset;
    ans = lidarPtr->getScanFrequency(_scan_frequency);
    if (IS_OK(ans))
    {
      frequency = _scan_frequency.frequency / 100.f;
      if (isTOFLidar(m_LidarType)) //TG雷达转速虚高0.4需要减去还原真实转速
        frequency -= 0.4;
      hz = m_ScanFrequency - frequency;
      logger.info("Current scan frequency: {:.02f}Hz", frequency);
      if (hz > 0)
      {
        // Large speed adjustment
        while (hz > 0.95)
        {
          lidarPtr->setScanFrequencyAdd(_scan_frequency);
          hz -= 1.0;
        }
        // Small speed adjustment
        while (hz > 0.09)
        {
          lidarPtr->setScanFrequencyAddMic(_scan_frequency);
          hz -= 0.1;
        }

        frequency = _scan_frequency.frequency / 100.0f;
      }
      else
      {
        while (hz < -0.95)
        {
          lidarPtr->setScanFrequencyDis(_scan_frequency);
          hz = hz + 1.0;
        }

        while (hz < -0.09)
        {
          lidarPtr->setScanFrequencyDisMic(_scan_frequency);
          hz = hz + 0.1;
        }

        frequency = _scan_frequency.frequency / 100.0f;
      }
    }
  }
  else
  {
    // m_ScanFrequency += frequencyOffset;
    logger.error("Current scan frequency[{}] is out of range.", m_ScanFrequency);
  }

  ans = lidarPtr->getScanFrequency(_scan_frequency);
  if (IS_OK(ans))
  {
    frequency = _scan_frequency.frequency / 100.0f;
    if (isTOFLidar(m_LidarType)) // TG lidar rotation speed is 0.4 higher, need to subtract to restore real rotation speed
        frequency -= 0.4;
    m_ScanFrequency = frequency;
  }

  //   if( (lidar_model  == DriverInterface::YDLIDAR_TG15)
  //       || (lidar_model  == DriverInterface::YDLIDAR_TG30)
  //       || (lidar_model  == DriverInterface::YDLIDAR_TG50) )
  //   {
  //       m_SampleRate = m_SampleRatebyD1;
  //   }

  // m_ScanFrequency -= frequencyOffset;
  m_FixedSize = m_SampleRate * 1000 / (m_ScanFrequency - 0.1);
  logger.info("Current scan frequency: {:.02f}Hz", m_ScanFrequency);

  return true;
}

bool CYdLidar::checkHeartBeat()
{
  if (!m_SupportHearBeat)
  {
    lidarPtr->setHeartBeat(false);
    return true;
  }

  bool ret = false;
  scan_heart_beat beat;
  int retry = 0;

  do
  {
    result_t ans = lidarPtr->setScanHeartbeat(beat);

    if (IS_OK(ans) && !beat.enable)
    {
      ret = true;
      break;
    }

    retry++;
  } while (retry < 4);

  lidarPtr->setHeartBeat(m_SupportHearBeat);
  return ret;
}

/*-------------------------------------------------------------
                        checkCalibrationAngle
-------------------------------------------------------------*/
bool CYdLidar::checkCalibrationAngle(const std::string &serialNumber)
{
  bool ret = false;
  m_AngleOffset = 0.0;
  result_t ans = RESULT_FAIL;
  offset_angle angle;
  int retry = 0;
  m_isAngleOffsetCorrected = false;

  while (retry < 2)
  {
    ans = lidarPtr->getZeroOffsetAngle(angle);

    if (IS_OK(ans))
    {
      if (angle.angle > zero_offset_angle_scale * 360 ||
          angle.angle < -zero_offset_angle_scale * 360)
      {
        ans = lidarPtr->getZeroOffsetAngle(angle);

        if (!IS_OK(ans))
        {
          retry++;
          continue;
        }
      }

      m_isAngleOffsetCorrected = (angle.angle != 180 * zero_offset_angle_scale);
      m_AngleOffset = angle.angle / zero_offset_angle_scale;
      ret = true;
      logger.info("Successfully obtained the {} offset angle[{}] from the lidar[{}]",
        m_isAngleOffsetCorrected ? "corrected" : "uncorrrected", m_AngleOffset, serialNumber);

      return ret;
    }

    retry++;
  }

  logger.info("Current {} AngleOffset : {}°",
    m_isAngleOffsetCorrected ? "corrected" : "uncorrrected", m_AngleOffset);

  return ret;
}

/*-------------------------------------------------------------
            checkConnect
-------------------------------------------------------------*/
bool CYdLidar::checkConnect()
{
  // Replacing the driver excludes setMotorEnabled() from another thread.
  std::unique_lock<std::mutex> driverLock(m_DriverMutex);

  // If lidar type has changed, need to delete old object first
  if (lidarPtr &&
    lidarPtr->getLidarType() != m_LidarType)
  {
      lidarPtr.reset();
  }
  // If object not created
  if (!lidarPtr)
  {
    logger.info("SDK initializing");

    // Create corresponding instance based on lidar type; a type whose driver is not built into this SDK is an
    // error (CMake YDLIDAR_DRIVER_*).
    const char *missingDriver = nullptr;

    if (isNetTOFLidar(m_LidarType)) // T15
    {
#if YDLIDAR_HAS_ET
      lidarPtr = std::make_unique<ydlidar::ETLidarDriver>();
#else
      missingDriver = "ET (YDLIDAR_DRIVER_ET)";
#endif
    }
    else if (isGSLidar(m_LidarType)) // GS
    {
#if YDLIDAR_HAS_GS
      lidarPtr = std::make_unique<ydlidar::GSLidarDriver>(m_DeviceType);
#else
      missingDriver = "GS (YDLIDAR_DRIVER_GS)";
#endif
    }
    else if (isSDMLidar(m_LidarType)) // SDM
    {
#if YDLIDAR_HAS_SDM
      lidarPtr = std::make_unique<ydlidar::SDMLidarDriver>();
#else
      missingDriver = "SDM (YDLIDAR_DRIVER_SDM)";
#endif
    }
    else if (isDTSLidar(m_LidarType)) // DTS
    {
#if YDLIDAR_HAS_DTS
      lidarPtr = std::make_unique<ydlidar::DTSLidarDriver>();
#else
      missingDriver = "DTS (YDLIDAR_DRIVER_DTS)";
#endif
    }
    else if (isTIALidar(m_LidarType)) // TIA
    {
#if YDLIDAR_HAS_TIA
      lidarPtr = std::make_unique<ydlidar::TiaLidarDriver>();
#else
      missingDriver = "TIA (YDLIDAR_DRIVER_TIA)";
#endif
    }
    else // Generic lidar
    {
#if YDLIDAR_HAS_TRIANGLE
      lidarPtr = std::make_unique<ydlidar::YDlidarDriver>(m_DeviceType);
#else
      missingDriver = "triangle (YDLIDAR_DRIVER_TRIANGLE)";
#endif
    }

    if (missingDriver)
    {
      logger.error("Lidar type {}: driver {} is not built into this SDK", m_LidarType, missingDriver);
      return false;
    }

    if (!lidarPtr)
    {
      logger.error("Create driver fail!");
      return false;
    }

    logger.info("SDK has been initialized");
    logger.info("SDK Version: {}", lidarPtr->getSDKVersion().c_str());
  }

  driverLock.unlock();

  if (lidarPtr->isconnected())
  {
    return true;
  }

  // Initialize
  lidarPtr->setSingleChannel(m_SingleChannel);
  lidarPtr->setLidarType(m_LidarType);
  lidarPtr->setScanFreq(m_ScanFrequency);
  lidarPtr->setSampleRate(m_SampleRate); // Set sample rate
  lidarPtr->setSupportMotorDtrCtrl(m_SupportMotorDtrCtrl);
  lidarPtr->setBottom(m_Bottom);
  lidarPtr->setDebug(m_Debug);
  lidarPtr->setOtaName(otaName);
  lidarPtr->setOtaEncode(otaEncode);
  lidarPtr->setIntensities(m_Intensity);
  lidarPtr->setIntensityBit(m_IntensityBit);
  lidarPtr->setAutoIntensity(m_AutoIntensity);
  {
    // Under the lock: a setMotorEnabled() racing this connect must not be overwritten with an older value.
    std::lock_guard<std::mutex> lock(m_DriverMutex);
    lidarPtr->setMotorEnabled(m_MotorEnabled);
  }

  uint32_t t = getms();

  // Is it COMX, X>4? ->  "\\.\COMX"
  if (m_SerialPort.size() >= 3)
  {
    if (tolower(m_SerialPort[0]) == 'c' &&
        tolower(m_SerialPort[1]) == 'o' &&
        tolower(m_SerialPort[2]) == 'm')
    {
      // Need to add "\\.\"?
      if (m_SerialPort.size() > 4 || m_SerialPort[3] > '4')
      {
        m_SerialPort = std::string("\\\\.\\") + m_SerialPort;
      }
    }
  }
  // Connect
  result_t op_result = lidarPtr->connect(m_SerialPort.c_str(), m_SerialBaudrate);
  if (!IS_OK(op_result))
  {
    if (isNetTOFLidar(m_LidarType))
    {
      logger.error("Can`t bind to the specified IP Address[{}]",
        m_SerialPort.c_str());
    }
    else
    {
      logger.error("Can`t bind to the specified [{}:{}] and [{}:{}]",
        m_DeviceType != YDLIDAR_TYPE_SERIAL ? "IP Address" : "serial port",
        m_SerialPort.c_str(),
        m_DeviceType != YDLIDAR_TYPE_SERIAL ? "network port" : "baudrate",
        m_SerialBaudrate);
    }

    return false;
  }

  logger.info("Connect elapsed time {} ms", getms() - t);
  logger.info("Lidar successfully connected [{}] at baudrate[{}]",
    m_SerialPort.c_str(), m_SerialBaudrate);
  return true;
}

/*-------------------------------------------------------------
                        checkStatus
-------------------------------------------------------------*/
bool CYdLidar::checkStatus()
{
  uint32_t t = getms();
  getDeviceHealth();
  getDeviceInfo();
  logger.info("Check status, Elapsed time {} ms", getms() - t);

  return true;
}

/*-------------------------------------------------------------
                        checkHardware
-------------------------------------------------------------*/
bool CYdLidar::checkHardware()
{
  if (!lidarPtr)
    return false;

  return lidarPtr->isscanning();
}

namespace ydlidar
{
  void os_init()
  {
    ydlidar::core::base::init();
  }

  bool os_isOk()
  {
    return ydlidar::core::base::ok();
  }

  void os_shutdown()
  {
    ydlidar::core::base::shutdown();
  }

  std::map<std::string, std::string> lidarPortList()
  {
    return ydlidar::YDlidarDriver::lidarPortList();
  }

// Print logo characters
void printLogo()
{
  std::cout << "__   ______  _     ___ ____    _    ____" << std::endl;
  std::cout << "\\ \\ / /  _ \\| |   |_ _|  _ \\  / \\  |  _ \\" << std::endl;
  std::cout << " \\ V /| | | | |    | || | | |/ _ \\ | |_) |" << std::endl;
  std::cout << "  | | | |_| | |___ | || |_| / ___ \\|  _ <" << std::endl;
  std::cout << "  |_| |____/|_____|___|____/_/   \\_\\_| \\_\\" << std::endl;
  std::cout << std::endl;
}

}
