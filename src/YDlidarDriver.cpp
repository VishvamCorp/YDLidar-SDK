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
#include "YDlidarDriver.h"

#include <math.h>

#include <algorithm>

#include "core/common/ydlidar_help.h"
#include "core/serial/common.h"
#include "core/serial/serial.h"
#include "ydlidar_config.h"

#if YDLIDAR_HAS_TCP
#include "core/network/ActiveSocket.h"
#endif

using namespace impl;

namespace ydlidar {
using namespace core::serial;
using namespace core::common;
#if YDLIDAR_HAS_TCP
using namespace core::network;
#endif

namespace {

/**
 * @brief Bytes as upper-case hex without separators, for the debug dump of the serial traffic.
 */
std::string hexDump(const uint8_t *data, size_t size) {
    static constexpr char DIGITS[] = "0123456789ABCDEF";
    std::string text;
    text.reserve(size * 2);

    for (size_t i = 0; i < size; ++i) {
        text += DIGITS[data[i] >> 4];
        text += DIGITS[data[i] & 0x0F];
    }

    return text;
}

}  // namespace

YDlidarDriver::YDlidarDriver(uint8_t type)
    :
#ifdef DEBUG_LOG
      logger("YDLIDAR DRV", Log::Facility::DEBUG)
#else
      logger("YDLIDAR DRV", Log::Facility::INFO)
#endif
{
    m_isConnected = false;
    m_isScanning  = false;
    // Serial port configuration parameters
    m_intensities         = false;
    isAutoReconnect       = true;
    isAutoconnting        = false;
    m_baudrate            = 230400;
    m_SupportMotorDtrCtrl = true;
    m_HeartBeat           = false;
    sample_rate           = 5000;
    m_PointTime           = 1e9 / 5000;
    trans_delay           = 0;
    m_sampling_rate       = -1;
    model                 = YDLIDAR_S2PRO;
    retryCount            = 0;
    has_device_header     = false;
    m_SingleChannel       = false;
    m_LidarType           = TYPE_TRIANGLE;
    m_DeviceType          = type;

    last_device_byte  = 0x00;
    _scanNodes.reserve(MAX_SCAN_NODES);

    get_device_health_success       = false;
    m_HasDeviceInfo                 = EPT_None;
    m_heartbeat_ts                  = getms();
}

YDlidarDriver::~YDlidarDriver() {
    disableDataGrabbing();

    m_isScanning = false;

    {
        ScopedLocker l(_cmd_lock);
        if (_serial) {
            if (_serial->isOpen()) {
                _serial->flush();
                _serial->closePort();
            }
        }
        m_isConnected = false;
    }
}

result_t YDlidarDriver::connect(const char *port_path, uint32_t baudrate) {
    m_baudrate = baudrate;
    m_port     = string(port_path);

    {
        ScopedLocker l(_cmd_lock);
        if (!_serial) {
            if (m_DeviceType == YDLIDAR_TYPE_TCP) {
#if YDLIDAR_HAS_TCP
                _serial = std::make_unique<CActiveSocket>();
#else
                logger.error("TCP transport is not built into this SDK (YDLIDAR_TRANSPORT_TCP)");
                setDriverError(NotOpenError);
                return RESULT_FAIL;
#endif
            } else {
                _serial = std::make_unique<serial::Serial>(m_port, m_baudrate, serial::Timeout::simpleTimeout(DEFAULT_TIMEOUT / 2));
            }
            _serial->bindport(port_path, baudrate);
        }

        if (!_serial->open()) {
            setDriverError(NotOpenError);
            return RESULT_FAIL;
        }

        m_isConnected = true;

        if (!_motorEnabled) {
            applyMotorLine();
        }
    }

    return RESULT_OK;
}

const char *YDlidarDriver::DescribeError([[maybe_unused]] bool isTCP) {
    char const *value = "";

    if (_serial) {
        return _serial->DescribeError();
    }

    return value;
}

void YDlidarDriver::setDTR() {
    if (!m_isConnected) {
        return;
    }

    if (_serial) {
        _serial->setDTR(1);
    }
}

void YDlidarDriver::clearDTR() {
    if (!m_isConnected) {
        return;
    }

    if (_serial) {
        _serial->setDTR(0);
    }
}

void YDlidarDriver::applyMotorLine(void) {
    if (!m_isConnected || !_serial) {
        return;
    }

    // Raised line = motor on when the adapter does not invert DTR (startMotor() uses the same rule).
    _serial->setDTR(_motorEnabled == m_SupportMotorDtrCtrl);
}

result_t YDlidarDriver::setMotorEnabled(bool enabled) {
    if (m_DeviceType == YDLIDAR_TYPE_TCP) {
        return RESULT_FAIL;
    }

    ScopedLocker l(_cmd_lock);
    _motorEnabled = enabled;
    applyMotorLine();
    logger.info("Motor line {}", enabled ? "on (full speed)" : "off (slow)");

    return RESULT_OK;
}

void YDlidarDriver::startWantedMotor(void) {
    if (_motorEnabled) {
        startMotor();
        return;
    }

    ScopedLocker l(_cmd_lock);
    applyMotorLine();
}

bool YDlidarDriver::isMotorEnabled(void) const {
    return _motorEnabled;
}

void YDlidarDriver::flushSerial() {
    if (!m_isConnected) {
        return;
    }

    size_t len = _serial->available();

    if (len) {
        _serial->readSize(len);
    }

    delay(20);
}

void YDlidarDriver::disconnect() {
    isAutoReconnect = false;

    if (!m_isConnected) {
        return;
    }

    stop();
    delay(10);

    ScopedLocker l(_cmd_lock);
    if (_serial) {
        if (_serial->isOpen()) {
            _serial->closePort();
        }
    }

    m_isConnected = false;
}

void YDlidarDriver::disableDataGrabbing() {
    m_isScanning = false;
    _scanThread.request_stop();
    _dataEvent.set();

    if (_scanThread.joinable()) {
        _scanThread.join();
    }
}

bool YDlidarDriver::isscanning() const {
    return m_isScanning;
}

bool YDlidarDriver::isconnected() const {
    return m_isConnected;
}

result_t YDlidarDriver::sendCommand(uint8_t cmd, const void *payload, size_t payloadsize) {
    uint8_t     pkt_header[10];
    cmd_packet *header   = reinterpret_cast<cmd_packet *>(pkt_header);
    uint8_t     checksum = 0;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    if (payloadsize && payload) {
        cmd |= LIDAR_CMDFLAG_HAS_PAYLOAD;
    }

    header->syncByte = LIDAR_CMD_SYNC_BYTE;
    header->cmd_flag = cmd;
    sendData(pkt_header, 2);

    if ((cmd & LIDAR_CMDFLAG_HAS_PAYLOAD) && payloadsize && payload) {
        checksum ^= LIDAR_CMD_SYNC_BYTE;
        checksum ^= cmd;
        checksum ^= (payloadsize & 0xFF);

        for (size_t pos = 0; pos < payloadsize; ++pos) {
            checksum ^= ((uint8_t *)payload)[pos];
        }

        uint8_t sizebyte = (uint8_t)(payloadsize);
        sendData(&sizebyte, 1);
        sendData((const uint8_t *)payload, sizebyte);
        sendData(&checksum, 1);
    }

    return RESULT_OK;
}

result_t YDlidarDriver::sendData(const uint8_t *data, size_t size) {
    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    if (data == NULL || size == 0) {
        return RESULT_FAIL;
    }

    size_t r = 0;

    while (size) {
        r = _serial->writeData(data, size);

        if (r < 1) {
            return RESULT_FAIL;
        }

        if (m_Debug) {
            logger.info("[send] {}", hexDump(data, r));
        }

        size -= r;
        data += r;
    }

    return RESULT_OK;
}

result_t YDlidarDriver::getData(uint8_t *data, size_t size) {
    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    size_t r = 0;
    while (size) {
        r = _serial->readData(data, size);
        if (r < 1) {
            return RESULT_FAIL;
        }

        if (m_Debug) {
            logger.info("[recv] {}", hexDump(data, r));
        }

        size -= r;
        data += r;
    }

    return RESULT_OK;
}

result_t YDlidarDriver::waitResponseHeader(lidar_ans_header *header, uint32_t timeout) {
    int      recvPos = 0;
    uint32_t startTs = getms();
    uint8_t  recvBuffer[sizeof(lidar_ans_header)];
    uint8_t *headerBuffer = reinterpret_cast<uint8_t *>(header);
    uint32_t waitTime     = 0;
    has_device_header     = false;
    last_device_byte      = 0x00;

    while ((waitTime = getms() - startTs) <= timeout) {
        size_t   remainSize = sizeof(lidar_ans_header) - recvPos;
        size_t   recvSize   = 0;
        result_t ans        = waitForData(remainSize, timeout - waitTime, &recvSize);

        if (!IS_OK(ans)) {
            return ans;
        }

        if (recvSize > remainSize) {
            recvSize = remainSize;
        }

        ans = getData(recvBuffer, recvSize);

        if (IS_FAIL(ans)) {
            return RESULT_FAIL;
        }

        for (size_t pos = 0; pos < recvSize; ++pos) {
            uint8_t currentByte = recvBuffer[pos];

            switch (recvPos) {
                case 0:
                    if (currentByte != LIDAR_ANS_SYNC_BYTE1) {
                        if (last_device_byte == (PH & 0xFF) && currentByte == (PH >> 8)) {
                            has_device_header = true;
                        }

                        last_device_byte = currentByte;
                        continue;
                    }

                    break;

                case 1:
                    if (currentByte != LIDAR_ANS_SYNC_BYTE2) {
                        last_device_byte = currentByte;
                        recvPos          = 0;
                        continue;
                    }

                    break;
            }

            headerBuffer[recvPos++] = currentByte;
            last_device_byte        = currentByte;

            if (recvPos == sizeof(lidar_ans_header)) {
                return RESULT_OK;
            }
        }
    }

    return RESULT_FAIL;
}

result_t YDlidarDriver::waitForData(size_t data_count, uint32_t timeout, size_t *returned_size) {
    size_t length = 0;

    if (returned_size == NULL) {
        returned_size = (size_t *)&length;
    }

    return (result_t)_serial->waitfordata(data_count, timeout, returned_size);
}

result_t YDlidarDriver::checkAutoConnecting([[maybe_unused]] bool serialError) {
    result_t ans       = RESULT_FAIL;
    m_InvalidNodeCount = 0;
    if (m_driverErrno != BlockError) {
        setDriverError(TimeoutError);
    }

    while (isAutoReconnect && isscanning()) {
        // First disconnect the serial port connection
        {
            ScopedLocker l(_cmd_lock);
            if (_serial) {
                if (_serial->isOpen()) {
                    // Determine error type based on serial port cache data size (somewhat ridiculous)
                    size_t buffer_size = _serial->available();
                    m_BufferSize += buffer_size;

                    if (m_BufferSize && m_BufferSize % 7 == 0) {
                        setDriverError(BlockError);
                    } else {
                        if (buffer_size > 0 || m_BufferSize > 0) {
                            if (m_driverErrno != BlockError) {
                                setDriverError(TrembleError);
                            }
                        } else {
                            setDriverError(NotBufferError);
                        }
                    }

                    m_isConnected = false;
                    _serial->closePort();
                }
            }
        }

        // Reconnect serial port
        while (isscanning() && connect(m_port.c_str(), m_baudrate) != RESULT_OK) {
            setDriverError(NotOpenError);
            delay(300);
        }
        // If serial port is not connected or scanning has stopped, return
        if (!isconnected() || !isscanning()) {
            return RESULT_FAIL;
        }

        // Try to start the lidar, if successful return success, otherwise enter the next cycle
        {
            delay(50);

            if (!m_SingleChannel) {
                device_info di;
                ans = getDeviceInfo(di, 1000);
                if (!IS_OK(ans)) {
                    stopScan();
                    ans = getDeviceInfo(di);
                }
                if (!IS_OK(ans)) {
                    setDriverError(DeviceNotFoundError);
                    continue;
                }
            }

            ans = startAutoScan();
            if (IS_OK(ans)) {
                if (getDriverError() == DeviceNotFoundError) {
                    setDriverError(NoError);
                }
                return ans;
            } else {
                setDriverError(DeviceNotFoundError);
            }
        }
    }

    return RESULT_FAIL;
}

result_t YDlidarDriver::autoHeartBeat() {
    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    ScopedLocker l(_cmd_lock);
    result_t     ans = sendCommand(LIDAR_CMD_SCAN);
    return ans;
}

void YDlidarDriver::KeepLiveHeartBeat() {
    if (m_HeartBeat) {
        uint32_t end_ts = getms();

        if (end_ts - m_heartbeat_ts > DEFAULT_HEART_BEAT) {
            autoHeartBeat();
            m_heartbeat_ts = end_ts;
        }
    }
}

void YDlidarDriver::CheckLaserStatus() {
    if (m_InvalidNodeCount < 2) {
        if (m_driverErrno == NoError) {
            setDriverError(LaserFailureError);
        }
    } else {
        if (m_driverErrno == LaserFailureError) {
            setDriverError(NoError);
        }
    }

    m_InvalidNodeCount = 0;
}

// Main function for scan data parsing thread
int YDlidarDriver::cacheScanData(std::stop_token stop) {
    node_info local_buf[TRI_PACKMAXNODES];
    size_t    count = TRI_PACKMAXNODES;
    // One revolution being collected; on the heap (120 KB), zeroed like the old stack array.
    std::vector<node_info> local_scan(MAX_SCAN_NODES);
    size_t                 scan_count = 0;
    result_t               ans        = RESULT_FAIL;

    int timeout_count       = 0;
    retryCount              = 0;
    m_BufferSize            = 0;
    m_heartbeat_ts          = getms();
    bool m_last_frame_valid = false;

    while (!stop.stop_requested()) {
        count = TRI_PACKMAXNODES;
        ans   = waitScanData(local_buf, count, DEFAULT_TIMEOUT / 2);
        if (!IS_OK(ans)) {
            if (timeout_count > DEFAULT_TIMEOUT_COUNT) {
                if (!isAutoReconnect) {
                    logger.error("Exit scanning thread!");
                    m_isScanning = false;
                    return RESULT_FAIL;
                } else {
                    if (m_last_frame_valid) {
                        m_BufferSize       = 0;
                        m_last_frame_valid = false;
                    }

                    ans = checkAutoConnecting(IS_FAIL(ans));
                    if (IS_OK(ans)) {
                        timeout_count      = 0;
                        local_scan[0].sync = NODE_UNSYNC;
                    } else {
                        m_isScanning = false;
                        return RESULT_FAIL;
                    }
                }
            } else {
                timeout_count++;
                local_scan[0].sync = NODE_UNSYNC;

                if (m_driverErrno == NoError) {
                    setDriverError(TimeoutError);
                }

                logger.warning("Timeout count: {}", timeout_count);
            }
        } else {
            timeout_count      = 0;
            m_last_frame_valid = true;

            if (retryCount != 0) {
                setDriverError(NoError);
            }

            retryCount   = 0;
            m_BufferSize = 0;
        }

        for (size_t pos = 0; pos < count; ++pos) {
            if (local_buf[pos].sync & LIDAR_RESP_SYNCBIT) {
                if (local_scan[0].sync & LIDAR_RESP_SYNCBIT) {
                    ScopedLocker l(_lock);
                    local_scan[0].delayTime = local_buf[pos].delayTime;
                    // TODO: Use the sampling time of the first point of the next circle as the sampling time of the current circle data

                    _scanNodes.assign(local_scan.begin(), local_scan.begin() + scan_count);
                    _dataEvent.set();
                }

                scan_count = 0;
            }

            local_scan[scan_count++] = local_buf[pos];

            if (scan_count == local_scan.size()) {
                scan_count -= 1;
            }
        }

        KeepLiveHeartBeat();
    }

    m_isScanning = false;

    return RESULT_OK;
}

// Get device information and health information from the lidar module
result_t YDlidarDriver::waitDevicePackage(uint32_t timeout) {
    result_t ret = RESULT_FAIL;

    uint32_t st = getms();
    uint32_t wt = 0;
    while ((wt = getms() - st) <= timeout) {
        struct lidar_ans_header head = {};
        ret                   = waitResponseHeader(&head, timeout);
        if (!IS_OK(ret)) {
            return ret;
        }

        if (head.type != LIDAR_ANS_TYPE_DEVINFO) {
            continue;
        }

        if (head.size < DEVICEINFOSIZE) {
            continue;
        }

        ret = waitForData(head.size, timeout);
        if (!IS_OK(ret)) {
            return ret;
        }

        device_info di;
        getData(reinterpret_cast<uint8_t *>(&di), DEVICEINFOSIZE);
        // Only use the module's lidar model code when the base plate is not enabled
        if (!m_Bottom) {
            model = di.model;
        }
        m_HasDeviceInfo |= EPT_Module;
        m_ModuleDevInfo = di;
        logDeviceInfo(logger, di, EPT_Module);
        break;
    }

    flushSerial();
    return ret;
}

result_t YDlidarDriver::readFrame(uint32_t timeout) {
    const uint32_t startTs  = getms();
    uint32_t       waitTime = 0;

    while ((waitTime = getms() - startTs) <= timeout) {
        const size_t wanted   = _frameParser.bytesWanted();
        size_t       recvSize = 0;
        result_t     ans      = waitForData(wanted, timeout - waitTime, &recvSize);
        if (IS_OK(ans)) {
            recvSize = std::min(recvSize, wanted);
            ans      = getData(_frameReadBuffer.data(), recvSize);
        }

        if (!IS_OK(ans)) {
            // The rest of a frame begun before the gap would be glued to whatever comes after it.
            _frameParser.dropPartial();
            return ans;
        }

        const auto result = _frameParser.push(std::span<const uint8_t>(_frameReadBuffer.data(), recvSize), getTime());

        if (result.commandAnswerSeen) {
            setDriverError(BlockError);
        }

        if (result.frameHeaderSeen && m_driverErrno == BlockError) {
            setDriverError(NoError);
        }

        if (result.oversizedCount > 0) {
            logger.warning("Current pack point count {} too big", result.oversizedCount);
        }

        if (result.stampChecksumErrors > 0) {
            logger.error("Checksum error c[0x{:02X}] != r[0x{:02X}]", result.stampChecksumComputed,
                         result.stampChecksumReceived);
        }

        if (!result.frameReady) {
            continue;
        }

        const TriangleFrame &frame = _frameParser.frame();

        if (!frame.checksumOk) {
            logger.error("Check Sum 0x{:04X} != 0x{:04X}", frame.checksumComputed, frame.checksumReceived);
        }

        m_InvalidNodeCount += frame.rangedNodes;

        if (frame.count > 0) {
            return RESULT_OK;
        }
    }

    return RESULT_TIMEOUT;
}

result_t YDlidarDriver::waitPackage(node_info *node, uint32_t timeout) {
    if (_frameNode >= _frameParser.frame().count) {
        const result_t ans = readFrame(timeout);
        if (!IS_OK(ans)) {
            return ans;
        }

        _frameNode = 0;
    }

    *node = _frameParser.frame().nodes[_frameNode++];
    return RESULT_OK;
}

result_t YDlidarDriver::waitScanData(node_info *nodebuffer, size_t &count, uint32_t timeout) {
    if (!m_isConnected) {
        count = 0;
        return RESULT_FAIL;
    }

    size_t   recvNodeCount = 0;
    uint32_t startTs       = getms();
    uint32_t waitTime      = 0;
    result_t ans           = RESULT_FAIL;

    while ((waitTime = getms() - startTs) <= timeout && recvNodeCount < count) {
        node_info node;
        ans = waitPackage(&node, timeout - waitTime);
        if (!IS_OK(ans)) {
            count = recvNodeCount;
            return ans;
        }

        nodebuffer[recvNodeCount++] = node;

        // If this is a zero-position packet point
        if (node.sync & LIDAR_RESP_SYNCBIT) {
            // Calculate delay time
            size_t   size      = _serial->available();
            uint64_t delayTime = 0;
            if (size > TRI_PACKHEADSIZE) {
                size_t packageNum  = 0;
                size_t Number      = 0;
                size_t PackageSize = TRI_PACKMAXNODES;
                packageNum         = size / PackageSize;
                Number             = size % PackageSize;
                delayTime          = packageNum * (PackageSize - TRI_PACKHEADSIZE) * m_PointTime / 2;

                if (Number > TRI_PACKHEADSIZE) {
                    delayTime += m_PointTime * ((Number - TRI_PACKHEADSIZE) / 2);
                }
            }
            nodebuffer[recvNodeCount - 1].delayTime = size * trans_delay + delayTime;

            count = recvNodeCount;
            CheckLaserStatus();
            return RESULT_OK;
        }

        if (recvNodeCount == count) {
            return RESULT_OK;
        }
    }

    count = recvNodeCount;
    return RESULT_FAIL;
}

result_t YDlidarDriver::grabScanData(node_info *nodes, size_t &count, uint32_t timeout) {
    switch (_dataEvent.wait(timeout)) {
        case Event::EVENT_TIMEOUT:
            count = 0;
            return RESULT_TIMEOUT;

        case Event::EVENT_OK: {
            ScopedLocker l(_lock);
            const size_t size_to_copy = std::min(count, _scanNodes.size());
            std::copy_n(_scanNodes.begin(), size_to_copy, nodes);
            count = size_to_copy;
            _scanNodes.clear();
            return RESULT_OK;
        }

        default:
            count = 0;
            return RESULT_FAIL;
    }
}

result_t YDlidarDriver::ascendScanData(node_info *nodebuffer, size_t count) {
    float inc_origin_angle = (float)360.0 / count;
    int   i                = 0;

    for (i = 0; i < (int)count; i++) {
        if (nodebuffer[i].dist == 0) {
            continue;
        } else {
            while (i != 0) {
                i--;
                float expect_angle = (nodebuffer[i + 1].angle >> LIDAR_RESP_ANGLE_SHIFT) / 64.0f - inc_origin_angle;

                if (expect_angle < 0.0f) {
                    expect_angle = 0.0f;
                }

                uint16_t checkbit   = nodebuffer[i].angle & LIDAR_RESP_CHECKBIT;
                nodebuffer[i].angle = (((uint16_t)(expect_angle * 64.0f)) << LIDAR_RESP_ANGLE_SHIFT) + checkbit;
            }

            break;
        }
    }

    if (i == (int)count) {
        return RESULT_FAIL;
    }

    for (i = (int)count - 1; i >= 0; i--) {
        if (nodebuffer[i].dist == 0) {
            continue;
        } else {
            while (i != ((int)count - 1)) {
                i++;
                float expect_angle = (nodebuffer[i - 1].angle >> LIDAR_RESP_ANGLE_SHIFT) / 64.0f + inc_origin_angle;

                if (expect_angle > 360.0f) {
                    expect_angle -= 360.0f;
                }

                uint16_t checkbit   = nodebuffer[i].angle & LIDAR_RESP_CHECKBIT;
                nodebuffer[i].angle = (((uint16_t)(expect_angle * 64.0f)) << LIDAR_RESP_ANGLE_SHIFT) + checkbit;
            }

            break;
        }
    }

    float frontAngle = (nodebuffer[0].angle >> LIDAR_RESP_ANGLE_SHIFT) / 64.0f;

    for (i = 1; i < (int)count; i++) {
        if (nodebuffer[i].dist == 0) {
            float expect_angle = frontAngle + i * inc_origin_angle;

            if (expect_angle > 360.0f) {
                expect_angle -= 360.0f;
            }

            uint16_t checkbit   = nodebuffer[i].angle & LIDAR_RESP_CHECKBIT;
            nodebuffer[i].angle = (((uint16_t)(expect_angle * 64.0f)) << LIDAR_RESP_ANGLE_SHIFT) + checkbit;
        }
    }

    size_t zero_pos   = 0;
    float  pre_degree = (nodebuffer[0].angle >> LIDAR_RESP_ANGLE_SHIFT) / 64.0f;

    for (i = 1; i < (int)count; ++i) {
        float degree = (nodebuffer[i].angle >> LIDAR_RESP_ANGLE_SHIFT) / 64.0f;

        if (zero_pos == 0 && (pre_degree - degree > 180)) {
            zero_pos = i;
            break;
        }

        pre_degree = degree;
    }

    std::vector<node_info> tmpbuffer(count);

    for (i = (int)zero_pos; i < (int)count; i++) {
        tmpbuffer[i - zero_pos] = nodebuffer[i];
    }

    for (i = 0; i < (int)zero_pos; i++) {
        tmpbuffer[i + (int)count - zero_pos] = nodebuffer[i];
    }

    memcpy(nodebuffer, tmpbuffer.data(), count * sizeof(node_info));

    return RESULT_OK;
}

/************************************************************************/
/* get health state of lidar                                            */
/************************************************************************/
result_t YDlidarDriver::getHealth(device_health &health, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    if (m_SingleChannel) {
        if (get_device_health_success) {
            health = this->health_;
            return RESULT_OK;
        }

        health.error_code = 0;
        health.status     = 0;
        return RESULT_OK;
    }

    // For dual-channel lidar, stop first
    stop();

    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_GET_DEVICE_HEALTH)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVHEALTH) {
            return RESULT_FAIL;
        }

        if (response_header.size < sizeof(device_health)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&health), sizeof(health));
    }
    return RESULT_OK;
}

/************************************************************************/
/* get device info of lidar                                             */
/************************************************************************/
result_t YDlidarDriver::getDeviceInfo(device_info &info, uint32_t timeout) {
    result_t ans = RESULT_FAIL;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    // Single channel: only module device information is available
    if (m_SingleChannel) {
        // Obtain device information thrown at startup or embedded in each frame
        if (m_HasDeviceInfo & EPT_Module) {
            info = m_ModuleDevInfo;
            return RESULT_OK;
        } else {
            // If device information is not retrieved, return an invalid record
            info.model = YDLIDAR_S2;
            return RESULT_FAIL;
        }
    }
    // Dual channel: only the baseboard device information can be acquired here
    else {
        if (m_Bottom) {
            flushSerial();
            ScopedLocker l(_cmd_lock);
            if ((ans = sendCommand(LIDAR_CMD_GET_DEVICE_INFO)) != RESULT_OK) {
                return ans;
            }

            lidar_ans_header response_header;
            if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
                return ans;
            }

            if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
                return RESULT_FAIL;
            }

            if (response_header.size < sizeof(device_info)) {
                return RESULT_FAIL;
            }

            if (waitForData(response_header.size, timeout) != RESULT_OK) {
                return RESULT_FAIL;
            }

            getData(reinterpret_cast<uint8_t *>(&info), sizeof(info));
            model = info.model;
            m_HasDeviceInfo |= EPT_Base;
            m_BaseDevInfo = info;
        }
        return ans;
    }
}

bool YDlidarDriver::getDeviceInfoEx(device_info &info, int type) {
    if ((type & EPT_Module) && (m_HasDeviceInfo & EPT_Module)) {
        info = m_ModuleDevInfo;
        return true;
    } else if ((type & EPT_Base) && (m_HasDeviceInfo & EPT_Base)) {
        info = m_BaseDevInfo;
        return true;
    }

    return false;
}

/************************************************************************/
/* the set to signal quality                                            */
/************************************************************************/
void YDlidarDriver::setIntensities(const bool &isintensities) {
    // The frame layout follows at the next createThread() (TriangleFrameParser::configure).
    m_intensities = isintensities;
}

/**
 * @brief Enable automatic reconnection when the lidar encounters errors \n
 * @param[in] enable    Whether auto reconnection is enabled:
 *     true    enable
 *     false   disable
 */
void YDlidarDriver::setAutoReconnect(const bool &enable) {
    isAutoReconnect = enable;
}

void YDlidarDriver::checkTransDelay() {
    // calc stamp
    trans_delay = _serial->getByteTime();
    sample_rate = getDefaultSampleRate(model).front() * 1000;

    switch (model) {
        case YDLIDAR_G4:  // g4
        case YDLIDAR_G5:
        case YDLIDAR_G4PRO:
        case YDLIDAR_F4PRO:
        case YDLIDAR_G6:  // g6
        case YDLIDAR_G7:
        case YDLIDAR_TG15:
        case YDLIDAR_TG30:
        case YDLIDAR_TG50:
            if (m_sampling_rate == -1) {
                sampling_rate _rate;
                _rate.rate = 0;
                getSamplingRate(_rate);
                m_sampling_rate = _rate.rate;
            }

            sample_rate = ConvertLidarToUserSmaple(model, m_sampling_rate);
            sample_rate *= 1000;
            break;

        case YDLIDAR_G2C:
            sample_rate = 4000;
            break;

        case YDLIDAR_G1:
            sample_rate = 9000;
            break;

        case YDLIDAR_G4C:
            sample_rate = 4000;
            break;

        default:
            break;
    }

    m_PointTime = 1e9 / sample_rate;
}

/************************************************************************/
/*  start to scan                                                       */
/************************************************************************/
result_t YDlidarDriver::startScan(bool force, uint32_t timeout) {
    result_t ret;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    if (m_isScanning) {
        return RESULT_OK;
    }

    stop();
    checkTransDelay();
    flushSerial();
    delay(30);
    {
        ScopedLocker l(_cmd_lock);
        // Send start command regardless of single or dual channel
        ret = sendCommand(force ? LIDAR_CMD_FORCE_SCAN : LIDAR_CMD_SCAN);
        if (!IS_OK(ret)) {
            return ret;
        }

        if (!m_SingleChannel)  // Dual-channel lidar
        {
            // Dual-channel lidar needs to wait for a response
            lidar_ans_header response_header;
            if ((ret = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
                return ret;
            }

            if (response_header.type != LIDAR_ANS_TYPE_MEASUREMENT) {
                return RESULT_FAIL;
            }

            if (response_header.size < 5) {
                return RESULT_FAIL;
            }

            // Only retrieve module device information here
            { waitDevicePackage(1000); }
        }

        // Only non-Tmini lidars automatically fetch the intensity flag
        if (m_AutoIntensity) {
            if (!isTminiLidar(model)) {
                // Fetch the intensity flag
                getIntensityFlag();
            }
        }

        // Create the data parsing thread
        ret = createThread();
    }

    if (isSupportMotorCtrl(model)) {
        startWantedMotor();
    }

    m_isScanning = true;

    return ret;
}

result_t YDlidarDriver::stopScan(uint32_t timeout) {
    UNUSED(timeout);

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    ScopedLocker l(_cmd_lock);
    sendCommand(LIDAR_CMD_FORCE_STOP);
    delay(5);
    sendCommand(LIDAR_CMD_STOP);
    delay(5);
    return RESULT_OK;
}

result_t YDlidarDriver::createThread() {
    // Scanning before the thread runs: a disableDataGrabbing() right after this call must not be undone by the
    // thread setting the flag at its start (the old thread did, and then never stopped).
    m_isScanning = true;
    _frameParser.configure(
        TriangleFrameFormat{.intensities = m_intensities, .intensityBit = m_intensityBit, .lidarType = m_LidarType, .model = model});
    _frameNode   = 0;
    _scanThread  = std::jthread([this](std::stop_token stop) { cacheScanData(stop); });
    if (!_scanThread.joinable()) {
        m_isScanning = false;
        logger.error("Fail to create thread");
        return RESULT_FAIL;
    }

    std::ostringstream oss;
    oss << "Create thread 0x" << std::hex << _scanThread.get_id();
    logger.info(oss.str());

    return RESULT_OK;
}

result_t YDlidarDriver::startAutoScan(bool force, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    flushSerial();
    delay(10);
    {

        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(force ? LIDAR_CMD_FORCE_SCAN : LIDAR_CMD_SCAN)) != RESULT_OK) {
            return ans;
        }

        if (!m_SingleChannel) {
            lidar_ans_header response_header;

            if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
                return ans;
            }

            if (response_header.type != LIDAR_ANS_TYPE_MEASUREMENT) {
                return RESULT_FAIL;
            }

            if (response_header.size < 5) {
                return RESULT_FAIL;
            }
        }
    }

    if (isSupportMotorCtrl(model)) {
        startWantedMotor();
    }

    return RESULT_OK;
}

/************************************************************************/
/*   stop scan                                                   */
/************************************************************************/
result_t YDlidarDriver::stop() {
    disableDataGrabbing();
    stopScan();

    if (isSupportMotorCtrl(model)) {
        stopMotor();
    }

    return RESULT_OK;
}

/************************************************************************/
/*  reset device                                                        */
/************************************************************************/
result_t YDlidarDriver::reset(uint32_t timeout) {
    UNUSED(timeout);
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    ScopedLocker l(_cmd_lock);

    if ((ans = sendCommand(LIDAR_CMD_RESET)) != RESULT_OK) {
        return ans;
    }

    return RESULT_OK;
}

/************************************************************************/
/*  startMotor                                                          */
/************************************************************************/
result_t YDlidarDriver::startMotor() {
    ScopedLocker l(_cmd_lock);

    if (m_SupportMotorDtrCtrl) {
        setDTR();
        delay(500);
    } else {
        clearDTR();
        delay(500);
    }

    return RESULT_OK;
}

/************************************************************************/
/*  stopMotor                                                           */
/************************************************************************/
result_t YDlidarDriver::stopMotor() {
    ScopedLocker l(_cmd_lock);

    if (m_SupportMotorDtrCtrl) {
        clearDTR();
        delay(500);
    } else {
        setDTR();
        delay(500);
    }

    return RESULT_OK;
}

/************************************************************************/
/* get the current scan frequency of lidar                              */
/************************************************************************/
result_t YDlidarDriver::getScanFrequency(scan_frequency &frequency, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_GET_AIMSPEED)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != sizeof(frequency)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&frequency), sizeof(frequency));
    }
    return RESULT_OK;
}

/************************************************************************/
/* add the scan frequency by 1Hz each time                              */
/************************************************************************/
result_t YDlidarDriver::setScanFrequencyAdd(scan_frequency &frequency, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_SET_AIMSPEED_ADD)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != sizeof(frequency)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&frequency), sizeof(frequency));
    }
    return RESULT_OK;
}

/************************************************************************/
/* decrease the scan frequency by 1Hz each time                         */
/************************************************************************/
result_t YDlidarDriver::setScanFrequencyDis(scan_frequency &frequency, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_SET_AIMSPEED_DIS)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != sizeof(frequency)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&frequency), sizeof(frequency));
    }
    return RESULT_OK;
}

/************************************************************************/
/* add the scan frequency by 0.1Hz each time                            */
/************************************************************************/
result_t YDlidarDriver::setScanFrequencyAddMic(scan_frequency &frequency, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_SET_AIMSPEED_ADDMIC)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != sizeof(frequency)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&frequency), sizeof(frequency));
    }
    return RESULT_OK;
}

/************************************************************************/
/* decrease the scan frequency by 0.1Hz each time                       */
/************************************************************************/
result_t YDlidarDriver::setScanFrequencyDisMic(scan_frequency &frequency, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_SET_AIMSPEED_DISMIC)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != sizeof(frequency)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&frequency), sizeof(frequency));
    }
    return RESULT_OK;
}

/************************************************************************/
/*  get the sampling rate of lidar                                      */
/************************************************************************/
result_t YDlidarDriver::getSamplingRate(sampling_rate &rate, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_GET_SAMPLING_RATE)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != sizeof(rate)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&rate), sizeof(rate));
        m_sampling_rate = rate.rate;
    }
    return RESULT_OK;
}

/************************************************************************/
/*  the set to sampling rate                                            */
/************************************************************************/
result_t YDlidarDriver::setSamplingRate(sampling_rate &rate, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_SET_SAMPLING_RATE)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != sizeof(rate)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&rate), sizeof(rate));
    }
    return RESULT_OK;
}

/************************************************************************/
/*  the get to zero offset angle                                        */
/************************************************************************/
result_t YDlidarDriver::getZeroOffsetAngle(offset_angle &angle, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_GET_OFFSET_ANGLE)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size < sizeof(offset_angle)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&angle), sizeof(angle));
    }
    return RESULT_OK;
}

/************************************************************************/
/*  the set to heart beat                                               */
/************************************************************************/
result_t YDlidarDriver::setScanHeartbeat(scan_heart_beat &beat, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    disableDataGrabbing();
    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_SET_HEART_BEAT)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size != 1) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&beat), sizeof(beat));
    }
    return RESULT_OK;
}

/************************************************************************/
/*  the get to zero offset angle                                        */
/************************************************************************/
result_t YDlidarDriver::getAutoZeroOffsetAngle(offset_angle &angle, uint32_t timeout) {
    result_t ans;

    if (!m_isConnected) {
        return RESULT_FAIL;
    }

    flushSerial();
    {
        ScopedLocker l(_cmd_lock);

        if ((ans = sendCommand(LIDAR_CMD_GET_OFFSET_ANGLE)) != RESULT_OK) {
            return ans;
        }

        lidar_ans_header response_header;

        if ((ans = waitResponseHeader(&response_header, timeout)) != RESULT_OK) {
            return ans;
        }

        if (response_header.type != LIDAR_ANS_TYPE_DEVINFO) {
            return RESULT_FAIL;
        }

        if (response_header.size < sizeof(offset_angle)) {
            return RESULT_FAIL;
        }

        if (waitForData(response_header.size, timeout) != RESULT_OK) {
            return RESULT_FAIL;
        }

        getData(reinterpret_cast<uint8_t *>(&angle), sizeof(angle));
    }
    return RESULT_OK;
}

std::string YDlidarDriver::getSDKVersion() {
    return YDLIDAR_SDK_VERSION_STR;
}

std::map<std::string, std::string> YDlidarDriver::lidarPortList() {
    std::vector<PortInfo>              lst = list_ports();
    std::map<std::string, std::string> ports;

    for (std::vector<PortInfo>::iterator it = lst.begin(); it != lst.end(); it++) {
        std::string port = "ydlidar" + (*it).device_id;
        ports[port]      = (*it).port;
    }

    return ports;
}

result_t YDlidarDriver::parseHeader(uint8_t &zero, uint32_t &headPos, uint32_t timeout) {
    int            recvPos                      = 0;
    uint32_t       startTime                    = getms();
    uint32_t       waitTime                     = 0;
    uint8_t        package_type                 = 0;
    result_t       ans                          = RESULT_TIMEOUT;
    static uint8_t s_buff[TRI_PACKHEADSIZE * 2] = {0};

    while ((waitTime = getms() - startTime) <= timeout) {
        size_t remainSize = TRI_PACKHEADSIZE - recvPos;
        size_t recvSize   = 0;
        ans               = waitForData(remainSize, timeout - waitTime, &recvSize);

        if (!IS_OK(ans)) {
            return ans;
        }

        if (recvSize > remainSize) {
            recvSize = remainSize;
        }

        getData(s_buff, recvSize);
        for (size_t pos = 0; pos < recvSize; ++pos) {
            uint8_t c = s_buff[pos];
            m_dataPos++;

            switch (recvPos) {
                case 0:
                    if (c != PH1) {
                        continue;
                    }

                    headPos = m_dataPos;
                    break;

                case 1:
                    if (c != PH2) {
                        recvPos = 0;
                        continue;
                    } else if (c == PH1) {
                        recvPos = 1;
                        continue;
                    }

                    break;

                case 2:
                    package_type = c & 0x01;  // Whether this is the zero-position packet flag
                    zero         = (package_type == CT_RingStart);
                    break;

                case 3:
                    // package_Sample_Num = c;
                    break;

                case 4:
                    if (c & LIDAR_RESP_CHECKBIT) {
                    } else {
                        recvPos = 0;
                        continue;
                    }
                    break;

                case 5:
                    break;

                case 6:
                    if (c & LIDAR_RESP_CHECKBIT) {
                    } else {
                        recvPos = 0;
                        continue;
                    }
                    break;

                case 7:
                case 8:
                case 9:
                default:
                    break;
            }

            recvPos++;
        }

        if (recvPos == TRI_PACKHEADSIZE) {
            ans = RESULT_OK;
            break;
        }

        ans = RESULT_TIMEOUT;
    }

    return ans;
}

#define ZERO_OFFSET12 12  // Zero-position packet length 12 (without intensity)
#define ZERO_OFFSET13 13  // Zero-position packet length 13 (with intensity)
result_t YDlidarDriver::getIntensityFlag() {
    // Only applies to triangular lidars
    if (!isTriangleLidar(m_LidarType)) {
        return RESULT_OK;
    }

    logger.info("Start to getting intensity flag");

    m_dataPos           = 0;
    uint32_t lastOffset = 0;
    // Iterate across 5 rotations; if consistent, treat as accurate
    int i = 5;
    while (i-- > 0) {
        uint8_t  zero     = 0;  // Zero-position packet marker
        uint32_t headPos  = 0;  // Packet header position
        uint32_t offset   = 0;  // Zero-position packet length in current revolution
        uint8_t  lastZero = 0;  // Whether the previous packet was zero-position
        uint32_t lastPos  = 0;  // Previous packet header position

        while (IS_OK(parseHeader(zero, headPos, 500))) {
            if (zero) {
                lastZero = 1;
            } else {
                if (lastZero) {
                    lastZero = 0;

                    offset = headPos - lastPos;
                    if (offset != ZERO_OFFSET12 && offset != ZERO_OFFSET13) {
                        break;
                    }

                    if (lastOffset && lastOffset != offset) {
                        logger.warning("Fail to getting intensity");
                        return RESULT_FAIL;
                    }

                    lastOffset = offset;
                    break;
                }
            }

            lastPos = headPos;
        }
    }

    if (lastOffset) {
        if (lastOffset == ZERO_OFFSET12) {
            setIntensities(false);
        } else if (lastOffset == ZERO_OFFSET13) {
            setIntensities(true);
            m_intensityBit = 8;
        }
        logger.info("Auto set intensity {}", m_intensities);
    }

    logger.info("End to getting intensity flag");

    return RESULT_OK;
}

bool YDlidarDriver::getPitchAngle(float &pitch) {
    if (!m_isConnected || m_SingleChannel) {
        return false;
    }

    result_t     ret = RESULT_OK;
    ScopedLocker l(_cmd_lock);
    ret = sendCommand(LIDAR_CMD_GETPITCH);

    if (!IS_OK(ret)) {
        return false;
    }

    uint32_t timeout = TIMEOUT_300;
    uint32_t st      = getms();
    uint32_t wt      = 0;
    while ((wt = getms() - st) <= timeout) {
        struct lidar_ans_header head = {};
        ret                   = waitResponseHeader(&head, timeout);
        if (!IS_OK(ret)) {
            return false;
        }

        if (head.type != LIDAR_ANS_TYPE_PITCH) {
            continue;
        }

        if (head.size < 4) {  // Data size is 4 bytes
            return false;
        }

        ret = waitForData(head.size, timeout);
        if (!IS_OK(ret)) {
            return false;
        }

        int32_t p = 0;
        getData(reinterpret_cast<uint8_t *>(&p), 4);
        pitch = p / 100.0f;  // Scaled down by 100
        return true;
    }

    return false;
}

}  // namespace ydlidar
