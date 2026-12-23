#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// DJI R SDK BLE Protocol (Osmo Action 4 / 5 Pro / 6 / Osmo 360)
// Reference: https://github.com/dji-sdk/Osmo-GPS-Controller-Demo
//
// Frame layout (all multi-byte integers are little-endian):
//   [0]     SOF      = 0xAA
//   [1..2]  Ver/Len  = bits[15:10]=version(0), bits[9:0]=total frame length
//   [3]     CmdType  = bits[4:0]=respType (0=none, 1=opt, 2=req), bit[5]=isAck
//   [4]     ENC      = 0x00 (unencrypted)
//   [5..7]  RES      = 0x00, 0x00, 0x00
//   [8..9]  SEQ      = 16-bit sequence number
//   [10..11] CRC-16  = CRC-16/ARC(poly=0xA001, init=0x3AA3) over bytes [0..9]
//   [12]    CmdSet
//   [13]    CmdID
//   [14..14+P-1] Payload (P bytes)
//   [14+P..17+P] CRC-32 = CRC-32(poly=0xEDB88320, init=0x3AA3) over [0..13+P]
// ============================================================================

namespace dji_rsdk {

constexpr uint16_t BLE_SERVICE_UUID = 0xFFF0;
constexpr uint16_t BLE_NOTIFY_UUID  = 0xFFF4;
constexpr uint16_t BLE_WRITE_UUID   = 0xFFF5;

constexpr uint8_t SOF_RSDK = 0xAA;
constexpr uint8_t SOF_DUML = 0x55;

constexpr size_t HEADER_SIZE   = 12; // SOF..CRC16
constexpr size_t FOOTER_SIZE   = 4;  // CRC32
constexpr size_t MIN_FRAME_LEN = HEADER_SIZE + 2 + FOOTER_SIZE; // 18 bytes
constexpr size_t MAX_FRAME_LEN = 256;

// Known DJI camera device IDs
constexpr uint32_t DEV_ID_ACTION_4     = 0x0000FF33;
constexpr uint32_t DEV_ID_ACTION_5_PRO = 0x0000FF44;
constexpr uint32_t DEV_ID_ACTION_6     = 0x0000FF55;
constexpr uint32_t DEV_ID_OSMO_360     = 0x0000FF66;

// CmdType flags
constexpr uint8_t CMD_NO_RESPONSE     = 0x00;
constexpr uint8_t CMD_RESPONSE_OR_NOT = 0x01;
constexpr uint8_t CMD_WAIT_RESULT     = 0x02;
constexpr uint8_t ACK_NO_RESPONSE     = 0x20;
constexpr uint8_t ACK_BIT_MASK        = 0x20;

// Command sets / IDs
constexpr uint8_t CMDSET_GENERAL      = 0x00;
constexpr uint8_t CMDID_CONNECT_REQ   = 0x19;

constexpr uint8_t CMDSET_CAMERA       = 0x1D;
constexpr uint8_t CMDID_STATUS_PUSH   = 0x02;
constexpr uint8_t CMDID_RECORD_CTRL   = 0x03;
constexpr uint8_t CMDID_STATUS_SUB    = 0x05;

// Camera status values in 0x1D/0x02 byte[1]
constexpr uint8_t CAM_STATUS_SCREEN_OFF    = 0x00;
constexpr uint8_t CAM_STATUS_IDLE          = 0x01;
constexpr uint8_t CAM_STATUS_PLAYBACK      = 0x02;
constexpr uint8_t CAM_STATUS_RECORDING     = 0x03;
constexpr uint8_t CAM_STATUS_PRERECORDING  = 0x05;

// Little-endian helpers
inline void putU16LE(uint8_t* dst, uint16_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFF);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
}

inline void putU32LE(uint8_t* dst, uint32_t v) {
  dst[0] = static_cast<uint8_t>(v & 0xFF);
  dst[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  dst[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
  dst[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

inline uint16_t getU16LE(const uint8_t* src) {
  return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline uint32_t getU32LE(const uint8_t* src) {
  return static_cast<uint32_t>(src[0]) |
         (static_cast<uint32_t>(src[1]) << 8) |
         (static_cast<uint32_t>(src[2]) << 16) |
         (static_cast<uint32_t>(src[3]) << 24);
}

// Reflected CRC-16 (poly 0xA001, init 0x3AA3, no final XOR)
inline uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0x3AA3;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      if (crc & 1) {
        crc = (crc >> 1) ^ 0xA001;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

// Reflected CRC-32 (poly 0xEDB88320, init 0x00003AA3, no final XOR)
inline uint32_t crc32(const uint8_t* data, size_t len) {
  uint32_t crc = 0x00003AA3UL;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      if (crc & 1UL) {
        crc = (crc >> 1) ^ 0xEDB88320UL;
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

// Build a complete DJI R SDK frame into outBuf. Returns total length, or 0 on overflow.
inline size_t buildFrame(
    uint8_t* outBuf,
    size_t outCapacity,
    uint8_t cmdType,
    uint16_t seq,
    uint8_t cmdSet,
    uint8_t cmdId,
    const uint8_t* payload,
    size_t payloadLen) {
  const size_t totalLen = HEADER_SIZE + 2 + payloadLen + FOOTER_SIZE;
  if (totalLen > outCapacity || totalLen > 0x03FF) {
    return 0;
  }

  outBuf[0] = SOF_RSDK;
  putU16LE(&outBuf[1], static_cast<uint16_t>(totalLen & 0x03FF));
  outBuf[3] = cmdType;
  outBuf[4] = 0x00; // ENC = none
  outBuf[5] = 0x00; // RES[0]
  outBuf[6] = 0x00; // RES[1]
  outBuf[7] = 0x00; // RES[2]
  putU16LE(&outBuf[8], seq);
  putU16LE(&outBuf[10], crc16(outBuf, 10));

  outBuf[12] = cmdSet;
  outBuf[13] = cmdId;
  if (payloadLen > 0 && payload != nullptr) {
    memcpy(&outBuf[14], payload, payloadLen);
  }

  const uint32_t c32 = crc32(outBuf, 14 + payloadLen);
  putU32LE(&outBuf[14 + payloadLen], c32);
  return totalLen;
}

// Connection Request (0x00 / 0x19) - Controller -> Camera (33-byte payload)
inline size_t buildConnectRequest(
    uint8_t* outBuf,
    size_t outCap,
    uint16_t seq,
    uint32_t controllerDeviceId,
    const uint8_t mac6[6],
    uint8_t verifyMode,
    uint16_t verifyCode) {
  uint8_t payload[33];
  memset(payload, 0, sizeof(payload));
  putU32LE(&payload[0], controllerDeviceId);
  payload[4] = 6; // mac_addr_len
  memcpy(&payload[5], mac6, 6);
  // payload[21..24] fw_version = 0 (prevents camera from pushing remote FW updates)
  // payload[25] conidx = 0
  payload[26] = verifyMode; // 1 = first pair popup, 0 = reconnect silently if paired
  putU16LE(&payload[27], verifyCode);
  // payload[29..32] reserved = 0
  return buildFrame(outBuf, outCap, CMD_RESPONSE_OR_NOT, seq,
                    CMDSET_GENERAL, CMDID_CONNECT_REQ, payload, sizeof(payload));
}

// Connection Response (0x00 / 0x19) - Controller -> Camera ACK (9-byte payload)
inline size_t buildConnectResponse(
    uint8_t* outBuf,
    size_t outCap,
    uint16_t echoSeq,
    uint32_t controllerDeviceId,
    uint8_t retCode = 0x00,
    uint32_t cameraNumber = 0) {
  uint8_t payload[9];
  putU32LE(&payload[0], controllerDeviceId);
  payload[4] = retCode;
  putU32LE(&payload[5], cameraNumber);
  return buildFrame(outBuf, outCap, ACK_NO_RESPONSE, echoSeq,
                    CMDSET_GENERAL, CMDID_CONNECT_REQ, payload, sizeof(payload));
}

// Camera Status Subscription (0x1D / 0x05) - 6-byte payload
inline size_t buildStatusSubscribe(
    uint8_t* outBuf,
    size_t outCap,
    uint16_t seq,
    uint8_t pushMode = 3,   // 3 = periodic + immediate on status change
    uint8_t pushFreq = 20)  // 20 = 2.0 Hz (fixed per DJI spec)
{
  uint8_t payload[6] = { pushMode, pushFreq, 0, 0, 0, 0 };
  return buildFrame(outBuf, outCap, CMD_RESPONSE_OR_NOT, seq,
                    CMDSET_CAMERA, CMDID_STATUS_SUB, payload, sizeof(payload));
}

// Recording Control (0x1D / 0x03) - 9-byte payload
// start == true  -> record_ctrl = 0 (Start recording)
// start == false -> record_ctrl = 1 (Stop recording)
inline size_t buildRecordControl(
    uint8_t* outBuf,
    size_t outCap,
    uint16_t seq,
    uint32_t targetDeviceId,
    bool start) {
  uint8_t payload[9];
  putU32LE(&payload[0], targetDeviceId);
  payload[4] = start ? 0x00 : 0x01;
  payload[5] = 0x00;
  payload[6] = 0x00;
  payload[7] = 0x00;
  payload[8] = 0x00;
  return buildFrame(outBuf, outCap, CMD_RESPONSE_OR_NOT, seq,
                    CMDSET_CAMERA, CMDID_RECORD_CTRL, payload, sizeof(payload));
}

// ----------------------------------------------------------------------------
// GPS Data Push (0x00 / 0x17) - 48-byte payload, camera embeds it into the video
// for DJI telemetry overlays. Response is optional (we send CmdType 0x00).
// ----------------------------------------------------------------------------
constexpr uint8_t CMDID_GPS_PUSH = 0x17;
constexpr size_t  GPS_PAYLOAD_LEN = 48;
constexpr int     GPS_TZ_OFFSET_HOURS = 8; // DJI spec encodes the time as UTC+8

struct GpsFix {
  bool     valid = false;
  // UTC date/time
  int      year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
  int32_t  lat_e7 = 0;      // degrees * 1e7
  int32_t  lon_e7 = 0;      // degrees * 1e7
  int32_t  height_mm = 0;   // altitude MSL in millimetres
  float    vNorth_cms = 0;  // cm/s
  float    vEast_cms = 0;   // cm/s
  float    vDown_cms = 0;   // cm/s (positive = descending)
  uint32_t vAcc_mm = 0;
  uint32_t hAcc_mm = 0;
  uint32_t sAcc_cms = 0;
  uint32_t sats = 0;
};

inline bool isLeapYear(int y) { return (y % 4 == 0 && y % 100 != 0) || (y % 400 == 0); }

inline int daysInMonth(int y, int m) {
  static const uint8_t d[12] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  return (m == 2 && isLeapYear(y)) ? 29 : d[(m - 1) % 12];
}

// Shift a UTC date/time forward by `hours` (0..23), rolling day/month/year.
inline void addHours(int& y, int& mo, int& d, int& h, int hours) {
  h += hours;
  while (h >= 24) {
    h -= 24;
    if (++d > daysInMonth(y, mo)) {
      d = 1;
      if (++mo > 12) {
        mo = 1;
        ++y;
      }
    }
  }
}

inline size_t buildGpsPush(uint8_t* outBuf, size_t outCap, uint16_t seq, const GpsFix& f) {
  int y = f.year, mo = f.month, d = f.day, h = f.hour;
  addHours(y, mo, d, h, GPS_TZ_OFFSET_HOURS);

  uint8_t p[GPS_PAYLOAD_LEN];
  putU32LE(&p[0],  static_cast<uint32_t>(y * 10000 + mo * 100 + d));
  putU32LE(&p[4],  static_cast<uint32_t>(h * 10000 + f.minute * 100 + f.second));
  putU32LE(&p[8],  static_cast<uint32_t>(f.lon_e7));
  putU32LE(&p[12], static_cast<uint32_t>(f.lat_e7));
  putU32LE(&p[16], static_cast<uint32_t>(f.height_mm));
  // IEEE-754 float, little-endian (ESP32 / x86 are LE)
  memcpy(&p[20], &f.vNorth_cms, 4);
  memcpy(&p[24], &f.vEast_cms, 4);
  memcpy(&p[28], &f.vDown_cms, 4);
  putU32LE(&p[32], f.vAcc_mm);
  putU32LE(&p[36], f.hAcc_mm);
  putU32LE(&p[40], f.sAcc_cms);
  putU32LE(&p[44], f.sats);
  return buildFrame(outBuf, outCap, CMD_NO_RESPONSE, seq,
                    CMDSET_GENERAL, CMDID_GPS_PUSH, p, sizeof(p));
}

// Build the 9-byte manufacturer data for DJI WKP wake-up broadcast:
//   "WKP" (0x57, 0x4B, 0x50) + camera MAC reversed (little-endian).
// In BLE AD format this becomes: 0A FF 57 4B 50 <mac5> <mac4> <mac3> <mac2> <mac1> <mac0>.
inline void buildWakeMfgData(uint8_t out9[9], const uint8_t camMac6[6]) {
  out9[0] = 0x57; // 'W'
  out9[1] = 0x4B; // 'K'
  out9[2] = 0x50; // 'P'
  for (int i = 0; i < 6; ++i) {
    out9[3 + i] = camMac6[5 - i];
  }
}

struct ParsedFrame {
  uint8_t cmdType;
  uint16_t seq;
  uint8_t cmdSet;
  uint8_t cmdId;
  const uint8_t* payload;
  size_t payloadLen;
  bool isAck() const { return (cmdType & ACK_BIT_MASK) != 0; }
};

struct CameraStatus {
  uint8_t cameraMode;
  uint8_t cameraStatus;
  uint16_t recordTimeSec;
  uint8_t powerMode;
  uint8_t batteryPct;

  bool isRecording() const { return cameraStatus == CAM_STATUS_RECORDING; }
  bool isAsleep() const { return powerMode == 3; }
};

inline bool parseCameraStatus(const uint8_t* payload, size_t len, CameraStatus& out) {
  if (len < 38) {
    return false;
  }
  out.cameraMode    = payload[0];
  out.cameraStatus  = payload[1];
  out.recordTimeSec = getU16LE(&payload[5]);
  out.powerMode     = payload[28];
  out.batteryPct    = payload[37];
  return true;
}

// Streaming reassembler for BLE notifications on 0xFFF4.
// Handles multi-packet fragmentation and skips interleaved 0x55 DUML packets.
class FrameStreamParser {
 public:
  void reset() { bufLen_ = 0; }

  template <typename Callback>
  void feed(const uint8_t* data, size_t len, Callback&& onFrame) {
    for (size_t i = 0; i < len; ++i) {
      if (bufLen_ >= sizeof(buf_)) {
        // Overflow safety: discard oldest byte
        memmove(buf_, buf_ + 1, sizeof(buf_) - 1);
        bufLen_ = sizeof(buf_) - 1;
      }
      buf_[bufLen_++] = data[i];
      drain(onFrame);
    }
  }

 private:
  uint8_t buf_[MAX_FRAME_LEN * 2];
  size_t bufLen_ = 0;

  void dropPrefix(size_t n) {
    if (n >= bufLen_) {
      bufLen_ = 0;
    } else if (n > 0) {
      memmove(buf_, buf_ + n, bufLen_ - n);
      bufLen_ -= n;
    }
  }

  template <typename Callback>
  void drain(Callback&& onFrame) {
    while (bufLen_ > 0) {
      // Align to SOF = 0xAA (skipping any 0x55 DUML telemetry or noise)
      if (buf_[0] != SOF_RSDK) {
        size_t pos = 1;
        while (pos < bufLen_ && buf_[pos] != SOF_RSDK) {
          ++pos;
        }
        dropPrefix(pos);
        if (bufLen_ == 0) {
          return;
        }
      }

      if (bufLen_ < HEADER_SIZE) {
        return; // Wait for full header
      }

      const uint16_t verLen   = getU16LE(&buf_[1]);
      const uint16_t frameLen = verLen & 0x03FF;
      const uint16_t hdrCrc   = getU16LE(&buf_[10]);

      if (frameLen < MIN_FRAME_LEN || frameLen > MAX_FRAME_LEN ||
          hdrCrc != crc16(buf_, 10)) {
        // False 0xAA byte (e.g., inside a DUML payload) -> advance by 1 byte
        dropPrefix(1);
        continue;
      }

      if (bufLen_ < frameLen) {
        return; // Wait for remaining fragments
      }

      const uint32_t expectedCrc32 = getU32LE(&buf_[frameLen - 4]);
      const uint32_t actualCrc32   = crc32(buf_, frameLen - 4);
      if (expectedCrc32 != actualCrc32) {
        dropPrefix(1);
        continue;
      }

      ParsedFrame frame;
      frame.cmdType    = buf_[3];
      frame.seq        = getU16LE(&buf_[8]);
      frame.cmdSet     = buf_[12];
      frame.cmdId      = buf_[13];
      frame.payload    = &buf_[14];
      frame.payloadLen = frameLen - HEADER_SIZE - 2 - FOOTER_SIZE;

      onFrame(frame);
      dropPrefix(frameLen);
    }
  }
};

} // namespace dji_rsdk
