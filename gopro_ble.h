#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// ============================================================================
// Open GoPro BLE Protocol (HERO9 / HERO10 / HERO11 / HERO12 / HERO13 / Mini)
// Reference: https://gopro.github.io/OpenGoPro/ble/
//
// Service UUID (advertised & GATT): 0xFEA6 (0000fea6-0000-1000-8000-00805f9b34fb)
// Characteristics:
//   Command Req  (GP-0072): b5f90072-aa8d-11e3-9046-0002a5d5c51b
//   Command Resp (GP-0073): b5f90073-aa8d-11e3-9046-0002a5d5c51b
//   Query Req    (GP-0076): b5f90076-aa8d-11e3-9046-0002a5d5c51b
//   Query Resp   (GP-0077): b5f90077-aa8d-11e3-9046-0002a5d5c51b
// ============================================================================

namespace gopro_ble {

constexpr uint16_t BLE_SERVICE_UUID16 = 0xFEA6;
constexpr const char* UUID_CMD_REQ    = "b5f90072-aa8d-11e3-9046-0002a5d5c51b";
constexpr const char* UUID_CMD_RESP   = "b5f90073-aa8d-11e3-9046-0002a5d5c51b";
constexpr const char* UUID_QUERY_REQ  = "b5f90076-aa8d-11e3-9046-0002a5d5c51b";
constexpr const char* UUID_QUERY_RESP = "b5f90077-aa8d-11e3-9046-0002a5d5c51b";

// Shutter commands written to GP-0072
constexpr uint8_t CMD_SHUTTER_ON[4]  = {0x03, 0x01, 0x01, 0x01};
constexpr uint8_t CMD_SHUTTER_OFF[4] = {0x03, 0x01, 0x01, 0x00};

// Query IDs
constexpr uint8_t QUERY_GET_STATUS           = 0x13;
constexpr uint8_t QUERY_REG_STATUS_UPDATES   = 0x53;
constexpr uint8_t QUERY_ASYNC_STATUS_NOTIFY  = 0x93;

// Status IDs
constexpr uint8_t STATUS_ENCODING    = 0x0A; // 10: 1 = recording, 0 = idle
constexpr uint8_t STATUS_BATTERY_PCT = 0x46; // 70: 0..100 %

// Register for encoding + battery percentage notifications on GP-0076
constexpr uint8_t CMD_REG_STATUS[4] = {0x03, QUERY_REG_STATUS_UPDATES, STATUS_ENCODING, STATUS_BATTERY_PCT};

struct Status {
  bool    hasEncoding = false;
  bool    encoding = false;
  bool    hasBattery = false;
  uint8_t batteryPct = 0;
};

// Reassembles Open GoPro BLE packets (5-bit / 13-bit / 16-bit headers + continuation 0x80)
// and parses Query Response TLVs (0x13, 0x53, 0x93).
class QueryPacketParser {
public:
  void reset() {
    expected_ = 0;
    len_ = 0;
  }

  // Feed one BLE notification from GP-0077. Returns true when a complete
  // status query response is parsed and updates `status`.
  bool feed(const uint8_t* data, size_t n, Status& status) {
    if (!data || n == 0) {
      return false;
    }
    const uint8_t hdr = data[0];
    if ((hdr & 0x80) == 0) {
      // Start packet
      len_ = 0;
      const uint8_t typeBits = (hdr >> 5) & 0x03;
      size_t hdrSize = 1;
      if (typeBits == 0) {
        expected_ = hdr & 0x1F;
        hdrSize = 1;
      } else if (typeBits == 1 && n >= 2) {
        expected_ = (static_cast<size_t>(hdr & 0x1F) << 8) | data[1];
        hdrSize = 2;
      } else if (typeBits == 2 && n >= 3) {
        expected_ = (static_cast<size_t>(data[1]) << 8) | data[2];
        hdrSize = 3;
      } else {
        reset();
        return false;
      }
      if (expected_ > sizeof(buf_)) {
        reset();
        return false;
      }
      append(data + hdrSize, n - hdrSize);
    } else {
      // Continuation packet: strip 1-byte header
      if (expected_ == 0) {
        return false;
      }
      append(data + 1, n - 1);
    }

    if (expected_ > 0 && len_ >= expected_) {
      const bool ok = parsePayload(buf_, expected_, status);
      reset();
      return ok;
    }
    return false;
  }

private:
  void append(const uint8_t* src, size_t n) {
    if (len_ + n > sizeof(buf_)) {
      n = sizeof(buf_) - len_;
    }
    if (n > 0) {
      memcpy(&buf_[len_], src, n);
      len_ += n;
    }
  }

  static bool parsePayload(const uint8_t* p, size_t n, Status& status) {
    if (n < 2) {
      return false;
    }
    const uint8_t queryId = p[0];
    const uint8_t errCode = p[1];
    if (errCode != 0) {
      return false;
    }
    if (queryId != QUERY_GET_STATUS &&
        queryId != QUERY_REG_STATUS_UPDATES &&
        queryId != QUERY_ASYNC_STATUS_NOTIFY) {
      return false;
    }
    size_t idx = 2;
    bool updated = false;
    while (idx + 2 <= n) {
      const uint8_t id  = p[idx];
      const uint8_t len = p[idx + 1];
      idx += 2;
      if (idx + len > n) {
        break;
      }
      if (id == STATUS_ENCODING && len >= 1) {
        status.encoding = (p[idx] != 0);
        status.hasEncoding = true;
        updated = true;
      } else if (id == STATUS_BATTERY_PCT && len >= 1) {
        status.batteryPct = p[idx];
        status.hasBattery = true;
        updated = true;
      }
      idx += len;
    }
    return updated;
  }

  uint8_t buf_[256] = {0};
  size_t expected_ = 0;
  size_t len_ = 0;
};

} // namespace gopro_ble
