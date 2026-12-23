#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
// Betaflight 2025.12+ MSPv2 OSD Custom Messages (MSP2_SET_TEXT 0x3007)
//
// MSPv2 request frame:
//   [0]     '$'
//   [1]     'X'
//   [2]     '<'
//   [3]     flags (0x00)
//   [4..5]  cmd   (uint16 LE = 0x3007)
//   [6..7]  size  (uint16 LE = 2 + textLen)
//   [8]     type  (7=Custom Msg 1, 8=Custom Msg 2, 9=Custom Msg 3, 10=Custom Msg 4)
//   [9]     textLen (uint8)
//   [10..]  ASCII text bytes (not null-terminated)
//   [last]  CRC8-DVB-S2 (poly 0xD5, init 0x00) over bytes [3 .. 9+textLen]
// ============================================================================

namespace msp_osd {

constexpr uint16_t MSP2_SET_TEXT = 0x3007;
constexpr uint8_t  TEXT_TYPE_CUSTOM_MSG_1 = 7;
constexpr uint8_t  TEXT_TYPE_CUSTOM_MSG_2 = 8;
constexpr uint8_t  TEXT_TYPE_CUSTOM_MSG_3 = 9;
constexpr uint8_t  TEXT_TYPE_CUSTOM_MSG_4 = 10;
constexpr size_t   MAX_OSD_TEXT_LEN = 30;

inline uint8_t crc8DvbS2(uint8_t crc, uint8_t a) {
  crc ^= a;
  for (int i = 0; i < 8; ++i) {
    if (crc & 0x80) {
      crc = static_cast<uint8_t>((crc << 1) ^ 0xD5);
    } else {
      crc = static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

inline size_t buildMsp2SetText(
    uint8_t* outBuf,
    size_t outCap,
    uint8_t textType,
    const char* text) {
  if (!outBuf || !text) {
    return 0;
  }
  size_t textLen = strlen(text);
  if (textLen > MAX_OSD_TEXT_LEN) {
    textLen = MAX_OSD_TEXT_LEN;
  }
  const uint16_t payloadLen = static_cast<uint16_t>(2 + textLen);
  const size_t totalLen = 8 + payloadLen + 1;
  if (outCap < totalLen) {
    return 0;
  }

  outBuf[0] = '$';
  outBuf[1] = 'X';
  outBuf[2] = '<';
  outBuf[3] = 0x00; // flags
  outBuf[4] = static_cast<uint8_t>(MSP2_SET_TEXT & 0xFF);
  outBuf[5] = static_cast<uint8_t>((MSP2_SET_TEXT >> 8) & 0xFF);
  outBuf[6] = static_cast<uint8_t>(payloadLen & 0xFF);
  outBuf[7] = static_cast<uint8_t>((payloadLen >> 8) & 0xFF);
  outBuf[8] = textType;
  outBuf[9] = static_cast<uint8_t>(textLen);
  if (textLen > 0) {
    memcpy(&outBuf[10], text, textLen);
  }

  uint8_t crc = 0;
  for (size_t i = 3; i < static_cast<size_t>(8) + payloadLen; ++i) {
    crc = crc8DvbS2(crc, outBuf[i]);
  }
  outBuf[8 + payloadLen] = crc;
  return totalLen;
}

struct OsdTelemetry {
  bool     camConnected = false;
  bool     isRecording = false;
  bool     isGoPro = false;
  uint8_t  batteryPct = 0;
  bool     hasBattery = false;
  uint16_t recSec = 0;
  bool     gpsValid = false;
  uint32_t gpsSats = 0;
  bool     armed = false;
};

// Format a template with tokens:
//   {cam}  -> "DJI" / "GP" / "---"
//   {link} -> "OK" / "SCAN"
//   {rec}  -> "REC" / "IDLE" / "SCAN"
//   {dur}  -> "MM:SS" when recording, "" otherwise
//   {bat}  -> "82%" or "--"
//   {gps}  -> "FIX" / "NO"
//   {sats} -> "14" or "0"
//   {arm}  -> "ARM" / "DIS"
inline void formatTemplate(
    const char* tmpl,
    char* out,
    size_t outCap,
    const OsdTelemetry& t) {
  if (!tmpl || !out || outCap == 0) {
    return;
  }
  char buf[64];
  size_t pos = 0;
  auto appendStr = [&](const char* s) {
    while (*s && pos + 1 < sizeof(buf)) {
      buf[pos++] = *s++;
    }
  };

  for (size_t i = 0; tmpl[i] != '\0' && pos + 1 < sizeof(buf);) {
    if (tmpl[i] == '{') {
      const char* end = strchr(&tmpl[i], '}');
      if (end) {
        const size_t tokLen = static_cast<size_t>(end - &tmpl[i] - 1);
        char tok[16] = {0};
        if (tokLen < sizeof(tok)) {
          memcpy(tok, &tmpl[i + 1], tokLen);
        }
        char tmp[16];
        if (strcmp(tok, "cam") == 0) {
          appendStr(t.camConnected ? (t.isGoPro ? "GP" : "DJI") : "---");
        } else if (strcmp(tok, "link") == 0) {
          appendStr(t.camConnected ? (t.isGoPro ? "GP OK" : "DJI OK") : "SCAN");
        } else if (strcmp(tok, "rec") == 0) {
          appendStr(!t.camConnected ? "SCAN" : (t.isRecording ? "REC" : "IDLE"));
        } else if (strcmp(tok, "dur") == 0) {
          if (t.camConnected && t.isRecording) {
            snprintf(tmp, sizeof(tmp), "%02u:%02u",
                     static_cast<unsigned>(t.recSec / 60),
                     static_cast<unsigned>(t.recSec % 60));
            appendStr(tmp);
          }
        } else if (strcmp(tok, "bat") == 0) {
          if (t.camConnected && t.hasBattery) {
            snprintf(tmp, sizeof(tmp), "%u%%", static_cast<unsigned>(t.batteryPct));
            appendStr(tmp);
          } else {
            appendStr("--");
          }
        } else if (strcmp(tok, "gps") == 0) {
          appendStr(t.gpsValid ? "FIX" : "NO");
        } else if (strcmp(tok, "sats") == 0) {
          snprintf(tmp, sizeof(tmp), "%lu", static_cast<unsigned long>(t.gpsSats));
          appendStr(tmp);
        } else if (strcmp(tok, "arm") == 0) {
          appendStr(t.armed ? "ARM" : "DIS");
        }
        i = static_cast<size_t>(end - tmpl) + 1;
        continue;
      }
    }
    buf[pos++] = tmpl[i++];
  }

  // Trim trailing spaces (e.g. from "{rec} {dur}" when not recording)
  while (pos > 0 && buf[pos - 1] == ' ') {
    --pos;
  }
  if (pos > MAX_OSD_TEXT_LEN) {
    pos = MAX_OSD_TEXT_LEN;
  }
  if (pos >= outCap) {
    pos = outCap - 1;
  }
  memcpy(out, buf, pos);
  out[pos] = '\0';
}

} // namespace msp_osd
