#pragma once

#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "dji_rsdk.h"

// ============================================================================
// Passive GPS stream parser. Listens to a u-blox / NMEA GPS module's TX line
// (the same line the flight controller reads) and produces dji_rsdk::GpsFix.
//
//  * UBX  : NAV-PVT (class 0x01, id 0x07, 92 bytes) - what Betaflight's
//           auto-config normally selects on M8/M9/M10 modules.
//  * NMEA : (opt-in via setNmeaEnabled) RMC (time/date/pos/speed/course) + GGA (sats/HDOP/altitude) -
//           Betaflight with gps_provider = NMEA, or any generic module.
//
// Both formats may be mixed on the wire; the parser resyncs on its own.
// ============================================================================

namespace gps_input {

class GpsParser {
public:
  // Feed one byte. Returns true when a new complete fix (valid or not) is ready.
  bool feed(uint8_t b) {
    switch (mode_) {
      case Mode::IDLE:
        if (b == 0xB5) {
          mode_ = Mode::UBX_SYNC2;
        } else if (b == '$' && nmeaEnabled_) {
          mode_ = Mode::NMEA;
          nmeaLen_ = 0;
        }
        return false;

      case Mode::UBX_SYNC2:
        if (b == 0x62) {
          mode_ = Mode::UBX_HDR;
          hdrLen_ = 0;
          ckA_ = ckB_ = 0;
        } else {
          mode_ = Mode::IDLE;
          return feed(b); // might be '$' or another 0xB5
        }
        return false;

      case Mode::UBX_HDR:
        ck(b);
        hdr_[hdrLen_++] = b;
        if (hdrLen_ == 4) {
          cls_ = hdr_[0];
          id_ = hdr_[1];
          ubxLen_ = static_cast<uint16_t>(hdr_[2] | (hdr_[3] << 8));
          ubxPos_ = 0;
          if (ubxLen_ > sizeof(ubx_)) {
            ++errors_;
            mode_ = Mode::IDLE;
          } else {
            mode_ = (ubxLen_ == 0) ? Mode::UBX_CKA : Mode::UBX_PAYLOAD;
          }
        }
        return false;

      case Mode::UBX_PAYLOAD:
        ck(b);
        ubx_[ubxPos_++] = b;
        if (ubxPos_ == ubxLen_) {
          mode_ = Mode::UBX_CKA;
        }
        return false;

      case Mode::UBX_CKA:
        rxCkA_ = b;
        mode_ = Mode::UBX_CKB;
        return false;

      case Mode::UBX_CKB:
        mode_ = Mode::IDLE;
        if (rxCkA_ == ckA_ && b == ckB_) {
          ++ubxFrames_;
          lastUbxClass_ = cls_;
          lastUbxId_ = id_;
          return handleUbx();
        }
        ++errors_;
        return false;

      case Mode::NMEA:
        if (b == '\n' || b == '\r') {
          mode_ = Mode::IDLE;
          nmea_[nmeaLen_] = 0;
          return handleNmea();
        }
        if (b == '$') { // restart on a fresh sentence
          nmeaLen_ = 0;
          return false;
        }
        if (nmeaLen_ < sizeof(nmea_) - 1) {
          nmea_[nmeaLen_++] = static_cast<char>(b);
        } else {
          ++errors_;
          mode_ = Mode::IDLE;
        }
        return false;
    }
    return false;
  }

  // NMEA is OFF by default: the project targets u-blox UBX (Betaflight gps_provider = UBLOX).
  void setNmeaEnabled(bool on) { nmeaEnabled_ = on; }

  const dji_rsdk::GpsFix& fix() const { return fix_; }
  uint32_t ubxFrames() const { return ubxFrames_; }
  uint32_t nmeaSentences() const { return nmeaCount_; }
  uint32_t errors() const { return errors_; }
  uint8_t lastUbxClass() const { return lastUbxClass_; }
  uint8_t lastUbxId() const { return lastUbxId_; }
  // Total valid frames of any kind (used for baud-rate auto-detect)
  uint32_t goodFrames() const { return ubxFrames_ + nmeaCount_; }

private:
  enum class Mode : uint8_t {
    IDLE, UBX_SYNC2, UBX_HDR, UBX_PAYLOAD, UBX_CKA, UBX_CKB, NMEA
  };

  void ck(uint8_t b) {
    ckA_ = static_cast<uint8_t>(ckA_ + b);
    ckB_ = static_cast<uint8_t>(ckB_ + ckA_);
  }

  static int32_t i32(const uint8_t* p) { return static_cast<int32_t>(dji_rsdk::getU32LE(p)); }

  // ---- UBX NAV-PVT --------------------------------------------------------
  bool handleUbx() {
    if (cls_ != 0x01 || id_ != 0x07 || ubxLen_ < 92) {
      return false;
    }
    const uint8_t* p = ubx_;
    dji_rsdk::GpsFix f;
    f.year   = dji_rsdk::getU16LE(&p[4]);
    f.month  = p[6];
    f.day    = p[7];
    f.hour   = p[8];
    f.minute = p[9];
    f.second = p[10];
    const uint8_t validFlags = p[11];  // bit0 validDate, bit1 validTime
    const uint8_t fixType    = p[20];
    const uint8_t flags      = p[21];  // bit0 gnssFixOK
    f.sats      = p[23];
    f.lon_e7    = i32(&p[24]);
    f.lat_e7    = i32(&p[28]);
    f.height_mm = i32(&p[36]);         // hMSL
    f.hAcc_mm   = dji_rsdk::getU32LE(&p[40]);
    f.vAcc_mm   = dji_rsdk::getU32LE(&p[44]);
    f.vNorth_cms = i32(&p[48]) / 10.0f; // mm/s -> cm/s
    f.vEast_cms  = i32(&p[52]) / 10.0f;
    f.vDown_cms  = i32(&p[56]) / 10.0f;
    f.sAcc_cms   = dji_rsdk::getU32LE(&p[68]) / 10;
    f.valid = (fixType >= 3) && (flags & 0x01) && ((validFlags & 0x03) == 0x03) &&
              f.year >= 2020 && f.month >= 1 && f.month <= 12 && f.day >= 1 && f.day <= 31;
    fix_ = f;
    return true;
  }

  // ---- NMEA ----------------------------------------------------------------
  // Verify "*HH" checksum and return pointer to body (after '$'), terminated at '*'.
  bool nmeaChecksumOk() {
    char* star = strrchr(nmea_, '*');
    if (!star || (star - nmea_) + 3 > static_cast<int>(nmeaLen_)) {
      return false;
    }
    uint8_t x = 0;
    for (const char* c = nmea_; c < star; ++c) {
      x ^= static_cast<uint8_t>(*c);
    }
    const unsigned want = static_cast<unsigned>(strtoul(star + 1, nullptr, 16));
    *star = 0;
    return want == x;
  }

  // Split in-place on ','; returns field count.
  size_t split(char** fields, size_t maxFields) {
    size_t n = 0;
    char* c = nmea_;
    fields[n++] = c;
    while (*c && n < maxFields) {
      if (*c == ',') {
        *c = 0;
        fields[n++] = c + 1;
      }
      ++c;
    }
    return n;
  }

  // ddmm.mmmm / dddmm.mmmm -> degrees*1e7 (integer arithmetic on the digits)
  static bool parseCoord(const char* s, char hemi, int32_t& out) {
    if (!*s) {
      return false;
    }
    const char* dot = strchr(s, '.');
    const int intDigits = dot ? static_cast<int>(dot - s) : static_cast<int>(strlen(s));
    if (intDigits < 4) {
      return false;
    }
    const int degDigits = intDigits - 2;
    char degBuf[4] = {0};
    if (degDigits > 3) {
      return false;
    }
    memcpy(degBuf, s, degDigits);
    const long deg = atol(degBuf);
    const double minutes = atof(s + degDigits);
    const double val = static_cast<double>(deg) * 1e7 + minutes * (1e7 / 60.0);
    int32_t v = static_cast<int32_t>(llround(val));
    if (hemi == 'S' || hemi == 'W') {
      v = -v;
    }
    out = v;
    return true;
  }

  bool handleNmea() {
    if (!nmeaChecksumOk() || strlen(nmea_) < 6) {
      ++errors_;
      return false;
    }
    ++nmeaCount_;
    char* f[20];
    const size_t n = split(f, 20);
    const char* type = f[0] + 2; // skip talker ID (GP/GN/GL/...)

    if (strncmp(type, "GGA", 3) == 0 && n >= 10) {
      // 6=quality 7=sats 8=hdop 9=alt(m)
      ggaQuality_ = atoi(f[6]);
      ggaSats_ = static_cast<uint32_t>(atoi(f[7]));
      ggaHdop_ = static_cast<float>(atof(f[8]));
      ggaAlt_mm_ = static_cast<int32_t>(lroundf(static_cast<float>(atof(f[9])) * 1000.0f));
      ggaSeen_ = true;
      return false;
    }

    if (strncmp(type, "RMC", 3) == 0 && n >= 10) {
      // 1=time 2=status 3=lat 4=N/S 5=lon 6=E/W 7=knots 8=course 9=date
      dji_rsdk::GpsFix g;
      const char* t = f[1];
      const char* d = f[9];
      if (strlen(t) < 6 || strlen(d) < 6) {
        fix_ = g; // invalid
        return true;
      }
      g.hour   = (t[0] - '0') * 10 + (t[1] - '0');
      g.minute = (t[2] - '0') * 10 + (t[3] - '0');
      g.second = (t[4] - '0') * 10 + (t[5] - '0');
      g.day    = (d[0] - '0') * 10 + (d[1] - '0');
      g.month  = (d[2] - '0') * 10 + (d[3] - '0');
      g.year   = 2000 + (d[4] - '0') * 10 + (d[5] - '0');
      const bool coordOk = parseCoord(f[3], f[4][0], g.lat_e7) &&
                           parseCoord(f[5], f[6][0], g.lon_e7);
      const float spd_ms = static_cast<float>(atof(f[7])) * 0.514444f;
      const float crs = static_cast<float>(atof(f[8])) * static_cast<float>(M_PI) / 180.0f;
      g.vNorth_cms = spd_ms * cosf(crs) * 100.0f;
      g.vEast_cms  = spd_ms * sinf(crs) * 100.0f;
      g.vDown_cms  = 0.0f; // NMEA has no vertical speed

      // Merge in the GGA from the same epoch (GGA normally precedes RMC)
      g.sats = ggaSeen_ ? ggaSats_ : 0;
      g.height_mm = ggaSeen_ ? ggaAlt_mm_ : 0;
      const float hdop = (ggaSeen_ && ggaHdop_ > 0.0f) ? ggaHdop_ : 2.0f;
      g.hAcc_mm = static_cast<uint32_t>(hdop * 2500.0f); // rough ~2.5 m CEP per HDOP
      g.vAcc_mm = g.hAcc_mm * 2;
      g.sAcc_cms = 100;
      const bool ggaOk = !ggaSeen_ || ggaQuality_ > 0;
      g.valid = (f[2][0] == 'A') && coordOk && ggaOk && g.year >= 2020 &&
                g.month >= 1 && g.month <= 12 && g.day >= 1 && g.day <= 31;
      ggaSeen_ = false; // require a fresh GGA next epoch
      fix_ = g;
      return true;
    }
    return false;
  }

  bool nmeaEnabled_ = false;
  Mode mode_ = Mode::IDLE;
  uint8_t hdr_[4] = {0};
  uint8_t hdrLen_ = 0;
  uint8_t cls_ = 0, id_ = 0;
  uint16_t ubxLen_ = 0, ubxPos_ = 0;
  uint8_t ckA_ = 0, ckB_ = 0, rxCkA_ = 0;
  uint8_t ubx_[100] = {0};

  char nmea_[120] = {0};
  size_t nmeaLen_ = 0;
  bool ggaSeen_ = false;
  int ggaQuality_ = 0;
  uint32_t ggaSats_ = 0;
  float ggaHdop_ = 0;
  int32_t ggaAlt_mm_ = 0;

  dji_rsdk::GpsFix fix_;
  uint32_t ubxFrames_ = 0, nmeaCount_ = 0, errors_ = 0;
  uint8_t lastUbxClass_ = 0, lastUbxId_ = 0;
};

} // namespace gps_input
