#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
// Runtime configuration + multi-camera registry (persisted in ESP32 NVS)
// ============================================================================

constexpr size_t MAX_SAVED_CAMERAS = 4;

enum class CameraKind : uint8_t {
  NONE  = 0,
  DJI   = 1,
  GOPRO = 2,
};

struct SavedCamera {
  uint8_t kind = 0;       // 0=empty, 1=DJI, 2=GoPro
  char    mac[18] = {0};  // lowercase "aa:bb:cc:dd:ee:ff"
  char    name[24] = {0}; // advertised name
};

struct AppConfig {
  // Trigger / Recording
  bool     pinioActiveHigh   = true;
  bool     syncOnConnect     = true;
  uint32_t disarmDelayMs     = 3000;   // wait before stopping on disarm (0 = immediate)

  // Camera
  uint8_t  cameraMode        = 0;      // 0 = Auto (DJI + GoPro), 1 = DJI only, 2 = GoPro only
  bool     djiWakeOnArm      = true;   // broadcast DJI WKP adv on arm if DJI cam is disconnected
  bool     goproWakeGuard    = true;   // skip GoPro auto-connect if sleeping (placeholder/best-effort)
  int      firstPairMinRssi  = -75;

  // GPS Telemetry Push (DJI)
  bool     enableGpsPush     = true;
  bool     gpsAcceptNmea     = false;  // false = u-blox UBX only
  uint32_t gpsPushIntervalMs = 200;    // 200 ms = 5 Hz
  uint32_t gpsMinSats        = 5;

  // Betaflight 2025.12+ OSD (MSP2_SET_TEXT)
  bool     enableOsd         = true;
  char     osdSlot[4][24]    = {
    "CAM:{bat}",
    "{rec} {dur}",
    "GPS:{sats}",
    "{link}"
  };

  // Wireless Betaflight Config Bridge (BLE <-> MSP UART)
  bool     enableMspBridge   = true;
  uint8_t  bridgeProfile     = 0;      // 0=SpeedyBee T2, 1=SpeedyBee T1, 2=NUS, 3=CC2541
  char     bridgeName[24]    = "SpeedyBee XIAO";
  bool     silenceBridgeOnArm = true;  // stop BLE bridge advertising while armed

  // Wi-Fi Config Portal (http://192.168.4.1)
  bool     wifiAutoStart     = true;   // start AP if no camera connects within 30s of boot
  bool     wifiOffOnArm      = true;   // auto-shutdown Wi-Fi AP as soon as quad arms
  char     wifiSsid[24]      = "DJI-FPV-XIAO";
  char     wifiPass[24]      = "12345678";

  // Radio / Hardware
  int8_t   bleTxDbm          = -9;     // -15, -12, -9, -6, -3, 0
  bool     useExtAntenna     = false;

  // Multi-camera priority list (index 0 = highest priority)
  SavedCamera cameras[MAX_SAVED_CAMERAS];
};

inline void setDefaultConfig(AppConfig& cfg) {
  cfg = AppConfig{};
}

inline int findSavedCamera(const AppConfig& cfg, const char* macLower) {
  if (!macLower || !macLower[0]) {
    return -1;
  }
  for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) {
    if (cfg.cameras[i].kind != 0 && strcmp(cfg.cameras[i].mac, macLower) == 0) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

inline size_t countSavedCameras(const AppConfig& cfg) {
  size_t n = 0;
  for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) {
    if (cfg.cameras[i].kind != 0 && cfg.cameras[i].mac[0] != '\0') {
      ++n;
    }
  }
  return n;
}

// Add or update a camera; if list is full, shifts old entries down and places new at index 0.
inline void upsertSavedCamera(AppConfig& cfg, uint8_t kind, const char* macLower, const char* name) {
  if (!macLower || !macLower[0] || kind == 0) {
    return;
  }
  const int existing = findSavedCamera(cfg, macLower);
  if (existing >= 0) {
    cfg.cameras[existing].kind = kind;
    if (name && name[0]) {
      snprintf(cfg.cameras[existing].name, sizeof(cfg.cameras[existing].name), "%s", name);
    }
    return;
  }
  for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) {
    if (cfg.cameras[i].kind == 0) {
      cfg.cameras[i].kind = kind;
      snprintf(cfg.cameras[i].mac, sizeof(cfg.cameras[i].mac), "%s", macLower);
      snprintf(cfg.cameras[i].name, sizeof(cfg.cameras[i].name), "%s", (name && name[0]) ? name : "Camera");
      return;
    }
  }
  // Full: drop lowest priority (last) and insert at 0
  for (size_t i = MAX_SAVED_CAMERAS - 1; i > 0; --i) {
    cfg.cameras[i] = cfg.cameras[i - 1];
  }
  cfg.cameras[0].kind = kind;
  snprintf(cfg.cameras[0].mac, sizeof(cfg.cameras[0].mac), "%s", macLower);
  snprintf(cfg.cameras[0].name, sizeof(cfg.cameras[0].name), "%s", (name && name[0]) ? name : "Camera");
}

inline void removeSavedCamera(AppConfig& cfg, size_t idx) {
  if (idx >= MAX_SAVED_CAMERAS) {
    return;
  }
  for (size_t i = idx; i + 1 < MAX_SAVED_CAMERAS; ++i) {
    cfg.cameras[i] = cfg.cameras[i + 1];
  }
  cfg.cameras[MAX_SAVED_CAMERAS - 1] = SavedCamera{};
}

inline void promoteSavedCamera(AppConfig& cfg, size_t idx) {
  if (idx == 0 || idx >= MAX_SAVED_CAMERAS || cfg.cameras[idx].kind == 0) {
    return;
  }
  SavedCamera tmp = cfg.cameras[idx];
  cfg.cameras[idx] = cfg.cameras[idx - 1];
  cfg.cameras[idx - 1] = tmp;
}

#ifdef ARDUINO
#include <Preferences.h>

inline void loadAppConfig(Preferences& prefs, AppConfig& cfg) {
  setDefaultConfig(cfg);
  prefs.begin("dji_fpv", true);

  cfg.pinioActiveHigh    = prefs.getBool("pinio_hi", cfg.pinioActiveHigh);
  cfg.syncOnConnect      = prefs.getBool("sync_con", cfg.syncOnConnect);
  cfg.disarmDelayMs      = prefs.getUInt("dis_dly", cfg.disarmDelayMs);

  cfg.cameraMode         = prefs.getUChar("cam_mode", cfg.cameraMode);
  cfg.djiWakeOnArm       = prefs.getBool("dji_wkp", cfg.djiWakeOnArm);
  cfg.goproWakeGuard     = prefs.getBool("gp_guard", cfg.goproWakeGuard);
  cfg.firstPairMinRssi   = prefs.getInt("pair_rssi", cfg.firstPairMinRssi);

  cfg.enableGpsPush      = prefs.getBool("gps_en", cfg.enableGpsPush);
  cfg.gpsAcceptNmea      = prefs.getBool("gps_nmea", cfg.gpsAcceptNmea);
  cfg.gpsPushIntervalMs  = prefs.getUInt("gps_ms", cfg.gpsPushIntervalMs);
  cfg.gpsMinSats         = prefs.getUInt("gps_sats", cfg.gpsMinSats);

  cfg.enableOsd          = prefs.getBool("osd_en", cfg.enableOsd);
  for (int i = 0; i < 4; ++i) {
    char key[12];
    snprintf(key, sizeof(key), "osd_%d", i);
    String v = prefs.getString(key, "");
    if (v.length() > 0) {
      snprintf(cfg.osdSlot[i], sizeof(cfg.osdSlot[i]), "%s", v.c_str());
    }
  }

  cfg.enableMspBridge    = prefs.getBool("br_en", cfg.enableMspBridge);
  cfg.bridgeProfile      = prefs.getUChar("br_prof", cfg.bridgeProfile);
  {
    String v = prefs.getString("br_name", "");
    if (v.length() > 0) {
      snprintf(cfg.bridgeName, sizeof(cfg.bridgeName), "%s", v.c_str());
    }
  }
  cfg.silenceBridgeOnArm = prefs.getBool("br_sil", cfg.silenceBridgeOnArm);

  cfg.wifiAutoStart      = prefs.getBool("wf_auto", cfg.wifiAutoStart);
  cfg.wifiOffOnArm       = prefs.getBool("wf_arm", cfg.wifiOffOnArm);
  {
    String s = prefs.getString("wf_ssid", "");
    if (s.length() > 0) {
      snprintf(cfg.wifiSsid, sizeof(cfg.wifiSsid), "%s", s.c_str());
    }
    String p = prefs.getString("wf_pass", "");
    if (p.length() >= 8) {
      snprintf(cfg.wifiPass, sizeof(cfg.wifiPass), "%s", p.c_str());
    }
  }

  cfg.bleTxDbm           = prefs.getChar("ble_dbm", cfg.bleTxDbm);
  cfg.useExtAntenna      = prefs.getBool("ext_ant", cfg.useExtAntenna);

  for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) {
    char kKind[12], kMac[12], kName[12];
    snprintf(kKind, sizeof(kKind), "c_k_%u", static_cast<unsigned>(i));
    snprintf(kMac,  sizeof(kMac),  "c_m_%u", static_cast<unsigned>(i));
    snprintf(kName, sizeof(kName), "c_n_%u", static_cast<unsigned>(i));
    cfg.cameras[i].kind = prefs.getUChar(kKind, 0);
    String m = prefs.getString(kMac, "");
    String n = prefs.getString(kName, "");
    snprintf(cfg.cameras[i].mac, sizeof(cfg.cameras[i].mac), "%s", m.c_str());
    snprintf(cfg.cameras[i].name, sizeof(cfg.cameras[i].name), "%s", n.c_str());
  }

  // Migrate legacy single-camera key ("cam_mac") if present and list is empty
  if (countSavedCameras(cfg) == 0) {
    String legacyMac = prefs.getString("cam_mac", "");
    if (legacyMac.length() == 17) {
      upsertSavedCamera(cfg, static_cast<uint8_t>(CameraKind::DJI), legacyMac.c_str(), "DJI Action");
    }
  }

  prefs.end();
}

inline void saveAppConfig(Preferences& prefs, const AppConfig& cfg) {
  prefs.begin("dji_fpv", false);

  prefs.putBool("pinio_hi",  cfg.pinioActiveHigh);
  prefs.putBool("sync_con",  cfg.syncOnConnect);
  prefs.putUInt("dis_dly",   cfg.disarmDelayMs);

  prefs.putUChar("cam_mode", cfg.cameraMode);
  prefs.putBool("dji_wkp",   cfg.djiWakeOnArm);
  prefs.putBool("gp_guard",  cfg.goproWakeGuard);
  prefs.putInt("pair_rssi",  cfg.firstPairMinRssi);

  prefs.putBool("gps_en",    cfg.enableGpsPush);
  prefs.putBool("gps_nmea",  cfg.gpsAcceptNmea);
  prefs.putUInt("gps_ms",    cfg.gpsPushIntervalMs);
  prefs.putUInt("gps_sats",  cfg.gpsMinSats);

  prefs.putBool("osd_en",    cfg.enableOsd);
  for (int i = 0; i < 4; ++i) {
    char key[12];
    snprintf(key, sizeof(key), "osd_%d", i);
    prefs.putString(key, cfg.osdSlot[i]);
  }

  prefs.putBool("br_en",     cfg.enableMspBridge);
  prefs.putUChar("br_prof",  cfg.bridgeProfile);
  prefs.putString("br_name", cfg.bridgeName);
  prefs.putBool("br_sil",    cfg.silenceBridgeOnArm);

  prefs.putBool("wf_auto",   cfg.wifiAutoStart);
  prefs.putBool("wf_arm",    cfg.wifiOffOnArm);
  prefs.putString("wf_ssid", cfg.wifiSsid);
  prefs.putString("wf_pass", cfg.wifiPass);

  prefs.putChar("ble_dbm",   cfg.bleTxDbm);
  prefs.putBool("ext_ant",   cfg.useExtAntenna);

  for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) {
    char kKind[12], kMac[12], kName[12];
    snprintf(kKind, sizeof(kKind), "c_k_%u", static_cast<unsigned>(i));
    snprintf(kMac,  sizeof(kMac),  "c_m_%u", static_cast<unsigned>(i));
    snprintf(kName, sizeof(kName), "c_n_%u", static_cast<unsigned>(i));
    prefs.putUChar(kKind, cfg.cameras[i].kind);
    prefs.putString(kMac,  cfg.cameras[i].mac);
    prefs.putString(kName, cfg.cameras[i].name);
  }

  prefs.end();
}
#endif
