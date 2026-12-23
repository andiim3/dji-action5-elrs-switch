/*
 * DJI Osmo Action 5 Pro / GoPro BLE Controller for FPV Drone
 * Target Board: Seeed Studio XIAO ESP32-C6 (Arduino IDE, Espressif esp32 core >= 3.0.4)
 *
 * No external Arduino libraries required — uses built-in ESP32 BLEDevice, WiFi, WebServer & Preferences.
 *
 * Features:
 *   1. ARM / PINIO Record Switch (D0) with configurable Disarm Stop Delay
 *   2. Multi-Camera Support: DJI Osmo Action 4/5 Pro/6/360 (R SDK) + GoPro HERO9+ (Open GoPro)
 *      with up to 4 saved cameras in NVS + DJI Wake-on-BLE (WKP)
 *   3. u-blox GPS Telemetry Overlay Push (D7 RX, listen-only tap -> DJI 0x00/0x17 at 5 Hz)
 *   4. Betaflight 2025.12+ Goggle OSD Status (MSP2_SET_TEXT Custom Messages 1-4 on D8/D9)
 *   5. Wireless Betaflight Config Bridge (SpeedyBee-style BLE <-> MSP UART on D8/D9, auto-silenced on arm)
 *   6. Built-in Wi-Fi AP Web Config Portal (http://192.168.4.1, auto-off on arm)
 *
 * Wiring:
 *   FC 5V BEC pad        -> XIAO 5V   (regulated 5V ONLY — NEVER LiPo VBAT!)
 *   FC GND pad           -> XIAO GND
 *   FC 3.3V PINIO pad    -> XIAO D0   (GPIO0, 3.3V logic ONLY!)
 *   GPS module TX pad    -> XIAO D7   (GPIO17 = RX, listen-only tap)
 *   FC spare UART TX pad -> XIAO D9   (GPIO20 = RX, set UART to MSP 115200 in Betaflight)
 *   FC spare UART RX pad -> XIAO D8   (GPIO19 = TX)
 *
 * Onboard Yellow LED (GPIO15, active LOW) status:
 *   Fast blink (150 ms)    : Scanning for camera
 *   Double blink           : Connecting / waiting for pairing confirm
 *   Slow heartbeat (1.5 s) : Connected & Standby
 *   Solid ON               : Camera actively RECORDING
 *
 * USB-C Serial Monitor (115200 baud, USB CDC On Boot = Enabled):
 *   1 / 0 = Manual Start / Stop rec | s = Status | g = GPS | b = BLE Bridge | w = Toggle Wi-Fi AP | r = Clear cams
 */

#include <Arduino.h>
#include <BLEDevice.h>
#include <BLEUtils.h>
#include <BLEScan.h>
#include <BLEClient.h>
#include <BLEServer.h>
#include <BLE2902.h>
#include <BLEAdvertising.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WebServer.h>
#include <esp_bt.h>

#include "dji_rsdk.h"
#include "gopro_ble.h"
#include "gps_input.h"
#include "msp_osd.h"
#include "config_store.h"
#include "web_ui.h"

// ============================================================================
// HARDWARE PINOUT
// ============================================================================
static constexpr int PINIO_PIN          = D0; // GPIO0: FC PINIO (3.3V only)
static constexpr int GPS_RX_PIN         = D7; // GPIO17: GPS TX listen-only tap
static constexpr int BRIDGE_TX_PIN      = D8; // GPIO19: FC spare UART RX
static constexpr int BRIDGE_RX_PIN      = D9; // GPIO20: FC spare UART TX
static constexpr int RESET_PAIR_BTN_PIN = 9;  // GPIO9: XIAO BOOT button (active LOW)

static constexpr uint32_t PINIO_DEBOUNCE_MS      = 50;
static constexpr uint32_t RESET_PAIR_HOLD_MS     = 3000;
static constexpr uint32_t CMD_RETRY_INTERVAL_MS  = 1500;
static constexpr uint8_t  CMD_MAX_RETRIES        = 3;
static constexpr uint32_t GPS_BAUD_HUNT_MS       = 2500;
static constexpr uint32_t GPS_BAUDS[]            = {115200, 57600, 38400, 9600, 230400, 19200};
static constexpr uint32_t BRIDGE_BAUD            = 115200;
static constexpr uint32_t BRIDGE_ADV_WINDOW_MS   = 10UL * 60UL * 1000UL;
static constexpr uint32_t OSD_PUSH_INTERVAL_MS   = 500;
static constexpr uint32_t WIFI_AUTO_DELAY_MS     = 30000;

// ============================================================================
// GLOBAL STATE
// ============================================================================
enum class LinkState : uint8_t {
  SCANNING = 0,
  CONNECTING,
  HANDSHAKING,
  READY
};

static Preferences g_prefs;
static AppConfig   g_cfg;
static LinkState   g_state = LinkState::SCANNING;

static uint8_t  g_ctrlMac[6]   = {0};
static uint32_t g_ctrlDeviceId = 0x11223344;
static uint32_t g_camDeviceId  = dji_rsdk::DEV_ID_ACTION_5_PRO;
static uint16_t g_seq          = 1;

// Active camera connection
static BLEClient*               g_client        = nullptr;
static BLEAdvertisedDevice*     g_targetDevice  = nullptr;
static CameraKind               g_targetKind    = CameraKind::NONE;
static CameraKind               g_activeKind    = CameraKind::NONE;
static String                   g_activeMac;
static String                   g_activeName;
static BLERemoteCharacteristic* g_djiWriteChar  = nullptr;
static BLERemoteCharacteristic* g_djiNotifyChar = nullptr;
static BLERemoteCharacteristic* g_gpCmdReq      = nullptr;
static BLERemoteCharacteristic* g_gpCmdResp     = nullptr;
static BLERemoteCharacteristic* g_gpQueryReq    = nullptr;
static BLERemoteCharacteristic* g_gpQueryResp   = nullptr;
static uint16_t                 g_attMtu        = 23;

static volatile bool g_foundTarget     = false;
static volatile bool g_bleDisconnected = false;
static uint32_t      g_bootMs          = 0;
static uint32_t      g_lastScanStartMs = 0;
static uint32_t      g_handshakeStartMs = 0;
static uint32_t      g_lastHandshakeRetryMs = 0;

// Unified camera status
static dji_rsdk::CameraStatus   g_djiStatus = {};
static gopro_ble::Status        g_gpStatus  = {};
static gopro_ble::QueryPacketParser g_gpParser;
static bool     g_hasCamStatus   = false;
static uint32_t g_lastStatusRxMs = 0;
static uint32_t g_recStartMs     = 0;
static bool     g_wasRecording   = false;

// Switch & recording sync + disarm delay
static bool     g_rawSwitch      = false;
static bool     g_stableSwitch   = false;
static uint32_t g_switchChangeMs = 0;
static bool     g_desiredRec     = false;
static bool     g_pendingSync    = false;
static uint8_t  g_retryCount     = 0;
static uint32_t g_lastCmdSentMs  = 0;
static uint32_t g_disarmStopAtMs = 0; // non-zero when waiting for disarm delay

// DJI RX ring buffer
static constexpr size_t RX_RING_SIZE = 1024;
static uint8_t  g_rxRing[RX_RING_SIZE];
static volatile size_t g_rxHead = 0;
static volatile size_t g_rxTail = 0;
static portMUX_TYPE g_rxMux = portMUX_INITIALIZER_UNLOCKED;
static dji_rsdk::FrameStreamParser g_parser;

// GPS state
static gps_input::GpsParser g_gps;
static size_t   g_gpsBaudIdx     = 0;
static uint32_t g_gpsBaudSinceMs = 0;
static uint32_t g_gpsLastGoodMs  = 0;
static uint32_t g_gpsLastGoodCnt = 0;
static bool     g_gpsLocked      = false;
static uint32_t g_gpsLastPushMs  = 0;
static uint32_t g_gpsPushCount   = 0;
static uint32_t g_gpsFixCount    = 0;

// BLE MSP Config Bridge state
static BLEServer*         g_brServer       = nullptr;
static BLECharacteristic* g_brTxChar       = nullptr;
static volatile bool      g_brConnected    = false;
static volatile bool      g_brAdvRestart   = false;
static bool               g_brAdvertising  = false;
static uint32_t           g_brAdvUntilMs   = 0;
static uint32_t           g_brBytesToPhone = 0;
static uint32_t           g_brBytesToFc    = 0;
static uint32_t           g_brLastTxMs     = 0;
static uint8_t            g_brTxBuf[244];
static size_t             g_brTxLen        = 0;

// Betaflight OSD push state
static uint32_t g_lastOsdPushMs = 0;
static char     g_lastOsdSent[4][32] = {{0}};

// Wi-Fi Config Portal state
static WebServer g_webServer(80);
static bool      g_wifiActive      = false;
static bool      g_wifiAutoTried   = false;
static bool      g_wifiUserStopped = false;

// ============================================================================
// FORWARD DECLARATIONS
// ============================================================================
static void startScan();
static void startWifiPortal();
static void stopWifiPortal();
static void sendRecordCommand(bool start);

// ============================================================================
// HARDWARE / RADIO HELPERS
// ============================================================================
static void initXiaoAntenna() {
  pinMode(3, OUTPUT);
  digitalWrite(3, LOW); // Enable RF switch on XIAO ESP32-C6
  pinMode(14, OUTPUT);
  digitalWrite(14, g_cfg.useExtAntenna ? HIGH : LOW);
}

static void setLed(bool on) {
  digitalWrite(LED_BUILTIN, on ? LOW : HIGH);
}

static bool isCameraRecording() {
  if (!g_hasCamStatus) return false;
  if (g_activeKind == CameraKind::DJI)   return g_djiStatus.isRecording();
  if (g_activeKind == CameraKind::GOPRO) return g_gpStatus.encoding;
  return false;
}

static void updateStatusLed() {
  const uint32_t now = millis();
  switch (g_state) {
    case LinkState::SCANNING:
    case LinkState::CONNECTING:
      setLed(((now / 150) % 2) == 0);
      break;
    case LinkState::HANDSHAKING: {
      const uint32_t phase = now % 1000;
      setLed((phase < 100) || (phase >= 200 && phase < 300));
      break;
    }
    case LinkState::READY:
      if (isCameraRecording()) {
        setLed(true);
      } else {
        setLed((now % 1500) < 100);
      }
      break;
  }
}

static esp_power_level_t mapBleTxPower(int8_t dbm) {
  if (dbm <= -15) return ESP_PWR_LVL_N15;
  if (dbm <= -12) return ESP_PWR_LVL_N12;
  if (dbm <= -9)  return ESP_PWR_LVL_N9;
  if (dbm <= -6)  return ESP_PWR_LVL_N6;
  if (dbm <= -3)  return ESP_PWR_LVL_N3;
  return ESP_PWR_LVL_P0;
}

static void setLowBleTxPower() {
  const esp_power_level_t lvl = mapBleTxPower(g_cfg.bleTxDbm);
#ifdef ESP_BLE_ENHANCED_PWR_TYPE_DEFAULT
  esp_ble_tx_power_set_enhanced(ESP_BLE_ENHANCED_PWR_TYPE_DEFAULT, 0, lvl);
  esp_ble_tx_power_set_enhanced(ESP_BLE_ENHANCED_PWR_TYPE_ADV,     0, lvl);
  esp_ble_tx_power_set_enhanced(ESP_BLE_ENHANCED_PWR_TYPE_SCAN,    0, lvl);
  esp_ble_tx_power_set_enhanced(ESP_BLE_ENHANCED_PWR_TYPE_INIT,    0, lvl);
#endif
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_DEFAULT, lvl);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_ADV,     lvl);
  esp_ble_tx_power_set(ESP_BLE_PWR_TYPE_SCAN,    lvl);
}

static void initControllerIdentity() {
  uint64_t efuseMac = ESP.getEfuseMac();
  for (int i = 0; i < 6; ++i) {
    g_ctrlMac[i] = static_cast<uint8_t>((efuseMac >> (8 * i)) & 0xFF);
  }
  g_ctrlDeviceId = (static_cast<uint32_t>(g_ctrlMac[2]) << 24) |
                   (static_cast<uint32_t>(g_ctrlMac[3]) << 16) |
                   (static_cast<uint32_t>(g_ctrlMac[4]) << 8)  |
                   static_cast<uint32_t>(g_ctrlMac[5]);
  if (g_ctrlDeviceId == 0) g_ctrlDeviceId = 0x11223344;
}

static bool readPinioActive() {
  const bool levelHigh = (digitalRead(PINIO_PIN) == HIGH);
  return g_cfg.pinioActiveHigh ? levelHigh : !levelHigh;
}

static bool parseMacBytes(const char* macStr, uint8_t out6[6]) {
  unsigned int b[6] = {0};
  if (sscanf(macStr, "%2x:%2x:%2x:%2x:%2x:%2x",
             &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]) != 6) {
    return false;
  }
  for (int i = 0; i < 6; ++i) out6[i] = static_cast<uint8_t>(b[i]);
  return true;
}

// ============================================================================
// DJI RX RING BUFFER & BLE SEND
// ============================================================================
static void rxRingPush(const uint8_t* data, size_t len) {
  portENTER_CRITICAL(&g_rxMux);
  for (size_t i = 0; i < len; ++i) {
    const size_t next = (g_rxHead + 1) % RX_RING_SIZE;
    if (next == g_rxTail) g_rxTail = (g_rxTail + 1) % RX_RING_SIZE;
    g_rxRing[g_rxHead] = data[i];
    g_rxHead = next;
  }
  portEXIT_CRITICAL(&g_rxMux);
}

static size_t rxRingPop(uint8_t* out, size_t maxLen) {
  size_t count = 0;
  portENTER_CRITICAL(&g_rxMux);
  while (count < maxLen && g_rxTail != g_rxHead) {
    out[count++] = g_rxRing[g_rxTail];
    g_rxTail = (g_rxTail + 1) % RX_RING_SIZE;
  }
  portEXIT_CRITICAL(&g_rxMux);
  return count;
}

static void rxRingClear() {
  portENTER_CRITICAL(&g_rxMux);
  g_rxHead = 0;
  g_rxTail = 0;
  portEXIT_CRITICAL(&g_rxMux);
  g_parser.reset();
}

static bool sendBleFrame(uint8_t* frame, size_t len) {
  if (!g_client || !g_client->isConnected() || !g_djiWriteChar || len == 0) {
    return false;
  }
  const size_t maxChunk = (g_attMtu > 3) ? static_cast<size_t>(g_attMtu - 3) : 20;
  size_t offset = 0;
  while (offset < len) {
    const size_t chunk = (len - offset > maxChunk) ? maxChunk : (len - offset);
    g_djiWriteChar->writeValue(frame + offset, chunk, false);
    offset += chunk;
    if (offset < len) delay(5);
  }
  return true;
}

static uint16_t nextSeq() {
  if (++g_seq == 0) g_seq = 1;
  return g_seq;
}

static void sendConnectRequest() {
  uint8_t buf[64];
  const bool paired = (findSavedCamera(g_cfg, g_activeMac.c_str()) >= 0);
  const uint8_t verifyMode = paired ? 0 : 1;
  const uint16_t verifyCode = 1234;
  const size_t len = dji_rsdk::buildConnectRequest(
      buf, sizeof(buf), nextSeq(), g_ctrlDeviceId, g_ctrlMac, verifyMode, verifyCode);
  if (sendBleFrame(buf, len)) {
    Serial.printf("[DJI] Sent ConnectRequest (verifyMode=%u)\n", verifyMode);
  }
}

static void sendConnectResponse(uint16_t echoSeq) {
  uint8_t buf[48];
  const size_t len = dji_rsdk::buildConnectResponse(buf, sizeof(buf), echoSeq, g_ctrlDeviceId, 0, 0);
  if (sendBleFrame(buf, len)) {
    Serial.printf("[DJI] Sent ConnectResponse (seq=0x%04X)\n", echoSeq);
  }
}

static void sendStatusSubscribe() {
  uint8_t buf[48];
  const size_t len = dji_rsdk::buildStatusSubscribe(buf, sizeof(buf), nextSeq(), 3, 20);
  if (sendBleFrame(buf, len)) {
    Serial.println("[DJI] Sent StatusSubscribe");
  }
}

static void sendRecordCommand(bool start) {
  if (g_activeKind == CameraKind::DJI) {
    uint8_t buf[48];
    const size_t len = dji_rsdk::buildRecordControl(buf, sizeof(buf), nextSeq(), g_camDeviceId, start);
    if (sendBleFrame(buf, len)) {
      Serial.printf("[DJI] Sent RECORD %s\n", start ? "START" : "STOP");
    }
  } else if (g_activeKind == CameraKind::GOPRO && g_gpCmdReq) {
    const uint8_t* cmd = start ? gopro_ble::CMD_SHUTTER_ON : gopro_ble::CMD_SHUTTER_OFF;
    g_gpCmdReq->writeValue(const_cast<uint8_t*>(cmd), 4, true);
    Serial.printf("[GOPRO] Sent SHUTTER %s\n", start ? "ON" : "OFF");
  }
}

// Broadcast DJI WKP wake packet briefly before resuming scan
static void triggerDjiWakeBurst() {
  if (!g_cfg.djiWakeOnArm) return;
  for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) {
    if (g_cfg.cameras[i].kind == static_cast<uint8_t>(CameraKind::DJI)) {
      uint8_t mac[6];
      if (!parseMacBytes(g_cfg.cameras[i].mac, mac)) continue;
      uint8_t wkp[9];
      dji_rsdk::buildWakeMfgData(wkp, mac);
      BLEAdvertisementData advData;
      advData.setManufacturerData(String(reinterpret_cast<const char*>(wkp), sizeof(wkp)));
      BLEAdvertising* adv = BLEDevice::getAdvertising();
      adv->stop();
      adv->setAdvertisementData(advData);
      adv->start();
      delay(120);
      adv->stop();
      Serial.printf("[DJI] Sent WKP wake burst for %s\n", g_cfg.cameras[i].mac);
      // Restore bridge advertising if enabled and not silenced
      if (g_cfg.enableMspBridge && !g_cfg.silenceBridgeOnArm) {
        g_brAdvRestart = true;
      }
      break;
    }
  }
}

// ============================================================================
// BLE CALLBACKS & MULTI-CAMERA DISCOVERY
// ============================================================================
static void onDjiNotify(BLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  if (data && len > 0) rxRingPush(data, len);
}

static void onGoProQueryNotify(BLERemoteCharacteristic*, uint8_t* data, size_t len, bool) {
  if (g_gpParser.feed(data, len, g_gpStatus)) {
    g_hasCamStatus = true;
    g_lastStatusRxMs = millis();
    const bool recNow = g_gpStatus.encoding;
    if (recNow && !g_wasRecording) g_recStartMs = millis();
    g_wasRecording = recNow;
    if (g_pendingSync && recNow == g_desiredRec) {
      g_pendingSync = false;
      g_retryCount = 0;
    }
  }
}

class DjiClientCallbacks : public BLEClientCallbacks {
  void onConnect(BLEClient*) override {}
  void onDisconnect(BLEClient*) override {
    g_bleDisconnected = true;
  }
};
static DjiClientCallbacks g_clientCallbacks;

static bool isSupportedCameraAdvertisement(BLEAdvertisedDevice& dev, CameraKind& outKind) {
  // Check DJI
  if (g_cfg.cameraMode == 0 || g_cfg.cameraMode == 1) {
    if (dev.haveManufacturerData()) {
      String mfg = dev.getManufacturerData();
      if (mfg.length() >= 3 &&
          static_cast<uint8_t>(mfg[0]) == 0xAA &&
          static_cast<uint8_t>(mfg[1]) == 0x08 &&
          static_cast<uint8_t>(mfg[2]) == 0xFA) {
        outKind = CameraKind::DJI;
        return true;
      }
    }
    if (dev.haveName()) {
      String n = dev.getName();
      if (n.indexOf("Osmo") >= 0 || n.indexOf("Action") >= 0) {
        outKind = CameraKind::DJI;
        return true;
      }
    }
  }
  // Check GoPro (0xFEA6)
  if (g_cfg.cameraMode == 0 || g_cfg.cameraMode == 2) {
    if (dev.haveServiceUUID() && dev.isAdvertisingService(BLEUUID(gopro_ble::BLE_SERVICE_UUID16))) {
      outKind = CameraKind::GOPRO;
      return true;
    }
  }
  return false;
}

class DjiScanCallbacks : public BLEAdvertisedDeviceCallbacks {
  void onResult(BLEAdvertisedDevice dev) override {
    if (g_foundTarget || g_state != LinkState::SCANNING) return;

    CameraKind kind = CameraKind::NONE;
    if (!isSupportedCameraAdvertisement(dev, kind)) return;

    String mac = dev.getAddress().toString().c_str();
    mac.toLowerCase();
    const int rssi = dev.getRSSI();
    const size_t savedCount = countSavedCameras(g_cfg);

    if (savedCount > 0) {
      if (findSavedCamera(g_cfg, mac.c_str()) < 0) return;
    } else {
      if (rssi < g_cfg.firstPairMinRssi) return;
    }

    Serial.printf("[BLE] Found %s camera: %s (%s) RSSI=%d\n",
                  (kind == CameraKind::DJI) ? "DJI" : "GoPro",
                  dev.haveName() ? dev.getName().c_str() : "unnamed",
                  mac.c_str(), rssi);

    delete g_targetDevice;
    g_targetDevice = new BLEAdvertisedDevice(dev);
    g_targetKind   = kind;
    g_foundTarget  = true;
    BLEDevice::getScan()->stop();
  }
};
static DjiScanCallbacks g_scanCallbacks;

// ============================================================================
// DJI R SDK FRAME HANDLER
// ============================================================================
static void handleDjiFrame(const dji_rsdk::ParsedFrame& f) {
  if (f.cmdSet == dji_rsdk::CMDSET_GENERAL && f.cmdId == dji_rsdk::CMDID_CONNECT_REQ) {
    if (!f.isAck() && f.payloadLen >= 7) {
      g_camDeviceId = dji_rsdk::getU32LE(&f.payload[0]);
      Serial.printf("[DJI] Camera ConnectReq (devId=0x%08lX)\n", static_cast<unsigned long>(g_camDeviceId));
      sendConnectResponse(f.seq);
      delay(60);
      sendStatusSubscribe();
      if (g_state != LinkState::READY) {
        g_state = LinkState::READY;
        upsertSavedCamera(g_cfg, static_cast<uint8_t>(CameraKind::DJI),
                          g_activeMac.c_str(), g_activeName.c_str());
        saveAppConfig(g_prefs, g_cfg);
        if (g_wifiActive && g_cfg.wifiAutoStart) {
          stopWifiPortal();
        }
        Serial.println("[DJI] READY!");
        if (g_cfg.syncOnConnect && g_desiredRec) {
          g_pendingSync = true;
          g_retryCount = 0;
          g_lastCmdSentMs = 0;
        }
      }
    }
    return;
  }

  if (f.cmdSet == dji_rsdk::CMDSET_CAMERA && f.cmdId == dji_rsdk::CMDID_STATUS_PUSH) {
    dji_rsdk::CameraStatus st;
    if (dji_rsdk::parseCameraStatus(f.payload, f.payloadLen, st)) {
      g_djiStatus = st;
      g_hasCamStatus = true;
      g_lastStatusRxMs = millis();
      const bool recNow = st.isRecording();
      if (recNow && !g_wasRecording) g_recStartMs = millis();
      g_wasRecording = recNow;
      if (g_pendingSync && recNow == g_desiredRec) {
        g_pendingSync = false;
        g_retryCount = 0;
      }
    }
  }
}

// ============================================================================
// CONNECTION LIFECYCLE
// ============================================================================
static void cleanupBleConnection() {
  g_djiWriteChar = nullptr;
  g_djiNotifyChar = nullptr;
  g_gpCmdReq = g_gpCmdResp = g_gpQueryReq = g_gpQueryResp = nullptr;
  g_hasCamStatus = false;
  g_wasRecording = false;
  g_pendingSync = false;
  g_activeKind = CameraKind::NONE;
  g_gpParser.reset();

  if (g_client) {
    if (g_client->isConnected()) g_client->disconnect();
    delete g_client;
    g_client = nullptr;
  }
  rxRingClear();
}

static void startScan() {
  cleanupBleConnection();
  g_foundTarget = false;
  g_state = LinkState::SCANNING;
  g_lastScanStartMs = millis();
  BLEScan* pScan = BLEDevice::getScan();
  pScan->clearResults();
  pScan->start(5, nullptr, false);
}

static bool connectAndHandshake() {
  if (!g_targetDevice) return false;

  g_state = LinkState::CONNECTING;
  g_activeKind = g_targetKind;
  g_activeMac = g_targetDevice->getAddress().toString().c_str();
  g_activeMac.toLowerCase();
  g_activeName = g_targetDevice->haveName() ? g_targetDevice->getName().c_str()
                                            : ((g_activeKind == CameraKind::DJI) ? "DJI Action" : "GoPro");

  g_client = BLEDevice::createClient();
  g_client->setClientCallbacks(&g_clientCallbacks);
  if (!g_client->connect(g_targetDevice)) {
    Serial.println("[BLE] Connect failed.");
    cleanupBleConnection();
    return false;
  }

  g_client->setMTU(247);
  g_attMtu = g_client->getMTU();
  if (g_attMtu < 23) g_attMtu = 23;

  if (g_activeKind == CameraKind::DJI) {
    BLERemoteService* svc = g_client->getService(BLEUUID(dji_rsdk::BLE_SERVICE_UUID));
    if (!svc) { cleanupBleConnection(); return false; }
    g_djiNotifyChar = svc->getCharacteristic(BLEUUID(dji_rsdk::BLE_NOTIFY_UUID));
    g_djiWriteChar  = svc->getCharacteristic(BLEUUID(dji_rsdk::BLE_WRITE_UUID));
    if (!g_djiNotifyChar || !g_djiWriteChar) { cleanupBleConnection(); return false; }
    if (g_djiNotifyChar->canNotify()) g_djiNotifyChar->registerForNotify(onDjiNotify);

    g_state = LinkState::HANDSHAKING;
    g_handshakeStartMs = millis();
    g_lastHandshakeRetryMs = millis();
    delay(150);
    sendConnectRequest();
    return true;
  }

  // Open GoPro BLE (0xFEA6)
  if (g_activeKind == CameraKind::GOPRO) {
    BLERemoteService* svc = g_client->getService(BLEUUID(gopro_ble::BLE_SERVICE_UUID16));
    if (!svc) { cleanupBleConnection(); return false; }
    g_gpCmdReq    = svc->getCharacteristic(BLEUUID(gopro_ble::UUID_CMD_REQ));
    g_gpCmdResp   = svc->getCharacteristic(BLEUUID(gopro_ble::UUID_CMD_RESP));
    g_gpQueryReq  = svc->getCharacteristic(BLEUUID(gopro_ble::UUID_QUERY_REQ));
    g_gpQueryResp = svc->getCharacteristic(BLEUUID(gopro_ble::UUID_QUERY_RESP));
    if (!g_gpCmdReq || !g_gpQueryReq || !g_gpQueryResp) {
      cleanupBleConnection();
      return false;
    }
    if (g_gpQueryResp->canNotify()) g_gpQueryResp->registerForNotify(onGoProQueryNotify);
    delay(150);
    g_gpQueryReq->writeValue(const_cast<uint8_t*>(gopro_ble::CMD_REG_STATUS), 4, true);

    g_state = LinkState::READY;
    upsertSavedCamera(g_cfg, static_cast<uint8_t>(CameraKind::GOPRO),
                      g_activeMac.c_str(), g_activeName.c_str());
    saveAppConfig(g_prefs, g_cfg);
    if (g_wifiActive && g_cfg.wifiAutoStart) stopWifiPortal();
    Serial.println("[GOPRO] READY!");
    if (g_cfg.syncOnConnect && g_desiredRec) {
      g_pendingSync = true;
      g_retryCount = 0;
      g_lastCmdSentMs = 0;
    }
    return true;
  }

  cleanupBleConnection();
  return false;
}

// ============================================================================
// PINIO (ARM) SWITCH + DISARM DELAY + RADIO SILENCING
// ============================================================================
static void pollPinioSwitch() {
  const uint32_t now = millis();
  const bool sample = readPinioActive();
  if (sample != g_rawSwitch) {
    g_rawSwitch = sample;
    g_switchChangeMs = now;
  }
  if (g_rawSwitch != g_stableSwitch && (now - g_switchChangeMs) >= PINIO_DEBOUNCE_MS) {
    g_stableSwitch = g_rawSwitch;
    Serial.printf("[PINIO] Armed/Switch -> %s\n", g_stableSwitch ? "ON (ARMED)" : "OFF (DISARMED)");

    if (g_stableSwitch) {
      // Armed: cancel pending disarm stop, auto-silence Wi-Fi & BLE bridge if configured
      g_disarmStopAtMs = 0;
      g_desiredRec = true;
      if (g_cfg.wifiOffOnArm && g_wifiActive) {
        stopWifiPortal();
      }
      if (g_cfg.silenceBridgeOnArm && g_brAdvertising && !g_brConnected) {
        BLEDevice::getAdvertising()->stop();
        g_brAdvertising = false;
        Serial.println("[BRIDGE] Silenced advertising while armed");
      }
      if (g_state != LinkState::READY) {
        triggerDjiWakeBurst();
      } else {
        g_pendingSync = true;
        g_retryCount = 0;
        g_lastCmdSentMs = 0;
      }
    } else {
      // Disarmed: apply disarm stop delay
      if (g_cfg.disarmDelayMs == 0) {
        g_desiredRec = false;
        if (g_state == LinkState::READY) {
          g_pendingSync = true;
          g_retryCount = 0;
          g_lastCmdSentMs = 0;
        }
      } else {
        g_disarmStopAtMs = now + g_cfg.disarmDelayMs;
        Serial.printf("[PINIO] Disarm stop scheduled in %lu ms\n",
                      static_cast<unsigned long>(g_cfg.disarmDelayMs));
      }
    }
  }

  if (g_disarmStopAtMs != 0 && static_cast<int32_t>(now - g_disarmStopAtMs) >= 0) {
    g_disarmStopAtMs = 0;
    if (!g_stableSwitch) {
      g_desiredRec = false;
      if (g_state == LinkState::READY) {
        g_pendingSync = true;
        g_retryCount = 0;
        g_lastCmdSentMs = 0;
      }
    }
  }

  if (g_state == LinkState::READY && g_pendingSync) {
    if (g_hasCamStatus && isCameraRecording() == g_desiredRec) {
      g_pendingSync = false;
      return;
    }
    if (g_lastCmdSentMs == 0 || (now - g_lastCmdSentMs) >= CMD_RETRY_INTERVAL_MS) {
      if (g_retryCount >= CMD_MAX_RETRIES) {
        g_pendingSync = false;
        return;
      }
      g_lastCmdSentMs = now;
      ++g_retryCount;
      sendRecordCommand(g_desiredRec);
    }
  }
}

// ============================================================================
// GPS INPUT -> DJI CAMERA PUSH
// ============================================================================
static void gpsBegin() {
  if (!g_cfg.enableGpsPush) return;
  g_gps.setNmeaEnabled(g_cfg.gpsAcceptNmea);
  Serial1.setRxBufferSize(1024);
  Serial1.begin(GPS_BAUDS[0], SERIAL_8N1, GPS_RX_PIN, -1);
  g_gpsBaudSinceMs = millis();
}

static void pollGps() {
  if (!g_cfg.enableGpsPush) return;
  const uint32_t now = millis();
  bool newFix = false;
  int budget = 512;
  while (budget-- > 0 && Serial1.available()) {
    if (g_gps.feed(static_cast<uint8_t>(Serial1.read()))) newFix = true;
  }

  const uint32_t good = g_gps.goodFrames();
  if (good != g_gpsLastGoodCnt) {
    g_gpsLastGoodCnt = good;
    g_gpsLastGoodMs = now;
    if (!g_gpsLocked) {
      g_gpsLocked = true;
      Serial.printf("[GPS] Locked at %lu baud\n", static_cast<unsigned long>(GPS_BAUDS[g_gpsBaudIdx]));
    }
  }
  const uint32_t huntAfter = g_gpsLocked ? 5000 : GPS_BAUD_HUNT_MS;
  const uint32_t ref = g_gpsLocked ? g_gpsLastGoodMs : g_gpsBaudSinceMs;
  if ((now - ref) > huntAfter) {
    g_gpsLocked = false;
    g_gpsBaudIdx = (g_gpsBaudIdx + 1) % (sizeof(GPS_BAUDS) / sizeof(GPS_BAUDS[0]));
    Serial1.updateBaudRate(GPS_BAUDS[g_gpsBaudIdx]);
    g_gpsBaudSinceMs = now;
    g_gpsLastGoodMs = now;
  }

  if (!newFix) return;
  const dji_rsdk::GpsFix& fix = g_gps.fix();
  if (fix.valid && fix.sats >= g_cfg.gpsMinSats) {
    ++g_gpsFixCount;
    if (g_state == LinkState::READY && g_activeKind == CameraKind::DJI &&
        (now - g_gpsLastPushMs) >= g_cfg.gpsPushIntervalMs) {
      g_gpsLastPushMs = now;
      uint8_t buf[96];
      const size_t len = dji_rsdk::buildGpsPush(buf, sizeof(buf), nextSeq(), fix);
      if (len > 0 && sendBleFrame(buf, len)) ++g_gpsPushCount;
    }
  }
}

// ============================================================================
// BETAFLIGHT MSP BRIDGE + 2025.12+ GOGGLE OSD (Serial0 on D8/D9)
// ============================================================================
static void bridgeStartAdvertising() {
  if (!g_cfg.enableMspBridge || !g_brServer) return;
  if (g_cfg.silenceBridgeOnArm && g_stableSwitch) return;
  BLEDevice::getAdvertising()->start();
  g_brAdvertising = true;
  g_brAdvUntilMs = millis() + BRIDGE_ADV_WINDOW_MS;
  Serial.println("[BRIDGE] Advertising BLE config bridge");
}

class BridgeServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer*) override {
    g_brConnected = true;
    g_brAdvertising = false;
    Serial.println("[BRIDGE] Phone connected");
  }
  void onDisconnect(BLEServer*) override {
    g_brConnected = false;
    g_brAdvRestart = true;
    Serial.println("[BRIDGE] Phone disconnected");
  }
};

class BridgeRxCallbacks : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic* c) override {
    const size_t n = c->getLength();
    if (n > 0) {
      Serial0.write(c->getData(), n);
      g_brBytesToFc += static_cast<uint32_t>(n);
    }
  }
};

static void bridgeBegin() {
  Serial0.setRxBufferSize(2048);
  Serial0.begin(BRIDGE_BAUD, SERIAL_8N1, BRIDGE_RX_PIN, BRIDGE_TX_PIN);

  if (!g_cfg.enableMspBridge) return;

  BLEUUID svc, wr, nt;
  bool shared = false;
  switch (g_cfg.bridgeProfile) {
    case 1:
      svc = BLEUUID("00000001-0000-1000-8000-00805f9b34fb");
      wr  = BLEUUID("00000002-0000-1000-8000-00805f9b34fb");
      nt  = BLEUUID("00000003-0000-1000-8000-00805f9b34fb");
      break;
    case 2:
      svc = BLEUUID("6e400001-b5a3-f393-e0a9-e50e24dcca9e");
      wr  = BLEUUID("6e400002-b5a3-f393-e0a9-e50e24dcca9e");
      nt  = BLEUUID("6e400003-b5a3-f393-e0a9-e50e24dcca9e");
      break;
    case 3:
      svc = BLEUUID(static_cast<uint16_t>(0xFFE0));
      wr = nt = BLEUUID(static_cast<uint16_t>(0xFFE1));
      shared = true;
      break;
    default:
      svc = BLEUUID(static_cast<uint16_t>(0xABF0));
      wr  = BLEUUID(static_cast<uint16_t>(0xABF1));
      nt  = BLEUUID(static_cast<uint16_t>(0xABF2));
      break;
  }

  g_brServer = BLEDevice::createServer();
  g_brServer->setCallbacks(new BridgeServerCallbacks());
  BLEService* service = g_brServer->createService(svc);

  if (shared) {
    g_brTxChar = service->createCharacteristic(
        nt, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE |
            BLECharacteristic::PROPERTY_WRITE_NR | BLECharacteristic::PROPERTY_NOTIFY);
    g_brTxChar->setCallbacks(new BridgeRxCallbacks());
  } else {
    BLECharacteristic* rx = service->createCharacteristic(
        wr, BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    rx->setCallbacks(new BridgeRxCallbacks());
    g_brTxChar = service->createCharacteristic(
        nt, BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  }
  g_brTxChar->addDescriptor(new BLE2902());
  service->start();

  BLEAdvertising* adv = BLEDevice::getAdvertising();
  adv->addServiceUUID(svc);
  adv->setScanResponse(true);
  adv->setMinPreferred(0x06);
  bridgeStartAdvertising();
}

static void pollBridgeAndOsd() {
  const uint32_t now = millis();

  if (g_brAdvRestart) {
    g_brAdvRestart = false;
    bridgeStartAdvertising();
  }
  if (g_brAdvertising && !g_brConnected && now > g_brAdvUntilMs) {
    BLEDevice::getAdvertising()->stop();
    g_brAdvertising = false;
  }

  if (g_brConnected && g_cfg.enableMspBridge) {
    size_t maxChunk = sizeof(g_brTxBuf);
    const uint16_t mtu = g_brServer->getPeerMTU(g_brServer->getConnId());
    if (mtu > 3 && static_cast<size_t>(mtu - 3) < maxChunk) maxChunk = mtu - 3;
    if (maxChunk > 20 && mtu <= 23) maxChunk = 20;

    while (g_brTxLen < maxChunk && Serial0.available()) {
      g_brTxBuf[g_brTxLen++] = static_cast<uint8_t>(Serial0.read());
    }
    if (g_brTxLen > 0 && (g_brTxLen >= maxChunk || (now - g_brLastTxMs) >= 5)) {
      g_brTxChar->setValue(g_brTxBuf, g_brTxLen);
      g_brTxChar->notify();
      g_brBytesToPhone += static_cast<uint32_t>(g_brTxLen);
      g_brTxLen = 0;
      g_brLastTxMs = now;
    }
    return;
  }

  // Phone not connected: drain any stale RX bytes and push Goggle OSD custom messages
  while (Serial0.available()) Serial0.read();
  g_brTxLen = 0;

  if (!g_cfg.enableOsd || (now - g_lastOsdPushMs) < OSD_PUSH_INTERVAL_MS) {
    return;
  }
  g_lastOsdPushMs = now;

  msp_osd::OsdTelemetry t;
  t.camConnected = (g_state == LinkState::READY);
  t.isGoPro      = (g_activeKind == CameraKind::GOPRO);
  t.isRecording  = isCameraRecording();
  t.armed        = g_stableSwitch;
  t.gpsValid     = g_gps.fix().valid;
  t.gpsSats      = g_gps.fix().sats;
  if (g_hasCamStatus) {
    t.hasBattery = (g_activeKind == CameraKind::DJI) || g_gpStatus.hasBattery;
    t.batteryPct = (g_activeKind == CameraKind::DJI) ? g_djiStatus.batteryPct : g_gpStatus.batteryPct;
    t.recSec     = (g_activeKind == CameraKind::DJI && g_djiStatus.recordTimeSec > 0)
                       ? g_djiStatus.recordTimeSec
                       : (t.isRecording ? static_cast<uint16_t>((now - g_recStartMs) / 1000) : 0);
  }

  for (uint8_t i = 0; i < 4; ++i) {
    if (g_cfg.osdSlot[i][0] == '\0') continue;
    char text[32];
    msp_osd::formatTemplate(g_cfg.osdSlot[i], text, sizeof(text), t);
    uint8_t frame[48];
    const size_t flen = msp_osd::buildMsp2SetText(
        frame, sizeof(frame), static_cast<uint8_t>(msp_osd::TEXT_TYPE_CUSTOM_MSG_1 + i), text);
    if (flen > 0) {
      Serial0.write(frame, flen);
      snprintf(g_lastOsdSent[i], sizeof(g_lastOsdSent[i]), "%s", text);
    }
  }
}

// ============================================================================
// WI-FI AP CONFIG PORTAL (http://192.168.4.1)
// ============================================================================
static void handleWebRoot() {
  g_webServer.send_P(200, "text/html", web_ui::INDEX_HTML);
}

static void handleWebStatus() {
  const char* stateStr = "SCANNING";
  if (g_state == LinkState::CONNECTING)  stateStr = "CONNECTING";
  if (g_state == LinkState::HANDSHAKING) stateStr = "PAIRING";
  if (g_state == LinkState::READY)       stateStr = "READY";

  const dji_rsdk::GpsFix& gf = g_gps.fix();
  const bool hasBat = g_hasCamStatus && ((g_activeKind == CameraKind::DJI) || g_gpStatus.hasBattery);
  const uint8_t bat = (g_activeKind == CameraKind::DJI) ? g_djiStatus.batteryPct : g_gpStatus.batteryPct;

  String j = "{";
  j += "\"camConnected\":" + String(g_state == LinkState::READY ? "true" : "false");
  j += ",\"camType\":\"" + String(g_activeKind == CameraKind::GOPRO ? "GoPro" : "DJI") + "\"";
  j += ",\"linkState\":\"" + String(stateStr) + "\"";
  j += ",\"recording\":" + String(isCameraRecording() ? "true" : "false");
  j += ",\"hasBat\":" + String(hasBat ? "true" : "false");
  j += ",\"bat\":" + String(bat);
  j += ",\"gpsValid\":" + String(gf.valid ? "true" : "false");
  j += ",\"gpsSats\":" + String(gf.sats);
  j += ",\"gpsPushed\":" + String(g_gpsPushCount);
  j += ",\"armed\":" + String(g_stableSwitch ? "true" : "false");
  j += ",\"brConn\":" + String(g_brConnected ? "true" : "false");
  j += ",\"brAdv\":" + String(g_brAdvertising ? "true" : "false");
  j += ",\"cameras\":[";
  bool first = true;
  for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) {
    if (g_cfg.cameras[i].kind == 0) continue;
    if (!first) j += ",";
    first = false;
    j += "{\"kind\":\"" + String(g_cfg.cameras[i].kind == 2 ? "GoPro" : "DJI") + "\"";
    j += ",\"mac\":\"" + String(g_cfg.cameras[i].mac) + "\"";
    j += ",\"name\":\"" + web_ui::jsonEscape(g_cfg.cameras[i].name) + "\"}";
  }
  j += "]}";
  g_webServer.send(200, "application/json", j);
}

static void handleWebGetConfig() {
  String j = "{";
  j += "\"pinioActiveHigh\":" + String(g_cfg.pinioActiveHigh ? "true" : "false");
  j += ",\"syncOnConnect\":" + String(g_cfg.syncOnConnect ? "true" : "false");
  j += ",\"disarmDelayMs\":" + String(g_cfg.disarmDelayMs);
  j += ",\"cameraMode\":" + String(g_cfg.cameraMode);
  j += ",\"djiWakeOnArm\":" + String(g_cfg.djiWakeOnArm ? "true" : "false");
  j += ",\"goproWakeGuard\":" + String(g_cfg.goproWakeGuard ? "true" : "false");
  j += ",\"firstPairMinRssi\":" + String(g_cfg.firstPairMinRssi);
  j += ",\"enableGpsPush\":" + String(g_cfg.enableGpsPush ? "true" : "false");
  j += ",\"gpsAcceptNmea\":" + String(g_cfg.gpsAcceptNmea ? "true" : "false");
  j += ",\"gpsPushIntervalMs\":" + String(g_cfg.gpsPushIntervalMs);
  j += ",\"gpsMinSats\":" + String(g_cfg.gpsMinSats);
  j += ",\"enableOsd\":" + String(g_cfg.enableOsd ? "true" : "false");
  j += ",\"osdSlot\":[";
  for (int i = 0; i < 4; ++i) {
    if (i > 0) j += ",";
    j += "\"" + web_ui::jsonEscape(g_cfg.osdSlot[i]) + "\"";
  }
  j += "]";
  j += ",\"enableMspBridge\":" + String(g_cfg.enableMspBridge ? "true" : "false");
  j += ",\"bridgeProfile\":" + String(g_cfg.bridgeProfile);
  j += ",\"bridgeName\":\"" + web_ui::jsonEscape(g_cfg.bridgeName) + "\"";
  j += ",\"silenceBridgeOnArm\":" + String(g_cfg.silenceBridgeOnArm ? "true" : "false");
  j += ",\"wifiAutoStart\":" + String(g_cfg.wifiAutoStart ? "true" : "false");
  j += ",\"wifiOffOnArm\":" + String(g_cfg.wifiOffOnArm ? "true" : "false");
  j += ",\"wifiSsid\":\"" + web_ui::jsonEscape(g_cfg.wifiSsid) + "\"";
  j += ",\"wifiPass\":\"" + web_ui::jsonEscape(g_cfg.wifiPass) + "\"";
  j += ",\"bleTxDbm\":" + String(g_cfg.bleTxDbm);
  j += ",\"useExtAntenna\":" + String(g_cfg.useExtAntenna ? "true" : "false");
  j += "}";
  g_webServer.send(200, "application/json", j);
}

static void handleWebPostConfig() {
  String b = g_webServer.arg("plain");
  g_cfg.pinioActiveHigh    = web_ui::jsonGetBool(b, "pinioActiveHigh", g_cfg.pinioActiveHigh);
  g_cfg.syncOnConnect      = web_ui::jsonGetBool(b, "syncOnConnect", g_cfg.syncOnConnect);
  g_cfg.disarmDelayMs      = static_cast<uint32_t>(web_ui::jsonGetLong(b, "disarmDelayMs", g_cfg.disarmDelayMs));
  g_cfg.cameraMode         = static_cast<uint8_t>(web_ui::jsonGetLong(b, "cameraMode", g_cfg.cameraMode));
  g_cfg.djiWakeOnArm       = web_ui::jsonGetBool(b, "djiWakeOnArm", g_cfg.djiWakeOnArm);
  g_cfg.goproWakeGuard     = web_ui::jsonGetBool(b, "goproWakeGuard", g_cfg.goproWakeGuard);
  g_cfg.firstPairMinRssi   = static_cast<int>(web_ui::jsonGetLong(b, "firstPairMinRssi", g_cfg.firstPairMinRssi));
  g_cfg.enableGpsPush      = web_ui::jsonGetBool(b, "enableGpsPush", g_cfg.enableGpsPush);
  g_cfg.gpsAcceptNmea      = web_ui::jsonGetBool(b, "gpsAcceptNmea", g_cfg.gpsAcceptNmea);
  g_cfg.gpsPushIntervalMs  = static_cast<uint32_t>(web_ui::jsonGetLong(b, "gpsPushIntervalMs", g_cfg.gpsPushIntervalMs));
  g_cfg.gpsMinSats         = static_cast<uint32_t>(web_ui::jsonGetLong(b, "gpsMinSats", g_cfg.gpsMinSats));
  g_cfg.enableOsd          = web_ui::jsonGetBool(b, "enableOsd", g_cfg.enableOsd);
  web_ui::jsonGetStrArray4(b, "osdSlot", g_cfg.osdSlot);
  g_cfg.enableMspBridge    = web_ui::jsonGetBool(b, "enableMspBridge", g_cfg.enableMspBridge);
  g_cfg.bridgeProfile      = static_cast<uint8_t>(web_ui::jsonGetLong(b, "bridgeProfile", g_cfg.bridgeProfile));
  web_ui::jsonGetStr(b, "bridgeName", g_cfg.bridgeName, sizeof(g_cfg.bridgeName));
  g_cfg.silenceBridgeOnArm = web_ui::jsonGetBool(b, "silenceBridgeOnArm", g_cfg.silenceBridgeOnArm);
  g_cfg.wifiAutoStart      = web_ui::jsonGetBool(b, "wifiAutoStart", g_cfg.wifiAutoStart);
  g_cfg.wifiOffOnArm       = web_ui::jsonGetBool(b, "wifiOffOnArm", g_cfg.wifiOffOnArm);
  web_ui::jsonGetStr(b, "wifiSsid", g_cfg.wifiSsid, sizeof(g_cfg.wifiSsid));
  web_ui::jsonGetStr(b, "wifiPass", g_cfg.wifiPass, sizeof(g_cfg.wifiPass));
  g_cfg.bleTxDbm           = static_cast<int8_t>(web_ui::jsonGetLong(b, "bleTxDbm", g_cfg.bleTxDbm));
  g_cfg.useExtAntenna      = web_ui::jsonGetBool(b, "useExtAntenna", g_cfg.useExtAntenna);

  g_gps.setNmeaEnabled(g_cfg.gpsAcceptNmea);
  setLowBleTxPower();
  saveAppConfig(g_prefs, g_cfg);
  g_webServer.send(200, "application/json", "{\"ok\":true}");
}

static void handleWebAction() {
  String op = g_webServer.arg("do");
  if (op == "rec_start") {
    g_desiredRec = true; g_pendingSync = true; g_retryCount = 0; g_lastCmdSentMs = 0;
  } else if (op == "rec_stop") {
    g_desiredRec = false; g_pendingSync = true; g_retryCount = 0; g_lastCmdSentMs = 0;
  } else if (op == "rescan") {
    startScan();
  } else if (op == "clear_cams") {
    for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) g_cfg.cameras[i] = SavedCamera{};
    saveAppConfig(g_prefs, g_cfg);
    startScan();
  } else if (op == "wifi_off") {
    g_webServer.send(200, "application/json", "{\"ok\":true}");
    delay(100);
    g_wifiUserStopped = true;
    stopWifiPortal();
    return;
  } else if (op == "reboot") {
    g_webServer.send(200, "application/json", "{\"ok\":true}");
    delay(200);
    ESP.restart();
    return;
  }
  g_webServer.send(200, "application/json", "{\"ok\":true}");
}

static void handleWebCameras() {
  String op = g_webServer.arg("op");
  int idx = g_webServer.arg("idx").toInt();
  if (idx >= 0 && idx < static_cast<int>(MAX_SAVED_CAMERAS)) {
    if (op == "del")     removeSavedCamera(g_cfg, static_cast<size_t>(idx));
    if (op == "promote") promoteSavedCamera(g_cfg, static_cast<size_t>(idx));
    saveAppConfig(g_prefs, g_cfg);
  }
  g_webServer.send(200, "application/json", "{\"ok\":true}");
}

static void startWifiPortal() {
  if (g_wifiActive) return;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(g_cfg.wifiSsid, g_cfg.wifiPass);
  g_webServer.on("/", HTTP_GET, handleWebRoot);
  g_webServer.on("/api/status", HTTP_GET, handleWebStatus);
  g_webServer.on("/api/config", HTTP_GET, handleWebGetConfig);
  g_webServer.on("/api/config", HTTP_POST, handleWebPostConfig);
  g_webServer.on("/api/action", HTTP_POST, handleWebAction);
  g_webServer.on("/api/cameras", HTTP_POST, handleWebCameras);
  g_webServer.begin();
  g_wifiActive = true;
  Serial.printf("[WIFI] Portal ON: SSID=\"%s\" IP=%s\n",
                g_cfg.wifiSsid, WiFi.softAPIP().toString().c_str());
}

static void stopWifiPortal() {
  if (!g_wifiActive) return;
  g_webServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  g_wifiActive = false;
  Serial.println("[WIFI] Portal OFF");
}

static void pollWifiPortal() {
  if (!g_wifiActive && g_cfg.wifiAutoStart && !g_wifiAutoTried && !g_wifiUserStopped &&
      !g_stableSwitch && g_state != LinkState::READY && (millis() - g_bootMs) >= WIFI_AUTO_DELAY_MS) {
    g_wifiAutoTried = true;
    startWifiPortal();
  }
  if (g_wifiActive) g_webServer.handleClient();
}

// ============================================================================
// BUTTON & SERIAL CONSOLE
// ============================================================================
static void pollResetPairingButton() {
  static uint32_t pressStartMs = 0;
  if (digitalRead(RESET_PAIR_BTN_PIN) == LOW) {
    if (pressStartMs == 0) {
      pressStartMs = millis();
    } else if ((millis() - pressStartMs) >= RESET_PAIR_HOLD_MS) {
      pressStartMs = 0;
      for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) g_cfg.cameras[i] = SavedCamera{};
      saveAppConfig(g_prefs, g_cfg);
      Serial.println("[SYS] Cleared all saved cameras");
      startScan();
      while (digitalRead(RESET_PAIR_BTN_PIN) == LOW) delay(20);
    }
  } else {
    if (pressStartMs != 0) {
      const uint32_t held = millis() - pressStartMs;
      if (held >= 30 && held < RESET_PAIR_HOLD_MS) {
        if (!g_brConnected) bridgeStartAdvertising();
        if (!g_wifiActive && !(g_cfg.wifiOffOnArm && g_stableSwitch)) {
          startWifiPortal();
        }
      }
    }
    pressStartMs = 0;
  }
}

static void pollSerialCommands() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '1') {
      g_desiredRec = true; g_pendingSync = true; g_retryCount = 0; g_lastCmdSentMs = 0;
    } else if (c == '0') {
      g_desiredRec = false; g_pendingSync = true; g_retryCount = 0; g_lastCmdSentMs = 0;
    } else if (c == 's' || c == 'S') {
      Serial.printf("[STATUS] link=%u cam=%s(%s) rec=%u saved=%u pinio=%u wifi=%u\n",
                    static_cast<unsigned>(g_state), g_activeName.c_str(), g_activeMac.c_str(),
                    static_cast<unsigned>(isCameraRecording()),
                    static_cast<unsigned>(countSavedCameras(g_cfg)),
                    static_cast<unsigned>(g_stableSwitch),
                    static_cast<unsigned>(g_wifiActive));
    } else if (c == 'g' || c == 'G') {
      const dji_rsdk::GpsFix& f = g_gps.fix();
      Serial.printf("[GPS] baud=%lu locked=%u ubx=%lu valid=%u sats=%lu pushed=%lu\n",
                    static_cast<unsigned long>(GPS_BAUDS[g_gpsBaudIdx]),
                    static_cast<unsigned>(g_gpsLocked),
                    static_cast<unsigned long>(g_gps.ubxFrames()),
                    static_cast<unsigned>(f.valid), static_cast<unsigned long>(f.sats),
                    static_cast<unsigned long>(g_gpsPushCount));
    } else if (c == 'b' || c == 'B') {
      if (!g_brConnected) bridgeStartAdvertising();
      Serial.printf("[BRIDGE] conn=%u adv=%u toPhone=%lu toFC=%lu\n",
                    static_cast<unsigned>(g_brConnected), static_cast<unsigned>(g_brAdvertising),
                    static_cast<unsigned long>(g_brBytesToPhone), static_cast<unsigned long>(g_brBytesToFc));
    } else if (c == 'w' || c == 'W') {
      if (g_wifiActive) { g_wifiUserStopped = true; stopWifiPortal(); }
      else { g_wifiUserStopped = false; startWifiPortal(); }
    } else if (c == 'r' || c == 'R') {
      for (size_t i = 0; i < MAX_SAVED_CAMERAS; ++i) g_cfg.cameras[i] = SavedCamera{};
      saveAppConfig(g_prefs, g_cfg);
      startScan();
    }
  }
}

// ============================================================================
// ARDUINO SETUP & LOOP
// ============================================================================
void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  setLed(false);
  pinMode(PINIO_PIN, INPUT_PULLDOWN);
  pinMode(RESET_PAIR_BTN_PIN, INPUT_PULLUP);

  loadAppConfig(g_prefs, g_cfg);
  initXiaoAntenna();

  Serial.begin(115200);
  delay(400);
  Serial.println("\n=== DJI / GoPro FPV Controller (XIAO ESP32-C6) ===");

  g_bootMs = millis();
  initControllerIdentity();

  g_rawSwitch    = readPinioActive();
  g_stableSwitch = g_rawSwitch;
  g_desiredRec   = g_stableSwitch;

  BLEDevice::init(g_cfg.enableMspBridge ? g_cfg.bridgeName : "DJI-FPV-Sw");
  setLowBleTxPower();

  BLEScan* pScan = BLEDevice::getScan();
  pScan->setAdvertisedDeviceCallbacks(&g_scanCallbacks, false);
  pScan->setActiveScan(true);
  pScan->setInterval(100);
  pScan->setWindow(80);

  gpsBegin();
  bridgeBegin();
  startScan();
}

void loop() {
  uint8_t rxChunk[64];
  size_t n = 0;
  while ((n = rxRingPop(rxChunk, sizeof(rxChunk))) > 0) {
    g_parser.feed(rxChunk, n, handleDjiFrame);
  }

  if (g_bleDisconnected) {
    Serial.println("[BLE] Disconnected. Resuming scan...");
    g_bleDisconnected = false;
    startScan();
  }

  const uint32_t now = millis();
  switch (g_state) {
    case LinkState::SCANNING:
      if (g_foundTarget) {
        g_foundTarget = false;
        if (!connectAndHandshake()) {
          delay(400);
          startScan();
        }
      } else if ((now - g_lastScanStartMs) >= 6000) {
        startScan();
      }
      break;

    case LinkState::HANDSHAKING:
      if ((now - g_lastHandshakeRetryMs) >= 4000 && (now - g_handshakeStartMs) < 28000) {
        g_lastHandshakeRetryMs = now;
        sendConnectRequest();
      } else if ((now - g_handshakeStartMs) >= 30000) {
        Serial.println("[DJI] Handshake timed out.");
        startScan();
      }
      break;

    case LinkState::READY:
      if (g_activeKind == CameraKind::DJI && g_hasCamStatus && (now - g_lastStatusRxMs) > 6000) {
        g_lastStatusRxMs = now;
        sendStatusSubscribe();
      }
      break;

    case LinkState::CONNECTING:
      break;
  }

  pollPinioSwitch();
  pollGps();
  pollBridgeAndOsd();
  pollWifiPortal();
  pollResetPairingButton();
  pollSerialCommands();
  updateStatusLed();

  delay(10);
}
