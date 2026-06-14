#include <Wire.h>
#include <U8g2lib.h>
#include <ESP32Encoder.h>
#include <Preferences.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <BLE2902.h>
#include "esp_sleep.h"
#include "esp_bt.h"

// ============================================================================
// BLE Configuration
// ============================================================================
// Nordic nRF UART Service (NUS) — confirmed by BLE terminal scan
// This is the primary BLE transparent serial service on your module.
// NUS has TWO characteristics: one for WRITE (TX from ESP32), one for NOTIFY (RX to ESP32)
#define NUS_SERVICE_UUID    "6e400001-b5a3-f393-e0a9-e50e24dcca9e"
#define NUS_TX_CHAR_UUID    "6e400002-b5a3-f393-e0a9-e50e24dcca9e"  // Write TO BLE module
#define NUS_RX_CHAR_UUID    "6e400003-b5a3-f393-e0a9-e50e24dcca9e"  // Notify FROM BLE module

// Fallback: TI CC254X style (FFE0/FFE1) — some HM-10/CC2541 modules use this
#define BLE_SERVICE_UUID_1  "0000ffe0-0000-1000-8000-00805f9b34fb"
#define BLE_CHAR_UUID_1     "0000ffe1-0000-1000-8000-00805f9b34fb"
// Fallback: Another common BLE serial profile
#define BLE_SERVICE_UUID_2  "0000fff0-0000-1000-8000-00805f9b34fb"
#define BLE_CHAR_UUID_2     "0000fff1-0000-1000-8000-00805f9b34fb"

// Name to scan for — your BLE module's advertised name
// Your module advertises as "HC-05" in BLE mode (confirmed by phone app)
// HM-10 defaults to "HMSoft", AT-09 to "ATK-LORA", JDY-23 to "JDY-23"
#define BLE_TARGET_NAME     "HC-05"

// ============================================================================
// ESP32 Dev Module Hardware Pin Definitions
// ============================================================================
#define I2C_SDA   21
#define I2C_SCL   22
#define ENC_DT    25
#define ENC_CLK   26
#define ENC_SW    27
#define RGB_LED   2
#define BOOT_BTN  0
#define VBAT_PIN  34

// ============================================================================
// Battery Monitoring Constants
// ============================================================================
#define VBAT_DIVIDER_RATIO   2.0
#define VBAT_ADC_REF         3.3
#define VBAT_ADC_MAX         4095.0
#define VBAT_FULL            4.20
#define VBAT_NOMINAL         3.70
#define VBAT_LOW_WARN        3.40
#define VBAT_CRIT            3.20
#define VBAT_EMPTY           3.00
#define VBAT_CHARGING_THRESH 4.15
#define VBAT_SAMPLE_INTERVAL 30000
#define VBAT_AVG_COUNT       8
#define VBAT_LOW_BLINK_MS    2000

// ============================================================================
// OLED Display
// ============================================================================
U8G2_SSD1306_128X64_NONAME_F_HW_I2C u8g2(U8G2_R0, U8X8_PIN_NONE, I2C_SCL, I2C_SDA);

// ============================================================================
// Objects
// ============================================================================
ESP32Encoder encoder;
Preferences prefs;

// ============================================================================
// BLE Objects & State
// ============================================================================
static BLEClient* pBLEClient = nullptr;
// NUS has separate characteristics for write and notify:
// pWriteChar: the characteristic ESP32 WRITES to (6e400002 or fallback)
// pNotifyChar: the characteristic ESP32 receives NOTIFICATIONS from (6e400003 or fallback)
static BLERemoteCharacteristic* pWriteChar = nullptr;
static BLERemoteCharacteristic* pNotifyChar = nullptr;
static bool writeNoResponse = false;  // true if write char uses WRITE_NO_RESPONSE

static bool bleConnected = false;
static bool oldBleConnected = false;

// Simple receive buffer
#define BLE_RX_BUF_SIZE 256
static char bleRxBuf[BLE_RX_BUF_SIZE];
static volatile int bleRxHead = 0;
static volatile int bleRxTail = 0;

// ============================================================================
// Constants
// ============================================================================
#define VOL_MIN   0
#define VOL_MAX   50
#define BASS_MIN  0
#define BASS_MAX  14
#define TREB_MIN  0
#define TREB_MAX  14
#define IN_MIN    0
#define IN_MAX    3
#define GAIN_MIN  0
#define GAIN_MAX  7

#define NVS_NAMESPACE "audioctl"
#define NVS_KEY_VOL         "vol"
#define NVS_KEY_TREB        "treb"
#define NVS_KEY_BASS        "bass"
#define NVS_KEY_IN          "in"
#define NVS_KEY_FRONT_VOL   "fvol"
#define NVS_KEY_FRONT_GAIN  "fgain"
#define NVS_KEY_REAR_VOL    "rvol"
#define NVS_KEY_REAR_GAIN   "rgain"
#define NVS_KEY_CENTER_VOL  "cvol"
#define NVS_KEY_CENTER_GAIN "cgain"
#define NVS_KEY_SUB_VOL     "svol"
#define NVS_KEY_SUB_GAIN    "sgain"

#define ACTIVE_TIMEOUT_MS     15000
#define DIM_TIMEOUT_MS        60000
#define LIGHT_SLEEP_TIMEOUT_MS 300000
#define HB_INTERVAL_ACTIVE    5000
#define HB_INTERVAL_DIM       15000
#define HB_INTERVAL_LIGHT     30000
#define BT_RECONNECT_INTERVAL  5000
#define SYNC_THROTTLE_MS       50
#define BUTTON_DEBOUNCE_MS     300
#define LONG_PRESS_MS          1000
#define AUTO_SAVE_MS           10000

// ============================================================================
// Power State Machine
// ============================================================================
enum PowerState : uint8_t {
  PWR_ACTIVE, PWR_DIM, PWR_LIGHT_SLEEP, PWR_DEEP_SLEEP
};

static PowerState powerState = PWR_ACTIVE;
static unsigned long lastActivityTime = 0;

// ============================================================================
// Parameter Value Storage
// ============================================================================
int vol, treb, bass, in;
int frontVol, frontGain, rearVol, rearGain;
int centerVol, centerGain, subVol, subGain;
int chOffset[4] = {0, 0, 0, 0};

bool isMuted = false;
bool isMultiChannel = false;
bool menuDirty = false;
unsigned long activityTime = 0;

// ============================================================================
// Battery State
// ============================================================================
static float batteryVoltage = 0.0;
static uint8_t batteryPercent = 100;
static bool batteryLow = false;
static bool batteryCharging = false;
static unsigned long lastBatterySample = 0;

// ============================================================================
// Bluetooth State
// ============================================================================
bool btConnected = false;
unsigned long lastReconnectAttempt = 0;
unsigned long lastHeartbeat = 0;
unsigned long lastSyncSent = 0;
bool needsSync = true;
bool needsFullSync = true;
static char lastSyncPayload[80] = "";

// ============================================================================
// Screen Navigation
// ============================================================================
enum Screen : uint8_t {
  SCR_HOME, SCR_MENU, SCR_CH_VOL, SCR_CH_GAIN, SCR_TONE, SCR_INPUT, SCR_MUTE,
  SCR_BT_STATUS
};

static Screen currentScreen = SCR_HOME;
static uint8_t menuIndex     = 0;
static uint8_t chVolIndex    = 0;
static uint8_t chGainIndex   = 0;
static uint8_t toneIndex     = 0;

static bool displayDirty = true;
static int32_t lastEncCount = 0;
static unsigned long lastButton = 0;
static unsigned long lastBootButton = 0;
#define BOOT_BTN_DEBOUNCE_MS 300
static bool displayOn = true;
#define RGB_LED_PIN 2

// ============================================================================
// Label Data
// ============================================================================
static const char* const menuItems[] = {
  "Ch Volume", "Ch Gain", "Tone", "Input", "BT Status"
};
static const uint8_t MENU_COUNT = 5;
static const char* const inputNames[] = { "IN1", "IN2", "IN3", "MULTI" };
static const char* const chNames[] = { "FRONT", "REAR", "CENTER", "SUB" };
static const char* const toneNames[] = { "BASS", "TREBLE" };
static const char* const chShort[] = { "FR", "RR", "CR", "SU" };

// ============================================================================
// BLE Receive Buffer Helpers
// ============================================================================
static void bleRxPush(char c) {
  bleRxBuf[bleRxHead] = c;
  bleRxHead = (bleRxHead + 1) % BLE_RX_BUF_SIZE;
}
static bool bleRxAvailable() {
  return bleRxHead != bleRxTail;
}
static char bleRxRead() {
  char c = bleRxBuf[bleRxTail];
  bleRxTail = (bleRxTail + 1) % BLE_RX_BUF_SIZE;
  return c;
}

// ============================================================================
// BLE Notification Callback — receives data from BLE module
// ============================================================================
static void notifyCallback(BLERemoteCharacteristic* pChar, uint8_t* pData, size_t length, bool isNotify) {
  for (size_t i = 0; i < length; i++) {
    bleRxPush((char)pData[i]);
  }
}

// ============================================================================
// BLE Client Callbacks — connection/disconnection
// ============================================================================
class MyClientCallback : public BLEClientCallbacks {
  void onConnect(BLEClient* pclient) {
    Serial.println("BLE: Connected!");
    bleConnected = true;
  }
  void onDisconnect(BLEClient* pclient) {
    Serial.println("BLE: Disconnected");
    bleConnected = false;
  }
};

// ============================================================================
// BLE Connection — scan, find, connect, discover service
// ============================================================================
static bool connectToBLE() {
  // Clean up any existing connection
  if (pBLEClient->isConnected()) {
    pBLEClient->disconnect();
  }
  pWriteChar = nullptr;
  pNotifyChar = nullptr;
  writeNoResponse = false;
  
  Serial.println("BLE: Scanning for devices (5s)...");
  BLEScan* pScan = BLEDevice::getScan();
  pScan->setInterval(100);
  pScan->setWindow(99);
  pScan->setActiveScan(true);
  BLEScanResults* pResults = pScan->start(5, false);

  Serial.printf("BLE: Found %d device(s)\n", pResults->getCount());
  
  BLEAdvertisedDevice targetDevice;
  bool targetFound = false;
  
  for (int i = 0; i < pResults->getCount(); i++) {
    BLEAdvertisedDevice pDevice = pResults->getDevice(i);

    String name = pDevice.getName().c_str();
    String addr = pDevice.getAddress().toString().c_str();
    
    // Match by name or partial name, but only if the advertised name is non-empty.
    bool nameMatch = false;
    if (name.length() > 0) {
      nameMatch = (name.indexOf(BLE_TARGET_NAME) >= 0 || 
                   String(BLE_TARGET_NAME).indexOf(name) >= 0);
    }
    
    // Also match by NUS service UUID in advertisement (if advertised)
    bool serviceMatch = false;
    if (pDevice.haveServiceUUID()) {
      String svcUUID = pDevice.getServiceUUID().toString().c_str();
      serviceMatch = (svcUUID.indexOf("6e40") >= 0 || svcUUID.indexOf("ffe0") >= 0);
      if (serviceMatch) Serial.printf("    -> Advertises service: %s\n", svcUUID.c_str());
    }
    
    if (nameMatch || serviceMatch) {
      targetDevice = pDevice;
      targetFound = true;
      Serial.printf("  -> Matched! (name=%d, service=%d)\n", nameMatch, serviceMatch);
      break;
    }
  }

  if (!targetFound) {
    // Fallback: try to connect to any device that has UART-like service UUIDs
    Serial.println("BLE: Target name not found, trying devices with UART service UUIDs...");
    for (int i = 0; i < pResults->getCount(); i++) {
      BLEAdvertisedDevice pDevice = pResults->getDevice(i);
      if (pDevice.haveServiceUUID()) {
        String svcUUID = pDevice.getServiceUUID().toString().c_str();
        if (svcUUID.indexOf("6e40") >= 0 || svcUUID.indexOf("ffe0") >= 0 || 
            svcUUID.indexOf("fff0") >= 0 || svcUUID.indexOf("4953") >= 0) {
          targetDevice = pDevice;
          targetFound = true;
          Serial.printf("  -> Found UART device: %s (%s)\n", 
            pDevice.getName().c_str(), pDevice.getAddress().toString().c_str());
          break;
        }
      }
    }
  }

  if (!targetFound) {
    Serial.println("BLE: Target device not found!");
    pScan->clearResults();
    return false;
  }

  Serial.printf("BLE: Found target '%s' at %s\n", 
    targetDevice.getName().c_str(),
    targetDevice.getAddress().toString().c_str());

  // Connect to the device
  if (!pBLEClient->connect(&targetDevice)) {
    Serial.println("BLE: Connection failed!");
    return false;
  }

  Serial.println("BLE: Connected, discovering services...");

  // === Step 1: Try Nordic nRF UART Service (NUS) — PRIMARY ===
  // Your BLE module confirmed to have this service via phone terminal app
  BLERemoteService* pService = nullptr;
  bool isNUS = false;

  pService = pBLEClient->getService(NUS_SERVICE_UUID);
  if (pService != nullptr) {
    Serial.println("BLE: Found Nordic UART Service (NUS)");
    isNUS = true;
  }

  // === Step 2: Fallback to FFE0/FFE1 ===
  if (pService == nullptr) {
    pService = pBLEClient->getService(BLE_SERVICE_UUID_1);
    if (pService != nullptr) {
      Serial.println("BLE: Found service FFE0");
    }
  }

  // === Step 3: Fallback to FFF0/FFF1 ===
  if (pService == nullptr) {
    pService = pBLEClient->getService(BLE_SERVICE_UUID_2);
    if (pService != nullptr) {
      Serial.println("BLE: Found service FFF0");
    }
  }

  // === Step 4: Last resort — scan all services for any serial-like UUID ===
  if (pService == nullptr) {
    Serial.println("BLE: Standard services not found, listing all services...");
    std::map<std::string, BLERemoteService*>* services = pBLEClient->getServices();
    for (auto& entry : *services) {
      String svcUUID = entry.first.c_str();
      Serial.printf("  Service: %s\n", svcUUID.c_str());
      
      // Check if this looks like a serial/UART service
      if (svcUUID.indexOf("ffe") >= 0 || svcUUID.indexOf("fff") >= 0 ||
          svcUUID.indexOf("6e40") >= 0 || svcUUID.indexOf("4953") >= 0) {
        pService = entry.second;
        Serial.printf("  -> Using this service\n");
        // Check if it's NUS by UUID pattern
        if (svcUUID.indexOf("6e40") >= 0) isNUS = true;
        break;
      }
    }
  }

  if (pService == nullptr) {
    Serial.println("BLE: No serial service found! Disconnecting.");
    pBLEClient->disconnect();
    return false;
  }

  // === Step 5: Discover characteristics ===
  // For NUS: separate WRITE and NOTIFY characteristics
  // For FFE0/FFE1 fallback: single characteristic with WRITE+NOTIFY
  pWriteChar = nullptr;
  pNotifyChar = nullptr;

  if (isNUS) {
    // NUS has two characteristics:
    //   6e400002 = write (ESP32 sends data TO BLE module)
    //   6e400003 = notify (BLE module sends data TO ESP32)
    pWriteChar = pService->getCharacteristic(NUS_TX_CHAR_UUID);
    pNotifyChar = pService->getCharacteristic(NUS_RX_CHAR_UUID);
    
    if (pWriteChar) {
      writeNoResponse = pWriteChar->canWriteNoResponse();
      Serial.printf("BLE: NUS write char (6e400002) found %s%s\n",
        pWriteChar->canWrite() ? "W" : "",
        writeNoResponse ? "Wn" : "");
    }
    else Serial.println("BLE: NUS write char (6e400002) NOT found!");
    
    if (pNotifyChar) Serial.println("BLE: NUS notify char (6e400003) found");
    else Serial.println("BLE: NUS notify char (6e400003) NOT found!");
  }

  // Fallback for non-NUS services: single char with WRITE+NOTIFY
  if (pWriteChar == nullptr && pNotifyChar == nullptr) {
    Serial.println("BLE: Not NUS, scanning characteristics for WRITE+NOTIFY...");
    std::map<std::string, BLERemoteCharacteristic*>* chars = pService->getCharacteristics();
    for (auto& entry : *chars) {
      String charUUID = entry.first.c_str();
      BLERemoteCharacteristic* pC = entry.second;
      Serial.printf("  Char: %s (%s%s%s%s)\n", charUUID.c_str(),
        pC->canRead() ? "R" : "",
        pC->canWrite() ? "W" : "",
        pC->canWriteNoResponse() ? "Wn" : "",
        pC->canNotify() ? "N" : "");
      
      // Single characteristic with both WRITE and NOTIFY
      if (pC->canWrite() && pC->canNotify()) {
        pWriteChar = pC;
        pNotifyChar = pC;  // Same char for both
        writeNoResponse = pC->canWriteNoResponse();
        Serial.println("  -> Using this characteristic for read+write");
        break;
      }
    }
    
    // If no combined char found, try to find separate write and notify chars
    if (pWriteChar == nullptr) {
      for (auto& entry : *chars) {
        BLERemoteCharacteristic* pC = entry.second;
        if (pC->canWrite() || pC->canWriteNoResponse()) {
          if (pWriteChar == nullptr) {
            pWriteChar = pC;
            writeNoResponse = pC->canWriteNoResponse();
            Serial.printf("  -> Using %s for WRITE\n", entry.first.c_str());
          }
        }
        if (pC->canNotify()) {
          if (pNotifyChar == nullptr) {
            pNotifyChar = pC;
            Serial.printf("  -> Using %s for NOTIFY\n", entry.first.c_str());
          }
        }
      }
    }
  }

  if (pWriteChar == nullptr) {
    Serial.println("BLE: No writable characteristic found!");
    pBLEClient->disconnect();
    return false;
  }

  // Enable notifications on the notify characteristic
  if (pNotifyChar != nullptr && pNotifyChar->canNotify()) {
    pNotifyChar->registerForNotify(notifyCallback);
    Serial.println("BLE: Notifications enabled");
  } else {
    Serial.println("BLE: WARNING — no notify characteristic, cannot receive data");
  }

  Serial.println("BLE: Ready to communicate!");
  return true;
}

// ============================================================================
// BLE Print — send data to BLE module (replaces SerialBT.print)
// ============================================================================
static void blePrint(const String& data) {
  if (!bleConnected || pWriteChar == nullptr) return;
  
  // BLE characteristics have a max MTU (usually 20 bytes default, up to 512)
  // Send in chunks if needed
  const char* p = data.c_str();
  int len = data.length();
  int offset = 0;
  
  while (offset < len) {
    int chunkSize = min(len - offset, 20);  // 20 bytes max per write
    // Debug: report write intent, chunk size and characteristic capabilities
    Serial.printf("BLE write: offset=%d chunk=%d writeNoResponse=%d canWrite=%d canWriteNoResponse=%d\n",
                  offset, chunkSize, writeNoResponse,
                  pWriteChar ? (int)pWriteChar->canWrite() : 0,
                  pWriteChar ? (int)pWriteChar->canWriteNoResponse() : 0);
    // The third parameter to writeValue is `response`:
    //   true  -> write WITH response
    //   false -> write WITHOUT response
    // Use `writeNoResponse` to choose NO_RESPONSE (false).
    if (writeNoResponse) {
      pWriteChar->writeValue((uint8_t*)(p + offset), chunkSize, false);  // no response
    } else {
      pWriteChar->writeValue((uint8_t*)(p + offset), chunkSize, true);  // with response
    }
    offset += chunkSize;
    if (offset < len) delay(5);  // Small delay between chunks
  }
}

// ============================================================================
// BLE Available — check if data received (replaces SerialBT.available)
// ============================================================================
static bool bleAvailable() {
  return bleRxAvailable();
}

// ============================================================================
// BLE Read — read one byte (replaces SerialBT.read)
// ============================================================================
static int bleRead() {
  if (!bleRxAvailable()) return -1;
  return (int)bleRxRead();
}

// ============================================================================
// Clamping Functions
// ============================================================================
void vol_func()        { if(vol < VOL_MIN) vol = VOL_MIN; if(vol > VOL_MAX) vol = VOL_MAX; }
void treb_func()       { if(treb > TREB_MAX) treb = TREB_MAX; if(treb < TREB_MIN) treb = TREB_MIN; }
void bass_func()       { if(bass > BASS_MAX) bass = BASS_MAX; if(bass < BASS_MIN) bass = BASS_MIN; }
void in_func()         { if(in > IN_MAX) in = IN_MIN; if(in < IN_MIN) in = IN_MAX; }
void frontVol_func()   { if(frontVol < VOL_MIN) frontVol = VOL_MIN; if(frontVol > VOL_MAX) frontVol = VOL_MAX; }
void frontGain_func()  { if(frontGain < GAIN_MIN) frontGain = GAIN_MIN; if(frontGain > GAIN_MAX) frontGain = GAIN_MAX; }
void rearVol_func()    { if(rearVol < VOL_MIN) rearVol = VOL_MIN; if(rearVol > VOL_MAX) rearVol = VOL_MAX; }
void rearGain_func()   { if(rearGain < GAIN_MIN) rearGain = GAIN_MIN; if(rearGain > GAIN_MAX) rearGain = GAIN_MAX; }
void centerVol_func()  { if(centerVol < VOL_MIN) centerVol = VOL_MIN; if(centerVol > VOL_MAX) centerVol = VOL_MAX; }
void centerGain_func() { if(centerGain < GAIN_MIN) centerGain = GAIN_MIN; if(centerGain > GAIN_MAX) centerGain = GAIN_MAX; }
void subVol_func()     { if(subVol < VOL_MIN) subVol = VOL_MIN; if(subVol > VOL_MAX) subVol = VOL_MAX; }
void subGain_func()    { if(subGain < GAIN_MIN) subGain = GAIN_MIN; if(subGain > GAIN_MAX) subGain = GAIN_MAX; }

// ============================================================================
// Master + Offset Volume Model
// ============================================================================
void recalcChannelsFromOffsets() {
  frontVol  = constrain(vol + chOffset[0], VOL_MIN, VOL_MAX);
  rearVol   = constrain(vol + chOffset[1], VOL_MIN, VOL_MAX);
  centerVol = constrain(vol + chOffset[2], VOL_MIN, VOL_MAX);
  subVol    = constrain(vol + chOffset[3], VOL_MIN, VOL_MAX);
}

// ============================================================================
// Display Value Conversion
// ============================================================================
static int toneToDisplay(int chipTone) { return 7 - chipTone; }
static int gainToDisplay(int chipGain) { return chipGain * 2; }

static int getDisplayValue() {
  switch (currentScreen) {
    case SCR_HOME:    return vol;
    case SCR_CH_VOL:
      switch (chVolIndex) {
        case 0: return frontVol;  case 1: return rearVol;
        case 2: return centerVol; case 3: return subVol;
      }
      break;
    case SCR_CH_GAIN:
      switch (chGainIndex) {
        case 0: return gainToDisplay(frontGain);  case 1: return gainToDisplay(rearGain);
        case 2: return gainToDisplay(centerGain); case 3: return gainToDisplay(subGain);
      }
      break;
    case SCR_TONE:
      return (toneIndex == 0) ? toneToDisplay(bass) : toneToDisplay(treb);
    default: break;
  }
  return 0;
}

// ============================================================================
// Battery Monitoring
// ============================================================================
static float readBatteryVoltage() {
  uint32_t adcSum = 0;
  for (int i = 0; i < VBAT_AVG_COUNT; i++) {
    adcSum += analogRead(VBAT_PIN);
    delayMicroseconds(200);
  }
  float adcAvg = (float)adcSum / (float)VBAT_AVG_COUNT;
  float pinVoltage = (adcAvg / VBAT_ADC_MAX) * VBAT_ADC_REF;
  return pinVoltage * VBAT_DIVIDER_RATIO;
}

static uint8_t voltageToPercent(float v) {
  if (v >= VBAT_FULL) return 100;
  if (v <= VBAT_EMPTY) return 0;
  return (uint8_t)((v - VBAT_EMPTY) / (VBAT_FULL - VBAT_EMPTY) * 100.0);
}

void updateBattery() {
  unsigned long now = millis();
  if (now - lastBatterySample < VBAT_SAMPLE_INTERVAL && lastBatterySample != 0) return;
  lastBatterySample = now;

  float newVoltage = readBatteryVoltage();
  batteryVoltage = newVoltage;
  batteryPercent = voltageToPercent(newVoltage);

  bool wasCharging = batteryCharging;
  batteryCharging = (newVoltage > VBAT_CHARGING_THRESH);

  bool wasLow = batteryLow;
  batteryLow = (newVoltage < VBAT_LOW_WARN && newVoltage > VBAT_EMPTY);

  if (batteryLow && !wasLow) {
    Serial.printf("BATTERY LOW: %.2fV (%d%%)\n", newVoltage, batteryPercent);
    displayDirty = true;
  }
  if (batteryCharging != wasCharging) {
    Serial.printf("Battery: %s (%.2fV)\n", batteryCharging ? "CHARGING" : "ON BATTERY", newVoltage);
    displayDirty = true;
  }

  if (newVoltage < VBAT_CRIT && newVoltage > VBAT_EMPTY && !batteryCharging) {
    Serial.printf("BATTERY CRITICAL: %.2fV — deep sleep!\n", newVoltage);
    setDisplayOn(true);
    u8g2.clearBuffer();
    drawCentered("LOW BATTERY", 28, u8g2_font_6x13_tr);
    char buf[16];
    snprintf(buf, sizeof(buf), "%.1fV", newVoltage);
    drawCentered(buf, 46, u8g2_font_logisoso20_tr);
    drawCentered("Sleeping...", 60, u8g2_font_5x8_tr);
    u8g2.sendBuffer();
    delay(3000);
    enterDeepSleep();
    return;
  }

  Serial.printf("Battery: %.2fV (%d%%) %s\n", newVoltage, batteryPercent,
                 batteryCharging ? "[CHG]" : "");
}

// ============================================================================
// OLED Display Control
// ============================================================================
void setDisplayOn(bool on) {
  if (on == displayOn) return;
  displayOn = on;
  if (on) { u8g2.setPowerSave(0); displayDirty = true; }
  else u8g2.setPowerSave(1);
  Serial.printf("OLED: %s\n", on ? "ON" : "OFF");
}

// ============================================================================
// OLED Drawing Helpers
// ============================================================================
static void drawCentered(const char* str, int y, const uint8_t* font) {
  u8g2.setFont(font);
  int w = u8g2.getStrWidth(str);
  u8g2.drawStr((128 - w) / 2, y, str);
}

static void drawBigNumber(int value, int y) {
  if (value < 0) value = 0; if (value > 99) value = 99;
  char buf[4]; snprintf(buf, sizeof(buf), "%2d", value);
  drawCentered(buf, y, u8g2_font_logisoso30_tn);
}

static void drawSignedNumber(int value, int y) {
  if (value > 7) value = 7; if (value < -7) value = -7;
  char buf[5];
  if (value < 0) snprintf(buf, sizeof(buf), "%d", value);
  else if (value > 0) snprintf(buf, sizeof(buf), "+%d", value);
  else snprintf(buf, sizeof(buf), "0");
  drawCentered(buf, y, u8g2_font_logisoso30_tn);
}

static void drawGainValue(int gainDisplay, int y) {
  char buf[8]; snprintf(buf, sizeof(buf), "%ddB", gainDisplay);
  drawCentered(buf, y, u8g2_font_logisoso30_tn);
}

static void drawBatteryIcon(int x, int y, uint8_t percent) {
  u8g2.drawFrame(x, y, 10, 7);
  u8g2.drawBox(x + 10, y + 2, 2, 3);
  if (percent > 0) {
    int fillW = map(percent, 0, 100, 0, 8);
    if (fillW > 0) u8g2.drawBox(x + 1, y + 1, fillW, 5);
  }
  if (batteryCharging) { u8g2.setFont(u8g2_font_5x8_tr); u8g2.drawStr(x - 5, y + 6, "+"); }
}

// ─── HOME Screen ─────────────────────────────────────────────────────────────
static void drawHomeScreen() {
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_5x8_tr);
  u8g2.drawStr(0, 8, inputNames[in]);
  u8g2.drawStr(28, 8, "VOL");
  drawBatteryIcon(88, 1, batteryPercent);
  if (batteryVoltage > 0) { char b[5]; snprintf(b,5,"%d%%",batteryPercent); u8g2.drawStr(77,8,b); }
  if (btConnected) u8g2.drawStr(115, 8, "BT*");
  else             u8g2.drawStr(118, 8, "BT-");
  u8g2.drawHLine(0, 10, 128);
  if (isMuted) drawCentered("MUTE", 42, u8g2_font_logisoso20_tr);
  else { char b[4]; snprintf(b,4,"%2d",vol); drawCentered(b, 44, u8g2_font_logisoso30_tn); }
  u8g2.setFont(u8g2_font_5x8_tr);
  int fv=(vol==0)?0:frontVol, rv=(vol==0)?0:rearVol, cv=(vol==0)?0:centerVol, sv=(vol==0)?0:subVol;
  char chBuf[22]; snprintf(chBuf,22,"FR%2d RR%2d CR%2d SU%2d",fv,rv,cv,sv);
  u8g2.drawStr(0, 58, chBuf);
  u8g2.drawHLine(0, 49, 128);
  int barWidth = map(vol, 0, VOL_MAX, 0, 126);
  u8g2.drawFrame(0, 60, 128, 4);
  if (barWidth > 0) u8g2.drawBox(1, 61, barWidth, 2);
  if (batteryLow && !batteryCharging && (millis()/VBAT_LOW_BLINK_MS)%2==0) {
    u8g2.drawBox(38,0,36,10); u8g2.setDrawColor(0);
    u8g2.setFont(u8g2_font_5x8_tr); u8g2.drawStr(40,8,"LOW BAT"); u8g2.setDrawColor(1);
  }
  u8g2.sendBuffer();
}

// ─── MENU Screen ─────────────────────────────────────────────────────────────
static void drawMenuScreen() {
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x13_tr);
  for (uint8_t i=0; i<MENU_COUNT; i++) {
    int y=12+i*12;
    if (i==menuIndex) { u8g2.drawBox(0,y-11,128,12); u8g2.setDrawColor(0); u8g2.drawStr(4,y,menuItems[i]); u8g2.setDrawColor(1); }
    else u8g2.drawStr(4,y,menuItems[i]);
  }
  u8g2.sendBuffer();
}

// ─── CH VOL Screen ───────────────────────────────────────────────────────────
static void drawChVolScreen() {
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x13_tr);
  char l[16]; snprintf(l,16,"%s VOLUME",chNames[chVolIndex]); u8g2.drawStr(0,11,l);
  u8g2.drawHLine(0,13,128);
  int v=getDisplayValue(); drawBigNumber(v,45);
  u8g2.setFont(u8g2_font_5x8_tr);
  char o[16]; int off=chOffset[chVolIndex];
  if(off>=0) snprintf(o,16,"offset: +%d",off); else snprintf(o,16,"offset: %d",off);
  drawCentered(o,58,u8g2_font_5x8_tr);
  int bw=map(v,0,VOL_MAX,0,126); u8g2.drawFrame(0,60,128,4); if(bw>0) u8g2.drawBox(1,61,bw,2);
  u8g2.sendBuffer();
}

// ─── CH GAIN Screen ──────────────────────────────────────────────────────────
static void drawChGainScreen() {
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x13_tr);
  char l[16]; snprintf(l,16,"%s GAIN",chNames[chGainIndex]); u8g2.drawStr(0,11,l);
  u8g2.drawHLine(0,13,128);
  int v=getDisplayValue(); drawGainValue(v,45);
  u8g2.setFont(u8g2_font_5x8_tr);
  int rg; switch(chGainIndex){case 0:rg=frontGain;break;case 1:rg=rearGain;break;case 2:rg=centerGain;break;case 3:rg=subGain;break;default:rg=0;}
  char s[16]; snprintf(s,16,"step: %d/7",rg); drawCentered(s,58,u8g2_font_5x8_tr);
  int bw=map(v,0,14,0,126); u8g2.drawFrame(0,60,128,4); if(bw>0) u8g2.drawBox(1,61,bw,2);
  u8g2.sendBuffer();
}

// ─── TONE Screen ─────────────────────────────────────────────────────────────
static void drawToneScreen() {
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x13_tr);
  u8g2.drawStr(0,11,toneNames[toneIndex]); u8g2.drawHLine(0,13,128);
  int v=getDisplayValue(); drawSignedNumber(v,45);
  u8g2.setFont(u8g2_font_5x8_tr);
  drawCentered(toneIndex==0?"rotate to adjust":"press to switch",58,u8g2_font_5x8_tr);
  int c=64,bw=map(v,-7,7,-60,60); u8g2.drawFrame(0,60,128,4); u8g2.drawVLine(c,59,6);
  if(bw>0) u8g2.drawBox(c,61,bw,2); else if(bw<0) u8g2.drawBox(c+bw,61,-bw,2);
  u8g2.sendBuffer();
}

// ─── INPUT Screen ────────────────────────────────────────────────────────────
static void drawInputScreen() {
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x13_tr);
  for(uint8_t i=0;i<4;i++){int y=12+i*14;char b[16];
    if(i==3)snprintf(b,16,"%s (5.1)",inputNames[i]);else snprintf(b,16,"%s",inputNames[i]);
    if(i==in){u8g2.drawBox(0,y-11,128,13);u8g2.setDrawColor(0);u8g2.drawStr(6,y,b);u8g2.setDrawColor(1);}
    else u8g2.drawStr(6,y,b);}
  u8g2.setFont(u8g2_font_5x8_tr);
  if(in==3) drawCentered("5.1 Multi-Channel Input",60,u8g2_font_5x8_tr);
  else drawCentered("Stereo Input",60,u8g2_font_5x8_tr);
  u8g2.sendBuffer();
}

// ─── MUTE Screen ─────────────────────────────────────────────────────────────
static void drawMuteScreen() {
  u8g2.clearBuffer();
  drawCentered("MUTE",32,u8g2_font_logisoso20_tr);
  drawCentered("Press or BOOT to unmute",50,u8g2_font_5x8_tr);
  if(batteryVoltage>0){char b[16];snprintf(b,16,"BAT:%.1fV %d%%",batteryVoltage,batteryPercent);drawCentered(b,60,u8g2_font_5x8_tr);}
  if((millis()/500)%2==0){u8g2.drawBox(0,0,128,3);u8g2.drawBox(0,61,128,3);}
  u8g2.sendBuffer();
}

// ─── BT STATUS Screen ────────────────────────────────────────────────────────
static void drawBTStatusScreen() {
  u8g2.clearBuffer(); u8g2.setFont(u8g2_font_6x13_tr);
  u8g2.drawStr(0,11,"Bluetooth LE"); u8g2.drawHLine(0,13,128);
  if(btConnected){u8g2.drawStr(4,27,"Connected");u8g2.drawFrame(100,16,20,14);u8g2.drawStr(102,27,"BLE");}
  else u8g2.drawStr(4,27,"Disconnected");
  u8g2.setFont(u8g2_font_5x8_tr);
  const char* ps; switch(powerState){case PWR_ACTIVE:ps="Pwr:ACTIVE";break;case PWR_DIM:ps="Pwr:DIM";break;case PWR_LIGHT_SLEEP:ps="Pwr:SLEEP";break;default:ps="Pwr:DEEP";break;}
  u8g2.drawStr(4,39,ps);
  if(batteryVoltage>0){char b[22];snprintf(b,22,"BAT:%.2fV %d%%",batteryVoltage,batteryPercent);u8g2.drawStr(4,49,b);}
  u8g2.drawStr(4,59,"Press=Reconnect");
  u8g2.drawStr(4,63,"Rotate=Back");
  u8g2.sendBuffer();
}

// ─── Splash Screen ───────────────────────────────────────────────────────────
static void drawSplashScreen() {
  u8g2.clearBuffer();
  drawCentered("E-VOL",30,u8g2_font_logisoso20_tr);
  drawCentered("Audio Remote",48,u8g2_font_5x8_tr);
  drawCentered("R2S15902FP 5.1",58,u8g2_font_5x8_tr);
  u8g2.sendBuffer();
}

// ─── Display Dispatch ────────────────────────────────────────────────────────
static void renderScreen() {
  if(!displayOn||!displayDirty) return;
  switch(currentScreen){
    case SCR_HOME:drawHomeScreen();break;case SCR_MENU:drawMenuScreen();break;
    case SCR_CH_VOL:drawChVolScreen();break;case SCR_CH_GAIN:drawChGainScreen();break;
    case SCR_TONE:drawToneScreen();break;case SCR_INPUT:drawInputScreen();break;
    case SCR_MUTE:drawMuteScreen();break;case SCR_BT_STATUS:drawBTStatusScreen();break;
  }
  displayDirty=false;
}

static void updateAnimatedScreens() {
  if(!displayOn) return;
  bool r=false;
  if(currentScreen==SCR_MUTE) r=true;
  if(currentScreen==SCR_HOME&&batteryLow&&!batteryCharging) r=true;
  if(r) displayDirty=true;
}

static void goToScreen(Screen scr) { currentScreen=scr; displayDirty=true; }

// ============================================================================
// Power State Management
// ============================================================================
void enterActiveState() {
  if(powerState==PWR_ACTIVE) return;
  Serial.printf("Power: -> ACTIVE (was %d)\n",powerState);
  powerState=PWR_ACTIVE; activityTime=millis(); setDisplayOn(true); displayDirty=true;
}

void enterDimState() {
  if(powerState==PWR_DIM) return;
  Serial.println("Power: -> DIM"); powerState=PWR_DIM; setDisplayOn(false);
  if(menuDirty){saveToNVS();menuDirty=false;}
}

void enterLightSleep() {
  if(powerState==PWR_LIGHT_SLEEP) return;
  Serial.println("Power: -> LIGHT_SLEEP"); powerState=PWR_LIGHT_SLEEP; setDisplayOn(false);
  if(menuDirty){saveToNVS();menuDirty=false;}
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_27,LOW);
  esp_sleep_enable_ext1_wakeup(BIT(ENC_DT)|BIT(ENC_CLK),ESP_EXT1_WAKEUP_ANY_HIGH);
  esp_sleep_enable_timer_wakeup(HB_INTERVAL_LIGHT*1000ULL);
}

void enterDeepSleep() {
  Serial.println("Power: -> DEEP_SLEEP");
  if(menuDirty){saveToNVS();menuDirty=false;}
  setDisplayOn(false);
  if(bleConnected) { blePrint("DS\n"); pBLEClient->disconnect(); bleConnected=false; btConnected=false; }
  Serial.flush();
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_27,LOW);
  esp_sleep_enable_ext1_wakeup(BIT(BOOT_BTN),ESP_EXT1_WAKEUP_ALL_LOW);
  esp_deep_sleep_start();
}

void managePowerState() {
  unsigned long idle=millis()-activityTime;
  switch(powerState){
    case PWR_ACTIVE: if(idle>=ACTIVE_TIMEOUT_MS) enterDimState(); break;
    case PWR_DIM: if(idle>=DIM_TIMEOUT_MS) enterLightSleep(); break;
    case PWR_LIGHT_SLEEP: if(idle>=LIGHT_SLEEP_TIMEOUT_MS) enterDeepSleep(); break;
    default:break;
  }
}

void doLightSleep() {
  unsigned long idle=millis()-activityTime;
  unsigned long ne; unsigned long tds=(LIGHT_SLEEP_TIMEOUT_MS>idle)?(LIGHT_SLEEP_TIMEOUT_MS-idle):0;
  ne=min((unsigned long)HB_INTERVAL_LIGHT,tds);
  if(ne<100)ne=100; if(ne>30000)ne=30000;
  esp_sleep_enable_timer_wakeup(ne*1000ULL);
  esp_sleep_enable_ext0_wakeup(GPIO_NUM_27,LOW);
  esp_sleep_enable_ext1_wakeup(BIT(ENC_DT)|BIT(ENC_CLK)|BIT(BOOT_BTN),ESP_EXT1_WAKEUP_ANY_HIGH);
  esp_light_sleep_start();
  if(esp_sleep_get_wakeup_cause()!=ESP_SLEEP_WAKEUP_TIMER) enterActiveState();
  else sendHeartbeat();
}

// ============================================================================
// BLE Communication (replaces SerialBT)
// ============================================================================
void sendStateSync() {
  if(!btConnected) return;
  unsigned long now=millis();
  if(now-lastSyncSent<SYNC_THROTTLE_MS) return;
  lastSyncSent=now;
  char buf[80];
  snprintf(buf,sizeof(buf),"S:%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",
    vol,bass,treb,in,frontGain,frontVol,rearGain,rearVol,
    centerGain,centerVol,subGain,subVol,isMuted?1:0,isMultiChannel?1:0);
  Serial.print("BLE TX: ");
  Serial.print(buf);
  if (strcmp(buf, lastSyncPayload) != 0) {
    blePrint(buf);
    strncpy(lastSyncPayload, buf, sizeof(lastSyncPayload) - 1);
    lastSyncPayload[sizeof(lastSyncPayload) - 1] = '\0';
  } else {
    Serial.println("BLE: Sync skipped, payload unchanged");
  }
  needsSync=false;
}

void sendHeartbeat() {
  if(!btConnected) return;
  unsigned long interval;
  switch(powerState){case PWR_ACTIVE:interval=HB_INTERVAL_ACTIVE;break;case PWR_DIM:interval=HB_INTERVAL_DIM;break;default:interval=HB_INTERVAL_LIGHT;break;}
  unsigned long now=millis();
  if(now-lastHeartbeat>=interval){lastHeartbeat=now; blePrint("H\n");}
}

void manageBluetoothConnection() {
  unsigned long now=millis();
  // Detect disconnection
  if(btConnected && !bleConnected) {
    btConnected=false; needsFullSync=true; needsSync=false; displayDirty=true;
    pWriteChar=nullptr; pNotifyChar=nullptr; writeNoResponse=false;  // Clear stale pointers
    digitalWrite(RGB_LED_PIN,LOW); Serial.println("BLE: Disconnected");
  }
  // Try reconnecting
  if(!btConnected && (now-lastReconnectAttempt>=BT_RECONNECT_INTERVAL)) {
    lastReconnectAttempt=now;
    if(connectToBLE()) {
      btConnected=true; needsFullSync=true; needsSync=true; displayDirty=true;
      digitalWrite(RGB_LED_PIN,HIGH);
    }
  }
  // Flush incoming BLE data
  while(bleAvailable()) bleRead();
}

void audioUpdate() { needsSync=true; activityTime=millis(); }

// ============================================================================
// NVS Persistence
// ============================================================================
void saveToNVS() {
  prefs.begin(NVS_NAMESPACE,false);
  prefs.putInt(NVS_KEY_VOL,vol); prefs.putInt(NVS_KEY_TREB,treb); prefs.putInt(NVS_KEY_BASS,bass);
  prefs.putInt(NVS_KEY_IN,in); prefs.putInt(NVS_KEY_FRONT_VOL,frontVol); prefs.putInt(NVS_KEY_FRONT_GAIN,frontGain);
  prefs.putInt(NVS_KEY_REAR_VOL,rearVol); prefs.putInt(NVS_KEY_REAR_GAIN,rearGain);
  prefs.putInt(NVS_KEY_CENTER_VOL,centerVol); prefs.putInt(NVS_KEY_CENTER_GAIN,centerGain);
  prefs.putInt(NVS_KEY_SUB_VOL,subVol); prefs.putInt(NVS_KEY_SUB_GAIN,subGain);
  prefs.end();
}

void loadFromNVS() {
  prefs.begin(NVS_NAMESPACE,true);
  vol=prefs.getInt(NVS_KEY_VOL,25); treb=prefs.getInt(NVS_KEY_TREB,7); bass=prefs.getInt(NVS_KEY_BASS,7);
  in=prefs.getInt(NVS_KEY_IN,0); frontVol=prefs.getInt(NVS_KEY_FRONT_VOL,25); frontGain=prefs.getInt(NVS_KEY_FRONT_GAIN,0);
  rearVol=prefs.getInt(NVS_KEY_REAR_VOL,25); rearGain=prefs.getInt(NVS_KEY_REAR_GAIN,0);
  centerVol=prefs.getInt(NVS_KEY_CENTER_VOL,25); centerGain=prefs.getInt(NVS_KEY_CENTER_GAIN,0);
  subVol=prefs.getInt(NVS_KEY_SUB_VOL,25); subGain=prefs.getInt(NVS_KEY_SUB_GAIN,0);
  prefs.end();
  vol_func();treb_func();bass_func();in_func();frontVol_func();frontGain_func();
  rearVol_func();rearGain_func();centerVol_func();centerGain_func();subVol_func();subGain_func();
  chOffset[0]=frontVol-vol;chOffset[1]=rearVol-vol;chOffset[2]=centerVol-vol;chOffset[3]=subVol-vol;
}

// ============================================================================
// Encoder Handler
// ============================================================================
static void processEncoder() {
  int32_t nc=encoder.getCount();
  if(nc==lastEncCount) return;
  int delta=(int)(nc-lastEncCount); lastEncCount=nc; encoder.setCount(0); lastEncCount=0;
  if(delta==0) return;
  activityTime=millis(); menuDirty=true;
  if(powerState!=PWR_ACTIVE) enterActiveState();
  switch(currentScreen){
    case SCR_HOME: vol+=delta; vol_func(); recalcChannelsFromOffsets(); audioUpdate(); displayDirty=true; break;
    case SCR_MENU: menuIndex+=delta; if(menuIndex>MENU_COUNT-1)menuIndex=MENU_COUNT-1; if(menuIndex<0)menuIndex=0; displayDirty=true; return;
    case SCR_CH_VOL: switch(chVolIndex){case 0:frontVol+=delta;frontVol_func();chOffset[0]=frontVol-vol;break;case 1:rearVol+=delta;rearVol_func();chOffset[1]=rearVol-vol;break;case 2:centerVol+=delta;centerVol_func();chOffset[2]=centerVol-vol;break;case 3:subVol+=delta;subVol_func();chOffset[3]=subVol-vol;break;} audioUpdate(); displayDirty=true; break;
    case SCR_CH_GAIN: switch(chGainIndex){case 0:frontGain+=delta;frontGain_func();break;case 1:rearGain+=delta;rearGain_func();break;case 2:centerGain+=delta;centerGain_func();break;case 3:subGain+=delta;subGain_func();break;} audioUpdate(); displayDirty=true; break;
    case SCR_TONE: if(toneIndex==0){bass+=delta;bass_func();}else{treb+=delta;treb_func();} audioUpdate(); displayDirty=true; break;
    case SCR_INPUT: in+=delta; in_func(); isMultiChannel=(in==3); audioUpdate(); displayDirty=true; break;
    case SCR_BT_STATUS: goToScreen(SCR_MENU); return;
    default:return;
  }
}

// ============================================================================
// Button Handler
// ============================================================================
static void handleButton() {
  if(digitalRead(ENC_SW)!=LOW) return;
  if(millis()-lastButton<BUTTON_DEBOUNCE_MS) return;
  lastButton=millis(); activityTime=millis();
  if(powerState!=PWR_ACTIVE) enterActiveState();
  unsigned long ps=millis();
  while(digitalRead(ENC_SW)==LOW&&millis()-ps<LONG_PRESS_MS) yield();
  bool lp=(millis()-ps>=LONG_PRESS_MS); menuDirty=true;
  if(lp){switch(currentScreen){case SCR_HOME:isMuted=!isMuted;if(isMuted)goToScreen(SCR_MUTE);audioUpdate();break;case SCR_MUTE:isMuted=false;goToScreen(SCR_HOME);audioUpdate();break;default:goToScreen(SCR_HOME);break;}}
  else{switch(currentScreen){
    case SCR_HOME:menuIndex=0;goToScreen(SCR_MENU);break;
    case SCR_MENU:switch(menuIndex){case 0:chVolIndex=0;goToScreen(SCR_CH_VOL);break;case 1:chGainIndex=0;goToScreen(SCR_CH_GAIN);break;case 2:toneIndex=0;goToScreen(SCR_TONE);break;case 3:goToScreen(SCR_INPUT);break;case 4:goToScreen(SCR_BT_STATUS);break;}break;
    case SCR_CH_VOL:chVolIndex=(chVolIndex+1)%4;goToScreen(SCR_CH_VOL);break;
    case SCR_CH_GAIN:chGainIndex=(chGainIndex+1)%4;goToScreen(SCR_CH_GAIN);break;
    case SCR_TONE:toneIndex=(toneIndex+1)%2;goToScreen(SCR_TONE);break;
    case SCR_INPUT:goToScreen(SCR_HOME);break;
    case SCR_MUTE:isMuted=false;goToScreen(SCR_HOME);audioUpdate();break;
    case SCR_BT_STATUS:if(!btConnected)lastReconnectAttempt=0;goToScreen(SCR_HOME);break;
  }}
  delay(50);
}

static void handleBootButton() {
  if(digitalRead(BOOT_BTN)!=LOW) return;
  if(millis()-lastBootButton<BOOT_BTN_DEBOUNCE_MS) return;
  lastBootButton=millis(); activityTime=millis();
  if(powerState!=PWR_ACTIVE) enterActiveState();
  unsigned long ps=millis();
  while(digitalRead(BOOT_BTN)==LOW&&(millis()-ps)<500) yield();
  isMuted=!isMuted; menuDirty=true;
  if(isMuted){Serial.println("BOOT: MUTE ON");goToScreen(SCR_MUTE);}
  else{Serial.println("BOOT: MUTE OFF");goToScreen(SCR_HOME);}
  audioUpdate(); delay(50);
}

static void handleAutoSave() {
  if(millis()-activityTime>AUTO_SAVE_MS&&menuDirty){saveToNVS();menuDirty=false;
    if(currentScreen!=SCR_HOME&&currentScreen!=SCR_MUTE)goToScreen(SCR_HOME);}
}

// ============================================================================
// Setup
// ============================================================================
void setup() {
  Serial.begin(115200);
  esp_sleep_wakeup_cause_t wr=esp_sleep_get_wakeup_cause();
  bool fromDS=(wr==ESP_SLEEP_WAKEUP_EXT0||wr==ESP_SLEEP_WAKEUP_EXT1);

  pinMode(RGB_LED_PIN,OUTPUT); digitalWrite(RGB_LED_PIN,LOW);
  pinMode(BOOT_BTN,INPUT_PULLUP);
  pinMode(VBAT_PIN,INPUT);
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  if(fromDS) Serial.println("\n=== Woke from DEEP SLEEP ===");
  else Serial.println("\n=== R2S15902FP OLED Remote (ESP32 Dev Module - BLE) ===");

  Wire.begin(I2C_SDA,I2C_SCL);
  u8g2.begin(); u8g2.setPowerSave(0); displayOn=true;
  if(!fromDS){drawSplashScreen();delay(2000);}

  encoder.attachHalfQuad(ENC_DT,ENC_CLK);
  encoder.setCount(0); encoder.clearCount();
  pinMode(ENC_SW,INPUT_PULLUP); pinMode(ENC_DT,INPUT_PULLUP); pinMode(ENC_CLK,INPUT_PULLUP);

  loadFromNVS(); isMultiChannel=(in==3);

  batteryVoltage=readBatteryVoltage(); batteryPercent=voltageToPercent(batteryVoltage);
  batteryCharging=(batteryVoltage>VBAT_CHARGING_THRESH);
  batteryLow=(batteryVoltage<VBAT_LOW_WARN&&batteryVoltage>VBAT_EMPTY&&!batteryCharging);
  lastBatterySample=millis();
  Serial.printf("Battery: %.2fV (%d%%) %s\n",batteryVoltage,batteryPercent,batteryCharging?"[CHG]":"");

  for(int i=0;i<3;i++){digitalWrite(RGB_LED_PIN,HIGH);delay(100);digitalWrite(RGB_LED_PIN,LOW);delay(100);}

  // Initialize BLE
  Serial.println("BLE: Initializing...");
  BLEDevice::init("");
  pBLEClient = BLEDevice::createClient();
  pBLEClient->setClientCallbacks(new MyClientCallback());

  // Show connecting screen
  u8g2.clearBuffer();
  drawCentered("Scanning...",24,u8g2_font_6x13_tr);
  drawCentered("BLE Module",40,u8g2_font_5x8_tr);
  if(batteryVoltage>0){char b[16];snprintf(b,16,"BAT: %.1fV %d%%",batteryVoltage,batteryPercent);drawCentered(b,54,u8g2_font_5x8_tr);}
  u8g2.sendBuffer();

  // First connection attempt
  if(connectToBLE()) {
    btConnected=true; needsFullSync=true; needsSync=true; displayDirty=true;
    digitalWrite(RGB_LED_PIN,HIGH);
  } else {
    Serial.println("BLE: Will retry in loop...");
  }

  if(!fromDS) delay(1000);
  powerState=PWR_ACTIVE; activityTime=millis(); audioUpdate(); goToScreen(SCR_HOME);
  Serial.println("Setup complete");
}

// ============================================================================
// Main Loop
// ============================================================================
void loop() {
  switch(powerState){
    case PWR_ACTIVE:
      manageBluetoothConnection();
      if(needsSync&&btConnected) sendStateSync();
      sendHeartbeat(); handleButton(); handleBootButton(); processEncoder();
      updateBattery(); renderScreen(); updateAnimatedScreens(); handleAutoSave(); managePowerState();
      delay(1); break;
    case PWR_DIM:
      manageBluetoothConnection();
      if(needsSync&&btConnected) sendStateSync();
      sendHeartbeat(); handleButton(); handleBootButton(); processEncoder();
      updateBattery(); handleAutoSave(); managePowerState();
      delay(10); break;
    case PWR_LIGHT_SLEEP:
      manageBluetoothConnection();
      if(needsSync&&btConnected) sendStateSync();
      updateBattery(); managePowerState(); doLightSleep(); break;
    case PWR_DEEP_SLEEP:
      enterDeepSleep(); break;
  }
  yield();
}
