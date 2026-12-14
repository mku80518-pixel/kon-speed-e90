/*
 * ============================================================================
 *  KON SPEED — BMW E90 N46 (N46B20) Smart OBD-II Gauge Firmware
 *  Hardware : ESP32-2432S028R (CYD 2.8" ILI9341 320x240 + XPT2046 + LDR + RGB)
 *  Engine   : BMW E90 318i / 320i N46 (ISO 15765-4 CAN 500kbps / ELM327 BT)
 *  Graphics : Dual-Core FreeRTOS + 120 FPS Segmented DMA Sprite Engine
 *             + Touch Swipe Left/Right Page Transitions + Web OTA
 * ============================================================================
 */

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <BluetoothSerial.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <Preferences.h>
#include <math.h>

// ===================== HARDWARE PINS (CYD 2.8" ESP32-2432S028R) =====================
#define TFT_BL_PIN      21
#define LDR_PIN         34
#define RGB_RED_PIN      4
#define RGB_GREEN_PIN   16
#define RGB_BLUE_PIN    17

// XPT2046 Touch on dedicated VSPI bus (ไม่ชนกับ SPI จอภาพ)
#define TOUCH_CS_PIN    33
#define TOUCH_IRQ_PIN   36
#define TOUCH_CLK_PIN   25
#define TOUCH_MISO_PIN  39
#define TOUCH_MOSI_PIN  32

// ===================== BMW E90 N46 ENGINE CONSTANTS =====================
// เครื่องยนต์ BMW N46B20 ใช้ Map-Controlled Thermostat อุณหภูมิทำงานปกติจะสูงถึง 102-108°C
#define N46_RPM_MAX             7000.0f
#define N46_REDLINE_RPM         6500.0f
#define N46_DEFAULT_SHIFT_RPM   6000.0f
#define N46_COOLANT_WARM        70.0f     // ต่ำกว่า 70°C = เครื่องยังไม่ร้อน (ห้ามลากรอบสูง)
#define N46_COOLANT_NORMAL_MAX  108.0f    // 70-108°C = ปกติของระบบ Map Thermostat E90 N46
#define N46_COOLANT_WARN        112.0f    // 109-114°C = เริ่มสูง (เตือนสีส้ม)
#define N46_COOLANT_DANGER      115.0f    // >= 115°C = โอเวอร์ฮีท (เตือนสีแดง + ไฟกะพริบ)
#define N46_VOLT_LOW            12.2f
#define N46_VOLT_HIGH           15.1f

// ===================== DISPLAY & 120 FPS ENGINE CONFIG =====================
#define SCREEN_W        320
#define SCREEN_H        240
#define TOP_BAR_H        32
#define BOT_BAR_H        32
#define CANVAS_H        (SCREEN_H - TOP_BAR_H - BOT_BAR_H) // 176 px
#define TARGET_FPS      120
#define FRAME_TIME_US   (1000000UL / TARGET_FPS)           // 8,333 us (8.33 ms)
#define TOTAL_PAGES     5

// ===================== COLOR PALETTE (RGB565 MOTORSPORT THEME) =====================
#define C_BG            0x0841  // Deep Carbon Black (#080A0C)
#define C_PANEL         0x10A2  // Dark Gunmetal (#12161C)
#define C_PANEL_HI      0x18E3  // Elevated Card (#1A2028)
#define C_BORDER        0x2965  // Subtle Steel Border
#define C_TEXT          0xFFFF  // Pure White
#define C_MUTED         0x8C71  // Cool Silver-Grey
#define C_DIM           0x4A69  // Dark Grey
#define C_ORANGE        0xFB20  // KON SPEED Racing Orange (#FF6600)
#define C_AMBER         0xFD20  // Warning Amber
#define C_RED           0xF800  // Redline / Alarm Red
#define C_RED_DARK      0x6000  // Deep Red Fill
#define C_GREEN         0x07E8  // Emerald OK
#define C_GREEN_DARK    0x0262  // Dark Emerald Fill
#define C_CYAN          0x06FF  // Electric Cyan (BMW Cool / Warmup)
#define C_BLUE          0x1C9F  // M-Sport Blue

// ===================== GLOBAL OBJECTS =====================
TFT_eSPI tft = TFT_eSPI();
TFT_eSprite sprTop = TFT_eSprite(&tft);
TFT_eSprite sprMain = TFT_eSprite(&tft);
TFT_eSprite sprBot = TFT_eSprite(&tft);

SPIClass touchSPI(VSPI);
XPT2046_Touchscreen ts(TOUCH_CS_PIN, TOUCH_IRQ_PIN);

BluetoothSerial SerialBT;
WebServer server(80);
Preferences prefs;

// ===================== TELEMETRY & SHARED STATE (CORE 0 <-> CORE 1) =====================
portMUX_TYPE dataMux = portMUX_INITIALIZER_UNLOCKED;

struct TelemetryData {
  float rpm;
  float speed;
  float coolant;
  float battery;
  float throttle;
  float load;
  float iat;
  float maf;
  float timing;
  float stft;
  float ltft;
  float kml;
  float l100km;
  uint32_t runtimeSec;

  float peakRpm;
  float peakSpeed;
  float peakCoolant;
  float minBattery;

  bool obdConnected;
  bool obdScanning;
  bool simMode;
  char btStatus[48];
  char btTargetName[32];
  uint8_t btTargetMac[6];
  bool hasSavedMac;
  uint32_t obdHz;
  uint32_t obdPollCount;

  int dtcCount;
  char dtcCodes[8][8];
  char dtcStatus[48];
};

TelemetryData gData;

struct DisplayValues {
  float rpm = 0;
  float speed = 0;
  float coolant = 88.0f;
  float battery = 14.1f;
  float throttle = 0;
  float load = 0;
  float iat = 32.0f;
  float maf = 0;
  float timing = 10.0f;
  float stft = 0;
  float ltft = 0;
  float kml = 0;
};
DisplayValues disp;

// ===================== USER SETTINGS =====================
struct UserSettings {
  bool simMode = true;
  bool autoBrightness = true;
  uint8_t manualBrightness = 215;
  float shiftRpm = N46_DEFAULT_SHIFT_RPM;
  bool shiftLedEnabled = true;
  char wifiSsid[32] = "";
  char wifiPass[32] = "";
};
UserSettings cfg;

// ===================== UI & SWIPE NAVIGATION STATE =====================
int currentPage = 0;
int prevPage = 0;
float swipeOffsetX = 0.0f;
bool isTouching = false;
bool isDragging = false;
int touchStartX = 0;
int touchStartY = 0;
int touchLastX = 0;
int touchLastY = 0;
uint32_t touchDownMs = 0;
uint32_t lastTouchActionMs = 0;

volatile bool cmdScanBt = false;
volatile bool cmdReconnectBt = false;
volatile bool cmdReadDtc = false;
volatile bool cmdClearDtc = false;
volatile bool cmdResetPeaks = false;

float currentFps = 120.0f;
uint8_t appliedBrightness = 215;
bool use8BitSprite = false;

// ===================== HELPER: PWM BACKLIGHT & RGB LED =====================
void setBacklight(uint8_t level) {
  if (level < 12) level = 12;
  if (level == appliedBrightness) return;
  appliedBrightness = level;
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(TFT_BL_PIN, level);
#else
  ledcWrite(0, level);
#endif
}

void setRgbLed(bool r, bool g, bool b) {
  digitalWrite(RGB_RED_PIN,   r ? LOW : HIGH);
  digitalWrite(RGB_GREEN_PIN, g ? LOW : HIGH);
  digitalWrite(RGB_BLUE_PIN,  b ? LOW : HIGH);
}

void updateShiftAndWarningLed(float rpm, float coolant, float battery, uint32_t nowMs) {
  bool blinkFast = ((nowMs / 110) % 2) == 0;

  if (coolant >= N46_COOLANT_DANGER || (battery > 5.0f && battery < N46_VOLT_LOW)) {
    setRgbLed(blinkFast, false, false);
    return;
  }

  if (!cfg.shiftLedEnabled) {
    setRgbLed(false, false, false);
    return;
  }

  if (rpm >= cfg.shiftRpm) {
    setRgbLed(blinkFast, false, !blinkFast);
  } else if (rpm >= cfg.shiftRpm - 500.0f) {
    setRgbLed(true, false, false);
  } else if (rpm >= cfg.shiftRpm - 1100.0f) {
    setRgbLed(true, true, false);
  } else if (rpm >= cfg.shiftRpm - 1800.0f) {
    setRgbLed(false, true, false);
  } else {
    setRgbLed(false, false, false);
  }
}

// ===================== SETTINGS STORAGE (NVS) =====================
void loadSettings() {
  prefs.begin("konspeed", true);
  cfg.simMode          = prefs.getBool("sim", true);
  cfg.autoBrightness   = prefs.getBool("autobl", true);
  cfg.manualBrightness = prefs.getUChar("bl", 215);
  cfg.shiftRpm         = prefs.getFloat("shiftrpm", N46_DEFAULT_SHIFT_RPM);
  cfg.shiftLedEnabled  = prefs.getBool("shiftled", true);
  String sSsid         = prefs.getString("ssid", "");
  String sPass         = prefs.getString("pass", "");
  String sBtName       = prefs.getString("btname", "OBDII");
  strlcpy(cfg.wifiSsid, sSsid.c_str(), sizeof(cfg.wifiSsid));
  strlcpy(cfg.wifiPass, sPass.c_str(), sizeof(cfg.wifiPass));

  portENTER_CRITICAL(&dataMux);
  gData.simMode = cfg.simMode;
  strlcpy(gData.btTargetName, sBtName.c_str(), sizeof(gData.btTargetName));
  gData.hasSavedMac = (prefs.getBytesLength("btmac") == 6);
  if (gData.hasSavedMac) {
    prefs.getBytes("btmac", gData.btTargetMac, 6);
  }
  portEXIT_CRITICAL(&dataMux);
  prefs.end();
}

void saveSettings() {
  prefs.begin("konspeed", false);
  prefs.putBool("sim", cfg.simMode);
  prefs.putBool("autobl", cfg.autoBrightness);
  prefs.putUChar("bl", cfg.manualBrightness);
  prefs.putFloat("shiftrpm", cfg.shiftRpm);
  prefs.putBool("shiftled", cfg.shiftLedEnabled);
  prefs.putString("ssid", cfg.wifiSsid);
  prefs.putString("pass", cfg.wifiPass);
  prefs.end();

  portENTER_CRITICAL(&dataMux);
  gData.simMode = cfg.simMode;
  portEXIT_CRITICAL(&dataMux);
}

void saveBtDevice(const char* name, const uint8_t* mac) {
  prefs.begin("konspeed", false);
  prefs.putString("btname", name);
  if (mac != nullptr) {
    prefs.putBytes("btmac", mac, 6);
  }
  prefs.end();
}

void resetPeakValues() {
  portENTER_CRITICAL(&dataMux);
  gData.peakRpm = 0.0f;
  gData.peakSpeed = 0.0f;
  gData.peakCoolant = 0.0f;
  gData.minBattery = 99.9f;
  portEXIT_CRITICAL(&dataMux);
}

// ===================== ELM327 / BMW E90 N46 OBD-II ENGINE (CORE 0) =====================
String sendElmCommand(const char* cmd, uint32_t timeoutMs = 220) {
  while (SerialBT.available()) SerialBT.read();
  SerialBT.print(cmd);
  SerialBT.print('\r');

  String resp = "";
  resp.reserve(96);
  uint32_t start = millis();
  while ((millis() - start) < timeoutMs) {
    while (SerialBT.available()) {
      char c = (char)SerialBT.read();
      if (c == '>') {
        return resp;
      }
      if (c != '\r' && c != '\n') {
        resp += c;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  return resp;
}

int parseHexByte(const String& s, int idx) {
  if (idx + 1 >= (int)s.length()) return -1;
  char buf[3] = { s[idx], s[idx + 1], '\0' };
  char* endPtr = nullptr;
  long val = strtol(buf, &endPtr, 16);
  if (endPtr == buf) return -1;
  return (int)val;
}

bool extractPidBytes(String raw, const char* expectedHeader, int* bytesOut, int count) {
  raw.toUpperCase();
  raw.replace(" ", "");
  int pos = raw.indexOf(expectedHeader);
  if (pos < 0) return false;
  int dataStart = pos + strlen(expectedHeader);
  for (int i = 0; i < count; i++) {
    int b = parseHexByte(raw, dataStart + i * 2);
    if (b < 0) return false;
    bytesOut[i] = b;
  }
  return true;
}

bool initElm327ForE90N46() {
  portENTER_CRITICAL(&dataMux);
  strlcpy(gData.btStatus, "Init ELM327 (E90 CAN)...", sizeof(gData.btStatus));
  portEXIT_CRITICAL(&dataMux);

  String r = sendElmCommand("ATZ", 900);
  vTaskDelay(pdMS_TO_TICKS(150));
  sendElmCommand("ATE0", 200);
  sendElmCommand("ATL0", 200);
  sendElmCommand("ATS0", 200);
  sendElmCommand("ATH0", 200);
  sendElmCommand("ATAT2", 200);
  sendElmCommand("ATST19", 200);

  // BMW E90 (2005-2011) uses ISO 15765-4 CAN (11-bit ID, 500 kbps) = ATSP6
  sendElmCommand("ATSP6", 300);
  String test = sendElmCommand("01001", 600);
  test.toUpperCase();
  if (test.indexOf("4100") < 0) {
    sendElmCommand("ATSP0", 300);
    test = sendElmCommand("01001", 1200);
    test.toUpperCase();
  }

  return (test.indexOf("4100") >= 0 || test.indexOf("ELM") >= 0 || r.indexOf("ELM") >= 0);
}

void readDtcFromE90() {
  portENTER_CRITICAL(&dataMux);
  strlcpy(gData.dtcStatus, "Scanning DME Faults...", sizeof(gData.dtcStatus));
  portEXIT_CRITICAL(&dataMux);

  String raw = sendElmCommand("03", 1200);
  raw.toUpperCase();
  raw.replace(" ", "");

  int found = 0;
  char tempCodes[8][8];
  int idx = raw.indexOf("43");
  if (idx >= 0) {
    int pos = idx + 2;
    while (pos + 3 < (int)raw.length() && found < 8) {
      int b1 = parseHexByte(raw, pos);
      int b2 = parseHexByte(raw, pos + 2);
      pos += 4;
      if (b1 < 0 || b2 < 0) break;
      if (b1 == 0 && b2 == 0) continue;

      const char prefixes[4] = { 'P', 'C', 'B', 'U' };
      char sysChar = prefixes[(b1 >> 6) & 0x03];
      uint8_t d1 = (b1 >> 4) & 0x03;
      uint8_t d2 = b1 & 0x0F;
      uint8_t d3 = (b2 >> 4) & 0x0F;
      uint8_t d4 = b2 & 0x0F;
      snprintf(tempCodes[found], 8, "%c%X%X%X%X", sysChar, d1, d2, d3, d4);
      found++;
    }
  }

  portENTER_CRITICAL(&dataMux);
  gData.dtcCount = found;
  for (int i = 0; i < found; i++) {
    strlcpy(gData.dtcCodes[i], tempCodes[i], 8);
  }
  if (found == 0) {
    strlcpy(gData.dtcStatus, "No Fault Codes (Clean)", sizeof(gData.dtcStatus));
  } else {
    snprintf(gData.dtcStatus, sizeof(gData.dtcStatus), "Found %d DTC Code(s)", found);
  }
  portEXIT_CRITICAL(&dataMux);
}

void clearDtcOnE90() {
  sendElmCommand("04", 1000);
  portENTER_CRITICAL(&dataMux);
  gData.dtcCount = 0;
  strlcpy(gData.dtcStatus, "DTC Cleared! (Mode 04)", sizeof(gData.dtcStatus));
  portEXIT_CRITICAL(&dataMux);
}

void scanAndConnectObd() {
  portENTER_CRITICAL(&dataMux);
  gData.obdScanning = true;
  strlcpy(gData.btStatus, "Scanning Bluetooth...", sizeof(gData.btStatus));
  portEXIT_CRITICAL(&dataMux);

  BTScanResults* pResults = SerialBT.discover(3500);
  bool connected = false;

  if (pResults && pResults->getCount() > 0) {
    int count = pResults->getCount();
    for (int i = 0; i < count; i++) {
      BTAdvertisedDevice* dev = pResults->getDevice(i);
      String name = dev->getName().c_str();
      String upper = name;
      upper.toUpperCase();

      if (upper.indexOf("OBD") >= 0 || upper.indexOf("ELM") >= 0 ||
          upper.indexOf("V-LINK") >= 0 || upper.indexOf("KONNWEI") >= 0 ||
          upper.indexOf("CAR") >= 0 || upper.indexOf("BMW") >= 0) {
        uint8_t* mac = (uint8_t*)dev->getAddress().getNative();
        portENTER_CRITICAL(&dataMux);
        snprintf(gData.btStatus, sizeof(gData.btStatus), "Connecting %s...", name.c_str());
        portEXIT_CRITICAL(&dataMux);

        if (SerialBT.connect(mac)) {
          connected = true;
          portENTER_CRITICAL(&dataMux);
          strlcpy(gData.btTargetName, name.length() > 0 ? name.c_str() : "ELM327-OBD", sizeof(gData.btTargetName));
          memcpy(gData.btTargetMac, mac, 6);
          gData.hasSavedMac = true;
          portEXIT_CRITICAL(&dataMux);
          saveBtDevice(gData.btTargetName, mac);
          break;
        }
      }
    }

    if (!connected) {
      BTAdvertisedDevice* dev = pResults->getDevice(0);
      uint8_t* mac = (uint8_t*)dev->getAddress().getNative();
      String name = dev->getName().c_str();
      if (SerialBT.connect(mac)) {
        connected = true;
        portENTER_CRITICAL(&dataMux);
        strlcpy(gData.btTargetName, name.length() > 0 ? name.c_str() : "BT-ELM327", sizeof(gData.btTargetName));
        memcpy(gData.btTargetMac, mac, 6);
        gData.hasSavedMac = true;
        portEXIT_CRITICAL(&dataMux);
        saveBtDevice(gData.btTargetName, mac);
      }
    }
  }

  if (connected) {
    initElm327ForE90N46();
    portENTER_CRITICAL(&dataMux);
    gData.obdConnected = true;
    gData.simMode = false;
    cfg.simMode = false;
    snprintf(gData.btStatus, sizeof(gData.btStatus), "LIVE: %s", gData.btTargetName);
    portEXIT_CRITICAL(&dataMux);
  } else {
    portENTER_CRITICAL(&dataMux);
    gData.obdConnected = false;
    strlcpy(gData.btStatus, "No OBD Found (Tap Scan)", sizeof(gData.btStatus));
    portEXIT_CRITICAL(&dataMux);
  }

  portENTER_CRITICAL(&dataMux);
  gData.obdScanning = false;
  portEXIT_CRITICAL(&dataMux);
}

void updateSimulatedN46Data(float tSec) {
  float cycle = fmodf(tSec, 24.0f);
  float simRpm = 780.0f;
  float simSpeed = 0.0f;
  float simThrottle = 12.0f;

  if (cycle < 4.0f) {
    simRpm = 760.0f + 22.0f * sinf(tSec * 5.0f);
    simSpeed = 0.0f;
    simThrottle = 11.5f;
  } else if (cycle < 10.0f) {
    float p = (cycle - 4.0f) / 6.0f;
    float gearSaw = fmodf(p * 2.6f, 1.0f);
    simRpm = 2200.0f + gearSaw * 4150.0f;
    simSpeed = 15.0f + p * 98.0f;
    simThrottle = 78.0f + 18.0f * sinf(p * 3.14f);
  } else if (cycle < 18.0f) {
    float p = (cycle - 10.0f) / 8.0f;
    simRpm = 2650.0f + 350.0f * sinf(p * 6.28f);
    simSpeed = 102.0f + 14.0f * sinf(p * 6.28f);
    simThrottle = 26.0f + 6.0f * sinf(p * 4.0f);
  } else {
    float p = (cycle - 18.0f) / 6.0f;
    simRpm = 2650.0f * (1.0f - p) + 780.0f * p;
    simSpeed = 102.0f * (1.0f - p);
    simThrottle = 11.0f;
  }

  float simCoolant = (cycle >= 10.0f && cycle < 18.0f)
                     ? (103.5f + 1.8f * sinf(tSec * 0.4f))
                     : (93.0f + 3.0f * sinf(tSec * 0.3f));
  float simBatt = 14.2f + 0.15f * cosf(tSec * 1.1f);
  float simLoad = constrain((simThrottle * 0.85f) + (simRpm / 7000.0f) * 20.0f, 14.0f, 98.0f);
  float simIat  = 34.0f + 2.5f * sinf(tSec * 0.2f);
  float simMaf  = 3.2f + (simRpm / 6500.0f) * (simThrottle / 100.0f) * 88.0f;
  float simTim  = 8.0f + (simRpm / 7000.0f) * 24.0f - (simLoad * 0.12f);
  float simStft = 1.5f * sinf(tSec * 1.4f);
  float simLtft = 2.3f;

  float litersPerHour = (simMaf * 3600.0f) / (14.7f * 745.0f);
  float simKml = (simSpeed > 3.0f && litersPerHour > 0.1f) ? (simSpeed / litersPerHour) : 0.0f;
  float simL100 = (simKml > 0.5f) ? (100.0f / simKml) : 0.0f;

  portENTER_CRITICAL(&dataMux);
  gData.rpm = simRpm;
  gData.speed = simSpeed;
  gData.coolant = simCoolant;
  gData.battery = simBatt;
  gData.throttle = simThrottle;
  gData.load = simLoad;
  gData.iat = simIat;
  gData.maf = simMaf;
  gData.timing = simTim;
  gData.stft = simStft;
  gData.ltft = simLtft;
  gData.kml = simKml;
  gData.l100km = simL100;
  gData.runtimeSec = (uint32_t)tSec;
  gData.obdHz = 60;

  if (simRpm > gData.peakRpm) gData.peakRpm = simRpm;
  if (simSpeed > gData.peakSpeed) gData.peakSpeed = simSpeed;
  if (simCoolant > gData.peakCoolant) gData.peakCoolant = simCoolant;
  if (simBatt < gData.minBattery) gData.minBattery = simBatt;
  portEXIT_CRITICAL(&dataMux);
}

void obdCore0Task(void* pvParameters) {
  SerialBT.begin("KON_SPEED_E90", true);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  SerialBT.setPin("1234", 4);
#else
  SerialBT.setPin("1234");
#endif

  uint8_t slowIdx = 0;
  uint32_t hzTimer = millis();
  uint32_t pollsInSec = 0;
  int bytes[4];

  for (;;) {
    if (cmdResetPeaks) {
      cmdResetPeaks = false;
      resetPeakValues();
    }

    if (cmdScanBt) {
      cmdScanBt = false;
      scanAndConnectObd();
    }

    if (cmdReconnectBt) {
      cmdReconnectBt = false;
      bool hasMac = false;
      uint8_t mac[6];
      portENTER_CRITICAL(&dataMux);
      hasMac = gData.hasSavedMac;
      memcpy(mac, gData.btTargetMac, 6);
      strlcpy(gData.btStatus, "Reconnecting ELM327...", sizeof(gData.btStatus));
      portEXIT_CRITICAL(&dataMux);

      bool ok = hasMac ? SerialBT.connect(mac) : SerialBT.connect("OBDII");
      if (ok) {
        initElm327ForE90N46();
        portENTER_CRITICAL(&dataMux);
        gData.obdConnected = true;
        gData.simMode = false;
        cfg.simMode = false;
        strlcpy(gData.btStatus, "LIVE: Connected", sizeof(gData.btStatus));
        portEXIT_CRITICAL(&dataMux);
      } else {
        portENTER_CRITICAL(&dataMux);
        gData.obdConnected = false;
        strlcpy(gData.btStatus, "Connect Failed (Retry)", sizeof(gData.btStatus));
        portEXIT_CRITICAL(&dataMux);
      }
    }

    if (cmdReadDtc && SerialBT.connected()) {
      cmdReadDtc = false;
      readDtcFromE90();
    } else if (cmdReadDtc) {
      cmdReadDtc = false;
      portENTER_CRITICAL(&dataMux);
      strlcpy(gData.dtcStatus, "Connect OBD First!", sizeof(gData.dtcStatus));
      portEXIT_CRITICAL(&dataMux);
    }

    if (cmdClearDtc && SerialBT.connected()) {
      cmdClearDtc = false;
      clearDtcOnE90();
    } else if (cmdClearDtc) {
      cmdClearDtc = false;
    }

    bool btAlive = SerialBT.connected();
    bool isSim = cfg.simMode;

    if (btAlive && !isSim) {
      String rRpm = sendElmCommand("010C1", 90);
      if (extractPidBytes(rRpm, "410C", bytes, 2)) {
        float rpm = ((bytes[0] * 256.0f) + bytes[1]) / 4.0f;
        portENTER_CRITICAL(&dataMux);
        gData.rpm = rpm;
        if (rpm > gData.peakRpm) gData.peakRpm = rpm;
        portEXIT_CRITICAL(&dataMux);
        pollsInSec++;
      }

      String rSpd = sendElmCommand("010D1", 90);
      if (extractPidBytes(rSpd, "410D", bytes, 1)) {
        float spd = (float)bytes[0];
        portENTER_CRITICAL(&dataMux);
        gData.speed = spd;
        if (spd > gData.peakSpeed) gData.peakSpeed = spd;
        portEXIT_CRITICAL(&dataMux);
        pollsInSec++;
      }

      switch (slowIdx) {
        case 0: {
          String r = sendElmCommand("01051", 95);
          if (extractPidBytes(r, "4105", bytes, 1)) {
            float c = (float)bytes[0] - 40.0f;
            portENTER_CRITICAL(&dataMux);
            gData.coolant = c;
            if (c > gData.peakCoolant) gData.peakCoolant = c;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          break;
        }
        case 1: {
          String r = sendElmCommand("01421", 95);
          float v = 0.0f;
          if (extractPidBytes(r, "4142", bytes, 2)) {
            v = ((bytes[0] * 256.0f) + bytes[1]) / 1000.0f;
          } else {
            String rv = sendElmCommand("ATRV", 95);
            v = rv.toFloat();
          }
          if (v > 5.0f && v < 20.0f) {
            portENTER_CRITICAL(&dataMux);
            gData.battery = v;
            if (v < gData.minBattery) gData.minBattery = v;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          break;
        }
        case 2: {
          String rT = sendElmCommand("01111", 95);
          if (extractPidBytes(rT, "4111", bytes, 1)) {
            portENTER_CRITICAL(&dataMux);
            gData.throttle = (bytes[0] * 100.0f) / 255.0f;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          String rL = sendElmCommand("01041", 95);
          if (extractPidBytes(rL, "4104", bytes, 1)) {
            portENTER_CRITICAL(&dataMux);
            gData.load = (bytes[0] * 100.0f) / 255.0f;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          break;
        }
        case 3: {
          String rM = sendElmCommand("01101", 95);
          if (extractPidBytes(rM, "4110", bytes, 2)) {
            float maf = ((bytes[0] * 256.0f) + bytes[1]) / 100.0f;
            portENTER_CRITICAL(&dataMux);
            gData.maf = maf;
            float lph = (maf * 3600.0f) / (14.7f * 745.0f);
            gData.kml = (gData.speed > 3.0f && lph > 0.1f) ? (gData.speed / lph) : 0.0f;
            gData.l100km = (gData.kml > 0.5f) ? (100.0f / gData.kml) : 0.0f;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          break;
        }
        case 4: {
          String rI = sendElmCommand("010F1", 95);
          if (extractPidBytes(rI, "410F", bytes, 1)) {
            portENTER_CRITICAL(&dataMux);
            gData.iat = (float)bytes[0] - 40.0f;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          String rA = sendElmCommand("010E1", 95);
          if (extractPidBytes(rA, "410E", bytes, 1)) {
            portENTER_CRITICAL(&dataMux);
            gData.timing = ((float)bytes[0] / 2.0f) - 64.0f;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          break;
        }
        case 5: {
          String rS = sendElmCommand("01061", 95);
          if (extractPidBytes(rS, "4106", bytes, 1)) {
            portENTER_CRITICAL(&dataMux);
            gData.stft = ((bytes[0] - 128.0f) * 100.0f) / 128.0f;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          String rLt = sendElmCommand("01071", 95);
          if (extractPidBytes(rLt, "4107", bytes, 1)) {
            portENTER_CRITICAL(&dataMux);
            gData.ltft = ((bytes[0] - 128.0f) * 100.0f) / 128.0f;
            portEXIT_CRITICAL(&dataMux);
            pollsInSec++;
          }
          break;
        }
      }
      slowIdx = (slowIdx + 1) % 6;

      if (millis() - hzTimer >= 1000) {
        portENTER_CRITICAL(&dataMux);
        gData.obdConnected = true;
        gData.obdHz = pollsInSec;
        gData.obdPollCount += pollsInSec;
        portEXIT_CRITICAL(&dataMux);
        pollsInSec = 0;
        hzTimer = millis();
      }
      vTaskDelay(pdMS_TO_TICKS(2));
    } else {
      portENTER_CRITICAL(&dataMux);
      gData.obdConnected = btAlive;
      portEXIT_CRITICAL(&dataMux);

      if (isSim) {
        updateSimulatedN46Data(millis() / 1000.0f);
        vTaskDelay(pdMS_TO_TICKS(16));
      } else {
        vTaskDelay(pdMS_TO_TICKS(50));
      }
    }
  }
}

// ===================== WEB SERVER & OTA ENDPOINTS =====================
void setupWebServer() {
  if (strlen(cfg.wifiSsid) > 0) {
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(cfg.wifiSsid, cfg.wifiPass);
  } else {
    WiFi.mode(WIFI_AP);
  }
  WiFi.softAP("KON-SPEED-E90", "12345678");

  auto sendCors = []() {
    server.sendHeader("Access-Control-Allow-Origin", "*");
    server.sendHeader("Access-Control-Allow-Methods", "GET,POST,OPTIONS");
    server.sendHeader("Access-Control-Allow-Headers", "Content-Type");
  };

  server.on("/", HTTP_GET, [sendCors]() {
    sendCors();
    String html = F("<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'>"
                    "<title>KON SPEED E90 N46</title><style>body{background:#0b0e13;color:#f3f4f6;font-family:sans-serif;padding:18px;max-width:480px;margin:auto}"
                    ".card{background:#151a23;padding:16px;border-radius:12px;border:1px solid #262e3d;margin-bottom:14px}"
                    "h2{color:#ff6600;margin-top:0}input,button{width:100%;padding:10px;margin-top:8px;border-radius:8px;border:1px solid #334155;background:#0b0e13;color:#fff;box-sizing:border-box}"
                    "button,input[type=submit]{background:#ff6600;border:none;font-weight:bold;cursor:pointer}</style></head><body>"
                    "<div class='card'><h2>KON SPEED — BMW E90 N46</h2><p>IP: 192.168.4.1 | Web OTA & Telemetry Ready</p>"
                    "<form method='POST' action='/save'>"
                    "<label><input type='checkbox' name='sim' value='1' style='width:auto' ");
    if (cfg.simMode) html += "checked";
    html += F("> Sim Mode</label><br><label><input type='checkbox' name='autobl' value='1' style='width:auto' ");
    if (cfg.autoBrightness) html += "checked";
    html += F("> Auto LDR Brightness</label><input type='number' name='bl' min='15' max='255' value='");
    html += String(cfg.manualBrightness);
    html += F("'><input type='number' name='shiftrpm' min='3000' max='7000' value='");
    html += String((int)cfg.shiftRpm);
    html += F("'><input type='submit' value='Save Settings'></form></div>"
              "<div class='card'><h3>Web OTA (.bin)</h3><form method='POST' action='/update' enctype='multipart/form-data'>"
              "<input type='file' name='update' accept='.bin' required><input type='submit' value='Flash Firmware'></form></div></body></html>");
    server.send(200, "text/html", html);
  });

  server.on("/api/telemetry", HTTP_OPTIONS, [sendCors]() { sendCors(); server.send(204); });
  server.on("/api/telemetry", HTTP_GET, [sendCors]() {
    sendCors();
    TelemetryData snap;
    portENTER_CRITICAL(&dataMux);
    snap = gData;
    portEXIT_CRITICAL(&dataMux);

    char json[384];
    snprintf(json, sizeof(json),
      "{\"rpm\":%.0f,\"speed\":%.1f,\"coolant\":%.1f,\"battery\":%.2f,"
      "\"throttle\":%.1f,\"load\":%.1f,\"iat\":%.1f,\"maf\":%.2f,"
      "\"timing\":%.1f,\"stft\":%.1f,\"ltft\":%.1f,\"kml\":%.1f,"
      "\"sim\":%s,\"obd\":%s,\"fps\":%.0f,\"page\":%d}",
      snap.rpm, snap.speed, snap.coolant, snap.battery,
      snap.throttle, snap.load, snap.iat, snap.maf,
      snap.timing, snap.stft, snap.ltft, snap.kml,
      snap.simMode ? "true" : "false",
      snap.obdConnected ? "true" : "false",
      currentFps, currentPage
    );
    server.send(200, "application/json", json);
  });

  server.on("/save", HTTP_OPTIONS, [sendCors]() { sendCors(); server.send(204); });
  server.on("/save", HTTP_POST, [sendCors]() {
    sendCors();
    cfg.simMode = server.hasArg("sim") && (server.arg("sim") == "1" || server.arg("sim") == "true");
    cfg.autoBrightness = server.hasArg("autobl") && (server.arg("autobl") == "1" || server.arg("autobl") == "true");
    if (server.hasArg("bl")) cfg.manualBrightness = constrain(server.arg("bl").toInt(), 15, 255);
    if (server.hasArg("shiftrpm")) cfg.shiftRpm = constrain(server.arg("shiftrpm").toFloat(), 3000.0f, 7000.0f);
    if (server.hasArg("ssid")) strlcpy(cfg.wifiSsid, server.arg("ssid").c_str(), sizeof(cfg.wifiSsid));
    if (server.hasArg("pass")) strlcpy(cfg.wifiPass, server.arg("pass").c_str(), sizeof(cfg.wifiPass));
    saveSettings();
    server.send(200, "application/json", "{\"ok\":true}");
  });

  server.on("/reboot", HTTP_POST, [sendCors]() {
    sendCors();
    server.send(200, "application/json", "{\"rebooting\":true}");
    delay(300);
    ESP.restart();
  });

  server.on("/update", HTTP_OPTIONS, [sendCors]() { sendCors(); server.send(204); });
  server.on("/update", HTTP_POST,
    [sendCors]() {
      sendCors();
      bool ok = !Update.hasError();
      server.send(200, "text/plain", ok ? "OK - Rebooting..." : "FAIL");
      delay(400);
      if (ok) ESP.restart();
    },
    []() {
      HTTPUpload& upload = server.upload();
      if (upload.status == UPLOAD_FILE_START) {
        Update.begin(UPDATE_SIZE_UNKNOWN);
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        Update.write(upload.buf, upload.currentSize);
      } else if (upload.status == UPLOAD_FILE_END) {
        Update.end(true);
      }
    }
  );

  server.begin();
}

// ===================== 120 FPS GRAPHICS RENDERERS (CORE 1) =====================
uint16_t getCoolantColor(float c) {
  if (c < N46_COOLANT_WARM) return C_CYAN;
  if (c <= N46_COOLANT_NORMAL_MAX) return C_GREEN;
  if (c < N46_COOLANT_DANGER) return C_AMBER;
  return C_RED;
}

void drawTopBar(const TelemetryData& snap) {
  sprTop.fillSprite(C_PANEL);
  sprTop.drawFastHLine(0, TOP_BAR_H - 1, SCREEN_W, C_BORDER);

  sprTop.fillRoundRect(6, 5, 86, 22, 4, C_ORANGE);
  sprTop.setTextDatum(MC_DATUM);
  sprTop.setTextColor(C_BG, C_ORANGE);
  sprTop.drawString("KON SPEED", 49, 16, 2);

  sprTop.setTextDatum(ML_DATUM);
  sprTop.setTextColor(C_MUTED, C_PANEL);
  sprTop.drawString("E90 N46", 98, 16, 2);

  uint16_t pillCol = snap.obdConnected ? C_GREEN_DARK : (snap.simMode ? 0x3180 : C_RED_DARK);
  uint16_t txtCol  = snap.obdConnected ? C_GREEN : (snap.simMode ? C_AMBER : C_RED);
  const char* pillTxt = snap.obdConnected ? "OBD LIVE" : (snap.simMode ? "SIM MODE" : "NO OBD");
  sprTop.fillRoundRect(164, 5, 76, 22, 4, pillCol);
  sprTop.drawRoundRect(164, 5, 76, 22, 4, txtCol);
  sprTop.setTextDatum(MC_DATUM);
  sprTop.setTextColor(txtCol, pillCol);
  sprTop.drawString(pillTxt, 202, 16, 2);

  char fpsBuf[16];
  snprintf(fpsBuf, sizeof(fpsBuf), "%3.0f FPS", currentFps);
  sprTop.setTextDatum(MR_DATUM);
  sprTop.setTextColor(C_CYAN, C_PANEL);
  sprTop.drawString(fpsBuf, SCREEN_W - 8, 16, 2);

  sprTop.pushSprite(0, 0);
}

void drawBottomNavBar() {
  sprBot.fillSprite(C_PANEL);
  sprBot.drawFastHLine(0, 0, SCREEN_W, C_BORDER);

  const char* labels[TOTAL_PAGES] = { "RACE", "N46 TEMP", "FUEL/TRIM", "DTC SCAN", "SETUP" };
  int tabW = SCREEN_W / TOTAL_PAGES;

  for (int i = 0; i < TOTAL_PAGES; i++) {
    int x = i * tabW;
    bool active = (i == currentPage);
    if (active) {
      sprBot.fillRoundRect(x + 3, 4, tabW - 6, BOT_BAR_H - 7, 5, C_ORANGE);
      sprBot.setTextColor(C_BG, C_ORANGE);
    } else {
      sprBot.fillRoundRect(x + 3, 4, tabW - 6, BOT_BAR_H - 7, 5, C_PANEL_HI);
      sprBot.setTextColor(C_MUTED, C_PANEL_HI);
    }
    sprBot.setTextDatum(MC_DATUM);
    sprBot.drawString(labels[i], x + tabW / 2, 16, 1);
  }

  sprBot.pushSprite(0, SCREEN_H - BOT_BAR_H);
}

// ---------------- PAGE 0: RACING TACHOMETER & DIGITAL SPEED ----------------
void renderPage0_Race(int ox, const TelemetryData& snap, uint32_t nowMs) {
  const int barX = ox + 8;
  const int barY = 8;
  const int barW = 304;
  const int barH = 28;
  const int segments = 38;
  const int segGap = 2;
  const int segW = (barW - (segments - 1) * segGap) / segments;

  float rpmRatio = constrain(disp.rpm / N46_RPM_MAX, 0.0f, 1.0f);
  int activeSegs = (int)roundf(rpmRatio * segments);
  bool shiftFlash = (disp.rpm >= cfg.shiftRpm) && (((nowMs / 90) % 2) == 0);

  for (int i = 0; i < segments; i++) {
    int sx = barX + i * (segW + segGap);
    float segRpm = ((float)(i + 1) / segments) * N46_RPM_MAX;
    uint16_t col = C_DIM;

    if (i < activeSegs) {
      if (shiftFlash) {
        col = C_TEXT;
      } else if (segRpm >= N46_REDLINE_RPM) {
        col = C_RED;
      } else if (segRpm >= cfg.shiftRpm - 600.0f) {
        col = C_ORANGE;
      } else if (segRpm >= 4000.0f) {
        col = C_AMBER;
      } else {
        col = C_GREEN;
      }
    }
    int hBoost = (i >= segments - 6) ? 4 : 0;
    sprMain.fillRect(sx, barY + (4 - hBoost), segW, barH - (4 - hBoost), col);
  }

  sprMain.setTextDatum(TC_DATUM);
  sprMain.setTextColor(C_MUTED, C_BG);
  for (int k = 0; k <= 7; k++) {
    int tx = barX + (int)((k / 7.0f) * (barW - 6)) + 3;
    char num[4];
    snprintf(num, sizeof(num), "%d", k);
    sprMain.drawString(num, tx, barY + barH + 2, 1);
  }

  sprMain.fillRoundRect(ox + 8, 48, 152, 68, 8, C_PANEL_HI);
  sprMain.drawRoundRect(ox + 8, 48, 152, 68, 8, (disp.rpm >= cfg.shiftRpm) ? C_RED : C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString("ENGINE RPM", ox + 16, 54, 1);

  char rpmStr[12];
  snprintf(rpmStr, sizeof(rpmStr), "%4d", (int)roundf(disp.rpm));
  sprMain.setTextDatum(MR_DATUM);
  sprMain.setTextColor((disp.rpm >= N46_REDLINE_RPM) ? C_RED : C_TEXT, C_PANEL_HI);
  sprMain.drawString(rpmStr, ox + 150, 90, 6);

  sprMain.fillRoundRect(ox + 166, 48, 146, 68, 8, C_PANEL_HI);
  sprMain.drawRoundRect(ox + 166, 48, 146, 68, 8, C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString("SPEED km/h", ox + 174, 54, 1);

  char spdStr[12];
  snprintf(spdStr, sizeof(spdStr), "%3d", (int)roundf(disp.speed));
  sprMain.setTextDatum(MR_DATUM);
  sprMain.setTextColor(C_ORANGE, C_PANEL_HI);
  sprMain.drawString(spdStr, ox + 302, 90, 6);

  uint16_t cCol = getCoolantColor(disp.coolant);
  sprMain.fillRoundRect(ox + 8, 122, 100, 48, 7, C_PANEL);
  sprMain.drawRoundRect(ox + 8, 122, 100, 48, 7, cCol);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL);
  sprMain.drawString("COOLANT", ox + 14, 127, 1);
  char cStr[12];
  snprintf(cStr, sizeof(cStr), "%.0f C", disp.coolant);
  sprMain.setTextDatum(MC_DATUM);
  sprMain.setTextColor(cCol, C_PANEL);
  sprMain.drawString(cStr, ox + 58, 152, 4);

  uint16_t vCol = (disp.battery < N46_VOLT_LOW) ? C_RED : C_CYAN;
  sprMain.fillRoundRect(ox + 113, 122, 96, 48, 7, C_PANEL);
  sprMain.drawRoundRect(ox + 113, 122, 96, 48, 7, C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL);
  sprMain.drawString("BATTERY", ox + 119, 127, 1);
  char vStr[12];
  snprintf(vStr, sizeof(vStr), "%.1fV", disp.battery);
  sprMain.setTextDatum(MC_DATUM);
  sprMain.setTextColor(vCol, C_PANEL);
  sprMain.drawString(vStr, ox + 161, 152, 4);

  sprMain.fillRoundRect(ox + 214, 122, 98, 48, 7, C_PANEL);
  sprMain.drawRoundRect(ox + 214, 122, 98, 48, 7, C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL);
  sprMain.drawString("THROTTLE", ox + 220, 127, 1);
  char tStr[12];
  snprintf(tStr, sizeof(tStr), "%.0f%%", disp.throttle);
  sprMain.setTextDatum(MC_DATUM);
  sprMain.setTextColor(C_TEXT, C_PANEL);
  sprMain.drawString(tStr, ox + 263, 152, 4);
}

// ---------------- PAGE 1: BMW E90 N46 THERMAL & ENGINE HEALTH ----------------
void drawHorizontalGauge(int x, int y, int w, int h, const char* title, const char* valStr, float pct, uint16_t barCol) {
  sprMain.fillRoundRect(x, y, w, h, 6, C_PANEL);
  sprMain.drawRoundRect(x, y, w, h, 6, C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL);
  sprMain.drawString(title, x + 8, y + 6, 1);

  sprMain.setTextDatum(TR_DATUM);
  sprMain.setTextColor(barCol, C_PANEL);
  sprMain.drawString(valStr, x + w - 8, y + 5, 2);

  int innerW = w - 16;
  int fillW = (int)(constrain(pct, 0.0f, 1.0f) * innerW);
  sprMain.fillRoundRect(x + 8, y + h - 13, innerW, 7, 3, C_BG);
  if (fillW > 2) {
    sprMain.fillRoundRect(x + 8, y + h - 13, fillW, 7, 3, barCol);
  }
}

void renderPage1_Thermal(int ox, const TelemetryData& snap) {
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_ORANGE, C_BG);
  sprMain.drawString("BMW E90 N46B20 THERMAL & ENGINE MONITOR", ox + 10, 6, 1);

  const char* n46State = (disp.coolant < N46_COOLANT_WARM) ? "WARM-UP (<70C)" :
                         (disp.coolant <= N46_COOLANT_NORMAL_MAX) ? "MAP-THERMO OK" : "HIGH TEMP!";
  sprMain.setTextDatum(TR_DATUM);
  sprMain.setTextColor(getCoolantColor(disp.coolant), C_BG);
  sprMain.drawString(n46State, ox + 310, 6, 1);

  char buf[20];
  snprintf(buf, sizeof(buf), "%.1f C", disp.coolant);
  drawHorizontalGauge(ox + 8, 20, 149, 46, "COOLANT (70-108 OK)", buf, (disp.coolant - 40.0f) / 85.0f, getCoolantColor(disp.coolant));

  snprintf(buf, sizeof(buf), "%.1f C", disp.iat);
  drawHorizontalGauge(ox + 8, 72, 149, 46, "INTAKE AIR (IAT)", buf, disp.iat / 80.0f, C_CYAN);

  snprintf(buf, sizeof(buf), "%.1f deg", disp.timing);
  drawHorizontalGauge(ox + 8, 124, 149, 46, "IGNITION TIMING", buf, (disp.timing + 10.0f) / 50.0f, C_BLUE);

  snprintf(buf, sizeof(buf), "%.2f V", disp.battery);
  drawHorizontalGauge(ox + 163, 20, 149, 46, "ALTERNATOR / BATT", buf, (disp.battery - 10.0f) / 6.0f,
                      (disp.battery < N46_VOLT_LOW) ? C_RED : C_GREEN);

  snprintf(buf, sizeof(buf), "%.0f %%", disp.load);
  drawHorizontalGauge(ox + 163, 72, 149, 46, "ENGINE LOAD", buf, disp.load / 100.0f, C_AMBER);

  snprintf(buf, sizeof(buf), "%.1f g/s", disp.maf);
  drawHorizontalGauge(ox + 163, 124, 149, 46, "MAF AIR FLOW", buf, disp.maf / 120.0f, C_ORANGE);
}

// ---------------- PAGE 2: FUEL ECONOMY, TRIM & PEAK HOLD ----------------
void renderPage2_FuelAndPeaks(int ox, const TelemetryData& snap) {
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_ORANGE, C_BG);
  sprMain.drawString("FUEL CONSUMPTION, N46 TRIM & PEAK HOLD", ox + 10, 6, 1);

  sprMain.fillRoundRect(ox + 8, 20, 149, 64, 7, C_PANEL_HI);
  sprMain.drawRoundRect(ox + 8, 20, 149, 64, 7, C_BORDER);
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString("INSTANT FUEL", ox + 16, 26, 1);

  char fBuf[20];
  if (disp.kml > 0.2f) snprintf(fBuf, sizeof(fBuf), "%.1f km/L", disp.kml);
  else snprintf(fBuf, sizeof(fBuf), "--.- km/L");
  sprMain.setTextColor(C_GREEN, C_PANEL_HI);
  sprMain.drawString(fBuf, ox + 16, 42, 4);

  snprintf(fBuf, sizeof(fBuf), "%.1f L/100km", snap.l100km);
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString(fBuf, ox + 16, 69, 1);

  sprMain.fillRoundRect(ox + 163, 20, 149, 64, 7, C_PANEL_HI);
  sprMain.drawRoundRect(ox + 163, 20, 149, 64, 7, C_BORDER);
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString("FUEL TRIM (STFT/LTFT)", ox + 170, 26, 1);

  char trBuf[24];
  snprintf(trBuf, sizeof(trBuf), "ST:%+.1f%%", disp.stft);
  sprMain.setTextColor(fabsf(disp.stft) > 12.0f ? C_AMBER : C_CYAN, C_PANEL_HI);
  sprMain.drawString(trBuf, ox + 170, 43, 2);

  snprintf(trBuf, sizeof(trBuf), "LT:%+.1f%%", disp.ltft);
  sprMain.setTextColor(fabsf(disp.ltft) > 10.0f ? C_RED : C_TEXT, C_PANEL_HI);
  sprMain.drawString(trBuf, ox + 170, 62, 2);

  sprMain.fillRoundRect(ox + 8, 90, 304, 80, 7, C_PANEL);
  sprMain.drawRoundRect(ox + 8, 90, 304, 80, 7, C_BORDER);
  sprMain.setTextColor(C_ORANGE, C_PANEL);
  sprMain.drawString("SESSION PEAK RECORDS", ox + 16, 97, 1);

  sprMain.fillRoundRect(ox + 222, 95, 82, 22, 4, C_RED_DARK);
  sprMain.drawRoundRect(ox + 222, 95, 82, 22, 4, C_RED);
  sprMain.setTextDatum(MC_DATUM);
  sprMain.setTextColor(C_TEXT, C_RED_DARK);
  sprMain.drawString("RESET PEAK", ox + 263, 106, 1);

  sprMain.setTextDatum(TL_DATUM);
  char p1[32], p2[32];
  snprintf(p1, sizeof(p1), "MAX RPM: %.0f   MAX SPD: %.0f km/h", snap.peakRpm, snap.peakSpeed);
  snprintf(p2, sizeof(p2), "MAX COOL: %.1f C   MIN BATT: %.1f V",
           snap.peakCoolant, (snap.minBattery > 50.0f ? 0.0f : snap.minBattery));
  sprMain.setTextColor(C_TEXT, C_PANEL);
  sprMain.drawString(p1, ox + 16, 124, 2);
  sprMain.setTextColor(C_CYAN, C_PANEL);
  sprMain.drawString(p2, ox + 16, 146, 2);
}

// ---------------- PAGE 3: OBD-II BLUETOOTH CONNECT & DTC SCANNER ----------------
void renderPage3_ObdAndDtc(int ox, const TelemetryData& snap) {
  sprMain.fillRoundRect(ox + 8, 6, 304, 54, 7, C_PANEL_HI);
  sprMain.drawRoundRect(ox + 8, 6, 304, 54, 7, snap.obdConnected ? C_GREEN : C_BORDER);

  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString("ELM327 BLUETOOTH (E90 ISO 15765-4 CAN)", ox + 16, 12, 1);
  sprMain.setTextColor(snap.obdConnected ? C_GREEN : C_AMBER, C_PANEL_HI);
  sprMain.drawString(snap.btStatus, ox + 16, 26, 2);

  char hzBuf[32];
  snprintf(hzBuf, sizeof(hzBuf), "Rate: %lu PIDs/s | Mode: %s",
           (unsigned long)snap.obdHz, snap.simMode ? "SIM" : "LIVE");
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString(hzBuf, ox + 16, 46, 1);

  auto drawBtn = [&](int bx, int by, int bw, int bh, uint16_t fill, uint16_t border, const char* lbl) {
    sprMain.fillRoundRect(ox + bx, by, bw, bh, 6, fill);
    sprMain.drawRoundRect(ox + bx, by, bw, bh, 6, border);
    sprMain.setTextDatum(MC_DATUM);
    sprMain.setTextColor(C_TEXT, fill);
    sprMain.drawString(lbl, ox + bx + bw / 2, by + bh / 2, 2);
  };

  drawBtn(8,   66, 98, 32, C_ORANGE,     C_ORANGE, "SCAN OBD");
  drawBtn(111, 66, 98, 32, C_PANEL_HI,   C_CYAN,   "READ DTC");
  drawBtn(214, 66, 98, 32, C_RED_DARK,   C_RED,    "CLEAR DTC");

  sprMain.fillRoundRect(ox + 8, 104, 304, 66, 7, C_PANEL);
  sprMain.drawRoundRect(ox + 8, 104, 304, 66, 7, C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_AMBER, C_PANEL);
  sprMain.drawString(snap.dtcStatus, ox + 16, 111, 1);

  if (snap.dtcCount == 0) {
    sprMain.setTextColor(C_GREEN, C_PANEL);
    sprMain.drawString("DME Status: Ready / No Stored Faults", ox + 16, 134, 2);
  } else {
    String codesLine = "";
    for (int i = 0; i < snap.dtcCount; i++) {
      codesLine += snap.dtcCodes[i];
      if (i < snap.dtcCount - 1) codesLine += "  ";
    }
    sprMain.setTextColor(C_RED, C_PANEL);
    sprMain.drawString(codesLine, ox + 16, 134, 2);
  }
}

// ---------------- PAGE 4: SYSTEM SETTINGS, SHIFT RPM, BRIGHTNESS & OTA ----------------
void renderPage4_Settings(int ox, const TelemetryData& snap) {
  auto drawTouchBox = [&](int bx, int by, int bw, int bh, uint16_t fill, uint16_t border, const char* txt) {
    sprMain.fillRoundRect(ox + bx, by, bw, bh, 6, fill);
    sprMain.drawRoundRect(ox + bx, by, bw, bh, 6, border);
    sprMain.setTextDatum(MC_DATUM);
    sprMain.setTextColor(C_TEXT, fill);
    sprMain.drawString(txt, ox + bx + bw / 2, by + bh / 2, 2);
  };

  sprMain.fillRoundRect(ox + 8, 8, 304, 46, 7, C_PANEL);
  sprMain.drawRoundRect(ox + 8, 8, 304, 46, 7, C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_MUTED, C_PANEL);
  sprMain.drawString("SHIFT LIGHT RPM", ox + 16, 14, 1);
  char sBuf[16];
  snprintf(sBuf, sizeof(sBuf), "%.0f RPM", cfg.shiftRpm);
  sprMain.setTextColor(C_ORANGE, C_PANEL);
  sprMain.drawString(sBuf, ox + 16, 28, 2);

  drawTouchBox(190, 14, 54, 34, C_PANEL_HI, C_BORDER, "-250");
  drawTouchBox(250, 14, 54, 34, C_PANEL_HI, C_ORANGE, "+250");

  drawTouchBox(8,   62, 149, 44, cfg.autoBrightness ? C_GREEN_DARK : C_PANEL_HI, C_GREEN,
               cfg.autoBrightness ? "LDR AUTO: ON" : "LDR MANUAL");
  drawTouchBox(163, 62, 149, 44, cfg.simMode ? 0x3180 : C_BLUE, C_AMBER,
               cfg.simMode ? "MODE: SIM DEMO" : "MODE: OBD LIVE");

  sprMain.fillRoundRect(ox + 8, 114, 304, 56, 7, C_PANEL_HI);
  sprMain.drawRoundRect(ox + 8, 114, 304, 56, 7, C_BORDER);
  sprMain.setTextDatum(TL_DATUM);
  sprMain.setTextColor(C_CYAN, C_PANEL_HI);
  sprMain.drawString("WIFI AP: KON-SPEED-E90  (Pass: 12345678)", ox + 16, 121, 1);
  sprMain.setTextColor(C_TEXT, C_PANEL_HI);
  sprMain.drawString("Web & OTA URL: http://192.168.4.1", ox + 16, 136, 2);
  sprMain.setTextColor(C_MUTED, C_PANEL_HI);
  sprMain.drawString("Swipe Left/Right on screen to switch pages", ox + 16, 155, 1);
}

void renderPageContent(int pageIdx, int ox, const TelemetryData& snap, uint32_t nowMs) {
  switch (pageIdx) {
    case 0: renderPage0_Race(ox, snap, nowMs); break;
    case 1: renderPage1_Thermal(ox, snap); break;
    case 2: renderPage2_FuelAndPeaks(ox, snap); break;
    case 3: renderPage3_ObdAndDtc(ox, snap); break;
    case 4: renderPage4_Settings(ox, snap); break;
  }
}

// ===================== TOUCHSCREEN SWIPE & TAP CONTROLLER =====================
void handleTouchInput(uint32_t nowMs) {
  bool rawTouched = ts.touched();

  if (rawTouched) {
    TS_Point p = ts.getPoint();
    int tx = map(p.x, 240, 3820, 0, SCREEN_W);
    int ty = map(p.y, 260, 3850, 0, SCREEN_H);
    tx = constrain(tx, 0, SCREEN_W - 1);
    ty = constrain(ty, 0, SCREEN_H - 1);

    if (!isTouching) {
      isTouching = true;
      isDragging = false;
      touchStartX = tx;
      touchStartY = ty;
      touchLastX = tx;
      touchLastY = ty;
      touchDownMs = nowMs;
    } else {
      touchLastX = tx;
      touchLastY = ty;
      int dx = tx - touchStartX;
      if (abs(dx) > 12 && touchStartY >= TOP_BAR_H && touchStartY <= (SCREEN_H - BOT_BAR_H)) {
        isDragging = true;
        swipeOffsetX = (float)dx;
        if ((currentPage == 0 && swipeOffsetX > 0) ||
            (currentPage == TOTAL_PAGES - 1 && swipeOffsetX < 0)) {
          swipeOffsetX *= 0.35f;
        }
      }
    }
  } else if (isTouching) {
    int dx = touchLastX - touchStartX;
    uint32_t holdMs = nowMs - touchDownMs;

    if (isDragging) {
      if (dx <= -48 && currentPage < TOTAL_PAGES - 1) {
        currentPage++;
        swipeOffsetX = (float)(SCREEN_W + dx);
      } else if (dx >= 48 && currentPage > 0) {
        currentPage--;
        swipeOffsetX = (float)(-SCREEN_W + dx);
      }
    } else if (holdMs < 450 && (nowMs - lastTouchActionMs) > 180) {
      lastTouchActionMs = nowMs;
      int tx = touchLastX;
      int ty = touchLastY;

      if (ty >= (SCREEN_H - BOT_BAR_H)) {
        int tabW = SCREEN_W / TOTAL_PAGES;
        int tappedPage = constrain(tx / tabW, 0, TOTAL_PAGES - 1);
        if (tappedPage != currentPage) {
          swipeOffsetX = (tappedPage > currentPage) ? (float)SCREEN_W : (float)(-SCREEN_W);
          currentPage = tappedPage;
        }
      } else if (ty >= TOP_BAR_H && ty < (SCREEN_H - BOT_BAR_H)) {
        int cy = ty - TOP_BAR_H;

        if (currentPage == 2) {
          if (tx >= 218 && tx <= 308 && cy >= 90 && cy <= 122) {
            cmdResetPeaks = true;
          }
        } else if (currentPage == 3) {
          if (cy >= 62 && cy <= 102) {
            if (tx >= 8 && tx <= 106) cmdScanBt = true;
            else if (tx >= 111 && tx <= 209) cmdReadDtc = true;
            else if (tx >= 214 && tx <= 312) cmdClearDtc = true;
          }
        } else if (currentPage == 4) {
          if (cy >= 10 && cy <= 52) {
            if (tx >= 188 && tx <= 246) {
              cfg.shiftRpm = max(3500.0f, cfg.shiftRpm - 250.0f);
              saveSettings();
            } else if (tx >= 248 && tx <= 308) {
              cfg.shiftRpm = min(7000.0f, cfg.shiftRpm + 250.0f);
              saveSettings();
            }
          }
          if (cy >= 60 && cy <= 108) {
            if (tx >= 8 && tx <= 157) {
              cfg.autoBrightness = !cfg.autoBrightness;
              saveSettings();
            } else if (tx >= 163 && tx <= 312) {
              cfg.simMode = !cfg.simMode;
              saveSettings();
              if (!cfg.simMode && !gData.obdConnected) {
                cmdReconnectBt = true;
              }
            }
          }
        }
      }
    }

    isTouching = false;
    isDragging = false;
  }
}

// ===================== SETUP =====================
void setup() {
  Serial.begin(115200);

  pinMode(RGB_RED_PIN, OUTPUT);
  pinMode(RGB_GREEN_PIN, OUTPUT);
  pinMode(RGB_BLUE_PIN, OUTPUT);
  setRgbLed(false, false, false);

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(TFT_BL_PIN, 5000, 8);
#else
  ledcSetup(0, 5000, 8);
  ledcAttachPin(TFT_BL_PIN, 0);
#endif
  setBacklight(215);

  memset(&gData, 0, sizeof(gData));
  gData.coolant = 88.0f;
  gData.battery = 14.1f;
  gData.iat = 32.0f;
  gData.minBattery = 99.9f;
  gData.simMode = true;
  strlcpy(gData.btStatus, "Ready (Tap SCAN OBD)", sizeof(gData.btStatus));
  strlcpy(gData.dtcStatus, "Tap READ DTC to check DME", sizeof(gData.dtcStatus));

  loadSettings();

  tft.init();
  tft.setRotation(1);
  tft.fillScreen(C_BG);

  sprTop.setColorDepth(16);
  sprBot.setColorDepth(16);
  sprMain.setColorDepth(16);
  if (sprMain.createSprite(SCREEN_W, CANVAS_H) == nullptr) {
    use8BitSprite = true;
    sprTop.setColorDepth(8);
    sprBot.setColorDepth(8);
    sprMain.setColorDepth(8);
    sprMain.createSprite(SCREEN_W, CANVAS_H);
  }
  sprTop.createSprite(SCREEN_W, TOP_BAR_H);
  sprBot.createSprite(SCREEN_W, BOT_BAR_H);

  touchSPI.begin(TOUCH_CLK_PIN, TOUCH_MISO_PIN, TOUCH_MOSI_PIN, TOUCH_CS_PIN);
  ts.begin(touchSPI);
  ts.setRotation(1);

  setupWebServer();

  xTaskCreatePinnedToCore(
    obdCore0Task,
    "OBD_E90_Task",
    8192,
    nullptr,
    2,
    nullptr,
    0
  );
}

// ===================== MAIN 120 FPS UI LOOP (CORE 1) =====================
void loop() {
  static uint32_t lastFrameUs = micros();
  static uint32_t lastTopBarMs = 0;
  static uint32_t lastLdrMs = 0;
  static int lastDrawnNavPage = -1;

  uint32_t nowUs = micros();
  uint32_t elapsedUs = nowUs - lastFrameUs;

  if (elapsedUs < FRAME_TIME_US) {
    server.handleClient();
    return;
  }
  lastFrameUs = nowUs;
  float dt = constrain(elapsedUs / 1000000.0f, 0.001f, 0.05f);
  currentFps = currentFps * 0.90f + (1.0f / dt) * 0.10f;

  uint32_t nowMs = millis();

  handleTouchInput(nowMs);

  if (!isDragging && fabsf(swipeOffsetX) > 0.3f) {
    float springAlpha = 1.0f - expf(-24.0f * dt);
    swipeOffsetX += (0.0f - swipeOffsetX) * springAlpha;
    if (fabsf(swipeOffsetX) < 0.5f) swipeOffsetX = 0.0f;
  }

  TelemetryData snap;
  portENTER_CRITICAL(&dataMux);
  snap = gData;
  portEXIT_CRITICAL(&dataMux);

  float smoothFast = 1.0f - expf(-26.0f * dt);
  float smoothSlow = 1.0f - expf(-12.0f * dt);

  disp.rpm      += (snap.rpm      - disp.rpm)      * smoothFast;
  disp.speed    += (snap.speed    - disp.speed)    * smoothFast;
  disp.throttle += (snap.throttle - disp.throttle) * smoothFast;
  disp.coolant  += (snap.coolant  - disp.coolant)  * smoothSlow;
  disp.battery  += (snap.battery  - disp.battery)  * smoothSlow;
  disp.load     += (snap.load     - disp.load)     * smoothSlow;
  disp.iat      += (snap.iat      - disp.iat)      * smoothSlow;
  disp.maf      += (snap.maf      - disp.maf)      * smoothSlow;
  disp.timing   += (snap.timing   - disp.timing)   * smoothSlow;
  disp.stft     += (snap.stft     - disp.stft)     * smoothSlow;
  disp.ltft     += (snap.ltft     - disp.ltft)     * smoothSlow;
  disp.kml      += (snap.kml      - disp.kml)      * smoothSlow;

  updateShiftAndWarningLed(disp.rpm, disp.coolant, disp.battery, nowMs);

  if (nowMs - lastLdrMs >= 250) {
    lastLdrMs = nowMs;
    if (cfg.autoBrightness) {
      int ldrRaw = analogRead(LDR_PIN);
      uint8_t targetBl = (uint8_t)constrain(map(ldrRaw, 150, 3200, 255, 45), 35, 255);
      setBacklight(targetBl);
    } else {
      setBacklight(cfg.manualBrightness);
    }
  }

  sprMain.fillSprite(C_BG);
  int ox = (int)roundf(swipeOffsetX);
  renderPageContent(currentPage, ox, snap, nowMs);

  if (ox < 0 && currentPage < TOTAL_PAGES - 1) {
    renderPageContent(currentPage + 1, ox + SCREEN_W, snap, nowMs);
  } else if (ox > 0 && currentPage > 0) {
    renderPageContent(currentPage - 1, ox - SCREEN_W, snap, nowMs);
  }
  sprMain.pushSprite(0, TOP_BAR_H);

  if (nowMs - lastTopBarMs >= 100) {
    lastTopBarMs = nowMs;
    drawTopBar(snap);
  }
  if (lastDrawnNavPage != currentPage) {
    lastDrawnNavPage = currentPage;
    drawBottomNavBar();
  }

  server.handleClient();
}
