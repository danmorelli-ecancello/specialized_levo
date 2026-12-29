#include <Arduino.h>
#include <SPI.h>
#include <U8g2lib.h>
#include <NimBLEDevice.h>

#include "esp_sleep.h"

// Waveshare ESP32-S3-RLCD-4.2 SPI pins
#define RLCD_SCK   11
#define RLCD_MOSI  12
#define RLCD_DC    5
#define RLCD_CS    40
#define RLCD_RST   41

#define WAKE_KEY_PIN 18  // Onboard KEY button on Waveshare ESP32-S3-RLCD-4.2 (active LOW)

// Back connector GPIO pins
#define BTN_ASSIST_UP   2
#define BTN_ASSIST_DN   3
#define BTN_DIST_MODE   1
#define BTN_CAD_MODE    17

#define BAT_ADC_PIN   4     // Confirm exact BAT ADC pin on the Waveshare schematic
#define BAT_DIVIDER   3.0f  // Calibrated from 3.80 V meter / 1.29 V ADC (nominal 3:1 divider)
// Simple linear 18650 Li-ion estimate (3.20 V empty .. 4.10 V full)
#define BAT_EMPTY 3.20
#define BAT_FULL 4.10


U8G2_ST7305_300X400_F_4W_HW_SPI u8g2(U8G2_R1, RLCD_CS, RLCD_DC, RLCD_RST);

// Lopaka exported variables & draw call
extern const char* assist_level_val_text;
extern const char* assist_percent_val_text;
extern int assist_pwr_meter_w;
extern int batt_fill_w;
extern const char* batt_percent_val_text;
extern const char* cadence_val_text;
extern int motor_pwr_meter_h;
extern int motor_pwr_meter_y;
extern const char* motor_pwr_val_text;
extern const char* odm_val_text;
extern int rider_pwr_meter_h;
extern int rider_pwr_meter_y;
extern const char* rider_pwr_val_text;
extern const char* speed_val_text;
extern const char* volt_val_text;
extern const char* odm_label_text;
extern const char* cadence_label_text;
void drawScreen_1(void);

// Verified Gen 1 Specialized Turbo Levo BLE address & 128-bit UUIDs
static const char* LEVO_ADDR  = "cc:af:75:f6:fc:04";
static const char* UUID_READ  = "00000011-0000-4b49-4e4f-525441474947";
static const char* UUID_WRITE = "00000021-0000-4b49-4e4f-525441474947";
static const char* UUID_SET = "00000012-0000-4b49-4e4f-525441474947";


static char cellBattBuf[8] = "100";
static char cellVoltBuf[8] = "4.20";
static bool showingCell = false;

struct RegQuery {
  uint8_t sender;
  uint8_t channel;
};

// button debounce
static bool distBtnStable      = HIGH;
static bool distBtnLast        = HIGH;
static unsigned long distBtnMs = 0;
static const unsigned long DEBOUNCE_MS = 35;

struct DebouncedBtn {
  uint8_t pin;
  bool stableState;
  bool lastReading;
  unsigned long lastChangeMs;
};

static DebouncedBtn buttons[4] = {
  { BTN_ASSIST_UP, HIGH, HIGH, 0 },
  { BTN_ASSIST_DN, HIGH, HIGH, 0 },
  { BTN_DIST_MODE, HIGH, HIGH, 0 },
  { BTN_CAD_MODE,  HIGH, HIGH, 0 },
};

// Read once per connection (re-queued on reconnect or after editing assist config)
static const RegQuery CFG_LIST[] = {
  { 0x02, 0x03 },  // eco_assist_level (%)
  { 0x02, 0x04 },  // trail_assist_level (%)
  { 0x02, 0x05 },  // turbo_assist_level (%)
};
static const size_t CFG_COUNT = sizeof(CFG_LIST) / sizeof(CFG_LIST[0]);

// Fast lane: live riding metrics (~320 ms per full pass at 80 ms/query)
static const RegQuery FAST_LIST[] = {
  { 0x01, 0x02 },  // speed
  { 0x01, 0x0C },  // motor_power
  { 0x01, 0x02 },  // speed
  { 0x01, 0x00 },  // rider_power
  { 0x01, 0x02 },  // speed
  { 0x01, 0x01 },  // cadence
  { 0x01, 0x02 },  // speed
  { 0x01, 0x05 },  // assist slot (1=ECO, 2=TRAIL, 3=TURBO)
};
static const size_t FAST_COUNT = sizeof(FAST_LIST) / sizeof(FAST_LIST[0]);

// Slow lane: 1 item interleaved every SLOW_INTERVAL_MS
static const RegQuery SLOW_LIST[] = {
  { 0x00, 0x0C },  // charge_percent
  { 0x00, 0x05 },  // batt_volts
  { 0x01, 0x04 },  // odometer
};
static const size_t SLOW_COUNT = sizeof(SLOW_LIST) / sizeof(SLOW_LIST[0]);

static const unsigned long WRITE_TO_READ_MS = 50;    // Raise to 65-80 if replies lag one slot
static const unsigned long INTER_QUERY_MS   = 30;    // Short gap after read before next write
static const unsigned long SLOW_INTERVAL_MS = 3000;  // Time between slow-lane queries

static const unsigned long AUTO_SLEEP_MS   = 180000UL;  // 3 minutes at 0 mph
static const float         MOTION_EPS_MPH  = 0.2f;      // Ignore tiny sensor jitter
static unsigned long       lastMotionMs    = 0;

static const int ASSIST_STEP_PCT = 5;



static size_t cfgIdx  = 0;
static size_t fastIdx = 0;
static size_t slowIdx = 0;
static unsigned long lastSlowMs = 0;
static bool cfgDone = false;
// Persistent string buffers pointed to by Lopaka's const char* globals
static char speedBuf[8]     = "00";
static char cadBuf[8]       = "000";
static char battBuf[8]      = "100";
static char voltBuf[8]      = "36.0";
static char motorBuf[8]     = "0";
static char riderBuf[8]     = "0";
static char odmBuf[12]      = "00000.0";
static char assistPctBuf[8] = "35";

// Cached state
static uint8_t assistSlot = 1;
static uint8_t assistCfg[3] = { 35, 70, 100 };  // ECO, TRAIL, TURBO %

static NimBLEClient* levoClient = nullptr;
static NimBLERemoteCharacteristic* chrRead  = nullptr;
static NimBLERemoteCharacteristic* chrSet = nullptr;
static NimBLERemoteCharacteristic* chrWrite = nullptr;

enum PollState { POLL_IDLE, POLL_WAIT_REPLY };
static PollState pollState = POLL_IDLE;
static unsigned long lastStepMs = 0;
static unsigned long lastReconnectMs = 0;
static float currentSpeedMph = 0.0f;
static const float MAX_SPEED_MPH = 28.0f;  // Adjust to 20.0f for Class 1 assist limit

enum DistMode { DIST_ODM = 0, DIST_TRIP = 1, DIST_TIME = 2 };
static DistMode distMode = DIST_ODM;

enum CadMode { CAD_LIVE = 0, CAD_AVG = 1 };
static CadMode cadMode = CAD_LIVE;

static bool cadBtnStable      = HIGH;
static bool cadBtnLast        = HIGH;
static unsigned long cadBtnMs = 0;

static float    latestCadRpm = 0.0f;
static double   cadSumRpm    = 0.0;
static uint32_t cadSamples   = 0;

// Trip 
static float latestOdoMiles    = 0.0f;
static float tripStartMiles    = 0.0f;
static bool  tripBaselineSet   = false;
static unsigned long rideStartMs = 0;
static unsigned long lastTimeDrawMs = 0;


// low power sleep
void enterAutoSleep() {
  Serial.println("Idle timeout (0 mph for 3 min) -> entering deep sleep");
  Serial.flush();

  // Disconnect BLE cleanly so the Levo releases its single central slot
  if (levoClient && levoClient->isConnected()) {
    levoClient->disconnect();
  }
  NimBLEDevice::deinit(true);

  // Put ST7305 reflective LCD into low-power sleep (clears/holds panel off)
  u8g2.clearBuffer();
  u8g2.sendBuffer();
  u8g2.setPowerSave(1);

  // Wake when onboard KEY (GPIO18) is pulled LOW
  esp_sleep_enable_ext0_wakeup((gpio_num_t)WAKE_KEY_PIN, 0);

  // Small pause so a held button doesn't immediately re-trigger wake
  delay(100);
  esp_deep_sleep_start();
}

// On board 18650 battery
static int cellVoltageToPct(float v) {
  // Simple linear 18650 Li-ion estimate (3.20 V empty .. 4.18 V full)
  int pct = (int)lroundf((v - BAT_EMPTY) / (BAT_FULL - BAT_EMPTY) * 100.0f);
  return constrain(pct, 0, 100);
}

// Helpers that respect 0xFF frame padding
static uint16_t readU16(const uint8_t* b, size_t off) {
  if (b[off] == 0xFF && b[off + 1] == 0xFF) return 0;
  if (b[off + 1] == 0xFF) return b[off];
  return (uint16_t)b[off] | ((uint16_t)b[off + 1] << 8);
}

static uint32_t readU32(const uint8_t* b, size_t off) {
  uint32_t val = 0;
  for (size_t i = 0; i < 4; i++) {
    if (b[off + i] == 0xFF) break;
    val |= ((uint32_t)b[off + i]) << (8 * i);
  }
  return val;
}

void setDayMode(bool whiteBackground) {
  u8g2.sendF("c", whiteBackground ? 0x20 : 0x21);
}

void syncAssistDisplay() {
  static const char* NAMES[3] = { "ECONO", "TRAIL", "TURBO" };
  uint8_t idx = constrain((int)assistSlot - 1, 0, 2);
  uint8_t pct = constrain((int)assistCfg[idx], 0, 100);

  assist_level_val_text = NAMES[idx];
  snprintf(assistPctBuf, sizeof(assistPctBuf), "%u", pct);
  assist_percent_val_text = assistPctBuf;
  assist_pwr_meter_w = map(pct, 0, 100, 0, 154);
}

void bindLopakaPointers() {
  speed_val_text          = speedBuf;
  cadence_val_text        = cadBuf;
  batt_percent_val_text   = battBuf;
  volt_val_text           = voltBuf;
  motor_pwr_val_text      = motorBuf;
  rider_pwr_val_text      = riderBuf;
  odm_val_text            = odmBuf;
  assist_percent_val_text = assistPctBuf;
  syncAssistDisplay();
}

bool decodeFrame(const NimBLEAttValue& raw) {
  if (raw.size() < 4) return false;
  const uint8_t* b = raw.data();
  uint8_t sender = b[0];
  uint8_t chan   = b[1];
  bool dirty = false;
  char tmp[12];

  if (sender == 0x01 && chan == 0x02) {
    float mph = readU16(b, 2) * 0.1f * 0.621371f;
    if (mph > MOTION_EPS_MPH) {
      lastMotionMs = millis();
    }
    snprintf(tmp, sizeof(tmp), "%02d", constrain((int)lroundf(mph), 0, 99));
    if (strcmp(speedBuf, tmp) != 0 || fabsf(mph - currentSpeedMph) >= 0.5f) {
      strcpy(speedBuf, tmp);
      currentSpeedMph = mph;
      dirty = true;
    }
  } else if (sender == 0x01 && chan == 0x01) {
    float rpm = readU16(b, 2) * 0.1f;
    latestCadRpm = rpm;
    if (rpm > 0.5f) {
      cadSumRpm += rpm;
      cadSamples++;
    }
    char prev[8];
    strcpy(prev, cadBuf);
    refreshCadenceDisplay();
    if (strcmp(prev, cadBuf) != 0) dirty = true;
  } else if (sender == 0x01 && chan == 0x01) {
    int rpm = (int)lroundf(readU16(b, 2) * 0.1f);
    snprintf(tmp, sizeof(tmp), "%03d", constrain(rpm, 0, 999));
    if (strcmp(cadBuf, tmp) != 0) { strcpy(cadBuf, tmp); dirty = true; }
  } else if (sender == 0x01 && chan == 0x05) {
    uint8_t nextSlot = constrain((int)readU16(b, 2), 1, 3);
    if (nextSlot != assistSlot) {
      assistSlot = nextSlot;
      syncAssistDisplay();
      dirty = true;
    }
  } else if (sender == 0x01 && chan == 0x0C) {
    int motorW = (int)readU16(b, 2);
    snprintf(tmp, sizeof(tmp), "%3d", constrain(motorW, 0, 999));
    int mh = map(constrain(motorW, 0, 750), 0, 750, 0, 114);
    if (strcmp(motorBuf, tmp) != 0 || motor_pwr_meter_h != mh) {
      strcpy(motorBuf, tmp);
      motor_pwr_meter_h = mh;
      motor_pwr_meter_y = 171 - mh;
      dirty = true;
    }
  } else if (sender == 0x01 && chan == 0x00) {
    int riderW = (int)readU16(b, 2);
    snprintf(tmp, sizeof(tmp), "%3d", constrain(riderW, 0, 999));
    int rh = map(constrain(riderW, 0, 500), 0, 500, 0, 114);
    if (strcmp(riderBuf, tmp) != 0 || rider_pwr_meter_h != rh) {
      strcpy(riderBuf, tmp);
      rider_pwr_meter_h = rh;
      rider_pwr_meter_y = 171 - rh;
      dirty = true;
    }
  } else if (sender == 0x00 && chan == 0x0C && !showingCell) {
    int soc = constrain((int)b[2], 0, 100);
    snprintf(tmp, sizeof(tmp), "%d", soc);
    int fw = map(soc, 0, 100, 0, 59);
    if (strcmp(battBuf, tmp) != 0 || batt_fill_w != fw) {
      strcpy(battBuf, tmp);
      batt_fill_w = fw;
      dirty = true;
    }
  } else if (sender == 0x00 && chan == 0x05 && !showingCell) {
    float volts = 20.0 + readU16(b, 2) * 0.2f;
    snprintf(tmp, sizeof(tmp), "%.1f", volts);
    if (strcmp(voltBuf, tmp) != 0) { strcpy(voltBuf, tmp); dirty = true; }
  } else if (sender == 0x01 && chan == 0x04) {
    float dist = readU32(b, 2) * 0.001f * 0.621371f;
    latestOdoMiles = dist;
    if (!tripBaselineSet) {
      tripStartMiles = dist;
      tripBaselineSet = true;
    }
    if (distMode != DIST_TIME) {
      char prev[12];
      strcpy(prev, odmBuf);
      refreshDistDisplay(millis());
      if (strcmp(prev, odmBuf) != 0) dirty = true;
    }
  } else if (sender == 0x02 && chan >= 0x03 && chan <= 0x05) {
    uint8_t val = constrain((int)b[2], 0, 100);
    if (assistCfg[chan - 0x03] != val) {
      assistCfg[chan - 0x03] = val;
      syncAssistDisplay();
      dirty = true;
    }
  }
  return dirty;
}

static RegQuery pickNextQuery(unsigned long now) {
  if (!cfgDone) {
    RegQuery q = CFG_LIST[cfgIdx++];
    if (cfgIdx >= CFG_COUNT) {
      cfgIdx = 0;
      cfgDone = true;
    }
    return q;
  }
  if (now - lastSlowMs >= SLOW_INTERVAL_MS) {
    lastSlowMs = now;
    RegQuery q = SLOW_LIST[slowIdx];
    slowIdx = (slowIdx + 1) % SLOW_COUNT;
    return q;
  }
  RegQuery q = FAST_LIST[fastIdx];
  fastIdx = (fastIdx + 1) % FAST_COUNT;
  return q;
}

bool connectLevo() {
  if (!levoClient) {
    levoClient = NimBLEDevice::createClient();
    levoClient->setConnectTimeout(5000);
  }
  NimBLEAddress rndAddr(LEVO_ADDR, BLE_ADDR_RANDOM);
  if (!levoClient->connect(rndAddr)) return false;

  chrRead = chrWrite = nullptr;
  NimBLEUUID uRead(UUID_READ);
  NimBLEUUID uWrite(UUID_WRITE);
  NimBLEUUID uSet(UUID_SET);
  for (auto* svc : levoClient->getServices(true)) {
    for (auto* chr : svc->getCharacteristics(true)) {
      const NimBLEUUID& u = chr->getUUID();
      if (u == uRead)  chrRead  = chr;
      if (u == uWrite) chrWrite = chr;
      if (u == uSet)   chrSet   = chr;
    }
  }

  return (chrRead != nullptr && chrWrite != nullptr);
}

void drawSpeedArc(float speedMph, float maxMph) {
  const int cx = 200;
  const int cy = 122;
  const float startDeg = 140.0f;
  const float sweepDeg = 260.0f;
  const float degToRad = 3.1415926f / 180.0f;

  // Thin outer guide arc at radius 94 px
  for (float a = startDeg; a <= startDeg + sweepDeg; a += 0.8f) {
    float rad = a * degToRad;
    u8g2.drawPixel(cx + (int)lroundf(cosf(rad) * 94.0f),
                   cy + (int)lroundf(sinf(rad) * 94.0f));
  }

  // 16 inner speed blocks (radius 80..90 px)
  const int totalSegs = 16;
  float ratio = speedMph / maxMph;
  if (ratio < 0.0f) ratio = 0.0f;
  if (ratio > 1.0f) ratio = 1.0f;
  int activeSegs = (int)lroundf(ratio * totalSegs);

  const float slotDeg = sweepDeg / totalSegs;
  const float fillDeg = slotDeg - 3.5f;  // Gap between blocks

  for (int i = 0; i < activeSegs; i++) {
    float a0 = startDeg + i * slotDeg;
    float a1 = a0 + fillDeg;
    for (float a = a0; a <= a1; a += 0.7f) {
      float rad = a * degToRad;
      float c = cosf(rad);
      float s = sinf(rad);
      for (int r = 80; r <= 90; r++) {
        u8g2.drawPixel(cx + (int)lroundf(c * r),
                       cy + (int)lroundf(s * r));
      }
    }
  }
}

void drawDashboard() {
  u8g2.clearBuffer();
  drawScreen_1();
  drawSpeedArc(currentSpeedMph, MAX_SPEED_MPH);
  u8g2.sendBuffer();
}

void refreshCadenceDisplay() {
  if (cadMode == CAD_LIVE) {
    cadence_label_text = "CADENCE";
    int rpm = (int)lroundf(latestCadRpm);
    snprintf(cadBuf, sizeof(cadBuf), "%03d", constrain(rpm, 0, 999));
  } else {
    cadence_label_text = "AVG CAD";
    float avg = (cadSamples > 0) ? (float)(cadSumRpm / (double)cadSamples) : 0.0f;
    int rpm = (int)lroundf(avg);
    snprintf(cadBuf, sizeof(cadBuf), "%03d", constrain(rpm, 0, 999));
  }
}

void pollCadButton(unsigned long now) {
  bool reading = digitalRead(BTN_CAD_MODE);
  if (reading != cadBtnLast) {
    cadBtnLast = reading;
    cadBtnMs = now;
  }
  if ((now - cadBtnMs >= DEBOUNCE_MS) && (reading != cadBtnStable)) {
    cadBtnStable = reading;
    if (cadBtnStable == LOW) {
      cadMode = (CadMode)((cadMode + 1) % 2);
      Serial.printf("Cadence mode -> %s\n", (cadMode == CAD_LIVE) ? "LIVE" : "AVG");
      refreshCadenceDisplay();
      drawDashboard();
    }
  }
}


// Trip/ODM/Time
void refreshDistDisplay(unsigned long now) {
  if (distMode == DIST_ODM) {
    odm_label_text = "ODM";
    snprintf(odmBuf, sizeof(odmBuf), "%07.1f", latestOdoMiles);
  } else if (distMode == DIST_TRIP) {
    odm_label_text = "TRP";
    float trip = latestOdoMiles - tripStartMiles;
    if (trip < 0.0f) trip = 0.0f;
    snprintf(odmBuf, sizeof(odmBuf), "%07.1f", trip);
  } else {
    odm_label_text = "TIME";
    unsigned long elapsedSec = (now - rideStartMs) / 1000UL;
    unsigned long hrs  = elapsedSec / 3600UL;
    unsigned long mins = (elapsedSec % 3600UL) / 60UL;
    unsigned long secs = elapsedSec % 60UL;
    snprintf(odmBuf, sizeof(odmBuf), "%02lu:%02lu:%02lu", hrs, mins, secs);
  }
}

void pollDistButton(unsigned long now) {
  bool reading = digitalRead(BTN_DIST_MODE);
  if (reading != distBtnLast) {
    distBtnLast = reading;
    distBtnMs = now;
  }
  if ((now - distBtnMs >= DEBOUNCE_MS) && (reading != distBtnStable)) {
    distBtnStable = reading;
    if (distBtnStable == LOW) {
      distMode = (DistMode)((distMode + 1) % 3);
      Serial.printf("Dist mode -> %d\n", (int)distMode);
      refreshDistDisplay(now);
      drawDashboard();
    }
  }

  // Keep elapsed clock ticking once per second while TIME is shown
  if (distMode == DIST_TIME && (now - lastTimeDrawMs >= 1000)) {
    lastTimeDrawMs = now;
    refreshDistDisplay(now);
    drawDashboard();
  }
}

bool sendActiveAssistPct(uint8_t modeIdx, uint8_t targetPct) {
  if (!chrSet || !levoClient || !levoClient->isConnected()) return false;
  uint8_t frame[3] = { 0x02, (uint8_t)(0x03 + modeIdx), targetPct };
  return chrSet->writeValue(frame, sizeof(frame), true);
}

bool edgePressed(DebouncedBtn& entry, unsigned long nowMs) {
  bool rawPin = digitalRead(entry.pin);
  if (rawPin != entry.lastReading) {
    entry.lastReading = rawPin;
    entry.lastChangeMs = nowMs;
  }
  if ((nowMs - entry.lastChangeMs >= DEBOUNCE_MS) && (rawPin != entry.stableState)) {
    entry.stableState = rawPin;
    return (entry.stableState == LOW);
  }
  return false;
}

void pollAssistButtons(unsigned long nowMs) {
  int delta = 0;
  if (edgePressed(buttons[0], nowMs)) delta = ASSIST_STEP_PCT;
  if (edgePressed(buttons[1], nowMs)) delta = -ASSIST_STEP_PCT;
  if (delta == 0) return;

  uint8_t modeIdx = constrain((int)assistSlot - 1, 0, 2);
  int updated = constrain((int)assistCfg[modeIdx] + delta, 0, 100);
  if (updated == assistCfg[modeIdx]) return;

  assistCfg[modeIdx] = (uint8_t)updated;
  syncAssistDisplay();
  drawDashboard();
  bool sent = sendActiveAssistPct(modeIdx, assistCfg[modeIdx]);
  Serial.printf("Assist slot %u -> %u%% (tx=%d)\n", assistSlot, assistCfg[modeIdx], sent);
}

void updateKeyBatteryOverlay() {
  // Ignore presses right after waking from deep sleep
  if (millis() < 600) return;

  bool held = digitalRead(WAKE_KEY_PIN);
  if (!held) {
    Serial.println("Button Held");
    float vCell = (analogReadMilliVolts(BAT_ADC_PIN) * 0.001f) * BAT_DIVIDER;
    int pct = cellVoltageToPct(vCell);
    snprintf(cellBattBuf, sizeof(cellBattBuf), "%d", pct);
    snprintf(cellVoltBuf, sizeof(cellVoltBuf), "%.2f", vCell);

    batt_percent_val_text = cellBattBuf;
    volt_val_text         = cellVoltBuf;
    batt_fill_w           = map(pct, 0, 100, 0, 59);
    showingCell = true;
    drawDashboard();
  } else if (showingCell) {
    // Restore live Levo battery values as soon as KEY is released
    batt_percent_val_text = battBuf;
    volt_val_text         = voltBuf;
    batt_fill_w           = map(constrain(atoi(battBuf), 0, 100), 0, 100, 0, 59);
    showingCell = false;
    drawDashboard();
  }
}


void setup() {
  Serial.begin(115200);
  SPI.begin(RLCD_SCK, -1, RLCD_MOSI, RLCD_CS);
  u8g2.begin();
  u8g2.setBusClock(24000000);
  setDayMode(true);

  pinMode(BTN_DIST_MODE, INPUT_PULLUP);
  pinMode(BTN_CAD_MODE, INPUT_PULLUP);
  pinMode(BTN_ASSIST_UP, INPUT_PULLUP);
  pinMode(BTN_ASSIST_DN, INPUT_PULLUP);
  rideStartMs = millis();
  tripBaselineSet   = false;
  pinMode(WAKE_KEY_PIN, INPUT_PULLUP);

  bindLopakaPointers();
  drawDashboard();
  NimBLEDevice::init("LevoDash");

  lastMotionMs = millis(); 
}

void loop() {
  unsigned long now = millis();

  if (now - lastMotionMs >= AUTO_SLEEP_MS) {
    enterAutoSleep();
  }

  pollDistButton(now);
  pollCadButton(now);
  pollAssistButtons(now);

  updateKeyBatteryOverlay();  // check if reading the 18650 value

  if (!levoClient || !levoClient->isConnected() || !chrRead || !chrWrite) {
    chrRead = chrWrite = nullptr;
    pollState = POLL_IDLE;
    cfgDone = false;
    cfgIdx = 0;
    fastIdx = 0;
    lastSlowMs = now;
    if (now - lastReconnectMs >= 3000) {
      lastReconnectMs = now;
      if (!connectLevo()) {
        Serial.println("Retrying connection...");
      }
      else {
        Serial.println("Levo Connection...");
      }
    }
    return;
  }

  if (pollState == POLL_IDLE && (now - lastStepMs >= INTER_QUERY_MS)) {
    RegQuery q = pickNextQuery(now);
    uint8_t req[2] = { q.sender, q.channel };
    if (chrWrite->writeValue(req, sizeof(req), true)) {
      lastStepMs = now;
      pollState = POLL_WAIT_REPLY;
    } else {
      lastStepMs = now;
    }
  } else if (pollState == POLL_WAIT_REPLY && (now - lastStepMs >= WRITE_TO_READ_MS)) {
    NimBLEAttValue reply = chrRead->readValue();
    if (decodeFrame(reply)) {
      drawDashboard();
    }
    lastStepMs = now;
    pollState = POLL_IDLE;
  }
}
