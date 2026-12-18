/*
  Smart Greenhouse Controller
  Board : Arduino Uno / Nano (ATmega328P)
  Author: Olimi Archangel — IRUGA

  Reads air temperature/humidity (DHT22) and soil moisture (capacitive/resistive
  probe on A0), then drives a water pump and a ventilation fan through relays.

  - Non-blocking: everything runs off millis(), no delay() in the loop
  - Hysteresis on both loops so relays don't chatter
  - Pump dry-run protection: max run time, then a forced rest period
  - Sensor fault detection with fail-safe outputs
  - Thresholds and soil calibration saved to EEPROM (with checksum)
  - Serial command interface (115200 baud) — type HELP
*/

#include <EEPROM.h>
#include <Wire.h>
#include <DHT.h>
#include <LiquidCrystal_I2C.h>

// ---------- Pins ----------
const uint8_t PIN_DHT      = 2;
const uint8_t PIN_SOIL     = A0;
const uint8_t PIN_PUMP     = 7;
const uint8_t PIN_FAN      = 8;
const uint8_t PIN_STATUS   = LED_BUILTIN;   // mirrors pump state

const bool RELAY_ACTIVE_LOW = false;        // set true for most cheap relay boards

// ---------- Timing ----------
const unsigned long SENSOR_INTERVAL_MS = 2000;
const unsigned long LCD_INTERVAL_MS    = 1000;
const unsigned long PUMP_MAX_RUN_MS    = 60UL * 1000;      // 1 min max per cycle
const unsigned long PUMP_REST_MS       = 5UL * 60 * 1000;  // 5 min forced rest
const float         FAN_HYSTERESIS_C   = 1.5;

// ---------- Settings (persisted) ----------
struct Settings {
  uint16_t magic;
  uint8_t  moistLow;    // % — pump turns ON below this
  uint8_t  moistHigh;   // % — pump turns OFF above this
  float    tempHigh;    // °C — fan turns ON above this
  uint16_t soilDry;     // raw ADC reading in dry air
  uint16_t soilWet;     // raw ADC reading in water
  uint8_t  checksum;
};

const uint16_t SETTINGS_MAGIC = 0x6A52;
Settings cfg;

enum Mode : uint8_t { AUTO, FORCED_ON, FORCED_OFF };
const char* modeName(Mode m) { return m == AUTO ? "AUTO" : (m == FORCED_ON ? "ON" : "OFF"); }

// ---------- State ----------
DHT dht(PIN_DHT, DHT22);
LiquidCrystal_I2C lcd(0x27, 16, 2);

float   tempC = NAN, humidity = NAN;
uint8_t soilPct = 0;
uint16_t soilRaw = 0;
bool    dhtFault = true;

bool pumpOn = false, fanOn = false;
Mode pumpMode = AUTO, fanMode = AUTO;
unsigned long pumpStartedAt = 0, pumpRestUntil = 0;
bool pumpResting = false;

unsigned long lastSensor = 0, lastLcd = 0;
char cmdBuf[40];
uint8_t cmdLen = 0;

// ---------- Settings helpers ----------
uint8_t calcChecksum(const Settings& s) {
  const uint8_t* p = (const uint8_t*)&s;
  uint8_t sum = 0;
  for (size_t i = 0; i < sizeof(Settings) - 1; i++) sum ^= p[i];
  return sum;
}

void loadDefaults() {
  cfg.magic = SETTINGS_MAGIC;
  cfg.moistLow = 35;
  cfg.moistHigh = 60;
  cfg.tempHigh = 30.0;
  cfg.soilDry = 1023;
  cfg.soilWet = 300;
}

void loadSettings() {
  EEPROM.get(0, cfg);
  if (cfg.magic != SETTINGS_MAGIC || cfg.checksum != calcChecksum(cfg)) {
    loadDefaults();
    Serial.println(F("[cfg] no valid settings in EEPROM, using defaults"));
  } else {
    Serial.println(F("[cfg] settings loaded from EEPROM"));
  }
}

void saveSettings() {
  cfg.checksum = calcChecksum(cfg);
  EEPROM.put(0, cfg);
  Serial.println(F("[cfg] saved"));
}

// ---------- Outputs ----------
void writeRelay(uint8_t pin, bool on) {
  digitalWrite(pin, (on ^ RELAY_ACTIVE_LOW) ? HIGH : LOW);
}

void setPump(bool on) {
  if (on == pumpOn) return;
  pumpOn = on;
  writeRelay(PIN_PUMP, on);
  digitalWrite(PIN_STATUS, on ? HIGH : LOW);
  if (on) pumpStartedAt = millis();
  Serial.print(F("[pump] ")); Serial.println(on ? F("ON") : F("OFF"));
}

void setFan(bool on) {
  if (on == fanOn) return;
  fanOn = on;
  writeRelay(PIN_FAN, on);
  Serial.print(F("[fan] ")); Serial.println(on ? F("ON") : F("OFF"));
}

// ---------- Sensors ----------
uint8_t rawToPercent(uint16_t raw) {
  long pct = map((long)raw, cfg.soilDry, cfg.soilWet, 0, 100);
  return (uint8_t)constrain(pct, 0, 100);
}

void readSensors() {
  // Average 8 samples to smooth ADC noise
  uint32_t acc = 0;
  for (uint8_t i = 0; i < 8; i++) acc += analogRead(PIN_SOIL);
  soilRaw = acc / 8;
  soilPct = rawToPercent(soilRaw);

  float t = dht.readTemperature();
  float h = dht.readHumidity();
  dhtFault = isnan(t) || isnan(h);
  if (!dhtFault) { tempC = t; humidity = h; }
}

// ---------- Control logic ----------
void controlPump() {
  unsigned long now = millis();

  if (pumpResting && (long)(now - pumpRestUntil) >= 0) {
    pumpResting = false;
    Serial.println(F("[pump] rest period over"));
  }

  if (pumpMode == FORCED_OFF) { setPump(false); return; }

  // Dry-run protection applies in every mode that can run the pump
  if (pumpOn && now - pumpStartedAt >= PUMP_MAX_RUN_MS) {
    setPump(false);
    pumpResting = true;
    pumpRestUntil = now + PUMP_REST_MS;
    Serial.println(F("[pump] max run time reached, resting (check water supply)"));
    return;
  }
  if (pumpResting) return;

  if (pumpMode == FORCED_ON) { setPump(true); return; }

  // AUTO with hysteresis
  if (!pumpOn && soilPct < cfg.moistLow)  setPump(true);
  if (pumpOn  && soilPct >= cfg.moistHigh) setPump(false);
}

void controlFan() {
  if (fanMode == FORCED_ON)  { setFan(true);  return; }
  if (fanMode == FORCED_OFF) { setFan(false); return; }

  if (dhtFault) { setFan(false); return; }   // fail-safe: no reading, no action
  if (!fanOn && tempC > cfg.tempHigh)                   setFan(true);
  if (fanOn  && tempC < cfg.tempHigh - FAN_HYSTERESIS_C) setFan(false);
}

// ---------- Display ----------
void updateLcd() {
  char line[17];
  lcd.setCursor(0, 0);
  if (dhtFault) {
    snprintf(line, sizeof(line), "T:ERR   S:%3u%%  ", soilPct);
  } else {
    char t[7]; dtostrf(tempC, 5, 1, t);
    snprintf(line, sizeof(line), "T:%sC S:%3u%% ", t, soilPct);
  }
  lcd.print(line);

  lcd.setCursor(0, 1);
  const char* pumpTxt = pumpResting ? "REST" : (pumpOn ? "ON  " : "OFF ");
  snprintf(line, sizeof(line), "P:%s  F:%s   ", pumpTxt, fanOn ? "ON " : "OFF");
  lcd.print(line);
}

// ---------- Serial commands ----------
void printStatus() {
  Serial.println(F("---- STATUS ----"));
  Serial.print(F("Temp      : ")); if (dhtFault) Serial.println(F("SENSOR FAULT")); else { Serial.print(tempC, 1); Serial.println(F(" C")); }
  Serial.print(F("Humidity  : ")); if (dhtFault) Serial.println(F("SENSOR FAULT")); else { Serial.print(humidity, 1); Serial.println(F(" %")); }
  Serial.print(F("Soil      : ")); Serial.print(soilPct); Serial.print(F(" % (raw ")); Serial.print(soilRaw); Serial.println(F(")"));
  Serial.print(F("Pump      : ")); Serial.print(pumpOn ? F("ON") : F("OFF")); Serial.print(F(" mode=")); Serial.print(modeName(pumpMode)); if (pumpResting) Serial.print(F(" RESTING")); Serial.println();
  Serial.print(F("Fan       : ")); Serial.print(fanOn ? F("ON") : F("OFF")); Serial.print(F(" mode=")); Serial.println(modeName(fanMode));
  Serial.print(F("Thresholds: moist ")); Serial.print(cfg.moistLow); Serial.print(F("-")); Serial.print(cfg.moistHigh);
  Serial.print(F("%, temp ")); Serial.print(cfg.tempHigh, 1); Serial.println(F(" C"));
  Serial.print(F("Soil cal  : dry=")); Serial.print(cfg.soilDry); Serial.print(F(" wet=")); Serial.println(cfg.soilWet);
}

void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  STATUS                    show readings and outputs"));
  Serial.println(F("  SET MOIST_LOW <0-100>     pump ON below this %"));
  Serial.println(F("  SET MOIST_HIGH <0-100>    pump OFF above this %"));
  Serial.println(F("  SET TEMP_HIGH <C>         fan ON above this temp"));
  Serial.println(F("  CAL DRY | CAL WET         store current soil reading as dry/wet point"));
  Serial.println(F("  PUMP ON|OFF|AUTO          override pump"));
  Serial.println(F("  FAN ON|OFF|AUTO           override fan"));
  Serial.println(F("  SAVE | DEFAULTS           write settings / restore defaults"));
}

Mode parseMode(const char* s, bool& ok) {
  ok = true;
  if (!strcmp(s, "ON"))   return FORCED_ON;
  if (!strcmp(s, "OFF"))  return FORCED_OFF;
  if (!strcmp(s, "AUTO")) return AUTO;
  ok = false; return AUTO;
}

void handleCommand(char* cmd) {
  for (char* p = cmd; *p; p++) *p = toupper(*p);
  char* a = strtok(cmd, " ");
  char* b = strtok(NULL, " ");
  char* c = strtok(NULL, " ");
  if (!a) return;

  bool ok = true;
  if (!strcmp(a, "HELP"))          printHelp();
  else if (!strcmp(a, "STATUS"))   printStatus();
  else if (!strcmp(a, "SAVE"))     saveSettings();
  else if (!strcmp(a, "DEFAULTS")) { loadDefaults(); Serial.println(F("[cfg] defaults restored (SAVE to keep)")); }
  else if (!strcmp(a, "CAL") && b) {
    if (!strcmp(b, "DRY"))      { cfg.soilDry = soilRaw; Serial.print(F("[cal] dry=")); Serial.println(soilRaw); }
    else if (!strcmp(b, "WET")) { cfg.soilWet = soilRaw; Serial.print(F("[cal] wet=")); Serial.println(soilRaw); }
    else ok = false;
  }
  else if (!strcmp(a, "SET") && b && c) {
    float v = atof(c);
    if (!strcmp(b, "MOIST_LOW") && v >= 0 && v < cfg.moistHigh)       cfg.moistLow = (uint8_t)v;
    else if (!strcmp(b, "MOIST_HIGH") && v <= 100 && v > cfg.moistLow) cfg.moistHigh = (uint8_t)v;
    else if (!strcmp(b, "TEMP_HIGH") && v > 0 && v < 60)               cfg.tempHigh = v;
    else ok = false;
    if (ok) Serial.println(F("[cfg] updated (SAVE to keep after reboot)"));
  }
  else if (!strcmp(a, "PUMP") && b) { Mode m = parseMode(b, ok); if (ok) { pumpMode = m; Serial.print(F("[pump] mode=")); Serial.println(modeName(m)); } }
  else if (!strcmp(a, "FAN") && b)  { Mode m = parseMode(b, ok); if (ok) { fanMode = m;  Serial.print(F("[fan] mode="));  Serial.println(modeName(m)); } }
  else ok = false;

  if (!ok) Serial.println(F("? invalid command or value — type HELP"));
}

void pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdLen) handleCommand(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = ch;
    }
  }
}

// ---------- Main ----------
void setup() {
  pinMode(PIN_PUMP, OUTPUT);
  pinMode(PIN_FAN, OUTPUT);
  pinMode(PIN_STATUS, OUTPUT);
  writeRelay(PIN_PUMP, false);
  writeRelay(PIN_FAN, false);

  Serial.begin(115200);
  Serial.println(F("\nSmart Greenhouse Controller — IRUGA"));
  loadSettings();

  dht.begin();
  lcd.init();
  lcd.backlight();
  lcd.print(F("IRUGA Greenhouse"));
  lcd.setCursor(0, 1);
  lcd.print(F("Starting..."));

  readSensors();
  printHelp();
}

void loop() {
  unsigned long now = millis();
  pollSerial();

  if (now - lastSensor >= SENSOR_INTERVAL_MS) {
    lastSensor = now;
    readSensors();
    controlPump();
    controlFan();
  }

  if (now - lastLcd >= LCD_INTERVAL_MS) {
    lastLcd = now;
    updateLcd();
  }
}
