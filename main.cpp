/*
  Incubator Control — BME280 sensor + v18 menu/relay system (v19)
  ---------------------------------------------------------------------------
  This revision merges two things:

    1) The BME280-based temperature/humidity sensing (I2C auto-detect at
       0x76/0x77, validity/range checking) from the "temp code" that was
       confirmed working on the bench — replacing the old RS232 sensor
       input entirely. BME280 shares the same I2C bus as the LCD, RTC,
       EEPROM and MCP23017 (SDA=21, SCL=22) — no separate bus needed.

    2) The debounced/auto-repeat button handling, blinking-cursor menu
       system, EEPROM settings layout, Set Date/Time screen, and relay
       control logic from the older (v18) sketch — UNCHANGED:
         * Heater ON when liveTemp < Temp Control "Min" (default 27C)
         * Humidifier ON when liveHum < Humidity "Min" (default 60%)
           OR liveTemp > Temp Control "Max" (default 30C)
         * Light is AUTOMATIC: ON at configured START time and OFF at configured END time
       (NOT adopted from the BME280 sketch: its own reimplementation of
       the menu/relays, its Fogger/Heater-tied-to-humidity logic, and its
       automatic Light Schedule — those were left out since the point of
       this merge was to keep the older, already-correct menu/relay code
       and just swap in the new sensor. Say the word if you actually want
       the time-based light schedule instead of the manual toggle.)

  Relay control is gated on sensorValid: until the BME280 has produced at
  least one good reading, all three relays are forced OFF, exactly as the
  old rs232HasData gate did — otherwise the liveTemp/liveHum=0 default at
  boot would look like "very cold, very dry" and fire the heater/
  humidifier before a real reading ever arrives.

  GPB1/GPB2 error LEDs (LED_Error_Temp / LED_Error_Humid) unchanged.

  EEPROM_MAGIC_VAL unchanged from v18 (0xBEF4) — the settings[] layout
  (Temp Control, Humidity, Light) didn't change in this merge, only the
  sensor source did, so old saved settings from v18 remain valid.
*/

#include <Wire.h>
#include <math.h>
#include <LiquidCrystal_I2C.h>
#include "RTClib.h"
#include <Adafruit_BME280.h>

// ==================== Pin / address map ====================
#define I2C1_SDA 21
#define I2C1_SCL 22

#define LCD_ADDR        0x27
#define MCP23017_ADDR ((uint8_t)0x20)
#define EEPROM_ADDR     0x50

#define MCP_RESET_PIN   12

// Confirmed against schematic: IO34 -> Sw_Front-Pos, IO35 -> Sw_Back-Pos.
// (No longer used in v18 - door/turn tracking removed - left commented
// for reference only in case it's needed again later.)
// #define SW_FRONT_POS_PIN 34
// #define SW_BACK_POS_PIN  35
// #define SW_DOOR_PIN      36
// #define BUTTON_LOG_PIN   39

#define LED_STATUS_PIN   2

#define MCP_IODIRA  0x00
#define MCP_IODIRB  0x01
#define MCP_GPPUA   0x0C
#define MCP_GPIOA   0x12
#define MCP_GPIOB   0x13

// GPIOB bit map (per schematic "16 Bit Port Expander" sheet):
//   bit0 LED_Error_Position (unused in v18)
//   bit1 LED_Error_Temp
//   bit2 LED_Error_Humid
//   bit3 LED_Error_RPM (unused in v18)
//   bit4 Relay_Heater
//   bit5 Relay_Fan (reserved, not driven in v18)
//   bit6 Relay_Humidifier
//   bit7 Relay_Light
#define GPB_BIT_LED_TEMP        1
#define GPB_BIT_LED_HUMID       2
#define GPB_BIT_RELAY_HEATER    4
#define GPB_BIT_RELAY_FAN       5
#define GPB_BIT_RELAY_HUMIDIFIER 6
#define GPB_BIT_RELAY_LIGHT     7

LiquidCrystal_I2C lcd(LCD_ADDR, 20, 4);
RTC_DS3231 rtc;
Adafruit_BME280 bme;

// ==================== Live sensor values ====================
uint8_t bmeAddress = 0;
float liveTemp = 0, liveHum = 0, livePressure = 0;
bool sensorValid = false;   // true once at least one valid reading arrives
bool tempFault = false, humFault = false;

// ==================== Forward declarations ====================
// The Arduino IDE auto-generates prototypes for every function in a .ino
// file, so the code below never needed these. Building this file as a
// plain .cpp (e.g. PlatformIO's `src/main.cpp`) does NOT do that, so
// anything used before its real definition — by updateSensor(), further
// down — needs to be declared here explicitly.
enum AppState {
  STATE_HOME, STATE_MENU_LIST, STATE_SCREEN_BROWSE, STATE_SCREEN_EDIT,
  STATE_DATETIME_EDIT
};
extern AppState appState;
extern bool needsRedraw;
void refreshLiveReadings();

// Relay status (also drives the LCD status row)
bool heaterOn = false, humidifierOn = false, lightOn = false;

// ==================== Cursor glyph + software blink ====================
byte cursorGlyph[8] = {
  0b01000, 0b01100, 0b01110, 0b01111,
  0b01111, 0b01110, 0b01100, 0b01000
};
#define CURSOR_CHAR 0

bool cursorBlinkOn = true;
unsigned long lastBlinkToggle = 0;
const unsigned long BLINK_INTERVAL_MS = 400;

void printCursorCell(bool isSelected) {
  if (isSelected && cursorBlinkOn) lcd.write(byte(CURSOR_CHAR));
  else lcd.print(" ");
}

// ==================== MCP23017 (buttons, LEDs, relays) ====================
void mcpWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MCP23017_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}
uint8_t mcpRead(uint8_t reg) {
  Wire.beginTransmission(MCP23017_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MCP23017_ADDR, (uint8_t)1);
  return Wire.available() ? Wire.read() : 0xFF;
}
void mcpInit() {
  mcpWrite(MCP_IODIRA, 0b00001111);  // lower 4 bits = button inputs
  mcpWrite(MCP_GPPUA,  0b00001111);  // pull-ups on button inputs
  mcpWrite(MCP_IODIRB, 0x00);        // all outputs (error LEDs + relays)
}
uint8_t mcpReadButtonsRaw() { return mcpRead(MCP_GPIOA) & 0x0F; }

// Shared shadow byte for GPIOB (error LEDs share the same register/byte
// as the relays, so every bit write goes through this one helper).
uint8_t gpbShadow = 0x00;
void mcpSetGPBBit(uint8_t bit, bool on) {
  if (on) gpbShadow |= (1 << bit); else gpbShadow &= ~(1 << bit);
  mcpWrite(MCP_GPIOB, gpbShadow);
}

// ==================== Temp/Humidity via BME280 (main I2C bus) ====================
void detectSensor() {
  Serial.println("[SENSOR] Scanning for BME280 (SDA=21, SCL=22)...");
  if (bme.begin(0x76, &Wire)) {
    bmeAddress = 0x76;
    Serial.println("[SENSOR] BME280 detected at 0x76");
    return;
  }
  if (bme.begin(0x77, &Wire)) {
    bmeAddress = 0x77;
    Serial.println("[SENSOR] BME280 detected at 0x77");
    return;
  }
  bmeAddress = 0;
  Serial.println("[SENSOR] BME280 NOT detected! Check SDA=GPIO21, SCL=GPIO22, VCC and GND.");
}

bool readSensor() {
  if (bmeAddress == 0) return false;

  float t = bme.readTemperature();
  float h = bme.readHumidity();
  float p = bme.readPressure() / 100.0F;

  if (isnan(t) || isnan(h) || isnan(p)) return false;
  if (t < -40.0 || t > 85.0) return false;
  if (h < 0.0 || h > 100.0) return false;

  liveTemp = t;
  liveHum = h;
  livePressure = p;
  sensorValid = true;
  return true;
}

// Called every 2s from loop(). Populates liveTemp/liveHum (and
// tempFault/humFault, via refreshLiveReadings()) whenever a fresh, valid
// reading comes in; leaves the last-known values in place otherwise.
void updateSensor() {
  if (readSensor()) {
    Serial.printf("[SENSOR] Temp: %.2f C | Humidity: %.2f %% | Pressure: %.2f hPa\n", liveTemp, liveHum, livePressure);
    refreshLiveReadings();
    if (appState == STATE_HOME) needsRedraw = true;
  }
}

// ==================== EEPROM (AT24C64) settings persistence ====================
void eepromWriteByte(uint16_t addr, uint8_t data) {
  Wire.beginTransmission(EEPROM_ADDR);
  Wire.write((addr >> 8) & 0xFF);
  Wire.write(addr & 0xFF);
  Wire.write(data);
  Wire.endTransmission();
  delay(5);
}
uint8_t eepromReadByte(uint16_t addr) {
  Wire.beginTransmission(EEPROM_ADDR);
  Wire.write((addr >> 8) & 0xFF);
  Wire.write(addr & 0xFF);
  Wire.endTransmission(false);
  Wire.requestFrom(EEPROM_ADDR, 1);
  return Wire.available() ? Wire.read() : 0xFF;
}
void eepromWriteFloat(uint16_t addr, float v) {
  uint8_t* p = (uint8_t*)&v;
  for (int i = 0; i < 4; i++) eepromWriteByte(addr + i, p[i]);
}
float eepromReadFloat(uint16_t addr) {
  float v; uint8_t* p = (uint8_t*)&v;
  for (int i = 0; i < 4; i++) p[i] = eepromReadByte(addr + i);
  return v;
}

// ==================== Settings model ====================
enum SettingType { TYPE_TWOFIELD, TYPE_LIGHT_SCHEDULE };

struct SettingItem {
  const char* menuLabel;
  SettingType type;
  const char* title;
  const char* labelA;
  const char* labelB;
  const char* unit;
  float valueA, valueB, step;
  float minA, maxA, minB, maxB;
  bool boolValue;
  bool intFormat;
};

enum SettingIndex { SET_TEMP = 0, SET_HUMIDITY, SET_LIGHT, SET_COUNT };

SettingItem settings[SET_COUNT] = {
  // Temp: Max / Min
  { "Temp Control", TYPE_TWOFIELD, "TEMP CONTROL", "Max", "Min", "C",
    30.0, 27.0, 0.5, 0, 100, 0, 100, false, false },

  // Humidity: Max / Min
  { "Humidity", TYPE_TWOFIELD, "HUMIDITY CONTROL", "Max", "Min", "%",
    70.0, 60.0, 1.0, 0, 100, 0, 100, false, false },

  // Light: automatic START / END time
  { "Light Schedule", TYPE_LIGHT_SCHEDULE, "LIGHT SCHEDULE", "", "", "",
    0, 0, 0, 0, 0, 0, 0, false, true }
};

#define MENU_ITEM_COUNT (SET_COUNT + 1)
#define MENU_IDX_DATETIME SET_COUNT

// EEPROM layout:
// +0/+1  magic
// +8     Temp Max (float)
// +12    Temp Min (float)
// +16    Humidity Max (float)
// +20    Humidity Min (float)
// +24    Light START hour
// +25    Light START minute
// +26    Light END hour
// +27    Light END minute
#define EEPROM_MAGIC_ADDR 0
#define EEPROM_MAGIC_VAL  0xBEF5
#define EEPROM_DATA_ADDR  8

// Automatic light schedule defaults: 09:00 -> 15:30.
int lightOnHour = 9;
int lightOnMinute = 0;
int lightOffHour = 15;
int lightOffMinute = 30;

void clampAndValidate(int idx);

void saveSettingsToEEPROM() {
  Serial.println("[EEPROM] Saving settings...");

  eepromWriteByte(EEPROM_MAGIC_ADDR,     EEPROM_MAGIC_VAL & 0xFF);
  eepromWriteByte(EEPROM_MAGIC_ADDR + 1, (EEPROM_MAGIC_VAL >> 8) & 0xFF);

  uint16_t addr = EEPROM_DATA_ADDR;

  eepromWriteFloat(addr, settings[SET_TEMP].valueA); addr += 4;
  eepromWriteFloat(addr, settings[SET_TEMP].valueB); addr += 4;

  eepromWriteFloat(addr, settings[SET_HUMIDITY].valueA); addr += 4;
  eepromWriteFloat(addr, settings[SET_HUMIDITY].valueB); addr += 4;

  eepromWriteByte(addr++, (uint8_t)lightOnHour);
  eepromWriteByte(addr++, (uint8_t)lightOnMinute);
  eepromWriteByte(addr++, (uint8_t)lightOffHour);
  eepromWriteByte(addr++, (uint8_t)lightOffMinute);

  Serial.printf("[EEPROM] Save complete. Light %02d:%02d -> %02d:%02d\n",
                lightOnHour, lightOnMinute, lightOffHour, lightOffMinute);
}

void loadSettingsFromEEPROM() {
  uint16_t magic =
      eepromReadByte(EEPROM_MAGIC_ADDR) |
      (eepromReadByte(EEPROM_MAGIC_ADDR + 1) << 8);

  if (magic != EEPROM_MAGIC_VAL) {
    Serial.println("[EEPROM] No valid saved settings - writing defaults.");
    saveSettingsToEEPROM();
    return;
  }

  uint16_t addr = EEPROM_DATA_ADDR;

  settings[SET_TEMP].valueA = eepromReadFloat(addr); addr += 4;
  settings[SET_TEMP].valueB = eepromReadFloat(addr); addr += 4;

  settings[SET_HUMIDITY].valueA = eepromReadFloat(addr); addr += 4;
  settings[SET_HUMIDITY].valueB = eepromReadFloat(addr); addr += 4;

  lightOnHour    = eepromReadByte(addr++);
  lightOnMinute  = eepromReadByte(addr++);
  lightOffHour   = eepromReadByte(addr++);
  lightOffMinute = eepromReadByte(addr++);

  clampAndValidate(SET_TEMP);
  clampAndValidate(SET_HUMIDITY);

  if (lightOnHour > 23) lightOnHour = 9;
  if (lightOnMinute > 59) lightOnMinute = 0;
  if (lightOffHour > 23) lightOffHour = 15;
  if (lightOffMinute > 59) lightOffMinute = 30;

  Serial.printf("[EEPROM] Settings loaded. Light %02d:%02d -> %02d:%02d\n",
                lightOnHour, lightOnMinute, lightOffHour, lightOffMinute);
}

// ==================== App state ====================
// (enum AppState, appState, and needsRedraw are declared near the top of
// the file now - see "Forward declarations" - since updateSensor() needs
// them and plain PlatformIO/.cpp builds don't auto-generate prototypes
// the way the Arduino IDE does for .ino files.)
AppState appState = STATE_HOME;

int menuCursor = 0;
int menuTopRow = 0;
int activeSetting = 0;
int fieldCursor = 0;
bool needsRedraw = true;

// ==================== Set Date/Time screen state ====================
int dtYear = 2026, dtMonth = 1, dtDay = 1, dtHour = 0, dtMinute = 0;
int dtFieldCursor = 0; // 0=Year 1=Month 2=Day 3=Hour 4=Minute

void enterDateTimeEdit() {
  DateTime now = rtc.now();
  dtYear = now.year(); dtMonth = now.month(); dtDay = now.day();
  dtHour = now.hour(); dtMinute = now.minute();
  dtFieldCursor = 0;
  appState = STATE_DATETIME_EDIT;
  needsRedraw = true;
}

void adjustDateTimeField(int delta) {
  switch (dtFieldCursor) {
    case 0: dtYear += delta; if (dtYear < 2020) dtYear = 2099; if (dtYear > 2099) dtYear = 2020; break;
    case 1: dtMonth += delta; if (dtMonth < 1) dtMonth = 12; if (dtMonth > 12) dtMonth = 1; break;
    case 2: dtDay += delta; if (dtDay < 1) dtDay = 31; if (dtDay > 31) dtDay = 1; break;
    case 3: dtHour += delta; if (dtHour < 0) dtHour = 23; if (dtHour > 23) dtHour = 0; break;
    case 4: dtMinute += delta; if (dtMinute < 0) dtMinute = 59; if (dtMinute > 59) dtMinute = 0; break;
  }
}

// ==================== Live readings / fault + relay control ====================
void refreshLiveReadings() {
  tempFault = (liveTemp > settings[SET_TEMP].valueA ||
               liveTemp < settings[SET_TEMP].valueB);

  humFault = (liveHum > settings[SET_HUMIDITY].valueA ||
              liveHum < settings[SET_HUMIDITY].valueB);

  mcpSetGPBBit(GPB_BIT_LED_TEMP, tempFault);
  mcpSetGPBBit(GPB_BIT_LED_HUMID, humFault);

  digitalWrite(LED_STATUS_PIN,
               (tempFault || humFault) ? LOW : HIGH);
}

int currentMinutes() {
  DateTime now = rtc.now();
  return now.hour() * 60 + now.minute();
}

bool lightScheduleIsOn() {
  int nowMin = currentMinutes();
  int startMin = lightOnHour * 60 + lightOnMinute;
  int endMin   = lightOffHour * 60 + lightOffMinute;

  // Same START and END means disabled.
  if (startMin == endMin)
    return false;

  // Normal schedule, e.g. 09:00 -> 15:30.
  if (startMin < endMin)
    return (nowMin >= startMin && nowMin < endMin);

  // Overnight schedule, e.g. 22:00 -> 06:00.
  return (nowMin >= startMin || nowMin < endMin);
}

void updateRelayControl() {
  bool oldHeater = heaterOn;
  bool oldHumidifier = humidifierOn;
  bool oldLight = lightOn;

  if (!sensorValid) {
    // Never energize environmental relays before a valid BME280 reading.
    heaterOn = false;
    humidifierOn = false;
  } else {
    // SCHEMATIC: GPB4 -> Relay_Heater
    // Heater ON when temperature is BELOW 27 C by default.
    heaterOn = (liveTemp < settings[SET_TEMP].valueB);

    // SCHEMATIC: GPB6 -> Relay_Humidifier
    // Humidifier ON when humidity is BELOW 60% by default.
    // Also preserve the older v18 high-temperature condition:
    // temperature above Temp Max (30 C default) -> humidifier ON.
    humidifierOn =
        (liveHum < settings[SET_HUMIDITY].valueB) ||
        (liveTemp > settings[SET_TEMP].valueA);
  }

  // SCHEMATIC: GPB7 -> Relay_Light
  // Light is NOT a manual toggle. RTC START/END controls it.
  lightOn = lightScheduleIsOn();

  // Write the physical MCP23017 outputs.
  mcpSetGPBBit(GPB_BIT_RELAY_HEATER, heaterOn);       // GPB4
  mcpSetGPBBit(GPB_BIT_RELAY_FAN, false);             // GPB5 reserved
  mcpSetGPBBit(GPB_BIT_RELAY_HUMIDIFIER, humidifierOn); // GPB6
  mcpSetGPBBit(GPB_BIT_RELAY_LIGHT, lightOn);         // GPB7

  if (oldHeater != heaterOn)
    Serial.printf("[RELAY] Heater GPB4 -> %s\n", heaterOn ? "ON" : "OFF");

  if (oldHumidifier != humidifierOn)
    Serial.printf("[RELAY] Humidifier GPB6 -> %s\n",
                  humidifierOn ? "ON" : "OFF");

  if (oldLight != lightOn)
    Serial.printf("[RELAY] Light GPB7 -> %s\n",
                  lightOn ? "ON" : "OFF");
}

// ==================== LCD render helpers ====================
void printPadded(const String& s, uint8_t width) {
  String out = s;
  while (out.length() < width) out += ' ';
  if (out.length() > width) out = out.substring(0, width);
  lcd.print(out);
}

String fixedBlock(const String& content, int width) {
  String s = content;
  while ((int)s.length() < width) s += ' ';
  if ((int)s.length() > width) s = s.substring(0, width);
  return s;
}

String twoDig(int v) {
  char b[3];
  snprintf(b, sizeof(b), "%02d", v);
  return String(b);
}

void renderHome() {
  DateTime now = rtc.now();

  // Row 0: Date (left) + 12-hour time w/ AM PM (right)
  char dateBuf[11];
  snprintf(dateBuf, sizeof(dateBuf), "%02d-%02d-%04d", now.day(), now.month(), now.year());
  int hour12 = now.hour() % 12; if (hour12 == 0) hour12 = 12;
  char timeBuf[9];
  snprintf(timeBuf, sizeof(timeBuf), "%02d:%02d%s", hour12, now.minute(), now.hour() < 12 ? "AM" : "PM");
  String row0 = String(dateBuf);
  int gap = 20 - row0.length() - strlen(timeBuf);
  for (int i = 0; i < gap; i++) row0 += ' ';
  row0 += timeBuf;
  lcd.setCursor(0, 0);
  printPadded(row0, 20);

  // Row 1: live Temp / Humidity values
  String tempStr = (!sensorValid) ? "--.-C" : (String(liveTemp, 1) + "C");
  String humStr  = (!sensorValid) ? "--.-%" : (String(liveHum, 1) + "%");
  String row1 = "T:" + tempStr + " H:" + humStr;
  lcd.setCursor(0, 1);
  printPadded(row1, 20);

  // Row 2: relay status - Heater / Humidifier / Light
  String row2 = "HT:" + fixedBlock(heaterOn ? "ON" : "OFF", 3) +
                " HM:" + fixedBlock(humidifierOn ? "ON" : "OFF", 3) +
                " LT:" + fixedBlock(lightOn ? "ON" : "OFF", 3);
  lcd.setCursor(0, 2);
  printPadded(row2, 20);

  // Row 3: fault line, same style as the previous error line - blank
  // labels that only appear when that fault is active. Before the first
  // valid BME280 reading, show a plain waiting message instead.
  lcd.setCursor(0, 3);
  if (!sensorValid) {
    printPadded("SENSOR WAITING...", 20);
    return;
  }
  auto statusField = [](bool active, const char* label) -> String {
    String s = String(label);
    if (!active) { for (int i = 0; i < (int)s.length(); i++) s.setCharAt(i, ' '); }
    return s;
  };
  lcd.print(statusField(tempFault, "TEMP"));
  lcd.print("/");
  lcd.print(statusField(humFault, "HUMI"));
  printPadded("", 20 - 4 - 1 - 4); // pad remainder of the row
}

void renderMenuList() {
  if (menuCursor < menuTopRow) menuTopRow = menuCursor;
  if (menuCursor > menuTopRow + 2) menuTopRow = menuCursor - 2;
  lcd.setCursor(0, 0);
  printPadded("SETTINGS MENU", 20);
  for (int row = 0; row < 3; row++) {
    int idx = menuTopRow + row;
    lcd.setCursor(0, row + 1);
    if (idx < MENU_ITEM_COUNT) {
      printCursorCell(idx == menuCursor);
      const char* label = (idx == MENU_IDX_DATETIME) ? "Set Date/Time" : settings[idx].menuLabel;
      printPadded(label, 19);
    } else {
      printPadded("", 20);
    }
  }
}

void renderFieldLine(int row, const char* label, float value, const char* unit, bool isCursor, bool isEditing, bool intFormat) {
  lcd.setCursor(0, row);
  printCursorCell(isCursor);

  String valStr = intFormat ? String((int)value) : String(value, 1);
  String line;
  if (isCursor && isEditing) line = "[" + valStr + "]" + String(unit) + "   " + String(label);
  else line = String(label) + ": " + valStr + " " + String(unit);
  printPadded(line, 19);
}

void renderTwoFieldScreen(bool editing) {
  SettingItem& s = settings[activeSetting];
  lcd.setCursor(0, 0);
  printPadded(s.title, 20);
  renderFieldLine(1, s.labelA, s.valueA, s.unit, fieldCursor == 0, editing, s.intFormat);
  renderFieldLine(2, s.labelB, s.valueB, s.unit, fieldCursor == 1, editing, s.intFormat);
  lcd.setCursor(0, 3);
  printPadded(editing ? "UP/DN:Adjust EN:Save" : "UP/DN:Move   EN:Edit", 20);
}

void renderLightScheduleScreen(bool editing) {
  lcd.setCursor(0, 0);
  printPadded("LIGHT SCHEDULE", 20);

  lcd.setCursor(0, 1);
  printCursorCell(fieldCursor == 0);
  String startLine = "START: " + twoDig(lightOnHour) + ":" + twoDig(lightOnMinute);
  if (editing && fieldCursor == 0)
    startLine = "START:[" + twoDig(lightOnHour) + ":" + twoDig(lightOnMinute) + "]";
  printPadded(startLine, 19);

  lcd.setCursor(0, 2);
  printCursorCell(fieldCursor == 1);
  String endLine = "END  : " + twoDig(lightOffHour) + ":" + twoDig(lightOffMinute);
  if (editing && fieldCursor == 1)
    endLine = "END  :[" + twoDig(lightOffHour) + ":" + twoDig(lightOffMinute) + "]";
  printPadded(endLine, 19);

  lcd.setCursor(0, 3);
  printPadded(editing ? "UP/DN:+/-1min SAVE" : "UP/DN:Move EN:Edit", 20);
}

void renderDateTimeEdit() {
  lcd.setCursor(0, 0);
  printPadded("SET DATE / TIME", 20);

  String dayStr  = (dtFieldCursor == 2) ? ("[" + twoDig(dtDay) + "]") : twoDig(dtDay);
  String monStr  = (dtFieldCursor == 1) ? ("[" + twoDig(dtMonth) + "]") : twoDig(dtMonth);
  String yearStr = (dtFieldCursor == 0) ? ("[" + String(dtYear) + "]") : String(dtYear);
  String line1 = "Date:" + dayStr + "-" + monStr + "-" + yearStr;
  lcd.setCursor(0, 1);
  printPadded(line1, 20);

  String hourStr = (dtFieldCursor == 3) ? ("[" + twoDig(dtHour) + "]") : twoDig(dtHour);
  String minStr  = (dtFieldCursor == 4) ? ("[" + twoDig(dtMinute) + "]") : twoDig(dtMinute);
  String line2 = "Time:" + hourStr + ":" + minStr + " (24h)";
  lcd.setCursor(0, 2);
  printPadded(line2, 20);

  lcd.setCursor(0, 3);
  printPadded("UP/DN:Adjust EN:Next", 20);
}

// ==================== Validation ====================
void clampAndValidate(int idx) {
  SettingItem& s = settings[idx];
  if (s.valueA < s.minA) s.valueA = s.minA;
  if (s.valueA > s.maxA) s.valueA = s.maxA;
  if (s.valueB < s.minB) s.valueB = s.minB;
  if (s.valueB > s.maxB) s.valueB = s.maxB;
  // Keep Max >= Min ordering for Temp Control / Humidity.
  if (strcmp(s.labelA, "Max") == 0 && strcmp(s.labelB, "Min") == 0) {
    if (s.valueB >= s.valueA) s.valueB = s.valueA - s.step;
  }
}

// ==================== State transitions ====================
void enterHome() { appState = STATE_HOME; needsRedraw = true; }
void enterMenuList() { appState = STATE_MENU_LIST; needsRedraw = true; }
void enterScreenBrowse(int idx) {
  activeSetting = idx;
  SettingItem& s = settings[idx];
  fieldCursor = 0;
  appState = STATE_SCREEN_BROWSE;
  needsRedraw = true;
}

// ==================== Command handling ====================
void handleCommand(char cmd) {
  if (cmd == 's' && appState == STATE_HOME) {
    menuCursor = 0;
    enterMenuList();
    return;
  }

  switch (appState) {
    case STATE_HOME:
      break;

    case STATE_MENU_LIST:
      if (cmd == 'd') {
        menuCursor = (menuCursor + 1) % MENU_ITEM_COUNT;
        needsRedraw = true;
      }
      else if (cmd == 'u') {
        menuCursor = (menuCursor - 1 + MENU_ITEM_COUNT) % MENU_ITEM_COUNT;
        needsRedraw = true;
      }
      else if (cmd == 'e') {
        if (menuCursor == MENU_IDX_DATETIME)
          enterDateTimeEdit();
        else
          enterScreenBrowse(menuCursor);
      }
      else if (cmd == 'b') {
        enterHome();
      }
      break;

    case STATE_SCREEN_BROWSE: {
      if (cmd == 'd') {
        fieldCursor = (fieldCursor + 1) % 2;
        needsRedraw = true;
      }
      else if (cmd == 'u') {
        fieldCursor = (fieldCursor - 1 + 2) % 2;
        needsRedraw = true;
      }
      else if (cmd == 'e') {
        appState = STATE_SCREEN_EDIT;
        needsRedraw = true;
      }
      else if (cmd == 'b') {
        enterMenuList();
      }
      break;
    }

    case STATE_SCREEN_EDIT: {
      SettingItem& s = settings[activeSetting];

      if (s.type == TYPE_LIGHT_SCHEDULE) {
        // START and END are the two fields.
        // UP/DOWN changes the selected time by one minute.
        if (cmd == 'u') {
          if (fieldCursor == 0) {
            lightOnMinute++;
            if (lightOnMinute > 59) {
              lightOnMinute = 0;
              lightOnHour = (lightOnHour + 1) % 24;
            }
          } else {
            lightOffMinute++;
            if (lightOffMinute > 59) {
              lightOffMinute = 0;
              lightOffHour = (lightOffHour + 1) % 24;
            }
          }
          needsRedraw = true;
        }
        else if (cmd == 'd') {
          if (fieldCursor == 0) {
            lightOnMinute--;
            if (lightOnMinute < 0) {
              lightOnMinute = 59;
              lightOnHour = (lightOnHour + 23) % 24;
            }
          } else {
            lightOffMinute--;
            if (lightOffMinute < 0) {
              lightOffMinute = 59;
              lightOffHour = (lightOffHour + 23) % 24;
            }
          }
          needsRedraw = true;
        }
        else if (cmd == 'e') {
          saveSettingsToEEPROM();
          Serial.printf("[SETTING] Light START=%02d:%02d END=%02d:%02d\n",
                        lightOnHour, lightOnMinute,
                        lightOffHour, lightOffMinute);
          appState = STATE_SCREEN_BROWSE;
          needsRedraw = true;
        }
        else if (cmd == 'b') {
          appState = STATE_SCREEN_BROWSE;
          needsRedraw = true;
        }
      }
      else {
        float* target = (fieldCursor == 0) ? &s.valueA : &s.valueB;
        float lo = (fieldCursor == 0) ? s.minA : s.minB;
        float hi = (fieldCursor == 0) ? s.maxA : s.maxB;
        bool changed = false;

        if (cmd == 'u') {
          *target += s.step;
          changed = true;
        }
        else if (cmd == 'd') {
          *target -= s.step;
          changed = true;
        }
        else if (cmd == 'e') {
          clampAndValidate(activeSetting);
          saveSettingsToEEPROM();
          Serial.printf("[SETTING] %s saved: Max/A=%.1f Min/B=%.1f\n",
                        s.title, s.valueA, s.valueB);
          appState = STATE_SCREEN_BROWSE;
          needsRedraw = true;
        }
        else if (cmd == 'b') {
          appState = STATE_SCREEN_BROWSE;
          needsRedraw = true;
        }

        if (changed) {
          if (*target < lo) *target = lo;
          if (*target > hi) *target = hi;
          needsRedraw = true;
        }
      }
      break;
    }

    case STATE_DATETIME_EDIT:
      if (cmd == 'u') {
        adjustDateTimeField(+1);
        needsRedraw = true;
      }
      else if (cmd == 'd') {
        adjustDateTimeField(-1);
        needsRedraw = true;
      }
      else if (cmd == 'e') {
        if (dtFieldCursor < 4) {
          dtFieldCursor++;
          needsRedraw = true;
        }
        else {
          rtc.adjust(DateTime(dtYear, dtMonth, dtDay, dtHour, dtMinute, 0));
          Serial.printf("[RTC] Date/Time set to %04d-%02d-%02d %02d:%02d:00\n",
                        dtYear, dtMonth, dtDay, dtHour, dtMinute);
          appState = STATE_MENU_LIST;
          needsRedraw = true;
        }
      }
      else if (cmd == 'b') {
        appState = STATE_MENU_LIST;
        needsRedraw = true;
      }
      break;
  }
}

void readSerialCommands() {
  while (Serial.available() > 0) {
    char c = tolower(Serial.read());
    if (c == 'u' || c == 'd' || c == 'e' || c == 'b' || c == 's') {
      Serial.print("[SERIAL] Command: "); Serial.println(c);
      handleCommand(c);
    }
  }
}

// ==================== Physical buttons ====================
const uint16_t DEBOUNCE_MS     = 30;
const uint16_t REPEAT_START_MS = 500;
const uint16_t REPEAT_RATE_MS  = 150;

struct ButtonState {
  bool pressed = false, lastRaw = false;
  uint32_t lastChange = 0, pressStart = 0, lastRepeat = 0;
};
bool updateButton(ButtonState &b, bool rawPressed, uint32_t now);
bool checkRepeat(ButtonState &b, uint32_t now);

ButtonState btnMenu, btnUp, btnDown, btnEnter;

bool updateButton(ButtonState &b, bool rawPressed, uint32_t now) {
  bool clicked = false;
  if (rawPressed != b.lastRaw) { b.lastChange = now; b.lastRaw = rawPressed; }
  if (now - b.lastChange > DEBOUNCE_MS) {
    if (rawPressed && !b.pressed) { b.pressed = true; b.pressStart = now; }
    else if (!rawPressed && b.pressed) { b.pressed = false; clicked = true; }
  }
  return clicked;
}
bool checkRepeat(ButtonState &b, uint32_t now) {
  if (!b.pressed) return false;
  if (now - b.pressStart < REPEAT_START_MS) return false;
  if (now - b.lastRepeat >= REPEAT_RATE_MS) { b.lastRepeat = now; return true; }
  return false;
}

void readPhysicalButtons() {
  uint32_t now = millis();
  uint8_t raw = mcpReadButtonsRaw();
  bool rMenu  = !(raw & 0x01);
  bool rUp    = !(raw & 0x02);
  bool rDown  = !(raw & 0x04);
  bool rEnter = !(raw & 0x08);

  bool clickMenu  = updateButton(btnMenu,  rMenu,  now);
  bool clickUp    = updateButton(btnUp,    rUp,    now);
  bool clickDown  = updateButton(btnDown,  rDown,  now);
  bool clickEnter = updateButton(btnEnter, rEnter, now);

  if (clickMenu)  Serial.println("[BUTTON] MENU pressed");
  if (clickUp)    Serial.println("[BUTTON] UP pressed");
  if (clickDown)  Serial.println("[BUTTON] DOWN pressed");
  if (clickEnter) Serial.println("[BUTTON] ENTER pressed");

  bool repeatUp   = checkRepeat(btnUp,   now);
  bool repeatDown = checkRepeat(btnDown, now);

  if (clickUp)    handleCommand('u');
  if (clickDown)  handleCommand('d');
  if (repeatUp)   handleCommand('u');
  if (repeatDown) handleCommand('d');
  if (clickEnter) handleCommand('e');
  if (clickMenu)  { if (appState == STATE_HOME) handleCommand('s'); else handleCommand('b'); }
}

void updateCursorBlink() {
  bool hasCursor = (appState == STATE_MENU_LIST || appState == STATE_SCREEN_BROWSE ||
                     appState == STATE_SCREEN_EDIT || appState == STATE_DATETIME_EDIT);
  if (!hasCursor) return;
  if (millis() - lastBlinkToggle >= BLINK_INTERVAL_MS) {
    lastBlinkToggle = millis();
    cursorBlinkOn = !cursorBlinkOn;
    needsRedraw = true;
  }
}

// ==================== Setup / loop ====================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n\n=== Incubator Environmental Control (v19, BME280) boot ===");

  pinMode(MCP_RESET_PIN, OUTPUT);
  digitalWrite(MCP_RESET_PIN, HIGH);
  delay(10);

  pinMode(LED_STATUS_PIN, OUTPUT);

  Wire.begin(I2C1_SDA, I2C1_SCL);

  lcd.init();
  lcd.backlight();
  lcd.createChar(CURSOR_CHAR, cursorGlyph);
  mcpInit();

  if (!rtc.begin()) {
    Serial.println("[RTC] Not found! Check wiring/address - readings from rtc.now() will be unreliable.");
  } else if (rtc.lostPower()) {
    Serial.println("[RTC] Lost power (dead/missing backup battery?) - set the clock via the Settings menu (Set Date/Time).");
  }
  // Note: unlike earlier revisions, the clock is NOT force-set to compile
  // time here anymore, since v18 restores a proper "Set Date/Time" menu
  // screen - overwriting a user-set clock on every boot would fight that
  // feature. If the RTC has genuinely lost power, set it once from the menu.

  Wire.setClock(100000);
  detectSensor();

  loadSettingsFromEEPROM();

  // Safe startup state. updateRelayControl() will take over after
  // the first valid BME280 reading and RTC schedule evaluation.
  heaterOn = false;
  humidifierOn = false;
  lightOn = false;
  mcpSetGPBBit(GPB_BIT_RELAY_HEATER, false);
  mcpSetGPBBit(GPB_BIT_RELAY_FAN, false);
  mcpSetGPBBit(GPB_BIT_RELAY_HUMIDIFIER, false);
  mcpSetGPBBit(GPB_BIT_RELAY_LIGHT, false);

  Serial.printf("[LIGHT] START=%02d:%02d END=%02d:%02d\n",
                lightOnHour, lightOnMinute, lightOffHour, lightOffMinute);
  Serial.println("[BOOT] Setup complete.");
  enterHome();
}

void loop() {
  readPhysicalButtons();
  readSerialCommands();
  updateCursorBlink();

  // BME280 reads are slower/heavier than a button poll - do them on
  // their own 2s cadence (same interval the sensor code was bench-tested
  // with), separate from the faster relay/LED refresh below.
  static unsigned long lastSensorRead = 0;
  if (millis() - lastSensorRead >= 2000) {
    lastSensorRead = millis();
    updateSensor();
  }

  // Relay/LED outputs re-evaluate every 500ms using the latest known
  // readings, independent of how often the sensor itself refreshes.
  static unsigned long lastRelayUpdate = 0;
  if (millis() - lastRelayUpdate >= 500) {
    lastRelayUpdate = millis();
    updateRelayControl();
  }

  // Keep the on-screen clock ticking every second even between sensor
  // reads, same as v18 did.
  static unsigned long lastClockTick = 0;
  if (millis() - lastClockTick >= 1000) {
    lastClockTick = millis();
    if (appState == STATE_HOME) needsRedraw = true;
  }

  if (needsRedraw) {
    switch (appState) {
      case STATE_HOME:          renderHome();          break;
      case STATE_MENU_LIST:     renderMenuList();      break;
      case STATE_SCREEN_BROWSE:
        if (settings[activeSetting].type == TYPE_LIGHT_SCHEDULE)
          renderLightScheduleScreen(false);
        else
          renderTwoFieldScreen(false);
        break;

      case STATE_SCREEN_EDIT:
        if (settings[activeSetting].type == TYPE_LIGHT_SCHEDULE)
          renderLightScheduleScreen(true);
        else
          renderTwoFieldScreen(true);
        break;
      case STATE_DATETIME_EDIT: renderDateTimeEdit();  break;
    }
    needsRedraw = false;
  }
}
