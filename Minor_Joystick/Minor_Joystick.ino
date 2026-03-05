// =============================================================================
// GripSwitch – Minor + Joystick/Fahrhebel
// =============================================================================
// Griff:    Minor (2 Taster: Pin 4, Pin 5)
// Unterbau: Joystick/Fahrhebel (2x AS5600 via TCA9548A I2C-Multiplexer)
//           X-Achse: Multiplexer-Kanal 0
//           Y-Achse: Multiplexer-Kanal 1
// Board:    Arduino Pro Micro (ATmega32U4)
// Library:  M.Heironimus Joystick Library
// =============================================================================

#include <Wire.h>
#include <EEPROM.h>
#include <Joystick.h>

// =============================================================================
// === GRIP-SPECIFIC: BUTTON PINS ===
// =============================================================================
#define BUTTON_1_PIN  4
#define BUTTON_2_PIN  5
// =============================================================================

// =============================================================================
// === GRIP-SPECIFIC: CALIBRATION TRIGGER BUTTONS ===
// =============================================================================
#define CAL_BTN_A  BUTTON_1_PIN
#define CAL_BTN_B  BUTTON_2_PIN
// =============================================================================

// =============================================================================
// === GRIP-SPECIFIC: HID CONFIGURATION ===
// =============================================================================
#define HID_BUTTON_COUNT  3   // 2 physische + 1 Kalibrierungs-Indikator
#define CAL_INDICATOR_BTN 2
// =============================================================================

// --- AS5600 ---
#define AS5600_ADDR         0x36
#define AS5600_RAW_ANGLE_H  0x0C

// --- I2C Multiplexer (TCA9548A) ---
#define MUX_ADDR   0x70   // Standard-Adresse TCA9548A (alle Adresspins auf GND)
#define MUX_CH_X   0      // AS5600 für X-Achse an Kanal 0
#define MUX_CH_Y   1      // AS5600 für Y-Achse an Kanal 1

// --- Filter ---
#define FILTER_SIZE 8

// --- EEPROM (2 Achsen: X und Y, jeweils center/min/max) ---
#define EEPROM_FLAG_ADDR   0     // 1 Byte
#define EEPROM_X_CENTER    1     // 2 Bytes
#define EEPROM_X_MIN       3     // 2 Bytes
#define EEPROM_X_MAX       5     // 2 Bytes
#define EEPROM_Y_CENTER    7     // 2 Bytes
#define EEPROM_Y_MIN       9     // 2 Bytes
#define EEPROM_Y_MAX       11    // 2 Bytes
#define EEPROM_VALID_FLAG  0xAB  // Gesamt: 13 Bytes

// --- Kalibrierung Timings ---
#define CAL_ACTIVATE_MS  10000
#define CAL_CENTER_MS     5000
#define CAL_STOP_MS       5000

// --- HID Joystick (X + Y Achsen) ---
Joystick_ Joystick(
  JOYSTICK_DEFAULT_REPORT_ID,
  JOYSTICK_TYPE_JOYSTICK,
  HID_BUTTON_COUNT,    // Buttons
  0,                   // Hat Switches
  true,  true,  false, // X, Y, Z
  false, false, false, // Rx, Ry, Rz
  false, false,        // Rudder, Throttle
  false, false, false  // Accelerator, Brake, Steering
);

// --- Kalibrierungswerte X ---
int16_t xCenter = 2048;
int16_t xMin    = 0;
int16_t xMax    = 4095;

// --- Kalibrierungswerte Y ---
int16_t yCenter = 2048;
int16_t yMin    = 0;
int16_t yMax    = 4095;

// --- Filter X ---
int xFilterBuffer[FILTER_SIZE];
int xFilterIndex = 0;
long xFilterSum  = 0;

// --- Filter Y ---
int yFilterBuffer[FILTER_SIZE];
int yFilterIndex = 0;
long yFilterSum  = 0;

// =============================================================================
// I2C Multiplexer: Kanal auswählen
// =============================================================================
void selectMuxChannel(uint8_t channel) {
  Wire.beginTransmission(MUX_ADDR);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

// =============================================================================
// AS5600 lesen (aktiver Multiplexer-Kanal muss vorher gesetzt sein)
// =============================================================================
int readAS5600() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(AS5600_RAW_ANGLE_H);
  Wire.endTransmission(false);
  Wire.requestFrom(AS5600_ADDR, 2);
  if (Wire.available() >= 2) {
    int high = Wire.read();
    int low  = Wire.read();
    return ((high & 0x0F) << 8) | low;
  }
  return 2048; // Fallback
}

// =============================================================================
// Gefilterte Achswerte lesen
// =============================================================================
int readFilteredX() {
  selectMuxChannel(MUX_CH_X);
  int raw = readAS5600();
  xFilterSum -= xFilterBuffer[xFilterIndex];
  xFilterBuffer[xFilterIndex] = raw;
  xFilterSum += raw;
  xFilterIndex = (xFilterIndex + 1) % FILTER_SIZE;
  return (int)(xFilterSum / FILTER_SIZE);
}

int readFilteredY() {
  selectMuxChannel(MUX_CH_Y);
  int raw = readAS5600();
  yFilterSum -= yFilterBuffer[yFilterIndex];
  yFilterBuffer[yFilterIndex] = raw;
  yFilterSum += raw;
  yFilterIndex = (yFilterIndex + 1) % FILTER_SIZE;
  return (int)(yFilterSum / FILTER_SIZE);
}

void initFilters() {
  selectMuxChannel(MUX_CH_X);
  int initX = readAS5600();
  for (int i = 0; i < FILTER_SIZE; i++) xFilterBuffer[i] = initX;
  xFilterSum   = (long)initX * FILTER_SIZE;
  xFilterIndex = 0;

  selectMuxChannel(MUX_CH_Y);
  int initY = readAS5600();
  for (int i = 0; i < FILTER_SIZE; i++) yFilterBuffer[i] = initY;
  yFilterSum   = (long)initY * FILTER_SIZE;
  yFilterIndex = 0;
}

// =============================================================================
// EEPROM
// =============================================================================
void loadCalibration() {
  if (EEPROM.read(EEPROM_FLAG_ADDR) == EEPROM_VALID_FLAG) {
    EEPROM.get(EEPROM_X_CENTER, xCenter);
    EEPROM.get(EEPROM_X_MIN,    xMin);
    EEPROM.get(EEPROM_X_MAX,    xMax);
    EEPROM.get(EEPROM_Y_CENTER, yCenter);
    EEPROM.get(EEPROM_Y_MIN,    yMin);
    EEPROM.get(EEPROM_Y_MAX,    yMax);
  }
}

void saveCalibration() {
  EEPROM.put(EEPROM_X_CENTER, xCenter);
  EEPROM.put(EEPROM_X_MIN,    xMin);
  EEPROM.put(EEPROM_X_MAX,    xMax);
  EEPROM.put(EEPROM_Y_CENTER, yCenter);
  EEPROM.put(EEPROM_Y_MIN,    yMin);
  EEPROM.put(EEPROM_Y_MAX,    yMax);
  EEPROM.write(EEPROM_FLAG_ADDR, EEPROM_VALID_FLAG);
}

// =============================================================================
// Achsen-Mapping: zweistufig mit Mittelpunkt (für X und Y identisch)
// =============================================================================
int32_t mapAxis(int angle, int16_t center, int16_t minA, int16_t maxA) {
  if (angle <= center) {
    if (center == minA) return 0;
    return map((long)angle, minA, center, -32767, 0);
  } else {
    if (maxA == center) return 0;
    return map((long)angle, center, maxA, 0, 32767);
  }
}

// =============================================================================
// Kalibrierungs-Tasten
// =============================================================================
bool calButtonsHeld() {
  return (digitalRead(CAL_BTN_A) == LOW && digitalRead(CAL_BTN_B) == LOW);
}

// =============================================================================
// Hilfsfunktion: Kalibrierungs-Indikator blinken lassen
// intervalMs = Halbperiode (z.B. 100 = 5Hz, 500 = 1Hz)
// =============================================================================
void blinkIndicator(unsigned long intervalMs) {
  bool on = ((millis() / intervalMs) % 2 == 0);
  Joystick.setButton(CAL_INDICATOR_BTN, on ? 1 : 0);
  Joystick.sendState();
}

// =============================================================================
// Kalibrierungsmodus (2 Achsen: X und Y gleichzeitig)
//
// Blinkmuster:
//   Schnell (200ms)     = 2-Sek. Wartezeit nach Loslassen der Tasten
//   Langsam (500ms)     = Phase 1: Joystick in Mittelstellung halten
//   Dauerhaft AN        = Phase 2: Joystick in alle Richtungen bewegen
//   Sehr schnell (100ms)= Bestätigung: Werte gespeichert
// =============================================================================
void runCalibration() {
  Joystick.setButton(CAL_INDICATOR_BTN, 1);
  Joystick.sendState();

  // Tasten loslassen abwarten
  while (calButtonsHeld()) delay(10);

  // 2 Sekunden Wartezeit – schnelles Blinken (200ms)
  unsigned long waitStart = millis();
  while (millis() - waitStart < 2000) {
    blinkIndicator(200);
    delay(10);
  }

  // --- Phase 1: Mittelposition X + Y (5 Sekunden) ---
  // Langsames Blinken (500ms) = "Joystick in Mittelstellung halten"
  long xSum = 0, ySum = 0;
  int  samples = 0;
  unsigned long phaseStart = millis();

  while (millis() - phaseStart < CAL_CENTER_MS) {
    blinkIndicator(500);
    selectMuxChannel(MUX_CH_X);
    xSum += readAS5600();
    selectMuxChannel(MUX_CH_Y);
    ySum += readAS5600();
    samples++;
    delay(10);
  }
  xCenter = (int16_t)(xSum / samples);
  yCenter = (int16_t)(ySum / samples);
  xMin = xCenter; xMax = xCenter;
  yMin = yCenter; yMax = yCenter;

  // --- Phase 2: Min/Max X + Y automatisch erkennen ---
  // Indikator dauerhaft AN = "Jetzt in alle Richtungen bewegen!"
  Joystick.setButton(CAL_INDICATOR_BTN, 1);
  Joystick.sendState();

  unsigned long holdStart = 0;
  bool holding = false;

  while (true) {
    selectMuxChannel(MUX_CH_X);
    int rawX = readAS5600();
    if (rawX < xMin) xMin = rawX;
    if (rawX > xMax) xMax = rawX;

    selectMuxChannel(MUX_CH_Y);
    int rawY = readAS5600();
    if (rawY < yMin) yMin = rawY;
    if (rawY > yMax) yMax = rawY;

    // Stop: beide Tasten 5 Sek. halten
    if (calButtonsHeld()) {
      if (!holding) { holding = true; holdStart = millis(); }
      else if (millis() - holdStart >= CAL_STOP_MS) break;
    } else {
      holding = false;
    }

    Joystick.sendState();
    delay(10);
  }

  // Werte speichern
  saveCalibration();
  initFilters();

  // Bestätigung: sehr schnelles Blinken (100ms) für 1 Sekunde
  unsigned long confirmStart = millis();
  while (millis() - confirmStart < 1000) {
    blinkIndicator(100);
    delay(10);
  }

  Joystick.setButton(CAL_INDICATOR_BTN, 0);
  Joystick.sendState();
  while (calButtonsHeld()) delay(10);
}

// =============================================================================
// Setup
// =============================================================================
void setup() {
  Wire.begin();

  pinMode(BUTTON_1_PIN, INPUT_PULLUP);
  pinMode(BUTTON_2_PIN, INPUT_PULLUP);

  Joystick.begin(false);
  Joystick.setXAxisRange(-32767, 32767);
  Joystick.setYAxisRange(-32767, 32767);

  loadCalibration();
  initFilters();

  // Kalibrier-Check beim Start (10 Sek. halten)
  if (calButtonsHeld()) {
    unsigned long holdStart = millis();
    bool activated = false;
    while (calButtonsHeld()) {
      if (millis() - holdStart >= CAL_ACTIVATE_MS) { activated = true; break; }
      delay(10);
    }
    if (activated) runCalibration();
  }
}

// =============================================================================
// Hauptschleife
// =============================================================================
void loop() {
  // Kalibrierung jederzeit aktivierbar
  static unsigned long calHoldStart = 0;
  static bool calHolding = false;

  if (calButtonsHeld()) {
    if (!calHolding) { calHolding = true; calHoldStart = millis(); }
    else if (millis() - calHoldStart >= CAL_ACTIVATE_MS) {
      runCalibration();
      calHolding = false;
    }
  } else {
    calHolding = false;
  }

  // Achsen einlesen und mappen
  int xAngle = readFilteredX();
  int yAngle = readFilteredY();

  int32_t xAxis = constrain(mapAxis(xAngle, xCenter, xMin, xMax), -32767, 32767);
  int32_t yAxis = constrain(mapAxis(yAngle, yCenter, yMin, yMax), -32767, 32767);

  Joystick.setXAxis((int)xAxis);
  Joystick.setYAxis((int)yAxis);

  // Physische Taster
  Joystick.setButton(0, digitalRead(BUTTON_1_PIN) == LOW ? 1 : 0);
  Joystick.setButton(1, digitalRead(BUTTON_2_PIN) == LOW ? 1 : 0);
  Joystick.setButton(CAL_INDICATOR_BTN, 0);

  Joystick.sendState();
  delay(10); // ~100 Hz
}
