// =============================================================================
// GripSwitch – Minor + Lenkjoystick
// =============================================================================
// Griff:    Minor (2 Taster: Pin 4, Pin 5)
// Unterbau: Lenkjoystick (1x AS5600, X-Achse)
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
// Kalibrierung starten: beide Tasten (CAL_BTN_A + CAL_BTN_B) halten
// =============================================================================
#define CAL_BTN_A  BUTTON_1_PIN
#define CAL_BTN_B  BUTTON_2_PIN
// =============================================================================

// =============================================================================
// === GRIP-SPECIFIC: HID CONFIGURATION ===
// Letzte Button-Nummer ist immer der Kalibrierungs-Indikator (virtuell)
// =============================================================================
#define HID_BUTTON_COUNT  3   // 2 physische + 1 Kalibrierungs-Indikator
#define CAL_INDICATOR_BTN 2   // 0-basierter Index des Indikator-Buttons
// =============================================================================

// --- AS5600 ---
#define AS5600_ADDR         0x36
#define AS5600_RAW_ANGLE_H  0x0C  // High-Byte RAW ANGLE Register

// --- Filter ---
#define FILTER_SIZE 8

// --- EEPROM ---
#define EEPROM_FLAG_ADDR    0     // 1 Byte  – Validierungs-Flag
#define EEPROM_CENTER_ADDR  1     // 2 Bytes – centerAngle
#define EEPROM_MIN_ADDR     3     // 2 Bytes – minAngle
#define EEPROM_MAX_ADDR     5     // 2 Bytes – maxAngle
#define EEPROM_VALID_FLAG   0xAB

// --- Kalibrierung Timings ---
#define CAL_ACTIVATE_MS   10000  // 10 Sek. halten zum Aktivieren
#define CAL_CENTER_MS      5000  //  5 Sek. Mittelposition ermitteln
#define CAL_STOP_MS        5000  //  5 Sek. halten zum Beenden

// --- HID Joystick ---
Joystick_ Joystick(
  JOYSTICK_DEFAULT_REPORT_ID,
  JOYSTICK_TYPE_JOYSTICK,
  HID_BUTTON_COUNT,   // Buttons
  0,                  // Hat Switches
  true,               // X-Achse
  false, false,       // Y, Z
  false, false, false,// Rx, Ry, Rz
  false, false,       // Rudder, Throttle
  false, false, false // Accelerator, Brake, Steering
);

// --- Globale Variablen ---
int16_t centerAngle = 2048;
int16_t minAngle    = 0;
int16_t maxAngle    = 4095;

int filterBuffer[FILTER_SIZE];
int filterIndex = 0;
long filterSum  = 0;

// =============================================================================
// AS5600 lesen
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
  return centerAngle; // Fallback bei I2C-Fehler
}

// =============================================================================
// Moving Average Filter
// =============================================================================
int readFiltered() {
  int raw = readAS5600();
  filterSum -= filterBuffer[filterIndex];
  filterBuffer[filterIndex] = raw;
  filterSum += raw;
  filterIndex = (filterIndex + 1) % FILTER_SIZE;
  return (int)(filterSum / FILTER_SIZE);
}

void initFilter(int initialValue) {
  for (int i = 0; i < FILTER_SIZE; i++) {
    filterBuffer[i] = initialValue;
  }
  filterSum  = (long)initialValue * FILTER_SIZE;
  filterIndex = 0;
}

// =============================================================================
// EEPROM
// =============================================================================
void loadCalibration() {
  if (EEPROM.read(EEPROM_FLAG_ADDR) == EEPROM_VALID_FLAG) {
    EEPROM.get(EEPROM_CENTER_ADDR, centerAngle);
    EEPROM.get(EEPROM_MIN_ADDR,    minAngle);
    EEPROM.get(EEPROM_MAX_ADDR,    maxAngle);
  }
}

void saveCalibration() {
  EEPROM.put(EEPROM_CENTER_ADDR, centerAngle);
  EEPROM.put(EEPROM_MIN_ADDR,    minAngle);
  EEPROM.put(EEPROM_MAX_ADDR,    maxAngle);
  EEPROM.write(EEPROM_FLAG_ADDR, EEPROM_VALID_FLAG);
}

// =============================================================================
// Achsen-Mapping: zweistufig mit Mittelpunkt
// =============================================================================
int32_t mapAxis(int angle) {
  if (angle <= centerAngle) {
    // Linke Seite: minAngle → centerAngle = -32767 → 0
    if (centerAngle == minAngle) return 0;
    return map((long)angle, minAngle, centerAngle, -32767, 0);
  } else {
    // Rechte Seite: centerAngle → maxAngle = 0 → +32767
    if (maxAngle == centerAngle) return 0;
    return map((long)angle, centerAngle, maxAngle, 0, 32767);
  }
}

// =============================================================================
// Beide Kalibrierungs-Taster gedrückt?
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
// Kalibrierungsmodus
//
// Blinkmuster:
//   Schnell (200ms)     = 2-Sek. Wartezeit nach Loslassen der Tasten
//   Langsam (500ms)     = Phase 1: Griff neutral halten
//   Dauerhaft AN        = Phase 2: Griff frei bewegen
//   Sehr schnell (100ms)= Bestätigung: Werte gespeichert
// =============================================================================
void runCalibration() {
  // Indikator sofort AN = Kalibriermodus aktiv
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

  // --- Phase 1: Mittelposition (5 Sekunden) ---
  // Langsames Blinken (500ms) = "Griff neutral halten"
  long sum    = 0;
  int samples = 0;
  unsigned long phaseStart = millis();

  while (millis() - phaseStart < CAL_CENTER_MS) {
    blinkIndicator(500);
    sum += readAS5600();
    samples++;
    delay(10);
  }
  centerAngle = (int16_t)(sum / samples);
  minAngle    = centerAngle;
  maxAngle    = centerAngle;

  // --- Phase 2: Min/Max automatisch erkennen ---
  // Indikator dauerhaft AN = "Jetzt bewegen!"
  Joystick.setButton(CAL_INDICATOR_BTN, 1);
  Joystick.sendState();

  unsigned long holdStart = 0;
  bool holding = false;

  while (true) {
    int raw = readAS5600();
    if (raw < minAngle) minAngle = raw;
    if (raw > maxAngle) maxAngle = raw;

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
  initFilter(readAS5600());

  // Bestätigung: sehr schnelles Blinken (100ms) für 1 Sekunde
  unsigned long confirmStart = millis();
  while (millis() - confirmStart < 1000) {
    blinkIndicator(100);
    delay(10);
  }

  // Indikator aus, Tasten loslassen abwarten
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

  // Joystick initialisieren (autoSendState = false, manuell senden)
  Joystick.begin(false);
  Joystick.setXAxisRange(-32767, 32767);

  // Kalibrierung aus EEPROM laden
  loadCalibration();

  // Filter initialisieren
  initFilter(readAS5600());

  // Auf Kalibrier-Aktivierung prüfen (beide Taster beim Start + 10 Sek.)
  if (calButtonsHeld()) {
    unsigned long holdStart = millis();
    bool activated = false;
    while (calButtonsHeld()) {
      if (millis() - holdStart >= CAL_ACTIVATE_MS) {
        activated = true;
        break;
      }
      delay(10);
    }
    if (activated) {
      runCalibration();
    }
  }
}

// =============================================================================
// Hauptschleife
// =============================================================================
void loop() {
  // Kalibrierung jederzeit aktivierbar (10 Sek. halten)
  static unsigned long calHoldStart = 0;
  static bool calHolding = false;

  if (calButtonsHeld()) {
    if (!calHolding) {
      calHolding   = true;
      calHoldStart = millis();
    } else if (millis() - calHoldStart >= CAL_ACTIVATE_MS) {
      runCalibration();
      calHolding = false;
    }
  } else {
    calHolding = false;
  }

  // Achse einlesen und mappen
  int angle    = readFiltered();
  int32_t axis = constrain(mapAxis(angle), -32767, 32767);
  Joystick.setXAxis((int)axis);

  // Physische Taster
  Joystick.setButton(0, digitalRead(BUTTON_1_PIN) == LOW ? 1 : 0);
  Joystick.setButton(1, digitalRead(BUTTON_2_PIN) == LOW ? 1 : 0);

  // Kalibrierungs-Indikator immer aus im Normalbetrieb
  Joystick.setButton(CAL_INDICATOR_BTN, 0);

  Joystick.sendState();
  delay(10); // ~100 Hz
}
