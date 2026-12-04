/*
  Arduino Nano + relay (CH1) -> 12V 5A solenoid
  Keyboard control via Serial (115200 baud):

    w  -> solenoid ON (stays on, auto-off after MAX_ON_MS for safety)
    s  -> solenoid OFF
    d  -> quick tap: ON just long enough to reach full stroke (STROKE_MS), then OFF

  Wiring:
    Nano 5V -> Relay VCC, Nano GND -> Relay GND, Nano D2 -> Relay IN1
    PSU +12V -> COM1 (middle screw)
    NO1 (check with multimeter!) -> Solenoid +
    Solenoid - -> PSU -V
    Diode 1N5408 across solenoid, stripe (cathode) to +
*/
#include <Arduino.h>

const uint8_t RELAY_PIN = 2;

// Most of these modules are active-LOW (LOW = relay ON).
// If it works backwards, swap these two.
const uint8_t RELAY_ON = LOW;
const uint8_t RELAY_OFF = HIGH;

// ---- Tune these ----
// Time for the plunger to reach full stroke on 'd'.
// Relay needs ~10 ms to close + solenoid travel time.
// Start at 100 ms; lower it until the stroke is no longer full, then add ~20 ms.
const unsigned long STROKE_MS = 100;

// Minimum OFF time after a tap so the plunger can return before the next one
const unsigned long RELEASE_MS = 80;

// Safety auto-off for 'w' (5A solenoids heat up fast). 0 = disabled.
const unsigned long MAX_ON_MS = 5000;

enum Mode { OFF, ON_HOLD, ON_TAP };
Mode mode = OFF;
unsigned long onSince = 0;
unsigned long offSince = 0;

void relayOn()
{
  digitalWrite(RELAY_PIN, RELAY_ON);
  onSince = millis();
}
void relayOff()
{
  digitalWrite(RELAY_PIN, RELAY_OFF);
  offSince = millis();
  mode = OFF;
}

void cmdOn()
{
  if (mode == OFF) relayOn();
  mode = ON_HOLD;  // also turns a running tap into a hold
  Serial.println(F("W: ON"));
}

void cmdOff()
{
  relayOff();
  Serial.println(F("S: OFF"));
}

void cmdTap()
{
  if (mode != OFF) {  // already on -> ignore
    Serial.println(F("D: ignored (already ON, press s first)"));
    return;
  }
  if (millis() - offSince < RELEASE_MS) {  // plunger still returning
    Serial.println(F("D: too fast, wait"));
    return;
  }
  relayOn();
  mode = ON_TAP;
  Serial.println(F("D: TAP"));
}

void update()
{
  if (mode == OFF) return;
  unsigned long t = millis() - onSince;
  if (mode == ON_TAP && t >= STROKE_MS) {
    relayOff();
  } else if (mode == ON_HOLD && MAX_ON_MS > 0 && t >= MAX_ON_MS) {
    relayOff();
    Serial.println(F("! Auto-off (MAX_ON_MS)"));
  }
}

void setup()
{
  digitalWrite(RELAY_PIN, RELAY_OFF);  // OFF level before becoming output
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);
  offSince = millis();

  Serial.begin(115200);
  Serial.println(F("w = ON | s = OFF | d = tap (full stroke then off)"));
}

void loop()
{
  while (Serial.available()) {
    char c = Serial.read();
    switch (c) {
      case 'w':
      case 'W':
        cmdOn();
        break;
      case 's':
      case 'S':
        cmdOff();
        break;
      case 'd':
      case 'D':
        cmdTap();
        break;
      default:
        break;  // ignore Enter / other keys
    }
  }
  update();
}