// RDS3115 servo on a Teensy 4.1, driven from the keyboard over USB serial.
//
//   w : sweep 60 deg -> 0 deg
//   s : sweep  0 deg -> 60 deg
//
// Open the monitor (`pio device monitor`) and press the keys; no Enter needed,
// the monitor sends each key as it is typed. A key pressed during a sweep
// turns the servo round from wherever it is.
//
// Wiring, Teensy 4.1:
//   pin 2    -> servo signal (orange / yellow)
//   GND      -> servo GND (brown / black) AND the servo supply's GND
//   servo +  -> (red) its own 5-7.2 V supply, NOT the Teensy's 5 V / 3.3 V pins:
//               an RDS3115 can draw 2-3 A when it stalls.
// The Teensy's 3.3 V signal is enough for the RDS3115.
//
// Angles are the servo's own: 0 deg = SERVO_MIN_US, one end of its travel.
//
// The pulse comes from the hardware PWM timer (FlexPWM on pin 2), not the
// Servo library. That library times the pulse in an interrupt, and USB and other
// interrupts move its edges by a few us. The RDS3115 is a digital servo with a
// ~3 us deadband, so it chases that jitter and twitches even while holding still.
#include <Arduino.h>

#define SERVO_PIN        2        // must be a PWM pin
#define PWM_HZ           50       // servo frame rate: one pulse every 20 ms
#define PWM_BITS         16       // duty resolution (~0.3 us per step at 50 Hz)
#define SERVO_MIN_US     500      // pulse for 0 deg
#define SERVO_MAX_US     2500     // pulse for SERVO_RANGE_DEG
#define SERVO_RANGE_DEG  180.0f   // 180 for the RDS3115 180-deg version, 270 for the 270-deg one
#define ANGLE_W          0.0f     // where "w" sends it
#define ANGLE_S          60.0f    // where "s" sends it
#define SWEEP_DEG_PER_S  60.0f    // sweep speed: 60 deg in 1 s. 0 = jump at the servo's own speed
#define STEP_MS          20       // one step per servo frame (50 Hz)

static float angle  = ANGLE_S;    // starts at 60 deg, so the first "w" goes 60 -> 0
static float target = ANGLE_S;
static bool moving = false;
static elapsedMillis since_step;

static void write_angle(float deg) {
  float us = SERVO_MIN_US + deg / SERVO_RANGE_DEG * (SERVO_MAX_US - SERVO_MIN_US);
  us = constrain(us, SERVO_MIN_US, SERVO_MAX_US);
  // Pulse width as a fraction of the 20 ms period, in PWM_BITS counts.
  uint32_t duty = (uint32_t)(us * PWM_HZ * (float)(1UL << PWM_BITS) / 1e6f + 0.5f);
  analogWrite(SERVO_PIN, duty);
}

void setup() {
  Serial.begin(115200);                       // USB: the rate is ignored
  analogWriteResolution(PWM_BITS);
  analogWriteFrequency(SERVO_PIN, PWM_HZ);
  write_angle(angle);                         // the first pulse is already 60 deg
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'w' || c == 'W')      target = ANGLE_W;
    else if (c == 's' || c == 'S') target = ANGLE_S;
    else continue;
    moving = true;
    Serial.printf("%c: %.0f -> %.0f deg\r\n", tolower(c), angle, target);
  }

  if (since_step < STEP_MS) return;
  since_step = 0;
  if (!moving) return;

  float max_step = SWEEP_DEG_PER_S * STEP_MS / 1000.0f;
  float err = target - angle;
  if (SWEEP_DEG_PER_S <= 0 || fabsf(err) <= max_step) {
    angle = target;
    moving = false;
    Serial.printf("at %.0f deg\r\n", angle);
  } else {
    angle += (err > 0) ? max_step : -max_step;
  }
  write_angle(angle);
}
