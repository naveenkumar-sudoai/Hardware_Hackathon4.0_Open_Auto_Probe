#include <Arduino.h>

// One entry per servo. Add more GPIO numbers here to drive more servos.
// On an ESP32-C3 avoid GPIO 2, 8, 9 (boot pins) and 18, 19 (USB).
constexpr int SERVO_PINS[] = {0, 1};
constexpr int SERVO_COUNT = sizeof(SERVO_PINS) / sizeof(SERVO_PINS[0]);

constexpr int SERVO_FREQUENCY_HZ = 50;
// ESP32-C3 LEDC timers are at most 14 bits wide. Asking for 16 makes ledcAttach() fail.
constexpr int SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_DUTY_MAX = (1UL << SERVO_RESOLUTION_BITS) - 1;

// Pulse range. 600-2400 us is roughly 160 degrees on an MG995.
// WARNING: bare-servo bench test only. Do NOT run it with the arm links fitted:
// the sweep drives past the arm's travel, the servo stalls and strips its gears.
// Narrow the range (e.g. 1000-2000) if an arm is fitted.
constexpr int SERVO_MIN_PULSE_US = 600;
constexpr int SERVO_MAX_PULSE_US = 2400;
constexpr int SERVO_MID_PULSE_US = (SERVO_MIN_PULSE_US + SERVO_MAX_PULSE_US) / 2;

// The servo reads one pulse every 20 ms, so send one new position per pulse.
// Each step must be clearly larger than the MG995's dead band (about 5-10 us),
// otherwise it ignores some steps and then jumps, which looks jerky.
// 20 us per 20 ms is about 90 degrees per second. Do not go below about 12.
constexpr int STEP_US = 20;
constexpr uint32_t FRAME_MS = 20;

// Set true to make the second servo turn the opposite way to the first.
constexpr bool MIRROR_SECOND_SERVO = false;

void setServoPulse(int servo, int pulseMicros) {
  if (servo < 0 || servo >= SERVO_COUNT) {
    return;
  }
  pulseMicros = constrain(pulseMicros, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  const uint32_t duty =
      ((uint32_t)pulseMicros * SERVO_DUTY_MAX + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
  ledcWrite(SERVO_PINS[servo], duty);
}

// Kept for later use: 0-180 maps onto the pulse range above.
void setServoAngle(int servo, int angle) {
  setServoPulse(servo,
                map(constrain(angle, 0, 180), 0, 180, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US));
}

// Send one pulse width to every servo (the second one mirrored if enabled).
void setAllServos(int pulseMicros) {
  for (int i = 0; i < SERVO_COUNT; i++) {
    const bool mirrored = MIRROR_SECOND_SERVO && i == 1;
    setServoPulse(i, mirrored ? SERVO_MIN_PULSE_US + SERVO_MAX_PULSE_US - pulseMicros
                              : pulseMicros);
  }
}

// Move all servos from one pulse width to another at a steady rate,
// one step per servo frame.
void sweep(int fromUs, int toUs) {
  const int dir = (toUs >= fromUs) ? 1 : -1;
  uint32_t next = millis();
  for (int us = fromUs; (toUs - us) * dir > 0; us += dir * STEP_US) {
    setAllServos(us);
    next += FRAME_MS;
    while ((int32_t)(millis() - next) < 0) {
      delay(1);
    }
  }
  setAllServos(toUs);
}

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < SERVO_COUNT; i++) {
    if (!ledcAttach(SERVO_PINS[i], SERVO_FREQUENCY_HZ, SERVO_RESOLUTION_BITS)) {
      Serial.printf("Failed to attach PWM to GPIO %d\n", SERVO_PINS[i]);
      while (true) {
        delay(1000);
      }
    }
    // Centre each servo as it is attached, half a second apart,
    // so they do not all draw their start-up current at once.
    setServoPulse(i, SERVO_MID_PULSE_US);
    Serial.printf("Servo %d attached on GPIO %d\n", i, SERVO_PINS[i]);
    delay(500);
  }

  Serial.println("Sweeping servos.");
  delay(500);
  sweep(SERVO_MID_PULSE_US, SERVO_MIN_PULSE_US);
}

void loop() {
  sweep(SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  delay(300);
  sweep(SERVO_MAX_PULSE_US, SERVO_MIN_PULSE_US);
  delay(300);
}
