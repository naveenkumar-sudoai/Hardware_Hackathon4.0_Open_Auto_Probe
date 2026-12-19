#include <Arduino.h>

// Combined test: two MG995 servos sweep while one 28BYJ-48 stepper turns, all at the same time.
// (The separate tests are saved in backup/servo_test_main.cpp and backup/stepper_test_main.cpp.)
//
// Wiring:  servo signals -> GPIO 0 and GPIO 1
//          ULN2003 IN1..IN4 -> GPIO 4, 5, 6, 7
//          servo red wires and ULN2003 "+" -> 5 V from the buck converter, all grounds joined
// On an ESP32-C3 avoid GPIO 2, 8, 9 (boot pins) and 18, 19 (USB).

// ---------- Servos ----------
constexpr int SERVO_PINS[] = {0, 1};
constexpr int SERVO_COUNT = sizeof(SERVO_PINS) / sizeof(SERVO_PINS[0]);
constexpr int SERVO_FREQUENCY_HZ = 50;
// ESP32-C3 LEDC timers are at most 14 bits wide. Asking for 16 makes ledcAttach() fail.
constexpr int SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_DUTY_MAX = (1UL << SERVO_RESOLUTION_BITS) - 1;
// Narrow this range if a servo buzzes at either end.
constexpr int SERVO_MIN_PULSE_US = 600;
constexpr int SERVO_MAX_PULSE_US = 2400;
constexpr int SERVO_MID_PULSE_US = (SERVO_MIN_PULSE_US + SERVO_MAX_PULSE_US) / 2;
// One step per 20 ms servo frame. Do not go below about 12 or the motion turns jerky.
constexpr int SERVO_STEP_US = 20;
constexpr uint32_t SERVO_FRAME_US = 20000;
constexpr uint32_t SERVO_END_PAUSE_US = 300000;   // wait at each end of the sweep

// ---------- Stepper ----------
constexpr int COIL_PINS[4] = {4, 5, 6, 7};        // IN1, IN2, IN3, IN4 in that order
constexpr long HALF_STEPS_PER_TURN = 4076;
// Time between half-steps. Below about 1000 the motor stalls and just buzzes.
constexpr uint32_t STEP_DELAY_US = 1500;
constexpr uint32_t STEPPER_REST_US = 1000000;     // coils off between turns
constexpr uint8_t PHASES[8][4] = {
    {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
    {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}};

// ---------- Servo state ----------
int servoPulse = SERVO_MID_PULSE_US;
int servoDir = 1;
uint32_t servoNextUs = 0;

void setServoPulse(int servo, int pulseMicros) {
  pulseMicros = constrain(pulseMicros, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  const uint32_t duty =
      ((uint32_t)pulseMicros * SERVO_DUTY_MAX + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
  ledcWrite(SERVO_PINS[servo], duty);
}

// Call often. Moves both servos one step whenever a 20 ms frame has passed.
void updateServos(uint32_t now) {
  if ((int32_t)(now - servoNextUs) < 0) {
    return;
  }
  servoNextUs += SERVO_FRAME_US;
  servoPulse += servoDir * SERVO_STEP_US;
  if (servoPulse >= SERVO_MAX_PULSE_US || servoPulse <= SERVO_MIN_PULSE_US) {
    servoPulse = constrain(servoPulse, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
    servoDir = -servoDir;
    servoNextUs += SERVO_END_PAUSE_US;
  }
  for (int i = 0; i < SERVO_COUNT; i++) {
    setServoPulse(i, servoPulse);
  }
}

// ---------- Stepper state ----------
int phase = 0;
int stepperDir = 1;
long stepsLeft = HALF_STEPS_PER_TURN;
uint32_t stepperNextUs = 0;

void coilsOff() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(COIL_PINS[i], LOW);
  }
}

// Call often. Takes one half-step whenever it is due; after a full turn it
// switches the coils off, rests, then turns the other way.
void updateStepper(uint32_t now) {
  if ((int32_t)(now - stepperNextUs) < 0) {
    return;
  }
  if (stepsLeft == 0) {
    stepperDir = -stepperDir;
    stepsLeft = HALF_STEPS_PER_TURN;
    Serial.println(stepperDir > 0 ? "Stepper: turning one way" : "Stepper: turning back");
  }
  phase = (phase + stepperDir + 8) % 8;
  for (int i = 0; i < 4; i++) {
    digitalWrite(COIL_PINS[i], PHASES[phase][i] ? HIGH : LOW);
  }
  stepsLeft--;
  stepperNextUs += STEP_DELAY_US;
  if (stepsLeft == 0) {
    // Hold the last step briefly so the shaft settles, then release.
    delayMicroseconds(STEP_DELAY_US);
    coilsOff();
    stepperNextUs = micros() + STEPPER_REST_US;
  }
}

void setup() {
  Serial.begin(115200);

  for (int i = 0; i < 4; i++) {
    pinMode(COIL_PINS[i], OUTPUT);
  }
  coilsOff();

  for (int i = 0; i < SERVO_COUNT; i++) {
    if (!ledcAttach(SERVO_PINS[i], SERVO_FREQUENCY_HZ, SERVO_RESOLUTION_BITS)) {
      Serial.printf("Failed to attach PWM to GPIO %d\n", SERVO_PINS[i]);
      while (true) {
        delay(1000);
      }
    }
    // Centre each servo half a second apart so they do not both
    // draw their start-up current at the same moment.
    setServoPulse(i, SERVO_MID_PULSE_US);
    delay(500);
  }

  Serial.println("Combined test: servos sweeping, stepper turning.");
  delay(500);
  servoNextUs = micros();
  stepperNextUs = micros();
}

void loop() {
  const uint32_t now = micros();
  updateStepper(now);
  updateServos(now);
}
