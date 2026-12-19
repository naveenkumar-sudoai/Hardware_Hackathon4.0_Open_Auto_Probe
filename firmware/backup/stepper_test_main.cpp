#include <Arduino.h>

// Stepper test for a 28BYJ-48 motor on a ULN2003 driver board.
// (The two-servo test that used to be here is saved in backup/servo_test_main.cpp.)
//
// Wiring:  GPIO 4 -> IN1,  GPIO 5 -> IN2,  GPIO 6 -> IN3,  GPIO 7 -> IN4
//          ULN2003 "+" -> 5 V from the buck converter,  "-" -> ground (joined to the board's GND)
// On an ESP32-C3 avoid GPIO 2, 8, 9 (boot pins) and 18, 19 (USB).
constexpr int COIL_PINS[4] = {4, 5, 6, 7};   // IN1, IN2, IN3, IN4 in that order

// One turn of the output shaft is about 4076 half-steps (often quoted as 4096).
constexpr long HALF_STEPS_PER_TURN = 4076;

// Time between half-steps. Bigger = slower and stronger.
// 1500 us is about 10 turns per minute. Below about 1000 the motor stalls and just buzzes.
constexpr uint32_t STEP_DELAY_US = 1500;

// Half-step sequence: which of IN1..IN4 are on at each of the 8 phases.
constexpr uint8_t PHASES[8][4] = {
    {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
    {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}};

int phase = 0;

void writePhase(int p) {
  for (int i = 0; i < 4; i++) {
    digitalWrite(COIL_PINS[i], PHASES[p][i] ? HIGH : LOW);
  }
}

// Switch all coils off so the motor does not heat up while idle.
// It no longer holds its position when off.
void coilsOff() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(COIL_PINS[i], LOW);
  }
}

// Move by a number of half-steps. Positive and negative turn opposite ways.
void moveHalfSteps(long steps) {
  const int dir = (steps >= 0) ? 1 : -1;
  for (long n = labs(steps); n > 0; n--) {
    phase = (phase + dir + 8) % 8;
    writePhase(phase);
    delayMicroseconds(STEP_DELAY_US);
  }
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) {
    pinMode(COIL_PINS[i], OUTPUT);
  }
  coilsOff();
  delay(1000);
  Serial.println("Stepper test: one turn each way, then rest.");
}

void loop() {
  Serial.println("Turning one way...");
  moveHalfSteps(HALF_STEPS_PER_TURN);
  coilsOff();
  delay(1000);

  Serial.println("Turning back...");
  moveHalfSteps(-HALF_STEPS_PER_TURN);
  coilsOff();
  Serial.println("Done. Resting 2 seconds.");
  delay(2000);
}
