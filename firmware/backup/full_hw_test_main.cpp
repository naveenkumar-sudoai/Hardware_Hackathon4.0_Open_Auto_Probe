#include <Arduino.h>

// Full hardware test: four MG995 servos and two 28BYJ-48 steppers.
// (Older tests are in backup/: servo only, stepper only, 2 servos + 1 stepper.)
//
// Wiring (see the wiring notes given with this file):
//   Servo 0  arm A left   -> GPIO 0
//   Servo 1  arm A right  -> GPIO 1
//   Servo 2  arm B left   -> GPIO 10
//   Servo 3  arm B right  -> GPIO 20
//   Both ULN2003 boards in parallel: IN1..IN4 -> GPIO 4, 5, 6, 7
// On an ESP32-C3 avoid GPIO 2, 8, 9 (boot pins), 18, 19 (USB) and 21 (boot log).
//
// AUTO mode repeats: all four servos sweep once (min -> max -> min), coils
// off, then both steppers turn one turn forward and one back. Servos and
// steppers never move at the same time, because each arm's servos and stepper
// share one 5 V buck converter.
//
// Serial commands at 115200 baud (one per line):
//   AUTO            restart the automatic test
//   STOP            stop, servos hold position, stepper coils off
//   SERVO n us      set servo n (0-3) to a pulse width, 1000-2000 (stops AUTO)
//   ALL us          set all four servos to a pulse width, staggered (stops AUTO)
//   STEP n          move both steppers n half-steps, negative = reverse (stops AUTO)
//   STATUS          print current state

// ---------- Servos ----------
constexpr int SERVO_PINS[] = {0, 1, 10, 20};
constexpr const char *SERVO_NAMES[] = {"A left", "A right", "B left", "B right"};
constexpr int SERVO_COUNT = sizeof(SERVO_PINS) / sizeof(SERVO_PINS[0]);
constexpr int SERVO_FREQUENCY_HZ = 50;
// ESP32-C3 LEDC timers are at most 14 bits wide. Asking for 16 makes ledcAttach() fail.
constexpr int SERVO_RESOLUTION_BITS = 14;
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_DUTY_MAX = (1UL << SERVO_RESOLUTION_BITS) - 1;
// Fitted arms must NOT sweep to the servo's end stops or they stall and strip
// gears (this already happened once). Keep the sweep well inside the arm's travel.
// Use 600/2400 only on a bare, unfitted servo.
constexpr int SERVO_MIN_PULSE_US = 1000;
constexpr int SERVO_MAX_PULSE_US = 2000;
constexpr int SERVO_MID_PULSE_US = (SERVO_MIN_PULSE_US + SERVO_MAX_PULSE_US) / 2;
// One step per 20 ms servo frame (about 90 deg/s). Below about 12 the motion turns jerky.
constexpr int SERVO_STEP_US = 20;
constexpr uint32_t SERVO_FRAME_US = 20000;
constexpr uint32_t SERVO_END_PAUSE_US = 300000;   // wait at each end of the sweep
constexpr uint32_t SERVO_STAGGER_MS = 300;        // gap between servo starts on big jumps

// ---------- Stepper (both boards share these four pins) ----------
constexpr int COIL_PINS[4] = {4, 5, 6, 7};        // IN1, IN2, IN3, IN4 in that order
constexpr long HALF_STEPS_PER_TURN = 4076;
// Time between half-steps. Below about 1000 the motor stalls and just buzzes.
// Two motors on one set of pins is fine: each ULN2003 input draws under 1 mA.
constexpr uint32_t STEP_DELAY_US = 1500;
constexpr uint32_t PHASE_REST_US = 1000000;       // pause between test phases
constexpr uint8_t PHASES[8][4] = {
    {1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
    {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}};

// ---------- State ----------
enum class Mode { AutoServo, AutoStepperFwd, AutoStepperBack, Manual };
Mode mode = Mode::AutoServo;

int servoPulse[SERVO_COUNT];
int sweepPulse = SERVO_MID_PULSE_US;
int sweepDir = 1;
bool sweepLeftMid = false;
uint32_t servoNextUs = 0;

int phase = 0;
long stepsLeft = 0;      // signed: >0 forward, <0 back
uint32_t stepperNextUs = 0;
bool coilsOn = false;

// ---------- Servo output ----------
void setServoPulse(int servo, int pulseMicros) {
  pulseMicros = constrain(pulseMicros, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
  servoPulse[servo] = pulseMicros;
  const uint32_t duty =
      ((uint32_t)pulseMicros * SERVO_DUTY_MAX + SERVO_PERIOD_US / 2) / SERVO_PERIOD_US;
  ledcWrite(SERVO_PINS[servo], duty);
}

// One sweep: mid -> max -> min -> mid. Returns true when the sweep is done.
bool updateSweep(uint32_t now) {
  if ((int32_t)(now - servoNextUs) < 0) {
    return false;
  }
  servoNextUs += SERVO_FRAME_US;
  sweepPulse += sweepDir * SERVO_STEP_US;
  if (sweepPulse >= SERVO_MAX_PULSE_US || sweepPulse <= SERVO_MIN_PULSE_US) {
    sweepPulse = constrain(sweepPulse, SERVO_MIN_PULSE_US, SERVO_MAX_PULSE_US);
    sweepDir = -sweepDir;
    servoNextUs += SERVO_END_PAUSE_US;
  }
  for (int i = 0; i < SERVO_COUNT; i++) {
    setServoPulse(i, sweepPulse);
  }
  if (sweepPulse != SERVO_MID_PULSE_US) {
    sweepLeftMid = true;
    return false;
  }
  // Back at the middle after going round once.
  if (sweepLeftMid && sweepDir > 0) {
    sweepLeftMid = false;
    return true;
  }
  return false;
}

// ---------- Stepper output ----------
void coilsOff() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(COIL_PINS[i], LOW);
  }
  coilsOn = false;
}

// Takes one half-step when due. Returns true when stepsLeft reaches zero.
bool updateStepper(uint32_t now) {
  if (stepsLeft == 0) {
    return true;
  }
  if ((int32_t)(now - stepperNextUs) < 0) {
    return false;
  }
  const int dir = stepsLeft > 0 ? 1 : -1;
  phase = (phase + dir + 8) % 8;
  for (int i = 0; i < 4; i++) {
    digitalWrite(COIL_PINS[i], PHASES[phase][i] ? HIGH : LOW);
  }
  coilsOn = true;
  stepsLeft -= dir;
  stepperNextUs += STEP_DELAY_US;
  if (stepsLeft == 0) {
    delayMicroseconds(STEP_DELAY_US);   // let the shaft settle, then release
    coilsOff();
    return true;
  }
  return false;
}

void startStepper(long halfSteps) {
  stepsLeft = halfSteps;
  stepperNextUs = micros();
}

// ---------- Auto test sequence ----------
void startAuto() {
  coilsOff();
  stepsLeft = 0;
  sweepPulse = SERVO_MID_PULSE_US;
  sweepDir = 1;
  sweepLeftMid = false;
  // Bring every servo to the middle one at a time before sweeping together.
  for (int i = 0; i < SERVO_COUNT; i++) {
    if (servoPulse[i] != SERVO_MID_PULSE_US) {
      setServoPulse(i, SERVO_MID_PULSE_US);
      delay(SERVO_STAGGER_MS);
    }
  }
  mode = Mode::AutoServo;
  servoNextUs = micros();
  Serial.println("AUTO: servos sweeping");
}

void runAuto(uint32_t now) {
  switch (mode) {
    case Mode::AutoServo:
      if (updateSweep(now)) {
        mode = Mode::AutoStepperFwd;
        delay(PHASE_REST_US / 1000);   // let the servos settle before the steppers draw current
        Serial.println("AUTO: steppers one turn forward");
        startStepper(HALF_STEPS_PER_TURN);
      }
      break;
    case Mode::AutoStepperFwd:
      if (updateStepper(now)) {
        delay(PHASE_REST_US / 1000);
        Serial.println("AUTO: steppers one turn back");
        mode = Mode::AutoStepperBack;
        startStepper(-HALF_STEPS_PER_TURN);
      }
      break;
    case Mode::AutoStepperBack:
      if (updateStepper(now)) {
        delay(PHASE_REST_US / 1000);
        Serial.println("AUTO: servos sweeping");
        mode = Mode::AutoServo;
        servoNextUs = micros();
      }
      break;
    case Mode::Manual:
      break;
  }
}

// ---------- Serial commands ----------
void printStatus() {
  const char *names[] = {"AUTO servo sweep", "AUTO stepper fwd", "AUTO stepper back", "MANUAL"};
  Serial.printf("OK mode=%s\n", names[(int)mode]);
  for (int i = 0; i < SERVO_COUNT; i++) {
    Serial.printf("   servo %d (%s, GPIO %d) = %d us\n", i, SERVO_NAMES[i], SERVO_PINS[i],
                  servoPulse[i]);
  }
  Serial.printf("   stepper: %ld half-steps left, coils %s\n", stepsLeft, coilsOn ? "on" : "off");
}

void enterManual() {
  if (mode != Mode::Manual) {
    mode = Mode::Manual;
    stepsLeft = 0;
    coilsOff();
  }
}

void handleCommand(String line) {
  line.trim();
  line.toUpperCase();
  if (line.length() == 0) {
    return;
  }
  int n = 0;
  long v = 0;
  if (line == "AUTO") {
    startAuto();
    Serial.println("OK");
  } else if (line == "STOP") {
    enterManual();
    Serial.println("OK stopped");
  } else if (line == "STATUS") {
    printStatus();
  } else if (sscanf(line.c_str(), "SERVO %d %ld", &n, &v) == 2) {
    if (n < 0 || n >= SERVO_COUNT) {
      Serial.println("ERR servo must be 0-3");
      return;
    }
    if (stepsLeft != 0) {
      Serial.println("ERR stepper is moving");
      return;
    }
    enterManual();
    setServoPulse(n, v);
    Serial.printf("OK servo %d = %d us\n", n, servoPulse[n]);
  } else if (sscanf(line.c_str(), "ALL %ld", &v) == 1) {
    if (stepsLeft != 0) {
      Serial.println("ERR stepper is moving");
      return;
    }
    enterManual();
    for (int i = 0; i < SERVO_COUNT; i++) {
      setServoPulse(i, v);
      delay(SERVO_STAGGER_MS);
    }
    Serial.printf("OK all servos = %d us\n", servoPulse[0]);
  } else if (sscanf(line.c_str(), "STEP %ld", &v) == 1) {
    enterManual();
    startStepper(v);
    Serial.printf("OK stepping %ld half-steps (%.1f turns)\n", v,
                  (float)v / HALF_STEPS_PER_TURN);
  } else {
    Serial.println("ERR commands: AUTO, STOP, STATUS, SERVO n us, ALL us, STEP n");
  }
}

void readSerial() {
  static String buffer;
  while (Serial.available()) {
    const char c = Serial.read();
    if (c == '\n' || c == '\r') {
      handleCommand(buffer);
      buffer = "";
    } else if (buffer.length() < 64) {
      buffer += c;
    }
  }
}

// ---------- Main ----------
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
    // Centre each servo half a second apart so they do not all
    // draw their start-up current at the same moment.
    setServoPulse(i, SERVO_MID_PULSE_US);
    delay(500);
  }

  Serial.println("Full test: 4 servos (GPIO 0, 1, 10, 20), 2 steppers (GPIO 4-7).");
  Serial.println("Commands: AUTO, STOP, STATUS, SERVO n us, ALL us, STEP n");
  delay(500);
  startAuto();
}

void loop() {
  readSerial();
  const uint32_t now = micros();
  if (mode == Mode::Manual) {
    updateStepper(now);
  } else {
    runAuto(now);
  }
}
