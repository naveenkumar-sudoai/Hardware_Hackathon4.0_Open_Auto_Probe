#include <Arduino.h>
#include <Preferences.h>

#include "kinematics.h"

// Flying probe tester controller: two five-bar arms (4 x MG995), shared Z (2 x 28BYJ-48),
// two-wire resistance measurement between the probes.
// The PC app (ui/index.html) turns a Gerber into tests and sends the commands below.
// Older bring-up tests are in backup/.
//
// Wiring
//   Servo 0  arm A left  -> GPIO 0      ("left" = the servo at x = -50 in that arm's own frame,
//   Servo 1  arm A right -> GPIO 1       looking from the arm towards the board.
//   Servo 2  arm B left  -> GPIO 10      For arm A that is machine (-50, 0),
//   Servo 3  arm B right -> GPIO 20      for arm B machine (+50, 300).)
//   Both ULN2003 boards in parallel: IN1..IN4 -> GPIO 4, 5, 6, 7 (both probes go up and down together)
//   Probe A -> GPIO 3 (ADC), and through R_REF (1 k) to 3V3
//   Probe B -> GND
// On an ESP32-C3 avoid GPIO 2, 8, 9 (boot pins), 18, 19 (USB) and 21 (boot log).
//
// Each arm's servos and stepper share one 5 V buck converter, so the arms and Z
// never move at the same time.
//
// Serial protocol, 115200 baud, one command per line. Every command gets exactly one
// reply line: "OK <cmd> ..." or "ERR <cmd> <reason>". Moves reply when they finish.
// Lines starting with '#' are information only.
//   PING                        -> OK ping flying-probe 1
//   STATUS                      -> OK status state=idle a=x,y b=x,y z=mm us=s0,s1,s2,s3
//   GO ax ay bx by [mm/s]       move both probe tips (machine mm) in a straight line, together
//   HOME                        tips to the CAD home pose, Z fully up
//   Z depth                     both probes to depth mm below fully up (0 = up)
//   MEAS                        -> OK meas mv=.. ohm=..  (ohm=inf when open)
//   STOP                        stop any move; servos hold, stepper coils off
//   RELAX                       detach all servos (arms go free); any move re-powers them
//   SERVO n us                  raw servo pulse (bring-up / calibration)
//   STEP n                      raw Z half-steps, + = down (bring-up / calibration)
//   CAL                         show calibration
//   CAL SERVO n home_us us_per_deg   pulse at the CAD home angle; signed us per degree (+ = CCW from above)
//   CAL HOME A|B                take the arm's current pulses as its home pulses
//   CAL Z half_steps_per_mm dir      dir +1 or -1 (which way is down)
//   CAL METER r_ref_ohm vcc_mv r_offset_ohm
//   CAL SPEED mm_per_s
//   CAL RESET                   back to defaults

using kin::V2;

// ---------- Pins ----------
constexpr int SERVO_PINS[4] = {0, 1, 10, 20};
constexpr int COIL_PINS[4] = {4, 5, 6, 7};   // IN1..IN4
constexpr int PROBE_SENSE_PIN = 3;

// ---------- Servo output ----------
constexpr int SERVO_FREQUENCY_HZ = 50;
constexpr int SERVO_RESOLUTION_BITS = 14;    // the C3's LEDC timers are at most 14 bits
constexpr uint32_t SERVO_PERIOD_US = 20000;
constexpr uint32_t SERVO_DUTY_MAX = (1UL << SERVO_RESOLUTION_BITS) - 1;
constexpr float SERVO_MIN_US = 600;
constexpr float SERVO_MAX_US = 2400;
constexpr uint32_t FRAME_MS = 20;            // one servo update per PWM frame
constexpr float GUARD_GAP_MM = 0.5f;         // firmware refuses moves closer than this (the app plans with more)
constexpr float MAX_SWING_DEG = 90.0f;       // max turn from a servo's home angle (keep in step with ui/js/geometry.js)

// ---------- Z ----------
constexpr uint32_t STEP_DELAY_US = 1500;     // below about 1000 the 28BYJ-48 stalls
constexpr float Z_MAX_DEPTH_MM = 25.0f;
constexpr uint8_t PHASES[8][4] = {{1, 0, 0, 0}, {1, 1, 0, 0}, {0, 1, 0, 0}, {0, 1, 1, 0},
                                  {0, 0, 1, 0}, {0, 0, 1, 1}, {0, 0, 0, 1}, {1, 0, 0, 1}};

// ---------- Measurement ----------
constexpr int MEAS_SAMPLES = 64;
constexpr uint32_t MEAS_SETTLE_MS = 30;
constexpr int OPEN_MV = 2450;                // the C3 ADC tops out near 2.5 V: above this, call it open

// ---------- Calibration (kept in flash) ----------
struct Cal {
  float homeUs[4];
  float usPerDeg[4];
  float zStepsPerMm;
  int zDir;
  float rRef, vccMv, rOffset;
  float speed;
};
const Cal CAL_DEFAULT = {{1500, 1500, 1500, 1500}, {10, 10, 10, 10}, 108.12f, 1, 1000, 3300, 0, 60};
Cal cal = CAL_DEFAULT;
Preferences prefs;

void saveCal() {
  prefs.putBytes("cal", &cal, sizeof(cal));
}
void loadCal() {
  if (prefs.getBytesLength("cal") == sizeof(cal)) prefs.getBytes("cal", &cal, sizeof(cal));
}

// ---------- State ----------
float servoUs[4];
bool servoPowered = true;        // PWM running; RELAX detaches, any move re-powers
enum class Busy { Idle, Go, Z };
Busy busy = Busy::Idle;
String pendingCmd;             // the command that will get the reply when the move ends

struct Move {
  V2 from[2], to[2];
  uint32_t startMs, durMs, nextFrameMs;
} mv;

long zPos = 0;                 // half-steps below fully up
long zTarget = 0;
int phase = 0;
uint32_t zNextUs = 0;

void startHomeArms();

// ---------- Servos ----------
void servoPower(bool on) {
  if (on == servoPowered) return;
  servoPowered = on;
  if (on) {
    for (int i = 0; i < 4; i++) {
      ledcAttach(SERVO_PINS[i], SERVO_FREQUENCY_HZ, SERVO_RESOLUTION_BITS);
      ledcWrite(SERVO_PINS[i], (uint32_t)(servoUs[i] * SERVO_DUTY_MAX / SERVO_PERIOD_US + 0.5f));
    }
  } else {
    for (int i = 0; i < 4; i++) {
      ledcDetach(SERVO_PINS[i]);
      pinMode(SERVO_PINS[i], OUTPUT);
      digitalWrite(SERVO_PINS[i], LOW);
    }
  }
}

void writeServo(int i, float us) {
  if (!servoPowered) servoPower(true);   // RELAX is cancelled by the next command
  us = constrain(us, SERVO_MIN_US, SERVO_MAX_US);
  servoUs[i] = us;
  ledcWrite(SERVO_PINS[i], (uint32_t)(us * SERVO_DUTY_MAX / SERVO_PERIOD_US + 0.5f));
}

float angleToUs(int servo, float th) {
  const int side = servo % 2;
  return cal.homeUs[servo] + kin::wrap(th - kin::HOME_THETA[side]) / kin::DEG * cal.usPerDeg[servo];
}
float usToAngle(int servo, float us) {
  return kin::HOME_THETA[servo % 2] + (us - cal.homeUs[servo]) / cal.usPerDeg[servo] * kin::DEG;
}

// Pose of one arm for a tip in machine mm, with the pulses it needs.
struct ArmTarget {
  kin::Pose pose;
  float us[2];
  bool ok;
  const char *reason;
};
ArmTarget solveArm(int arm, V2 tipMachine) {
  ArmTarget t{};
  t.pose = kin::inverseTip(kin::toMachine(arm, tipMachine), MAX_SWING_DEG * kin::DEG);
  t.ok = t.pose.ok;
  t.reason = t.pose.reason;
  if (!t.ok) return t;
  for (int s = 0; s < 2; s++) {
    t.us[s] = angleToUs(arm * 2 + s, s == 0 ? t.pose.thL : t.pose.thR);
    if (t.us[s] < SERVO_MIN_US || t.us[s] > SERVO_MAX_US) {
      t.ok = false;
      t.reason = "servo out of range";
    }
  }
  return t;
}

// Current pose of an arm from its servo pulses.
kin::Pose currentPose(int arm) {
  return kin::forward(usToAngle(arm * 2, servoUs[arm * 2]), usToAngle(arm * 2 + 1, servoUs[arm * 2 + 1]));
}
bool currentTip(int arm, V2 &tip) {
  const kin::Pose p = currentPose(arm);
  if (!p.ok) return false;
  tip = kin::toMachine(arm, p.tip);
  return true;
}

// Checks a straight, in-step move of both tips. Returns nullptr if fine.
const char *checkPath(const V2 from[2], const V2 to[2], int samples) {
  static char why[64];
  for (int i = 1; i <= samples; i++) {
    const float t = (float)i / samples;
    ArmTarget a[2];
    for (int arm = 0; arm < 2; arm++) {
      a[arm] = solveArm(arm, from[arm] + (to[arm] - from[arm]) * t);
      if (!a[arm].ok) {
        snprintf(why, sizeof(why), "%c %s", 'A' + arm, a[arm].reason);
        return why;
      }
    }
    const float gap = kin::armGap(kin::shapeOf(0, a[0].pose), kin::shapeOf(1, a[1].pose));
    if (gap < GUARD_GAP_MM) {
      snprintf(why, sizeof(why), "arms would collide (gap %.1f mm)", gap);
      return why;
    }
  }
  return nullptr;
}

// ---------- Z ----------
void coilsOff() {
  for (int i = 0; i < 4; i++) digitalWrite(COIL_PINS[i], LOW);
}

void zUpdate(uint32_t nowUs) {
  if (zPos == zTarget) return;
  if ((int32_t)(nowUs - zNextUs) < 0) return;
  const int dir = zTarget > zPos ? 1 : -1;
  phase = (phase + dir * cal.zDir + 8) % 8;
  for (int i = 0; i < 4; i++) digitalWrite(COIL_PINS[i], PHASES[phase][i] ? HIGH : LOW);
  zPos += dir;
  zNextUs += STEP_DELAY_US;
  if (zPos == zTarget) {
    delayMicroseconds(STEP_DELAY_US);   // let the shaft settle, then release (the gearbox holds it)
    coilsOff();
    busy = Busy::Idle;
    if (pendingCmd == "home") {
      startHomeArms();
      return;
    }
    Serial.printf("OK %s\n", pendingCmd.c_str());
  }
}

// ---------- Moves ----------
void goUpdate(uint32_t nowMs) {
  if ((int32_t)(nowMs - mv.nextFrameMs) < 0) return;
  mv.nextFrameMs += FRAME_MS;
  float t = mv.durMs ? (float)(nowMs - mv.startMs) / mv.durMs : 1;
  if (t > 1) t = 1;
  const float s = t * t * (3 - 2 * t);   // ease in and out
  for (int arm = 0; arm < 2; arm++) {
    const ArmTarget a = solveArm(arm, mv.from[arm] + (mv.to[arm] - mv.from[arm]) * s);
    if (!a.ok) {   // checked before the move, so this should not happen
      busy = Busy::Idle;
      Serial.printf("ERR %s %c %s mid-move\n", pendingCmd.c_str(), 'A' + arm, a.reason);
      return;
    }
    writeServo(arm * 2, a.us[0]);
    writeServo(arm * 2 + 1, a.us[1]);
  }
  if (t >= 1) {
    busy = Busy::Idle;
    Serial.printf("OK %s\n", pendingCmd.c_str());
  }
}

bool startGo(const char *name, V2 ta, V2 tb, float speed, bool quiet = false) {
  V2 from[2];
  if (!currentTip(0, from[0]) || !currentTip(1, from[1])) {
    if (!quiet) Serial.printf("ERR %s current pose unknown: send HOME\n", name);
    return false;
  }
  const V2 to[2] = {ta, tb};
  const float dist = fmaxf(kin::len(to[0] - from[0]), kin::len(to[1] - from[1]));
  // Same sample points as the app's planner (ui/js/board.js planMoves).
  const char *why = checkPath(from, to, max(8, (int)ceilf(dist / 2)));
  if (why) {
    if (!quiet) Serial.printf("ERR %s %s\n", name, why);
    return false;
  }
  mv.from[0] = from[0];
  mv.from[1] = from[1];
  mv.to[0] = ta;
  mv.to[1] = tb;
  // Eased motion peaks at 1.5x the mean speed: size the time for that.
  mv.durMs = (uint32_t)(1.5f * dist / fmaxf(speed, 1) * 1000);
  mv.startMs = millis();
  mv.nextFrameMs = mv.startMs;
  pendingCmd = name;
  busy = Busy::Go;
  return true;
}

// Sets all four servos to their home pulses one at a time (start-up, or when the pose is unknown).
void staggerHome() {
  for (int i = 0; i < 4; i++) {
    writeServo(i, cal.homeUs[i]);
    delay(400);
  }
}

// Second half of HOME, with Z already up: glide to the CAD home pose, or if that
// path is blocked or the pose is unknown (after raw SERVO commands), set the home
// pulses one servo at a time.
void startHomeArms() {
  const kin::Pose home = kin::forward(kin::HOME_THETA[0], kin::HOME_THETA[1]);
  if (startGo("home", kin::toMachine(0, home.tip), kin::toMachine(1, home.tip), cal.speed, true)) return;
  Serial.println("# no clear straight path home: homing one servo at a time");
  staggerHome();
  Serial.println("OK home");
}

// ---------- Measurement ----------
void measure() {
  delay(MEAS_SETTLE_MS);
  uint32_t sum = 0;
  for (int i = 0; i < MEAS_SAMPLES; i++) sum += analogReadMilliVolts(PROBE_SENSE_PIN);
  const int mvolts = sum / MEAS_SAMPLES;
  if (mvolts >= OPEN_MV || mvolts >= cal.vccMv) {
    Serial.printf("OK meas mv=%d ohm=inf\n", mvolts);
    return;
  }
  float ohm = cal.rRef * mvolts / (cal.vccMv - mvolts) - cal.rOffset;
  if (ohm < 0) ohm = 0;
  Serial.printf("OK meas mv=%d ohm=%.2f\n", mvolts, ohm);
}

// ---------- Commands ----------
void printStatus() {
  const char *state = busy == Busy::Go ? "moving" : busy == Busy::Z ? "z" : "idle";
  V2 a, b;
  const bool okA = currentTip(0, a), okB = currentTip(1, b);
  Serial.printf("OK status state=%s a=", state);
  okA ? Serial.printf("%.2f,%.2f", a.x, a.y) : Serial.print("?");
  Serial.print(" b=");
  okB ? Serial.printf("%.2f,%.2f", b.x, b.y) : Serial.print("?");
  Serial.printf(" z=%.2f us=%.0f,%.0f,%.0f,%.0f\n", zPos / cal.zStepsPerMm, servoUs[0], servoUs[1],
                servoUs[2], servoUs[3]);
}

void printCal() {
  Serial.print("OK cal");
  for (int i = 0; i < 4; i++) Serial.printf(" s%d=%.1f/%.3f", i, cal.homeUs[i], cal.usPerDeg[i]);
  Serial.printf(" z=%.3f/%d meter=%.1f/%.0f/%.2f speed=%.0f\n", cal.zStepsPerMm, cal.zDir, cal.rRef,
                cal.vccMv, cal.rOffset, cal.speed);
}

void stopAll() {
  if (busy != Busy::Idle) Serial.printf("ERR %s stopped\n", pendingCmd.c_str());
  busy = Busy::Idle;
  zTarget = zPos;
  coilsOff();
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  line.toUpperCase();
  const int sp = line.indexOf(' ');
  String cmd = sp < 0 ? line : line.substring(0, sp);
  cmd.toLowerCase();
  const char *args = sp < 0 ? "" : line.c_str() + sp + 1;
  const char *c = cmd.c_str();

  // Allowed at any time.
  if (cmd == "stop") {
    stopAll();
    Serial.println("OK stop");
    return;
  }
  if (cmd == "status") return printStatus();
  if (cmd == "ping") {
    Serial.println("OK ping flying-probe 1");
    return;
  }
  if (busy != Busy::Idle) {
    Serial.printf("ERR %s busy\n", c);
    return;
  }
  if (cmd == "relax") {
    servoPower(false);
    Serial.println("OK relax (servos off, arms free; any move re-powers them)");
    return;
  }

  float a = 0, b = 0, x = 0, y = 0, sp5 = 0;
  int n = 0;
  if (cmd == "go") {
    const int got = sscanf(args, "%f %f %f %f %f", &a, &b, &x, &y, &sp5);
    if (got < 4) {
      Serial.println("ERR go usage: GO ax ay bx by [mm/s]");
      return;
    }
    startGo("go", V2{a, b}, V2{x, y}, got == 5 ? sp5 : cal.speed);
  } else if (cmd == "home") {
    // Raise Z first, then move the arms (zUpdate continues with startHomeArms).
    pendingCmd = "home";
    if (zPos != 0) {
      busy = Busy::Z;
      zTarget = 0;
      zNextUs = micros();
    } else {
      startHomeArms();
    }
  } else if (cmd == "z") {
    if (sscanf(args, "%f", &a) != 1 || a < 0 || a > Z_MAX_DEPTH_MM) {
      Serial.printf("ERR z usage: Z depth_mm (0 to %.0f)\n", Z_MAX_DEPTH_MM);
      return;
    }
    zTarget = lroundf(a * cal.zStepsPerMm);
    if (zTarget == zPos) {
      Serial.println("OK z");
      return;
    }
    pendingCmd = "z";
    busy = Busy::Z;
    zNextUs = micros();
  } else if (cmd == "meas") {
    measure();
  } else if (cmd == "servo") {
    if (sscanf(args, "%d %f", &n, &a) != 2 || n < 0 || n > 3) {
      Serial.println("ERR servo usage: SERVO n(0-3) us");
      return;
    }
    writeServo(n, a);
    Serial.printf("OK servo %d %.0f\n", n, servoUs[n]);
  } else if (cmd == "step") {
    long steps = 0;
    if (sscanf(args, "%ld", &steps) != 1) {
      Serial.println("ERR step usage: STEP half_steps");
      return;
    }
    zTarget = zPos + steps;
    pendingCmd = "step";
    busy = Busy::Z;
    zNextUs = micros();
    if (steps == 0) {
      busy = Busy::Idle;
      Serial.println("OK step");
    }
  } else if (cmd == "cal") {
    char what[8] = "";
    sscanf(args, "%7s", what);
    const char *rest = strchr(args, ' ');
    rest = rest ? rest + 1 : "";
    if (!what[0]) return printCal();
    if (!strcmp(what, "SERVO") && sscanf(rest, "%d %f %f", &n, &a, &b) == 3 && n >= 0 && n < 4 && b != 0) {
      cal.homeUs[n] = a;
      cal.usPerDeg[n] = b;
    } else if (!strcmp(what, "HOME") && (rest[0] == 'A' || rest[0] == 'B')) {
      const int arm = rest[0] - 'A';
      cal.homeUs[arm * 2] = servoUs[arm * 2];
      cal.homeUs[arm * 2 + 1] = servoUs[arm * 2 + 1];
    } else if (!strcmp(what, "Z") && sscanf(rest, "%f %d", &a, &n) == 2 && a > 0 && (n == 1 || n == -1)) {
      cal.zStepsPerMm = a;
      cal.zDir = n;
    } else if (!strcmp(what, "METER") && sscanf(rest, "%f %f %f", &a, &b, &x) == 3 && a > 0 && b > 0) {
      cal.rRef = a;
      cal.vccMv = b;
      cal.rOffset = x;
    } else if (!strcmp(what, "SPEED") && sscanf(rest, "%f", &a) == 1 && a > 0) {
      cal.speed = a;
    } else if (!strcmp(what, "RESET")) {
      cal = CAL_DEFAULT;
    } else {
      Serial.println("ERR cal usage: CAL [SERVO n home us/deg | HOME A|B | Z steps/mm dir | METER rref vcc roff | SPEED mm/s | RESET]");
      return;
    }
    saveCal();
    printCal();
  } else {
    Serial.printf("ERR %s unknown command\n", c);
  }
}

void readSerial() {
  static String buffer;
  while (Serial.available()) {
    const char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      handleCommand(buffer);
      buffer = "";
    } else if (buffer.length() < 96) {
      buffer += ch;
    }
  }
}

// ---------- Main ----------
void setup() {
  Serial.begin(115200);
  prefs.begin("fpt", false);
  loadCal();

  for (int i = 0; i < 4; i++) pinMode(COIL_PINS[i], OUTPUT);
  coilsOff();
  analogSetPinAttenuation(PROBE_SENSE_PIN, ADC_11db);

  // Hold each servo signal at 0 V from the first instruction, so a servo that is
  // already powered does not see a floating input and twitch during boot.
  for (int i = 0; i < 4; i++) { pinMode(SERVO_PINS[i], OUTPUT); digitalWrite(SERVO_PINS[i], LOW); }

  for (int i = 0; i < 4; i++) {
    if (!ledcAttach(SERVO_PINS[i], SERVO_FREQUENCY_HZ, SERVO_RESOLUTION_BITS)) {
      while (true) {
        Serial.printf("# failed to attach PWM to GPIO %d\n", SERVO_PINS[i]);
        delay(1000);
      }
    }
  }
  // Z is assumed fully up at power-on: there is no end stop.
  staggerHome();
  Serial.println("# flying probe ready. Z is taken as fully up. Send PING, STATUS, HOME, GO, Z, MEAS.");
}

void loop() {
  readSerial();
  if (busy == Busy::Go) goUpdate(millis());
  else if (busy == Busy::Z) zUpdate(micros());
}
