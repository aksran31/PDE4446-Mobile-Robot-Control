/*
 * =====================================================================
 *  PDE4446 - STEP 1: STRAIGHT LINE + CALIBRATION
 *  Only drives straight for a set distance. Nothing else.
 * =====================================================================
 *
 *  WHY: a robot that curves more and more towards the end is driving a
 *  gentle arc. The encoders keep the COUNTED left and right distances
 *  equal, but if LEFT_TICKS_PER_CM / RIGHT_TICKS_PER_CM do not match the
 *  real wheels, "equal counts" is not "equal distance", so the robot
 *  turns slowly the whole way. No controller can see this - it has to
 *  be calibrated. This sketch measures it and corrects it.
 *
 *  HOW TO START A RUN
 *   - It STARTS BY ITSELF 5 s after power-up or after pressing the
 *     Arduino's reset button (yellow LED blinks during the 5 s).
 *     Typing anything in the Serial Monitor during the 5 s cancels it.
 *   - Or hold a hand ~5 cm in front of the sensor for 1 s, then remove it
 *   - Or type "go" in the Serial Monitor (115200 baud, "Newline")
 *
 *  DO THIS FIRST: ENCODER SELF-TEST  (robot on a block, wheels OFF ground)
 *   type "test" -> spins each wheel alone and checks that the matching
 *   encoder counts. Tells you if encoders are swapped / not counting.
 *   type "ticks" -> live encoder counts; push the robot by hand to check.
 *
 *  SAFETY: if the left/right difference grows beyond 6 cm (~25 deg of
 *  heading) the run is stopped and reported as a steering fault.
 *
 *  CALIBRATION PROCEDURE (2-4 runs, ~10 minutes)
 *   1. Put tape on the floor along the line the robot should follow.
 *   2. Place the robot centred on the tape, start a run (default 400 cm).
 *   3. At the end measure:
 *        - sideways offset of the robot centre from the tape
 *          (+ = robot ended to the RIGHT, - = LEFT)
 *        - real distance travelled
 *   4. Plug in USB, open Serial Monitor, type for example:
 *          y 12.5      (ended 12.5 cm to the right)
 *          d 396       (really travelled 396 cm)
 *      The new calibration is calculated AND saved in EEPROM.
 *   5. Unplug, run again. Repeat until |y| < 2 cm and d within 2 cm.
 *   6. Type "show" and copy the values - you will need them in step 2.
 *
 *  OTHER COMMANDS
 *   len <cm>     test length (default 400)
 *   speed <pwm>  base PWM (default 135)
 *   kp <v>       heading P gain (default 2.85, your original)
 *   ki <v>       heading I gain (default 0.04, your original)
 *   show         print calibration + last run result
 *   reset        restore default calibration
 *   abort        stop
 *   test         encoder / wheel self-test (wheels off the ground!)
 *   ticks        toggle live encoder counts (push the robot by hand)
 *
 *  LEDs: green blink = waiting | yellow = hand seen / countdown |
 *        green solid = driving | red = finished
 * =====================================================================
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ---------------- PINS (same as before) ----------------
const uint8_t LEFT_DIR = 7, LEFT_PWM = 5, RIGHT_DIR = 8, RIGHT_PWM = 6;
const uint8_t LEFT_ENCODER = 2, RIGHT_ENCODER = 3;
const uint8_t TRIG_PIN = 9, ECHO_PIN = 10;
const uint8_t RED_LED = A2, GREEN_LED = A0, YELLOW_LED = A1;

// ---------------- DEFAULT CALIBRATION ----------------
const float DEF_LEFT_TPC   = 15.30f;   // ticks per cm
const float DEF_RIGHT_TPC  = 15.69f;
const float DEF_DIST_CORR  = 1.00f;
const float TRACK_CM       = 14.1f;    // wheel centre to wheel centre (measure yours)

// ---------------- MOTION ----------------
int         basePwm        = 135;
const int   LEFT_TRIM      = 7;        // from your original code
const int   MIN_PWM        = 48;       // MIN_ACTIVE_PWM from your original code
const int   MAX_PWM        = 200;
const float RAMP_UP_S      = 0.6f;     // 0 -> full speed in this time (less slip)
const float DECEL_CM       = 30.0f;    // start slowing this far before the end
const float COAST_CM       = 2.5f;     // cut motors this far before the end
float       testLenCm      = 400.0f;

// ---------------- HEADING PID (same as your original code) ----------------
// error = left cm - right cm  (that is heading x track width)
// Your original gains: on your robot they kept it straight for most of the
// run. The stronger gains I tried only worked in simulation, so they are
// gone. Try other values live with  kp <v>  ki <v>  (not saved).
float KP = 2.85f, KI = 0.04f, KD = 0.40f;
const float MAX_CORR_RATIO = 0.28f;    // of the current speed, as in the original
const float I_LIMIT        = 10.0f;
const float I_DECAY        = 0.97f;    // as in the original

const unsigned long LOOP_US = 10000;   // fixed 100 Hz loop
const unsigned long AUTO_START_MS = 5000; // 0 = no auto start
const float STEER_FAULT_CM = 6.0f;     // L-R difference that aborts the run

// ---------------- EEPROM ----------------
const uint16_t MAGIC = 0x5131;
struct Cal {
  uint16_t magic;
  float leftTpc, rightTpc, distCorr;
  // last run (survives the reset when USB is plugged in)
  float lastLen, lastLeftCm, lastRightCm, lastMaxErr;
  uint8_t lastValid;               // 1 = completed, 2 = steering fault
};
Cal cal;

// ---------------- STATE ----------------
enum : uint8_t { S_AUTO, S_WAIT, S_COUNTDOWN, S_RUN, S_DONE };
uint8_t state = S_AUTO;          // auto-start countdown after power-up

volatile long leftTicks = 0, rightTicks = 0;
void leftISR()  { leftTicks++; }
void rightISR() { rightTicks++; }

unsigned long lastLoopUs = 0, runStartMs = 0, countdownMs = 0, lastPingMs = 0;
unsigned long handSinceMs = 0;
bool  handArmed = false;
bool  liveTicks = false;
unsigned long lastTicksMs = 0;
float iTerm = 0, prevErr = 0, maxErr = 0;
float sonarCm = 999;
char  cmdBuf[32];
uint8_t cmdLen = 0;

// =====================================================================
void setMotors(int l, int r) {
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);
  analogWrite(LEFT_PWM, constrain(l, 0, 255));
  analogWrite(RIGHT_PWM, constrain(r, 0, 255));
}

void leds(bool r, bool y, bool g) {
  digitalWrite(RED_LED, r);
  digitalWrite(YELLOW_LED, y);
  digitalWrite(GREEN_LED, g);
}

void readTicks(long &l, long &r) {
  noInterrupts(); l = leftTicks; r = rightTicks; interrupts();
}

float leftCm(long l)  { return l / cal.leftTpc  * cal.distCorr; }
float rightCm(long r) { return r / cal.rightTpc * cal.distCorr; }

float pingCm() {
  digitalWrite(TRIG_PIN, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, 6000);
  if (us == 0) return 999;
  return us * 0.0343f * 0.5f;
}

void loadCal() {
  EEPROM.get(0, cal);
  if (cal.magic != MAGIC || isnan(cal.leftTpc) || cal.leftTpc < 5 || cal.leftTpc > 50) {
    cal.magic = MAGIC;
    cal.leftTpc = DEF_LEFT_TPC;
    cal.rightTpc = DEF_RIGHT_TPC;
    cal.distCorr = DEF_DIST_CORR;
    cal.lastValid = 0;
    EEPROM.put(0, cal);
  }
}

void showCal() {
  Serial.println(F("---- CALIBRATION ----"));
  Serial.print(F("LEFT_TICKS_PER_CM  = ")); Serial.println(cal.leftTpc, 4);
  Serial.print(F("RIGHT_TICKS_PER_CM = ")); Serial.println(cal.rightTpc, 4);
  Serial.print(F("DISTANCE_CORRECTION= ")); Serial.println(cal.distCorr, 4);
  if (cal.lastValid) {
    Serial.println(cal.lastValid == 2 ? F("---- LAST RUN: STOPPED BY STEERING FAULT ----")
                                      : F("---- LAST RUN ----"));
    Serial.print(F("target ")); Serial.print(cal.lastLen, 1);
    Serial.print(F(" cm | left ")); Serial.print(cal.lastLeftCm, 1);
    Serial.print(F(" cm | right ")); Serial.print(cal.lastRightCm, 1);
    Serial.print(F(" cm | max L-R error ")); Serial.print(cal.lastMaxErr, 2);
    Serial.println(F(" cm"));
    Serial.println(F("If L-R stayed small but the robot still curved -> calibration (type y <cm>)."));
    Serial.println(F("If L-R error was large (> 2 cm) -> the controller could not keep up."));
  }
  Serial.println(F("Measure, then type:  y <sideways cm, + right>   d <real distance cm>"));
}

void startRun() {
  noInterrupts(); leftTicks = 0; rightTicks = 0; interrupts();
  iTerm = 0; prevErr = 0; maxErr = 0;
  runStartMs = millis();
  state = S_RUN;
  Serial.print(F("# RUN "));
  Serial.print(testLenCm, 0);
  Serial.println(F(" cm"));
}

void finishRun(bool fault) {
  setMotors(0, 0);
  state = S_DONE;
  delay(600);                                   // let it coast to a stop
  long l, r; readTicks(l, r);
  cal.lastLen = testLenCm;
  cal.lastLeftCm = leftCm(l);
  cal.lastRightCm = rightCm(r);
  cal.lastMaxErr = maxErr;
  cal.lastValid = fault ? 2 : 1;
  EEPROM.put(0, cal);
  if (fault) Serial.println(F("# STOPPED: STEERING FAULT - run 'test' (wheels off the ground)"));
  Serial.print(F("# DONE in "));
  Serial.print((millis() - runStartMs) / 1000.0f, 2);
  Serial.println(F(" s"));
  showCal();
}

// ----------------------- one 10 ms control step -----------------------
void runStep(float dt) {
  long l, r; readTicks(l, r);
  float lc = leftCm(l), rc = rightCm(r);
  float dist = 0.5f * (lc + rc);
  float remaining = testLenCm - dist;

  if (remaining <= COAST_CM) { finishRun(false); return; }

  // Speed profile: ramp up (less wheel slip), slow down near the end
  float t = (millis() - runStartMs) / 1000.0f;
  float speed = basePwm * fminf(1.0f, t / RAMP_UP_S);
  if (remaining < DECEL_CM) {
    float s = MIN_PWM + (basePwm - MIN_PWM) * (remaining / DECEL_CM);
    speed = fminf(speed, s);
  }
  speed = fmaxf(speed, (float)MIN_PWM);

  // Heading PID on the left-right distance difference
  float err = lc - rc;                          // + = left ahead = turning right
  if (fabsf(err) > maxErr) maxErr = fabsf(err);
  if (fabsf(err) > STEER_FAULT_CM) { finishRun(true); return; }   // stop before a wall
  iTerm = constrain(iTerm * I_DECAY + err * dt, -I_LIMIT, I_LIMIT);
  float dErr = (err - prevErr) / dt;
  prevErr = err;
  float corr = KP * err + KI * iTerm + KD * dErr;
  float maxCorr = speed * MAX_CORR_RATIO;
  corr = constrain(corr, -maxCorr, maxCorr);

  int pl = (int)(speed - corr + LEFT_TRIM);
  int pr = (int)(speed + corr);
  setMotors(constrain(pl, 0, MAX_PWM), constrain(pr, 0, MAX_PWM));
}

// ----------------------- encoder / wheel self-test -----------------------
// Spins each wheel alone. The matching encoder must count, the other not.
void spinTest(bool leftMotor, long &dl, long &dr) {
  noInterrupts(); leftTicks = 0; rightTicks = 0; interrupts();
  setMotors(leftMotor ? 120 : 0, leftMotor ? 0 : 120);
  delay(1200);
  setMotors(0, 0);
  delay(400);
  readTicks(dl, dr);
}

void selfTest() {
  Serial.println(F("# SELF-TEST: robot on a block, wheels OFF the ground. Starting in 2 s"));
  delay(2000);
  long lA, rA, lB, rB;
  Serial.println(F("# spinning LEFT motor only - watch WHICH wheel turns and that it turns FORWARD"));
  spinTest(true, lA, rA);
  Serial.print(F("   left encoder: ")); Serial.print(lA);
  Serial.print(F("   right encoder: ")); Serial.println(rA);
  Serial.println(F("# spinning RIGHT motor only - watch WHICH wheel turns and that it turns FORWARD"));
  spinTest(false, lB, rB);
  Serial.print(F("   left encoder: ")); Serial.print(lB);
  Serial.print(F("   right encoder: ")); Serial.println(rB);

  bool okL = lA > 100 && rA < lA / 10;
  bool okR = rB > 100 && lB < rB / 10;
  bool swapped = rA > 100 && lA < rA / 10 && lB > 100 && rB < lB / 10;
  Serial.print(F("# RESULT: "));
  if (okL && okR) {
    Serial.println(F("encoders OK (each wheel counts on its own encoder)"));
    float ratio = (float)lA / (float)rB;
    Serial.print(F("   left/right ticks at the same PWM = ")); Serial.println(ratio, 3);
    Serial.println(F("   (far from 1.0 just means the motors differ - the PID handles that)"));
  } else if (swapped) {
    Serial.println(F("ENCODERS SWAPPED - steering pushes the wrong way!"));
    Serial.println(F("   Fix in code: swap the numbers of LEFT_ENCODER and RIGHT_ENCODER"));
  } else {
    if (lA < 100 && rA < 100) Serial.println(F("nothing counted with the LEFT motor (motor not turning or encoder dead)"));
    if (lB < 100 && rB < 100) Serial.println(F("nothing counted with the RIGHT motor (motor not turning or encoder dead)"));
    if (lA > 100 && rA >= lA / 10) Serial.println(F("RIGHT encoder counts when only the LEFT wheel turns -> electrical noise / crosstalk"));
    if (rB > 100 && lB >= rB / 10) Serial.println(F("LEFT encoder counts when only the RIGHT wheel turns -> electrical noise / crosstalk"));
  }
  Serial.println(F("# Also check: did the LEFT command turn the LEFT wheel, both FORWARD?"));
  Serial.println(F("#   If the left command turned the RIGHT wheel, the motor pins are swapped too."));
}

// --------------------------- serial commands ---------------------------
void handleCommand(char *line) {
  char *cmd = strtok(line, " ");
  char *arg = strtok(NULL, " ");
  if (!cmd) return;

  if (state == S_AUTO) {           // any command cancels the auto start
    state = S_WAIT;
    Serial.println(F("# auto-start cancelled"));
  }
  if (!strcmp(cmd, "test")) {
    if (state != S_RUN) selfTest();
  } else if (!strcmp(cmd, "ticks")) {
    liveTicks = !liveTicks;
    noInterrupts(); leftTicks = 0; rightTicks = 0; interrupts();
    Serial.println(liveTicks ? F("# live ticks ON - push the robot straight by hand (50 cm ~ 765 / 785 ticks)")
                             : F("# live ticks OFF"));
  } else if (!strcmp(cmd, "go")) {
    if (state != S_RUN) startRun();
  } else if (!strcmp(cmd, "abort")) {
    setMotors(0, 0); state = S_WAIT;
  } else if (!strcmp(cmd, "len") && arg) {
    testLenCm = atof(arg);
    Serial.print(F("length = ")); Serial.println(testLenCm, 1);
  } else if (!strcmp(cmd, "speed") && arg) {
    basePwm = constrain(atoi(arg), MIN_PWM, MAX_PWM);
    Serial.print(F("base PWM = ")); Serial.println(basePwm);
  } else if (!strcmp(cmd, "kp") && arg) {
    KP = atof(arg); Serial.print(F("KP = ")); Serial.println(KP, 2);
  } else if (!strcmp(cmd, "ki") && arg) {
    KI = atof(arg); Serial.print(F("KI = ")); Serial.println(KI, 2);
  } else if (!strcmp(cmd, "y") && arg) {
    // Arc model: sideways offset y after distance L -> wheel ratio error
    //   eps = 2 * y * track / L^2
    // Robot ended right (+y): left wheel really travels further than counted
    // -> fewer real cm per left tick... correct the LEFT ticks-per-cm.
    float y = atof(arg);
    float L = cal.lastValid ? cal.lastLen : testLenCm;
    float eps = 2.0f * y * TRACK_CM / (L * L);
    float old = cal.leftTpc;
    cal.leftTpc *= (1.0f - eps);
    EEPROM.put(0, cal);
    Serial.print(F("ratio error ")); Serial.print(eps * 100.0f, 3);
    Serial.print(F(" %  ->  LEFT_TICKS_PER_CM ")); Serial.print(old, 4);
    Serial.print(F(" -> ")); Serial.print(cal.leftTpc, 4);
    Serial.println(F("  (saved)"));
  } else if (!strcmp(cmd, "d") && arg) {
    float real = atof(arg);
    float L = cal.lastValid ? cal.lastLen : testLenCm;
    if (real > 10) {
      float old = cal.distCorr;
      cal.distCorr *= real / L;
      EEPROM.put(0, cal);
      Serial.print(F("DISTANCE_CORRECTION ")); Serial.print(old, 4);
      Serial.print(F(" -> ")); Serial.print(cal.distCorr, 4);
      Serial.println(F("  (saved)"));
    }
  } else if (!strcmp(cmd, "show")) {
    showCal();
  } else if (!strcmp(cmd, "reset")) {
    cal.magic = 0; EEPROM.put(0, cal); loadCal();
    Serial.println(F("calibration reset to defaults"));
  } else {
    Serial.println(F("commands: go | test | ticks | len <cm> | speed <pwm> | kp <v> | ki <v> | y <cm> | d <cm> | show | reset | abort"));
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen) { cmdBuf[cmdLen] = 0; handleCommand(cmdBuf); cmdLen = 0; }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// =====================================================================
void setup() {
  Serial.begin(115200);
  pinMode(LEFT_DIR, OUTPUT);  pinMode(LEFT_PWM, OUTPUT);
  pinMode(RIGHT_DIR, OUTPUT); pinMode(RIGHT_PWM, OUTPUT);
  pinMode(LEFT_ENCODER, INPUT_PULLUP); pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT); pinMode(ECHO_PIN, INPUT);
  pinMode(RED_LED, OUTPUT); pinMode(GREEN_LED, OUTPUT); pinMode(YELLOW_LED, OUTPUT);
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER), leftISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER), rightISR, RISING);
  setMotors(0, 0);
  loadCal();
  Serial.println(F("STEP 1 - STRAIGHT LINE CALIBRATION"));
  Serial.println(F("Starts by itself in 5 s (type anything to cancel). Wheels off ground? type: test"));
  showCal();
  lastLoopUs = micros();
}

void loop() {
  pollSerial();
  unsigned long now = millis();

  // Ultrasonic only used for the hand start (not while driving)
  if (state != S_RUN && now - lastPingMs >= 60) {
    lastPingMs = now;
    sonarCm = pingCm();
    if (state == S_WAIT || state == S_DONE) {
      if (!handArmed) {
        if (sonarCm < 10) {
          if (!handSinceMs) handSinceMs = now;
          if (now - handSinceMs >= 1000) handArmed = true;
        } else handSinceMs = 0;
      } else if (sonarCm > 20) {
        handArmed = false; handSinceMs = 0;
        countdownMs = now; state = S_COUNTDOWN;
      }
    }
  }

  if (state == S_COUNTDOWN && now - countdownMs >= 1500) startRun();
  if (state == S_AUTO && AUTO_START_MS > 0 && now >= AUTO_START_MS) startRun();
  if (state == S_AUTO && AUTO_START_MS == 0) state = S_WAIT;

  if (liveTicks && state != S_RUN && now - lastTicksMs >= 250) {
    lastTicksMs = now;
    long l, r; readTicks(l, r);
    Serial.print(F("left ")); Serial.print(l);
    Serial.print(F("  right ")); Serial.print(r);
    Serial.print(F("   -> left ")); Serial.print(leftCm(l), 1);
    Serial.print(F(" cm  right ")); Serial.print(rightCm(r), 1);
    Serial.println(F(" cm"));
  }

  unsigned long us = micros();
  if (us - lastLoopUs >= LOOP_US) {
    float dt = (us - lastLoopUs) * 1e-6f;
    lastLoopUs = us;
    if (state == S_RUN) runStep(dt);
  }

  // LEDs
  bool blink = (now / 400) & 1;
  switch (state) {
    case S_AUTO:      leds(false, blink, false); break;
    case S_WAIT:      leds(false, handArmed, handArmed ? false : blink); break;
    case S_COUNTDOWN: leds(false, true, false); break;
    case S_RUN:       leds(false, false, true); break;
    case S_DONE:      leds(!handArmed, handArmed, false); break;
  }
}