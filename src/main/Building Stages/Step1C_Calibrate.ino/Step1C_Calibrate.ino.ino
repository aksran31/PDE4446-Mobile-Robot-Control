/*
 * =====================================================================
 *  PDE4446 - STEP 1C: STRAIGHT LINE CALIBRATION BY MEASUREMENT
 *  Set LEFT_TICKS_PER_CM and speed directly ("left 15.45", "speed 110"),
 *  run, measure the end offset, repeat. Both values are SAVED.
 *  (Built on Step 1B: integral KI 2, kick-start, run log.)
 *  Only drives straight for a set distance. Nothing else.
 *
 *  DIFFERENCE TO STEP 1 (your original gains):
 *   - Integral that really works (KI 2, no decay): drives the counted
 *     left-right difference to ZERO instead of holding ~2.5 cm, which made
 *     every run end somewhere different.
 *   - Kick-start at PWM 90: your left motor barely moves below ~70.
 *   - Never slows below PWM 80 before the stop, for the same reason.
 *   Calibration starts fresh on upload (numbers tuned for Step 1 do not
 *   carry over, because Step 1 held a heading offset that hid them).
 * =====================================================================
 *
 *  WHY: a robot that curves more and more towards the end is driving a
 *  gentle arc. The encoders keep the COUNTED left and right distances
 *  equal, but if LEFT_TICKS_PER_CM / RIGHT_TICKS_PER_CM do not match the
 *  real wheels, "equal counts" is not "equal distance", so the robot
 *  turns slowly the whole way. No controller can see this - it has to
 *  be calibrated. This sketch measures it and corrects it.
 *
 *  RUN LOG (survives power-off and the USB reset)
 *   Every 0.3 s the left/right encoder counts and motor PWMs are written
 *   to EEPROM while driving. Even if you lift the robot or switch it off
 *   mid-run, everything up to that moment is kept. After a run: plug in
 *   USB, open the Serial Monitor and type  dump  -> CSV you can paste
 *   into Excel. Up to 40 s of driving is logged (every 0.3 s).
 *   While a log has not been dumped yet, the robot will NOT auto-start
 *   (red LED blinks), so plugging in USB cannot overwrite it.
 *
 *  HOW TO START A RUN
 *   - It STARTS BY ITSELF 5 s after power-up / reset (yellow LED blinks),
 *     unless a run log is waiting to be dumped. Typing anything in the
 *     Serial Monitor during the 5 s cancels it.
 *   - Or hold a hand ~5 cm in front of the sensor for 1 s, then remove it
 *   - Or type "go" in the Serial Monitor (115200 baud, "Newline")
 *
 *  STOPPING A RUN EARLY: put your hand or foot ~15 cm in front of the
 *  sensor. The robot stops and the log is saved (better than grabbing it).
 *
 *  SAFETY: if the counted left/right difference grows beyond 6 cm the run
 *  is stopped and reported as a steering fault.
 *
 *  CALIBRATION PROCEDURE
 *   1. Tape a straight line on the floor, robot centred on it.
 *   2. Run (default 400 cm). At the end measure the sideways offset of the
 *      robot centre from the tape (+ = RIGHT, - = LEFT) and the distance.
 *   3. Plug in USB and type, for example:
 *          y 12.5        ended 12.5 cm to the right after a full run
 *          y -42 250     stopped early: 42 cm left after 250 cm driven
 *          d 396         really travelled 396 cm
 *      The correction is calculated and saved in EEPROM.
 *   4. Run again. Repeat until |y| < 2 cm.  Then type "show".
 *
 *  CALIBRATION EVIDENCE: every y / d / kp / ki change is stored on the
 *  robot (last 9). "history" prints them as CSV (also printed by "dump") -
 *  paste into docs/calibration_log.csv in the repo.
 *
 *  COMMANDS
 *   dump         print the last run log (CSV) + history, unlock auto-start
 *   history      print the calibration history (CSV)
 *   show         calibration + last run summary
 *   len <cm>     test length (default 400)
 *   speed <pwm>  base PWM (default 135)
 *   kp <v> / ki <v>   heading gains, SAVED (defaults 2.85 / 2.0)
 *   test         encoder / wheel self-test (wheels OFF the ground!)
 *   ticks        toggle live encoder counts (push the robot by hand)
 *   reset        restore default calibration
 *   go / abort
 *
 *  LEDs: green blink = ready | red blink = log waiting for "dump" |
 *        yellow = hand seen / auto-start countdown | green solid = driving |
 *        red solid = finished
 *
 *  Board: Arduino Uno / Nano (1 KB EEPROM)
 * =====================================================================
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <avr/eeprom.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// ---------------- PINS (same as before) ----------------
const uint8_t LEFT_DIR = 7, LEFT_PWM = 5, RIGHT_DIR = 8, RIGHT_PWM = 6;
const uint8_t LEFT_ENCODER = 2, RIGHT_ENCODER = 3;
const uint8_t TRIG_PIN = 9, ECHO_PIN = 10;
const uint8_t RED_LED = A2, GREEN_LED = A0, YELLOW_LED = A1;

// ---------------- DEFAULT CALIBRATION ----------------
const float DEF_LEFT_TPC   = 15.70f;   // Step 1C measured: 15.40 -> 39R, 15.55 -> 35R, 15.70 -> 9R (avg of 4) // calibration history: 15.30 (42 cm left @250)
                                       // -> 15.59 (17 cm right @400) -> 15.5433
const float DEF_RIGHT_TPC  = 15.69f;
const float DEF_DIST_CORR  = 1.00f;
const float TRACK_CM       = 14.1f;    // wheel centre to wheel centre (measure yours)

// ---------------- MOTION ----------------
int         basePwm        = 135;
int         LEFT_TRIM      = 2;        // was 7: run log showed the left wheel only needs ~+2,
                                       // 7 pushed the robot right in the first second
                                       // change with  trim <v>  (SAVED)
const int   MIN_PWM        = 48;       // MIN_ACTIVE_PWM from your original code
const int   MAX_PWM        = 200;
const int   START_PWM      = 90;       // kick-start: your LEFT motor barely turns at
                                       // PWM 68 while the right turns at 34 (run log),
                                       // so ramping up from low PWM kicked it left
const float RAMP_UP_S      = 0.4f;     // START_PWM -> full speed in this time
const float DECEL_CM       = 30.0f;    // start slowing this far before the end
const int   DECEL_MIN_PWM  = 80;       // never slow below this while driving: the
                                       // left motor stalls below ~70 and kicks the robot
const float COAST_CM       = 2.5f;     // cut motors this far before the end
float       testLenCm      = 400.0f;

// ---------------- HEADING PID (same as your original code) ----------------
// error = left cm - right cm  (that is heading x track width)
// KI: the original 0.04 with INTEGRAL_DECAY 0.97 per loop could never build
// up (decay wiped it in ~0.3 s), so a constant L-R error of 2.4 cm stayed
// (run log) = constant heading offset. Now: no decay, KI = 2.
const float DEF_KP = 2.85f, DEF_KI = 2.0f;
float KP = DEF_KP, KI = DEF_KI, KD = 0.40f; // change with kp <v> / ki <v> (SAVED)
const float MAX_CORR_RATIO = 0.28f;    // of the current speed, as in the original
const float I_LIMIT        = 15.0f;    // KI 2 x 15 = 30 PWM max from the integral
const float I_DECAY        = 1.0f;     // no leak - the integral must hold its value

const unsigned long LOOP_US       = 10000;  // fixed 100 Hz control loop
const unsigned long AUTO_START_MS = 5000;   // 0 = no auto start
const float STEER_FAULT_CM        = 6.0f;   // L-R difference that aborts the run
const float STOP_NEAR_CM          = 20.0f;  // something this close ahead -> stop

// ---------------- EEPROM: CALIBRATION (bytes 0..63) ----------------
const uint16_t MAGIC = 0x5137;         // changed -> new defaults load on upload
struct Cal {
  uint16_t magic;
  float leftTpc, rightTpc, distCorr;
  float lastLen, lastLeftCm, lastRightCm, lastMaxErr;
  uint8_t lastValid;                   // 1 = completed, 2 = steering fault
  float kp, ki;                        // heading gains (saved)
  int16_t speedPwm;                    // base PWM (saved, Step 1C)
  int16_t trimPwm;                     // extra PWM on the left motor (saved)
};
Cal cal;

// ---------------- EEPROM: CALIBRATION HISTORY (bytes 64..211) ----------------
// Every "y" / "d" / "kp" / "ki" change is recorded -> "history" prints it as CSV
// header: [0-1] magic [2] count ; 9 entries x 16 bytes
const uint16_t HIST_MAGIC = 0xCA1B;
const int      HIST_HDR   = 64;
const int      HIST_DATA  = 68;
const uint8_t  HIST_MAX   = 9;
struct HistEntry {     // exactly 16 bytes, no padding
  float    before, after;
  int16_t  meas_mm;    // measured sideways offset (y) or real distance (d), mm
  uint16_t len_cm;     // run length the measurement refers to
  int16_t  maxErr_mm;  // max counted L-R difference in that run, mm
  uint8_t  n;          // change number (1, 2, 3 ...)
  uint8_t  type;       // 'y', 'd', 'p' (kp), 'i' (ki)
};
void printHistory();
void histAdd(char type, float before, float after, float meas_cm, float len_cm);

// ---------------- EEPROM: RUN LOG (bytes 212..1023) ----------------
// header: [0-1] magic  [2-3] sample count  [4-5] period ms  [6] end reason
//         [7] 1 = not dumped yet
// sample: left ticks (2) right ticks (2) left PWM (1) right PWM (1)
const uint16_t LOG_MAGIC     = 0x10A8;     // new: old Step 1 logs are ignored
const int      LOG_HDR       = 212;
const int      LOG_DATA      = 220;
const uint16_t LOG_PERIOD_MS = 300;
const uint16_t LOG_MAX       = (1024 - LOG_DATA) / 6;   // 134 samples = 40 s
enum : uint8_t { R_RUNNING, R_FINISHED, R_STEER_FAULT, R_OBSTACLE, R_ABORT };

// Background EEPROM writer: one byte per pass when the EEPROM is ready,
// so logging never stalls the control loop (a byte takes ~3.3 ms)
const uint8_t WQ_SIZE = 40;
uint16_t wqAddr[WQ_SIZE];
uint8_t  wqVal[WQ_SIZE];
uint8_t  wqHead = 0, wqCount = 0;
uint16_t logCount = 0;
unsigned long lastLogMs = 0;

// ---------------- STATE ----------------
enum : uint8_t { S_AUTO, S_WAIT, S_COUNTDOWN, S_RUN, S_DONE };
uint8_t state = S_AUTO;

volatile long leftTicks = 0, rightTicks = 0;
void leftISR()  { leftTicks++; }
void rightISR() { rightTicks++; }

unsigned long lastLoopUs = 0, runStartMs = 0, countdownMs = 0, lastPingMs = 0;
unsigned long handSinceMs = 0, doneMs = 0, lastTicksMs = 0;
bool  handArmed = false, handBlocked = false, liveTicks = false, logPending = false;
uint8_t nearCount = 0;
int   pwmL = 0, pwmR = 0;
float iTerm = 0, prevErr = 0, maxErr = 0;
float sonarCm = 999;
char  cmdBuf[32];
uint8_t cmdLen = 0;

// =====================================================================
void setMotors(int l, int r) {
  pwmL = constrain(l, 0, 255);
  pwmR = constrain(r, 0, 255);
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);
  analogWrite(LEFT_PWM, pwmL);
  analogWrite(RIGHT_PWM, pwmR);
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

// ----------------------------- EEPROM helpers -----------------------------
bool wqPush(uint16_t a, uint8_t v) {
  if (wqCount >= WQ_SIZE) return false;
  uint8_t i = (wqHead + wqCount) % WQ_SIZE;
  wqAddr[i] = a;
  wqVal[i] = v;
  wqCount++;
  return true;
}
void wqPush16(uint16_t a, uint16_t v) { wqPush(a, v & 0xFF); wqPush(a + 1, v >> 8); }

void wqService() {
  if (wqCount && eeprom_is_ready()) {
    EEPROM.write(wqAddr[wqHead], wqVal[wqHead]);
    wqHead = (wqHead + 1) % WQ_SIZE;
    wqCount--;
  }
}
void wqFlush() { while (wqCount) wqService(); }

uint16_t read16(int a) { return EEPROM.read(a) | ((uint16_t)EEPROM.read(a + 1) << 8); }

void logSample() {
  if (logCount >= LOG_MAX) return;            // log full (15.8 s) - keep the start
  if (WQ_SIZE - wqCount < 8) return;          // writer busy - skip this sample
  long l, r; readTicks(l, r);
  uint16_t a = LOG_DATA + logCount * 6;
  wqPush16(a,     (uint16_t)min(l, 65535L));
  wqPush16(a + 2, (uint16_t)min(r, 65535L));
  wqPush(a + 4, (uint8_t)pwmL);
  wqPush(a + 5, (uint8_t)pwmR);
  logCount++;
  wqPush16(LOG_HDR + 2, logCount);            // count written AFTER the data
}

void logStart() {
  wqFlush();
  logCount = 0;
  wqPush16(LOG_HDR, LOG_MAGIC);
  wqPush16(LOG_HDR + 2, 0);
  wqPush16(LOG_HDR + 4, LOG_PERIOD_MS);
  wqPush(LOG_HDR + 6, R_RUNNING);             // stays like this if power is cut
  wqPush(LOG_HDR + 7, 1);                     // not dumped yet
  wqFlush();                                  // ~30 ms, before the wheels move
  logPending = true;
  lastLogMs = millis();
  logSample();                                // t = 0
}

void logEnd(uint8_t reason) {
  logSample();                                // final resting position
  wqPush(LOG_HDR + 6, reason);
  wqFlush();
}

const __FlashStringHelper* reasonText(uint8_t r) {
  switch (r) {
    case R_FINISHED:    return F("finished the set distance");
    case R_STEER_FAULT: return F("stopped: steering fault (L-R > 6 cm)");
    case R_OBSTACLE:    return F("stopped: something in front of the sensor (hand/foot/wall)");
    case R_ABORT:       return F("stopped: abort command");
    default:            return F("did not finish: power off / lifted / reset during the run (data up to that moment)");
  }
}

void dumpLog() {
  if (read16(LOG_HDR) != LOG_MAGIC) { Serial.println(F("No run log saved yet.")); return; }
  uint16_t n = read16(LOG_HDR + 2);
  uint16_t per = read16(LOG_HDR + 4);
  if (n > LOG_MAX) n = LOG_MAX;
  Serial.println(F("========== RUN LOG =========="));
  Serial.print(F("End: ")); Serial.println(reasonText(EEPROM.read(LOG_HDR + 6)));
  Serial.print(F("Samples: ")); Serial.print(n);
  Serial.print(F(" every ")); Serial.print(per); Serial.println(F(" ms"));
  Serial.print(F("cm use LEFT_TPC=")); Serial.print(cal.leftTpc, 4);
  Serial.print(F(" RIGHT_TPC=")); Serial.println(cal.rightTpc, 4);
  Serial.println(F("t_s,left_ticks,right_ticks,left_cm,right_cm,LminusR_cm,pwmL,pwmR"));
  long lastL = 0, lastR = 0;
  for (uint16_t i = 0; i < n; i++) {
    int a = LOG_DATA + i * 6;
    long l = read16(a), r = read16(a + 2);
    lastL = l; lastR = r;
    Serial.print(i * per / 1000.0f, 1); Serial.print(',');
    Serial.print(l); Serial.print(',');
    Serial.print(r); Serial.print(',');
    Serial.print(leftCm(l), 1); Serial.print(',');
    Serial.print(rightCm(r), 1); Serial.print(',');
    Serial.print(leftCm(l) - rightCm(r), 2); Serial.print(',');
    Serial.print(EEPROM.read(a + 4)); Serial.print(',');
    Serial.println(EEPROM.read(a + 5));
  }
  Serial.println(F("---------- SUMMARY ----------"));
  Serial.print(F("Final ticks  left ")); Serial.print(lastL);
  Serial.print(F("  right ")); Serial.println(lastR);
  if (lastR > 0) {
    Serial.print(F("Tick ratio left/right = ")); Serial.println((float)lastL / lastR, 4);
  }
  Serial.print(F("Distance  left ")); Serial.print(leftCm(lastL), 1);
  Serial.print(F(" cm  right ")); Serial.print(rightCm(lastR), 1); Serial.println(F(" cm"));
  Serial.println(F("============================="));
  printHistory();
  EEPROM.write(LOG_HDR + 7, 0);               // dumped -> auto-start allowed again
  logPending = false;
}

// ----------------------------- calibration history -----------------------------
void histAdd(char type, float before, float after, float meas_cm, float len_cm) {
  uint8_t cnt = 0, lastN = 0;
  if (read16(HIST_HDR) == HIST_MAGIC) cnt = EEPROM.read(HIST_HDR + 2);
  else { EEPROM.put(HIST_HDR, HIST_MAGIC); }
  if (cnt > HIST_MAX) cnt = 0;
  if (cnt > 0) { HistEntry last; EEPROM.get(HIST_DATA + (cnt - 1) * 16, last); lastN = last.n; }
  if (cnt == HIST_MAX) {                        // full: drop the oldest
    for (uint8_t i = 1; i < HIST_MAX; i++) {
      HistEntry e; EEPROM.get(HIST_DATA + i * 16, e); EEPROM.put(HIST_DATA + (i - 1) * 16, e);
    }
    cnt--;
  }
  HistEntry e;
  e.n = lastN + 1;
  e.type = type;
  e.before = before;
  e.after = after;
  e.meas_mm = (int16_t)(meas_cm * 10.0f);
  e.len_cm = (uint16_t)len_cm;
  e.maxErr_mm = (int16_t)(cal.lastMaxErr * 10.0f);
  EEPROM.put(HIST_DATA + cnt * 16, e);
  EEPROM.write(HIST_HDR + 2, cnt + 1);
}

void printHistory() {
  Serial.println(F("---------- CALIBRATION HISTORY (CSV) ----------"));
  Serial.println(F("change,parameter,before,after,measured,run_length_cm,max_LminusR_cm"));
  if (read16(HIST_HDR) != HIST_MAGIC) { Serial.println(F("(none yet)")); return; }
  uint8_t cnt = EEPROM.read(HIST_HDR + 2);
  if (cnt > HIST_MAX) cnt = HIST_MAX;
  for (uint8_t i = 0; i < cnt; i++) {
    HistEntry e; EEPROM.get(HIST_DATA + i * 16, e);
    Serial.print(e.n); Serial.print(',');
    switch (e.type) {
      case 'y': Serial.print(F("LEFT_TICKS_PER_CM (y = sideways cm)")); break;
      case 'd': Serial.print(F("DISTANCE_CORRECTION (d = real cm)")); break;
      case 'p': Serial.print(F("KP")); break;
      default:  Serial.print(F("KI")); break;
    }
    Serial.print(','); Serial.print(e.before, 4);
    Serial.print(','); Serial.print(e.after, 4);
    Serial.print(',');
    if (e.type == 'y' || e.type == 'd') Serial.print(e.meas_mm / 10.0f, 1);
    Serial.print(',');
    if (e.type == 'y' || e.type == 'd') Serial.print(e.len_cm);
    Serial.print(','); Serial.println(e.maxErr_mm / 10.0f, 2);
  }
  Serial.println(F("-----------------------------------------------"));
}

// ----------------------------- calibration -----------------------------
void loadCal() {
  EEPROM.get(0, cal);
  if (cal.magic != MAGIC || isnan(cal.leftTpc) || cal.leftTpc < 5 || cal.leftTpc > 50) {
    cal.magic = MAGIC;
    cal.leftTpc = DEF_LEFT_TPC;
    cal.rightTpc = DEF_RIGHT_TPC;
    cal.distCorr = DEF_DIST_CORR;
    cal.lastValid = 0;
    cal.kp = DEF_KP;
    cal.ki = DEF_KI;
    cal.speedPwm = 110;                // calibrate a bit slower first (less slip)
    cal.trimPwm = 2;
    EEPROM.put(0, cal);
  }
  KP = cal.kp;
  KI = cal.ki;
  basePwm = constrain(cal.speedPwm, 90, MAX_PWM);
  LEFT_TRIM = constrain(cal.trimPwm, -20, 20);
}

void showCal() {
  Serial.println(F("---- CALIBRATION ----"));
  Serial.print(F("LEFT_TICKS_PER_CM  = ")); Serial.println(cal.leftTpc, 4);
  Serial.print(F("RIGHT_TICKS_PER_CM = ")); Serial.println(cal.rightTpc, 4);
  Serial.print(F("DISTANCE_CORRECTION= ")); Serial.println(cal.distCorr, 4);
  Serial.print(F("SPEED (PWM)        = ")); Serial.println(basePwm);
  Serial.print(F("LEFT_TRIM (PWM)    = ")); Serial.println(LEFT_TRIM);
  Serial.print(F("KP = ")); Serial.print(KP, 3);
  Serial.print(F("   KI = ")); Serial.println(KI, 3);
  if (cal.lastValid) {
    Serial.println(cal.lastValid == 2 ? F("---- LAST RUN: STOPPED BY STEERING FAULT ----")
                                      : F("---- LAST RUN ----"));
    Serial.print(F("target ")); Serial.print(cal.lastLen, 1);
    Serial.print(F(" cm | left ")); Serial.print(cal.lastLeftCm, 1);
    Serial.print(F(" cm | right ")); Serial.print(cal.lastRightCm, 1);
    Serial.print(F(" cm | max L-R error ")); Serial.print(cal.lastMaxErr, 2);
    Serial.println(F(" cm"));
  }
  Serial.println(F("Measure, then type:  y <sideways cm, + right> [distance driven]   d <real cm>"));
}

// ----------------------------- run control -----------------------------
void startRun() {
  setMotors(0, 0);
  noInterrupts(); leftTicks = 0; rightTicks = 0; interrupts();
  iTerm = 0; prevErr = 0; maxErr = 0; nearCount = 0;
  logStart();
  runStartMs = millis();
  lastLoopUs = micros();
  state = S_RUN;
  Serial.print(F("# RUN "));
  Serial.print(testLenCm, 0);
  Serial.println(F(" cm  (hand/foot in front of the sensor stops it)"));
}

void finishRun(uint8_t reason) {
  setMotors(0, 0);
  state = S_DONE;
  delay(600);                                 // let it coast to a stop
  long l, r; readTicks(l, r);
  cal.lastLen = testLenCm;
  cal.lastLeftCm = leftCm(l);
  cal.lastRightCm = rightCm(r);
  cal.lastMaxErr = maxErr;
  cal.lastValid = (reason == R_STEER_FAULT) ? 2 : 1;
  EEPROM.put(0, cal);
  logEnd(reason);
  Serial.print(F("# END: ")); Serial.println(reasonText(reason));
  Serial.print(F("# time ")); Serial.print((millis() - runStartMs) / 1000.0f, 2);
  Serial.print(F(" s, counted distance ")); Serial.print(0.5f * (cal.lastLeftCm + cal.lastRightCm), 1);
  Serial.println(F(" cm.  Type 'dump' for the full log."));
  doneMs = millis();
  handBlocked = true;                         // hand used to stop must leave first
  handArmed = false;
  handSinceMs = 0;
}

// One 10 ms control step
void runStep(float dt) {
  long l, r; readTicks(l, r);
  float lc = leftCm(l), rc = rightCm(r);
  float dist = 0.5f * (lc + rc);
  float remaining = testLenCm - dist;

  if (remaining <= COAST_CM) { finishRun(R_FINISHED); return; }

  // Speed profile: ramp up (less wheel slip), slow down near the end
  float t = (millis() - runStartMs) / 1000.0f;
  float speed = START_PWM + (basePwm - START_PWM) * fminf(1.0f, t / RAMP_UP_S);
  if (remaining < DECEL_CM) {
    float s = DECEL_MIN_PWM + (basePwm - DECEL_MIN_PWM) * (remaining / DECEL_CM);
    speed = fminf(speed, s);
  }
  speed = fmaxf(speed, (float)MIN_PWM);

  // Heading PID on the left-right distance difference (your original law)
  float err = lc - rc;                        // + = left ahead = turning right
  if (fabsf(err) > maxErr) maxErr = fabsf(err);
  if (fabsf(err) > STEER_FAULT_CM) { finishRun(R_STEER_FAULT); return; }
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
  Serial.println(F("# LEFT motor only - check it is the LEFT wheel, turning FORWARD"));
  spinTest(true, lA, rA);
  Serial.print(F("   left encoder: ")); Serial.print(lA);
  Serial.print(F("   right encoder: ")); Serial.println(rA);
  Serial.println(F("# RIGHT motor only - check it is the RIGHT wheel, turning FORWARD"));
  spinTest(false, lB, rB);
  Serial.print(F("   left encoder: ")); Serial.print(lB);
  Serial.print(F("   right encoder: ")); Serial.println(rB);

  bool okL = lA > 100 && rA < lA / 10;
  bool okR = rB > 100 && lB < rB / 10;
  bool swapped = rA > 100 && lA < rA / 10 && lB > 100 && rB < lB / 10;
  Serial.print(F("# RESULT: "));
  if (okL && okR) {
    Serial.println(F("encoders OK (each wheel counts on its own encoder)"));
  } else if (swapped) {
    Serial.println(F("ENCODERS SWAPPED - swap LEFT_ENCODER and RIGHT_ENCODER pin numbers"));
  } else {
    if (lA < 100 && rA < 100) Serial.println(F("nothing counted with the LEFT motor"));
    if (lB < 100 && rB < 100) Serial.println(F("nothing counted with the RIGHT motor"));
    if (lA > 100 && rA >= lA / 10) Serial.println(F("RIGHT encoder counts when only LEFT turns -> noise"));
    if (rB > 100 && lB >= rB / 10) Serial.println(F("LEFT encoder counts when only RIGHT turns -> noise"));
  }
}

// --------------------------- serial commands ---------------------------
void handleCommand(char *line) {
  char *cmd = strtok(line, " ");
  char *arg = strtok(NULL, " ");
  if (!cmd) return;

  if (!strcmp(cmd, "dump")) {
    if (state != S_RUN) dumpLog();
  } else if (!strcmp(cmd, "test")) {
    if (state != S_RUN) selfTest();
  } else if (!strcmp(cmd, "ticks")) {
    liveTicks = !liveTicks;
    noInterrupts(); leftTicks = 0; rightTicks = 0; interrupts();
    Serial.println(liveTicks ? F("# live ticks ON - push the robot straight by hand")
                             : F("# live ticks OFF"));
  } else if (!strcmp(cmd, "go")) {
    if (state != S_RUN) startRun();
  } else if (!strcmp(cmd, "abort")) {
    if (state == S_RUN) finishRun(R_ABORT);
    else { setMotors(0, 0); state = S_WAIT; }
  } else if (!strcmp(cmd, "len") && arg) {
    testLenCm = atof(arg);
    Serial.print(F("length = ")); Serial.println(testLenCm, 1);
  } else if (!strcmp(cmd, "speed") && arg) {
    basePwm = constrain(atoi(arg), 90, MAX_PWM);
    cal.speedPwm = basePwm; EEPROM.put(0, cal);
    Serial.print(F("SPEED (PWM) = ")); Serial.print(basePwm); Serial.println(F("  (saved)"));
  } else if (!strcmp(cmd, "trim") && arg) {
    LEFT_TRIM = constrain(atoi(arg), -20, 20);
    cal.trimPwm = LEFT_TRIM; EEPROM.put(0, cal);
    Serial.print(F("LEFT_TRIM = ")); Serial.print(LEFT_TRIM); Serial.println(F("  (saved)"));
  } else if (!strcmp(cmd, "left") && arg) {
    float v = atof(arg);
    if (v > 14.0f && v < 17.5f) {
      float old = cal.leftTpc;
      cal.leftTpc = v; EEPROM.put(0, cal);
      histAdd('y', old, v, 0, 0);
      Serial.print(F("LEFT_TICKS_PER_CM = ")); Serial.print(v, 4); Serial.println(F("  (saved)"));
    } else Serial.println(F("value must be between 14 and 17.5"));
  } else if (!strcmp(cmd, "kp") && arg) {
    float old = KP;
    KP = cal.kp = atof(arg); EEPROM.put(0, cal);
    histAdd('p', old, KP, 0, 0);
    Serial.print(F("KP = ")); Serial.print(KP, 3); Serial.println(F("  (saved)"));
  } else if (!strcmp(cmd, "ki") && arg) {
    float old = KI;
    KI = cal.ki = atof(arg); EEPROM.put(0, cal);
    histAdd('i', old, KI, 0, 0);
    Serial.print(F("KI = ")); Serial.print(KI, 3); Serial.println(F("  (saved)"));
  } else if (!strcmp(cmd, "history")) {
    printHistory();
  } else if (!strcmp(cmd, "y") && arg) {
    // Arc model: sideways offset y after distance L -> wheel ratio error
    //   eps = 2 * y * track / L^2      (+y = ended right)
    float y = atof(arg);
    char *arg2 = strtok(NULL, " ");          // optional distance driven
    float L = arg2 ? atof(arg2) : (cal.lastValid ? cal.lastLen : testLenCm);
    float eps = 2.0f * y * TRACK_CM / (L * L);
    float old = cal.leftTpc;
    cal.leftTpc *= (1.0f - eps);
    EEPROM.put(0, cal);
    histAdd('y', old, cal.leftTpc, y, L);
    Serial.print(F("over ")); Serial.print(L, 0);
    Serial.print(F(" cm: ratio error ")); Serial.print(eps * 100.0f, 3);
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
      histAdd('d', old, cal.distCorr, real, L);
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
    Serial.println(F("commands: left <v> | trim <pwm> | speed <pwm> | show | dump | history | go | abort | len <cm> | kp <v> | ki <v> |"));
    Serial.println(F("          y <cm> [driven cm] | d <cm> | test | ticks | reset"));
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (state == S_AUTO) {                    // any input cancels the auto start
      state = S_WAIT;
      Serial.println(F("# auto-start cancelled"));
    }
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
  Serial.println(F("STEP 1C - CALIBRATE (left <v>, trim <pwm>, speed <pwm>)"));
  showCal();

  logPending = (read16(LOG_HDR) == LOG_MAGIC && EEPROM.read(LOG_HDR + 7) == 1);
  if (logPending) {
    state = S_WAIT;
    Serial.print(F("# A run log is saved ("));
    Serial.print(reasonText(EEPROM.read(LOG_HDR + 6)));
    Serial.println(F("). Type 'dump' to print it. Auto-start is OFF until then."));
  } else if (AUTO_START_MS > 0) {
    state = S_AUTO;
    Serial.println(F("# Starts by itself in 5 s - type anything to cancel"));
  } else {
    state = S_WAIT;
  }
  lastLoopUs = micros();
}

void loop() {
  pollSerial();
  wqService();                                // background EEPROM writes
  unsigned long now = millis();

  // Ultrasonic every 60 ms: hand start when idle, safety stop while driving
  if (now - lastPingMs >= 60) {
    lastPingMs = now;
    sonarCm = pingCm();
    if (state == S_RUN) {
      if (sonarCm < STOP_NEAR_CM) {
        if (++nearCount >= 2) { finishRun(R_OBSTACLE); return; }
      } else nearCount = 0;
    } else if (state == S_WAIT || state == S_DONE) {
      if (handBlocked) {                      // after a stop, the hand must leave first
        if (now - doneMs > 3000 && sonarCm > 20) handBlocked = false;
      } else if (!handArmed) {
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
  if (state == S_AUTO && now >= AUTO_START_MS) startRun();

  // Log a sample every LOG_PERIOD_MS while driving.
  // (Fixed: 'now' is read before startRun() sets lastLogMs, so now - lastLogMs
  //  could wrap to a huge number and log on EVERY loop pass - the old time
  //  column was wrong by ~10x. Use a fresh millis() and a signed difference.)
  if (state == S_RUN && (long)(millis() - lastLogMs) >= (long)LOG_PERIOD_MS) {
    lastLogMs += LOG_PERIOD_MS;
    logSample();
  }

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
    if (dt > 0.05f) dt = 0.05f;
    if (state == S_RUN) runStep(dt);
  }

  // LEDs
  bool blink = (now / 400) & 1;
  switch (state) {
    case S_AUTO:      leds(false, blink, false); break;
    case S_WAIT:
      if (handArmed)       leds(false, true, false);
      else if (logPending) leds(blink, false, false);   // log waiting for dump
      else                 leds(false, false, blink);
      break;
    case S_COUNTDOWN: leds(false, true, false); break;
    case S_RUN:       leds(false, false, true); break;
    case S_DONE:      leds(!handArmed, handArmed, false); break;
  }
}
