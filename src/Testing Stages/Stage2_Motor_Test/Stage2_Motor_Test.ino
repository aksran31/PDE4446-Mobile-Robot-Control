/*
 * =====================================================================
 *  PDE4446 MOTION CONTROL COURSEWORK  -  Robot Controller v3
 *  Pololu TI-RSLK MAX chassis + Arduino Uno/Nano + HC-SR04 + 3 LEDs
 * =====================================================================
 *
 *  ARCHITECTURE (all non-blocking, no delay() during a run)
 *  ---------------------------------------------------------
 *  - Fixed-rate control loop (100 Hz) -> constant dt for every controller
 *  - Finite state machine: IDLE, COUNTDOWN, DRIVE, APPROACH, AVOID_OUT,
 *    AVOID_PASS, RETURN, STOP, FINISHED, FAULT
 *  - Stop scheduler sits ABOVE the state machine: every 3 s of moving
 *    time it pauses whatever the robot is doing (including obstacle
 *    avoidance) for 1 s, then resumes the same state exactly where it was
 *  - Dead-reckoning odometry (x, y, heading) from the wheel encoders.
 *    Encoders are never reset during a run, so heading is held over the
 *    whole course and a paused manoeuvre resumes without losing progress
 *  - Cascade control:
 *      outer: pure-pursuit path tracking (lateral offset -> heading ref)
 *      middle: heading PID (heading error -> left/right speed difference)
 *      inner: per-wheel speed PI + feedforward (speed -> PWM)
 *  - Acceleration / deceleration slew limits (less wheel slip, less
 *    current spikes on the shared battery)
 *  - Time-based braking into each scheduled stop, distance-based braking
 *    (v = sqrt(2*a*d)) into the finish
 *  - Ultrasonic pinged every 60 ms (avoids ghost echoes)
 *  - OBSTACLE VALIDATION (encoder + ultrasonic fusion): every reading is
 *    turned into a world position  X_obs = x_robot + 7 + d.  A real, static
 *    cone gives the SAME X_obs while the robot drives towards it (slope 0
 *    against robot travel); a floor echo moves with the robot (slope 1).
 *    A robust Theil-Sen slope over the last 8 readings (>= 8 cm travel)
 *    must be ~0 and >= 5 readings must agree before the robot reacts; the
 *    bypass is planned from their average, not from one reading.
 *    Once confirmed, the cone position is remembered, so echo dropouts
 *    close to the (small, tapered) cone do not matter.
 *  - Four ultrasonic filters run in parallel for logging / comparison in
 *    the report: 0 = raw, 1 = moving average, 2 = median-of-3 + EMA,
 *    3 = alpha-beta predictor.  (Control uses the validation above.)
 *  - Collision guard: if a wheel is blocked during avoidance the robot
 *    stops with a FAULT instead of carrying on with a wrong position
 *  - Obstacle avoidance as a smooth continuous-curvature lane change
 *    (no stop-and-turn), geometry computed from chassis + cone sizes
 *  - USB serial interface: live tuning, telemetry, test modes, motor
 *    calibration, run log saved to EEPROM (survives the USB reset)
 *
 *  LED MEANING
 *  -----------
 *   IDLE (ready)            green slow blink   (yellow solid = hand seen)
 *   COUNTDOWN               all three fast blink
 *   DRIVE (normal)          green solid
 *   APPROACH (slowing)      green + yellow solid
 *   AVOID_OUT / AVOID_PASS  yellow solid
 *   RETURN to path          yellow slow blink
 *   STOP (scheduled)        red solid
 *   FINISHED                red + green solid
 *   FAULT                   red fast blink
 *
 *  STARTING A RUN
 *  --------------
 *   - Hold a hand ~5 cm in front of the sensor for 1 s, then take it away
 *     -> 1.5 s countdown -> run.   OR   type "go" in the Serial Monitor.
 *
 *  SERIAL COMMANDS (115200 baud, newline)
 *  --------------------------------------
 *   help                 list commands
 *   go                   full course run (stops + avoidance as enabled)
 *   line <cm>            straight-line test, no stops, no avoidance
 *   detect               detection test: approach the cone and stop in
 *                        front of it (no avoidance), prints the gap
 *   abort                stop immediately
 *   stops <0|1>          enable/disable scheduled stops for "go"
 *   avoid <0|1>          enable/disable obstacle avoidance for "go"
 *   filter <0..3>        ultrasonic filter used for control
 *   log <0|1>            live CSV telemetry while running (20 Hz)
 *   set <name> <value>   change a tunable (see "get")
 *   get                  print all tunables
 *   status               print current state / pose / sensor values
 *   dump                 print the last run's summary + log from EEPROM
 *   cal                  motor feedforward calibration (wheels OFF ground)
 *
 *  NOTE: encoders are single-channel, so the robot only ever drives
 *  forward (no reversing / spinning on the spot) - odometry relies on it.
 * =====================================================================
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// =====================================================================
// PINS
// =====================================================================
const uint8_t LEFT_DIR      = 7;
const uint8_t LEFT_PWM      = 5;
const uint8_t RIGHT_DIR     = 8;
const uint8_t RIGHT_PWM     = 6;
const uint8_t LEFT_ENCODER  = 2;
const uint8_t RIGHT_ENCODER = 3;
const uint8_t TRIG_PIN      = 9;
const uint8_t ECHO_PIN      = 10;
const uint8_t RED_LED       = A2;
const uint8_t GREEN_LED     = A0;
const uint8_t YELLOW_LED    = A1;

// =====================================================================
// FIXED CALIBRATION
// =====================================================================
const float LEFT_TICKS_PER_CM   = 15.30f;
const float RIGHT_TICKS_PER_CM  = 15.69f;
const float DISTANCE_CORRECTION = 1.00f;   // scale all distances (0.97 - 1.03)

// =====================================================================
// COURSE
// =====================================================================
const float         COURSE_DISTANCE_CM = 446.8f;
const unsigned long DRIVE_INTERVAL_MS  = 3000;  // moving time between stops
const unsigned long STOP_DURATION_MS   = 1000;
const uint8_t       NUMBER_OF_STOPS    = 3;
const float         STOP_LEAD_S        = 0.08f; // reach zero speed this early
const float         FINISH_COAST_CM    = 2.0f;  // cut motors this far before end (tune)
const float         CREEP_SPEED        = 5.0f;  // cm/s minimum near the finish

// =====================================================================
// CHASSIS & CONE GEOMETRY
// =====================================================================
const float  CHASSIS_RADIUS_CM      = 7.0f;   // 14 cm chassis
const float  SENSOR_TO_CENTRE_CM    = 7.0f;   // sensor at the front edge
const float  CONE_HALF_WIDTH_CM     = 5.0f;   // 10 cm cone base
const float  CONE_DEPTH_CM          = 10.0f;
const float  MIN_OBSTACLE_GAP_CM    = 4.0f;
const float  SAFETY_MARGIN_CM       = 1.5f;
const float  AVOID_EXTRA_CM         = 3.0f;   // aim beyond the required offset
const float  TURN_TRANSIENT_CM      = 12.0f;  // forward distance lost while turning in
const float  LATE_WINDOW_CM         = 15.0f;  // steer harder if offset not reached in time
const float  AVOID_ANGLE_MAX_DEG    = 55.0f;
const float  RETURN_CLEAR_MARGIN_CM = 8.0f;   // extra travel past the cone before turning back
const float  RETURN_EARLY_CM        = 0.0f;   // raise to return sooner
const float  RETURN_DONE_Y_CM       = 1.0f;
const float  RETURN_DONE_TH_DEG     = 4.0f;
const float  AVOID_MAX_TRAVEL_CM    = 250.0f; // safety: fault if avoidance runs away
const int8_t AVOID_SIDE             = +1;     // +1 = pass on the right, -1 = left

// =====================================================================
// CONTROL
// =====================================================================
const unsigned long CONTROL_PERIOD_US = 10000; // 100 Hz
const uint8_t       SPEED_WINDOW      = 5;     // wheel speed over last 5 ticks (50 ms)
const float         DV_RATIO          = 0.5f;  // max speed difference = 50% of speed
const float         H_INT_LIMIT       = 0.5f;  // heading integral clamp (rad*s)
const float         V_INT_PWM_LIMIT   = 60.0f; // speed-loop integral clamp (PWM)
const int           MAX_PWM           = 230;
const float         STALL_SPEED       = 1.0f;  // cm/s
const unsigned long STALL_TIME_MS     = 1500;

// =====================================================================
// ULTRASONIC
// =====================================================================
const unsigned long SONAR_PERIOD_MS  = 60;     // >= 50 ms avoids ghost echoes
const unsigned long SONAR_TIMEOUT_US = 7600;   // ~130 cm max range
const float         SONAR_MIN_CM     = 2.0f;
const float         SONAR_MAX_CM     = 130.0f;
const uint8_t       SONAR_MISS_LIMIT = 4;      // misses before "nothing ahead"
const uint8_t       SMA_N            = 5;
const float         SLOW_HYST_CM     = 10.0f;

// Obstacle validation
const uint8_t       OBS_BUF          = 8;      // recent readings kept
const uint8_t       OBS_MIN_INLIERS  = 5;      // consistent readings needed
const float         OBS_TOL_CM       = 3.0f;   // max scatter of X_obs (cm)
const float         OBS_MIN_TRAVEL_CM = 8.0f;  // robot travel those readings must span
const float         OBS_MAX_SLOPE    = 0.35f;  // X_obs drift per cm travelled (real ~0, floor ~1)
const float         OBS_MAX_RANGE_CM = 100.0f; // ignore readings further than this
const uint8_t       OBS_LOST_COUNT   = 4;      // contradicting readings to forget it
const float         COLLISION_ERR_CMS = 15.0f; // wheel far slower than commanded...
const unsigned long COLLISION_MS     = 500;    // ...for this long during avoidance
const float         NO_OBST          = 999.0f;

// =====================================================================
// START
// =====================================================================
const float         HAND_START_CM   = 10.0f;
const float         HAND_RELEASE_CM = 20.0f;
const unsigned long HAND_HOLD_MS    = 1000;
const unsigned long COUNTDOWN_MS    = 1500;
const unsigned long AUTO_START_MS   = 5000;    // auto start this long after power-up (0 = off)

// =====================================================================
// LOGGING
// =====================================================================
const uint8_t       LOG_CAP             = 48;
const uint16_t      LOG_PERIOD_START_MS = 250;  // doubles automatically if the run is long
const unsigned long LIVE_LOG_PERIOD_MS  = 50;
const uint16_t      LOG_MAGIC           = 0x4446;

// =====================================================================
// TUNABLES (changeable over serial with "set <name> <value>")
//   X(serial name, variable, default)
// =====================================================================
#define TUNABLES(X)                                                        \
  X(cruise,     cruiseSpeed,     40.0f)  /* cm/s normal driving          */ \
  X(approach,   approachSpeed,   20.0f)  /* cm/s nearest the obstacle     */ \
  X(avoidv,     avoidSpeed,      24.0f)  /* cm/s during avoidance         */ \
  X(accel,      accelRate,       80.0f)  /* cm/s^2 acceleration limit     */ \
  X(decel,      decelRate,      120.0f)  /* cm/s^2 braking limit          */ \
  X(hkp,        hKp,             45.0f)  /* heading P  (rad -> cm/s)      */ \
  X(hki,        hKi,              4.0f)  /* heading I                     */ \
  X(hkd,        hKd,              3.0f)  /* heading D on yaw rate         */ \
  X(vkp,        vKp,              2.0f)  /* wheel speed P (cm/s -> PWM)   */ \
  X(vki,        vKi,              8.0f)  /* wheel speed I                 */ \
  X(ffl_off,    ffLOff,          47.0f)  /* left  feedforward PWM offset  */ \
  X(ffl_slope,  ffLSlope,         2.5f)  /* left  feedforward PWM per cm/s*/ \
  X(ffr_off,    ffROff,          40.0f)  /* right feedforward PWM offset  */ \
  X(ffr_slope,  ffRSlope,         2.5f)  /* right feedforward PWM per cm/s*/ \
  X(track,      trackCm,        14.64f)  /* effective track width (cm)    */ \
  X(look_drive, lookDrive,       80.0f)  /* pure-pursuit lookahead, drive */ \
  X(look_avoid, lookAvoid,       10.0f)  /* lookahead moving out          */ \
  X(look_ret,   lookReturn,      15.0f)  /* lookahead returning           */ \
  X(max_head,   maxDriveHeadDeg,  8.0f)  /* max heading correction, drive */ \
  X(avoid_ang,  avoidAngleDeg,   30.0f)  /* base avoidance angle (deg)    */ \
  X(slow_cm,    slowStartCm,     60.0f)  /* start slowing at this range   */ \
  X(trigger_cm, triggerCm,       40.0f)  /* start avoiding at this range  */ \
  X(ema_a,      emaAlpha,         0.4f)  /* EMA smoothing factor          */ \
  X(fuse_a,     fusionAlpha,     0.35f)  /* fusion correction gain        */ \
  X(gate_cm,    gateCm,          15.0f)  /* fusion outlier gate (cm)      */

#define X_DECL(n, v, d) float v = d;
TUNABLES(X_DECL)

// =====================================================================
// STATES & TYPES
// =====================================================================
enum : uint8_t {
  ST_IDLE, ST_COUNTDOWN, ST_DRIVE, ST_APPROACH, ST_AVOID_OUT,
  ST_AVOID_PASS, ST_RETURN, ST_STOP, ST_FINISHED, ST_FAULT
};
enum : uint8_t { FAULT_NONE, FAULT_STALL, FAULT_AVOID, FAULT_ABORT, FAULT_COLLISION };

struct LogRec {           // 11 bytes
  uint16_t t_cs;          // time since start, 0.01 s
  int16_t  x_mm;
  int16_t  y_mm;
  int16_t  th_ddeg;       // heading, 0.1 deg
  uint8_t  sonar_cm;      // filtered distance, 255 = nothing
  uint8_t  state;
  uint8_t  v_cms;         // commanded speed
};

struct RunSummary {
  uint16_t magic;
  uint8_t  count;
  uint8_t  filterMode;
  uint16_t periodMs;
  uint8_t  stopsDone;
  uint8_t  avoidCount;
  uint8_t  endState;
  uint8_t  faultCode;
  int16_t  stopX_mm[NUMBER_OF_STOPS];
  int16_t  stopY_mm[NUMBER_OF_STOPS];
  int16_t  endX_mm;
  int16_t  endY_mm;
  int16_t  endTh_ddeg;
  int16_t  maxAbsY_mm;    // largest drift from the line outside avoidance
  uint32_t runTimeMs;
};

// =====================================================================
// GLOBAL STATE
// =====================================================================
volatile long leftTicks  = 0;
volatile long rightTicks = 0;

uint8_t state       = ST_IDLE;
uint8_t resumeState = ST_DRIVE;
uint8_t faultCode   = FAULT_NONE;

// Odometry
long          prevL = 0, prevR = 0;
long          histL[SPEED_WINDOW], histR[SPEED_WINDOW];
unsigned long histT[SPEED_WINDOW];
uint8_t       histIdx = 0;
float x = 0, y = 0, theta = 0;      // cm, cm, rad (+ = turned right)
float dsTick = 0;                    // distance moved this control tick
float vLm = 0, vRm = 0, yawRate = 0; // measured wheel speeds (cm/s), rad/s

// Control
float vCmd = 0;                      // slew-limited speed command (cm/s)
float hInt = 0;                      // heading integral
float iL = 0, iR = 0;                // wheel speed integrals
int   pwmL = 0, pwmR = 0;
float stallMs = 0;

// Run / mission
float         runCourseLen = COURSE_DISTANCE_CM;
bool          runStops = true, runAvoid = true;
bool          enableStops = true, enableAvoid = true;
unsigned long movingUs = 0;          // moving time since start (for stops)
uint8_t       stopsDone = 0;
unsigned long stopStartMs = 0;
unsigned long runStartMs = 0;
unsigned long countdownStartMs = 0;

// Avoidance
float   avoidLateralNeed = 0, avoidAimY = 0;
float   avoidClearX = 0, avoidReturnX = 0, avoidStartX = 0;
float   avoidAngleActive = 0;
uint8_t avoidCount = 0;
float   maxAbsY = 0;
float   collisionMs = 0;
bool    runDetect = false;      // detection test mode
float   detectConeX = -1.0f;

// Obstacle validation (world-position consistency)
float   obsBufX[OBS_BUF];       // X_obs of each reading
float   obsBufRx[OBS_BUF];      // robot x when it was taken
uint8_t obsN = 0, obsIdx = 0;
bool    obsKnown = false;       // confirmed obstacle ahead
float   obsX = 0;               // its front face, along the path (cm)
uint8_t obsContradict = 0;

// Ultrasonic
float   sonarRaw = NO_OBST, sonarSma = NO_OBST, sonarMedEma = NO_OBST, sonarFused = NO_OBST;
float   smaBuf[SMA_N];
uint8_t smaCount = 0, smaIdx = 0;
float   win3[3];
uint8_t win3Count = 0, win3Idx = 0;
bool    medEmaValid = false, fusedValid = false;
uint8_t missCount = 0, gateRejects = 0;
bool    sonarNewPing = false;
uint8_t sonarFilterMode = 2;

// Start
bool          handArmed = false;
unsigned long handSinceMs = 0;
bool          autoStartDone = false;

// Timing
unsigned long lastControlUs = 0;
unsigned long lastPingMs = 0;

// Logging
LogRec        logBuf[LOG_CAP];
uint8_t       logCount = 0;
uint16_t      logPeriodMs = LOG_PERIOD_START_MS;
unsigned long lastLogMs = 0, lastLiveMs = 0;
bool          liveLog = false;
RunSummary    summary;

// LEDs
bool ledR = false, ledY = false, ledG = false;

// Serial
char    cmdBuf[40];
uint8_t cmdLen = 0;

// =====================================================================
// PROTOTYPES
// =====================================================================
void leftEncoderISR();
void rightEncoderISR();
void setMotors(int l, int r);
void motorsOff();
void resetOdometry();
void updateOdometry();
float median3(float a, float b, float c);
float readUltrasonicCm();
void sonarClearFilters();
void sonarPing();
void sonarPredict(float ds);
float sonarSelected();
void obstacleReset();
void obstacleFeed(float d);
void writeLeds(bool r, bool yel, bool g);
void updateLeds(unsigned long now);
const __FlashStringHelper* stateName(uint8_t s);
void enterState(uint8_t s);
bool isRunning();
unsigned long nextStopUs();
void startRun(float len, bool stops, bool avoid, bool detect);
void enterStop();
void resumeAfterStop();
void startAvoid();
int  wheelPwm(float vt, float vm, float &integ, float off, float slope, float dt);
void runMotion(float dt);
void handleIdle(unsigned long now);
void controlTick(float dt);
void finishRun(uint8_t endState, uint8_t code);
void logSample(unsigned long now);
void saveLogToEeprom();
void printSummary();
void dumpLog();
void printTelemetryHeader();
void printTelemetry(unsigned long now);
bool setTunable(const char* name, float val);
void printTunables();
void printHelp();
void printStatus();
void runMotorCalibration();
void handleCommand(char* line);
void pollSerial();

// =====================================================================
// ENCODERS
// =====================================================================
void leftEncoderISR()  { leftTicks++;  }
void rightEncoderISR() { rightTicks++; }

// =====================================================================
// MOTORS (LOW = forward)
// =====================================================================
void setMotors(int l, int r) {
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);
  pwmL = constrain(l, 0, MAX_PWM);
  pwmR = constrain(r, 0, MAX_PWM);
  analogWrite(LEFT_PWM, pwmL);
  analogWrite(RIGHT_PWM, pwmR);
}

void motorsOff() { setMotors(0, 0); }

// =====================================================================
// ODOMETRY  (dead reckoning, never reset during a run)
// =====================================================================
void resetOdometry() {
  noInterrupts();
  leftTicks = 0;
  rightTicks = 0;
  interrupts();
  prevL = prevR = 0;
  x = y = theta = 0;
  dsTick = 0;
  vLm = vRm = yawRate = 0;
  unsigned long t = micros();
  for (uint8_t i = 0; i < SPEED_WINDOW; i++) {
    histL[i] = 0; histR[i] = 0; histT[i] = t;
  }
  histIdx = 0;
}

void updateOdometry() {
  long l, r;
  noInterrupts();
  l = leftTicks;
  r = rightTicks;
  interrupts();

  float dL = (l - prevL) / LEFT_TICKS_PER_CM * DISTANCE_CORRECTION;
  float dR = (r - prevR) / RIGHT_TICKS_PER_CM * DISTANCE_CORRECTION;
  prevL = l;
  prevR = r;

  // Differential-drive kinematics (midpoint integration)
  dsTick = 0.5f * (dL + dR);
  float dTh = (dL - dR) / trackCm;
  float mid = theta + 0.5f * dTh;
  x += dsTick * cos(mid);
  y += dsTick * sin(mid);
  theta += dTh;

  // Wheel speeds over a 50 ms window: 5x better resolution than one tick
  unsigned long t = micros();
  float dtw = (t - histT[histIdx]) * 1e-6f;   // histIdx holds the oldest sample
  if (dtw > 0.001f) {
    float wL = (l - histL[histIdx]) / LEFT_TICKS_PER_CM * DISTANCE_CORRECTION;
    float wR = (r - histR[histIdx]) / RIGHT_TICKS_PER_CM * DISTANCE_CORRECTION;
    vLm = wL / dtw;
    vRm = wR / dtw;
    yawRate = (wL - wR) / trackCm / dtw;
  }
  histL[histIdx] = l;
  histR[histIdx] = r;
  histT[histIdx] = t;
  histIdx = (histIdx + 1) % SPEED_WINDOW;
}

// =====================================================================
// ULTRASONIC + FILTERS
// =====================================================================
float median3(float a, float b, float c) {
  return fmaxf(fminf(a, b), fminf(fmaxf(a, b), c));
}

// Returns distance in cm, or -1 for no/invalid echo
float readUltrasonicCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  unsigned long us = pulseIn(ECHO_PIN, HIGH, SONAR_TIMEOUT_US);
  if (us == 0) return -1.0f;
  float cm = us * 0.0343f * 0.5f;
  if (cm < SONAR_MIN_CM || cm > SONAR_MAX_CM) return -1.0f;
  return cm;
}

void sonarClearFilters() {
  smaCount = smaIdx = 0;
  win3Count = win3Idx = 0;
  medEmaValid = fusedValid = false;
  gateRejects = 0;
  sonarSma = sonarMedEma = sonarFused = NO_OBST;
}

// Runs every SONAR_PERIOD_MS. All four filters run in parallel so they
// can be compared in the log; sonarFilterMode picks the one used.
void sonarPing() {
  float m = readUltrasonicCm();
  sonarNewPing = true;

  if (m < 0) {
    sonarRaw = NO_OBST;
    if (++missCount >= SONAR_MISS_LIMIT) {
      missCount = SONAR_MISS_LIMIT;
      sonarClearFilters();             // nothing ahead any more
    }
    return;
  }
  missCount = 0;
  sonarRaw = m;

  // Validation uses raw readings, each paired with the robot position at
  // that moment (filters add lag, which would shift the cone position)
  if (state == ST_DRIVE || state == ST_APPROACH) obstacleFeed(m);

  // 1) Simple moving average of the last SMA_N valid readings
  smaBuf[smaIdx] = m;
  smaIdx = (smaIdx + 1) % SMA_N;
  if (smaCount < SMA_N) smaCount++;
  float sum = 0;
  for (uint8_t i = 0; i < smaCount; i++) sum += smaBuf[i];
  sonarSma = sum / smaCount;

  // 2) Median of 3 (kills single spikes) then EMA (smooths the rest)
  win3[win3Idx] = m;
  win3Idx = (win3Idx + 1) % 3;
  if (win3Count < 3) win3Count++;
  float med = (win3Count < 3) ? m : median3(win3[0], win3[1], win3[2]);
  sonarMedEma = medEmaValid ? sonarMedEma + emaAlpha * (med - sonarMedEma) : med;
  medEmaValid = true;

  // 3) Fusion: correct the encoder-predicted distance with the measurement.
  //    Readings far from the prediction are gated out as outliers; three in
  //    a row means the scene really changed, so re-initialise.
  if (!fusedValid) {
    sonarFused = med;
    fusedValid = true;
    gateRejects = 0;
  } else {
    float innov = med - sonarFused;
    if (fabsf(innov) > gateCm) {
      if (++gateRejects >= 3) { sonarFused = med; gateRejects = 0; }
    } else {
      sonarFused += fusionAlpha * innov;
      gateRejects = 0;
    }
  }
}

// Prediction step at 100 Hz: moving forward closes the gap by ds
void sonarPredict(float ds) {
  if (fusedValid) {
    sonarFused -= ds;
    if (sonarFused < 0) sonarFused = 0;
  }
}

void obstacleReset() {
  obsN = obsIdx = 0;
  obsKnown = false;
  obsContradict = 0;
}

// World-position consistency check (robust: tolerates spikes)
void obstacleFeed(float d) {
  if (d > OBS_MAX_RANGE_CM) return;
  float wx = x + SENSOR_TO_CENTRE_CM + d;   // where this reading puts the obstacle

  if (obsKnown) {                           // already confirmed: refine or forget
    if (fabsf(wx - obsX) <= 2.0f * OBS_TOL_CM) {
      obsX += 0.2f * (wx - obsX);
      obsContradict = 0;
    } else if (++obsContradict >= OBS_LOST_COUNT) {
      Serial.println(F("# obstacle no longer confirmed"));
      obstacleReset();
    }
    return;
  }

  obsBufX[obsIdx]  = wx;
  obsBufRx[obsIdx] = x;
  obsIdx = (obsIdx + 1) % OBS_BUF;
  if (obsN < OBS_BUF) obsN++;
  if (obsN < OBS_MIN_INLIERS) return;

  // Median of X_obs (insertion sort of a small copy)
  float s[OBS_BUF];
  for (uint8_t i = 0; i < obsN; i++) {
    float v = obsBufX[i];
    int8_t j = i - 1;
    while (j >= 0 && s[j] > v) { s[j + 1] = s[j]; j--; }
    s[j + 1] = v;
  }
  float med = s[obsN / 2];

  // Readings must span real robot travel
  float rMin = 1e9f, rMax = -1e9f;
  for (uint8_t i = 0; i < obsN; i++) {
    rMin = fminf(rMin, obsBufRx[i]);
    rMax = fmaxf(rMax, obsBufRx[i]);
  }
  if (rMax - rMin < OBS_MIN_TRAVEL_CM) return;

  // Theil-Sen slope of X_obs against robot x (median of pairwise slopes,
  // robust to spikes). Real static cone: slope ~0. Floor echo / anything
  // moving with the robot: slope ~1.
  float sl[OBS_BUF * (OBS_BUF - 1) / 2];
  uint8_t ns = 0;
  for (uint8_t i = 0; i < obsN; i++) {
    for (uint8_t j = i + 1; j < obsN; j++) {
      float dx = obsBufRx[j] - obsBufRx[i];
      if (fabsf(dx) < 2.0f) continue;
      float v = (obsBufX[j] - obsBufX[i]) / dx;
      int8_t k = ns - 1;
      while (k >= 0 && sl[k] > v) { sl[k + 1] = sl[k]; k--; }
      sl[k + 1] = v;
      ns++;
    }
  }
  if (ns < 8) return;
  float slope = sl[ns / 2];
  if (fabsf(slope) > OBS_MAX_SLOPE) return;

  // Enough readings must also agree on the position
  uint8_t n = 0;
  float sum = 0;
  for (uint8_t i = 0; i < obsN; i++) {
    if (fabsf(obsBufX[i] - med) <= OBS_TOL_CM) { n++; sum += obsBufX[i]; }
  }
  if (n >= OBS_MIN_INLIERS) {
    obsKnown = true;
    obsX = sum / n;
    obsContradict = 0;
    Serial.print(F("# obstacle CONFIRMED at x="));
    Serial.print(obsX, 1);
    Serial.print(F(" cm (distance "));
    Serial.print(obsX - x - SENSOR_TO_CENTRE_CM, 1);
    Serial.print(F(" cm, "));
    Serial.print(n);
    Serial.println(F(" readings agree)"));
  }
}

float sonarSelected() {
  switch (sonarFilterMode) {
    case 0:  return sonarRaw;
    case 1:  return smaCount ? sonarSma : NO_OBST;
    case 2:  return medEmaValid ? sonarMedEma : NO_OBST;
    default: return fusedValid ? sonarFused : NO_OBST;
  }
}

// =====================================================================
// LEDS (written only when they change)
// =====================================================================
void writeLeds(bool r, bool yel, bool g) {
  if (r != ledR)   { digitalWrite(RED_LED, r);      ledR = r; }
  if (yel != ledY) { digitalWrite(YELLOW_LED, yel); ledY = yel; }
  if (g != ledG)   { digitalWrite(GREEN_LED, g);    ledG = g; }
}

void updateLeds(unsigned long now) {
  bool slow = (now / 500) & 1;
  bool fast = (now / 120) & 1;
  switch (state) {
    case ST_IDLE:       writeLeds(false, handArmed, handArmed ? false : slow); break;
    case ST_COUNTDOWN:  writeLeds(fast, fast, fast);  break;
    case ST_DRIVE:      writeLeds(false, false, true); break;
    case ST_APPROACH:   writeLeds(false, true, true);  break;
    case ST_AVOID_OUT:
    case ST_AVOID_PASS: writeLeds(false, true, false); break;
    case ST_RETURN:     writeLeds(false, slow, false); break;
    case ST_STOP:       writeLeds(true, false, false); break;
    case ST_FINISHED:   writeLeds(true, false, true);  break;
    case ST_FAULT:      writeLeds(fast, false, false); break;
  }
}

// =====================================================================
// STATE MACHINE HELPERS
// =====================================================================
const __FlashStringHelper* stateName(uint8_t s) {
  switch (s) {
    case ST_IDLE:       return F("IDLE");
    case ST_COUNTDOWN:  return F("COUNTDOWN");
    case ST_DRIVE:      return F("DRIVE");
    case ST_APPROACH:   return F("APPROACH");
    case ST_AVOID_OUT:  return F("AVOID_OUT");
    case ST_AVOID_PASS: return F("AVOID_PASS");
    case ST_RETURN:     return F("RETURN");
    case ST_STOP:       return F("STOP");
    case ST_FINISHED:   return F("FINISHED");
    default:            return F("FAULT");
  }
}

void enterState(uint8_t s) {
  if (s == state) return;
  Serial.print(F("# "));
  Serial.print(isRunning() || s >= ST_DRIVE ? millis() - runStartMs : 0UL);
  Serial.print(F(" ms  "));
  Serial.print(stateName(state));
  Serial.print(F(" -> "));
  Serial.print(stateName(s));
  Serial.print(F("  x="));
  Serial.print(x, 1);
  Serial.print(F(" y="));
  Serial.println(y, 1);
  state = s;
  sonarNewPing = false;
}

bool isRunning() { return state >= ST_DRIVE && state <= ST_STOP; }

unsigned long nextStopUs() {
  return DRIVE_INTERVAL_MS * 1000UL * (unsigned long)(stopsDone + 1);
}

void startRun(float len, bool stops, bool avoid, bool detect) {
  motorsOff();
  resetOdometry();
  vCmd = 0; hInt = 0; iL = iR = 0; stallMs = 0; collisionMs = 0;
  movingUs = 0; stopsDone = 0;
  avoidCount = 0; maxAbsY = 0; faultCode = FAULT_NONE;
  runCourseLen = len; runStops = stops; runAvoid = avoid || detect;
  runDetect = detect; detectConeX = -1.0f;
  sonarClearFilters();
  obstacleReset();
  logCount = 0;
  logPeriodMs = LOG_PERIOD_START_MS;
  memset(&summary, 0, sizeof(summary));
  runStartMs = millis();
  lastLogMs = runStartMs - logPeriodMs;   // log the first sample immediately
  lastLiveMs = runStartMs;

  Serial.print(F("# RUN START  length="));
  Serial.print(len, 1);
  Serial.print(F(" cm  stops="));
  Serial.print(stops);
  Serial.print(F(" avoid="));
  Serial.print(avoid);
  Serial.print(F(" detect-test="));
  Serial.println(detect);
  if (liveLog) printTelemetryHeader();
  enterState(ST_DRIVE);
}

// Scheduled stop: pre-empts ANY moving state, remembers it, resumes it
void enterStop() {
  resumeState = state;
  stopsDone++;
  stopStartMs = millis();
  vCmd = 0; iL = iR = 0; stallMs = 0;
  motorsOff();
  Serial.print(F("# SCHEDULED STOP "));
  Serial.println(stopsDone);
  enterState(ST_STOP);
}

void resumeAfterStop() {
  uint8_t i = stopsDone - 1;
  if (i < NUMBER_OF_STOPS) {       // record where it actually came to rest
    summary.stopX_mm[i] = (int16_t)(x * 10.0f);
    summary.stopY_mm[i] = (int16_t)(y * 10.0f);
  }
  vCmd = 0; iL = iR = 0;
  enterState(resumeState);         // e.g. back into AVOID_PASS mid-manoeuvre
}

// Plan the lane change from the CONFIRMED cone position and the geometry
void startAvoid() {
  float d = obsX - x - SENSOR_TO_CENTRE_CM;

  if (runDetect) {                 // detection test: stop in front of the cone
    detectConeX = obsX;
    Serial.print(F("# DETECT TEST: cone confirmed, distance at trigger = "));
    Serial.print(d, 1);
    Serial.println(F(" cm"));
    finishRun(ST_FINISHED, FAULT_NONE);
    return;
  }

  avoidLateralNeed = CHASSIS_RADIUS_CM + CONE_HALF_WIDTH_CM
                   + MIN_OBSTACLE_GAP_CM + SAFETY_MARGIN_CM;          // 17.5 cm
  avoidAimY = AVOID_SIDE * (avoidLateralNeed + AVOID_EXTRA_CM);

  float coneFrontX = obsX;
  avoidClearX  = coneFrontX - CHASSIS_RADIUS_CM;   // must be offset by here
  avoidReturnX = coneFrontX + CONE_DEPTH_CM + CHASSIS_RADIUS_CM
               + RETURN_CLEAR_MARGIN_CM - RETURN_EARLY_CM;            // fully past

  // If the cone is close, use a steeper angle so the offset is reached in time
  float available = (avoidClearX - x) - TURN_TRANSIENT_CM;
  float needDeg = atan2(avoidLateralNeed, fmaxf(available, 5.0f)) * RAD_TO_DEG;
  float angDeg = constrain(fmaxf(avoidAngleDeg, needDeg), 10.0f, AVOID_ANGLE_MAX_DEG);
  avoidAngleActive = angDeg * DEG_TO_RAD;
  avoidStartX = x;
  avoidCount++;
  collisionMs = 0;
  obstacleReset();                 // the plan now holds the cone position

  Serial.print(F("# OBSTACLE at "));
  Serial.print(d, 1);
  Serial.print(F(" cm  angle="));
  Serial.print(angDeg, 1);
  Serial.print(F(" deg  offset="));
  Serial.print(avoidAimY, 1);
  Serial.print(F(" cm  returnX="));
  Serial.println(avoidReturnX, 1);
  enterState(ST_AVOID_OUT);
}

// =====================================================================
// INNER LOOP: wheel speed PI + feedforward
// =====================================================================
int wheelPwm(float vt, float vm, float &integ, float off, float slope, float dt) {
  if (vt < 0.5f) { integ = 0; return 0; }
  float err = vt - vm;
  integ += err * dt;
  if (vKi > 0.001f) {
    float lim = V_INT_PWM_LIMIT / vKi;
    integ = constrain(integ, -lim, lim);   // anti-windup
  }
  float pwm = off + slope * vt + vKp * err + vKi * integ;
  return (int)constrain(pwm, 0.0f, (float)MAX_PWM);
}

// =====================================================================
// MAIN MOTION CONTROL (moving states only)
// =====================================================================
void runMotion(float dt) {
  // ---- 1. Stop scheduler: counts moving time in EVERY moving state ----
  if (runStops && stopsDone < NUMBER_OF_STOPS) {
    movingUs += (unsigned long)(dt * 1e6f);
    if (movingUs >= nextStopUs()) { enterStop(); return; }
  }

  // ---- 2. Finish line (progress along the ORIGINAL path, x) ----
  float remaining = runCourseLen - x;
  if (remaining <= FINISH_COAST_CM) { finishRun(ST_FINISHED, FAULT_NONE); return; }

  // ---- 3. Behaviour: transitions + speed and heading references ----
  float vTarget  = cruiseSpeed;
  float thetaRef = 0.0f;
  bool  driving  = (state == ST_DRIVE || state == ST_APPROACH);

  if (driving) {
    // Only a CONFIRMED obstacle before the finish line counts. Its distance
    // is predicted from the remembered position, so dropouts don't matter.
    bool  ahead = runAvoid && obsKnown && obsX < runCourseLen;
    float d = ahead ? (obsX - x - SENSOR_TO_CENTRE_CM) : NO_OBST;

    if (state == ST_DRIVE && d < slowStartCm) enterState(ST_APPROACH);
    else if (state == ST_APPROACH && d > slowStartCm + SLOW_HYST_CM) enterState(ST_DRIVE);

    if (ahead && d <= triggerCm) { startAvoid(); return; }

    if (state == ST_APPROACH) {           // speed falls smoothly with distance
      float f = (d - triggerCm) / fmaxf(slowStartCm - triggerCm, 1.0f);
      f = constrain(f, 0.0f, 1.0f);
      vTarget = approachSpeed + f * (cruiseSpeed - approachSpeed);
    }
    // Pure pursuit back to the line y = 0 (also removes any leftover offset)
    float lim = maxDriveHeadDeg * DEG_TO_RAD;
    thetaRef = constrain(atan2(-y, lookDrive), -lim, lim);
    if (vCmd > 10.0f && fabsf(y) > maxAbsY) maxAbsY = fabsf(y);
  } else {
    vTarget = avoidSpeed;
    float side = AVOID_SIDE * y;

    if (state == ST_AVOID_OUT && side >= avoidLateralNeed) enterState(ST_AVOID_PASS);
    if ((state == ST_AVOID_OUT || state == ST_AVOID_PASS) && x >= avoidReturnX) enterState(ST_RETURN);

    if (state == ST_RETURN) {
      thetaRef = constrain(atan2(-y, lookReturn), -avoidAngleActive, avoidAngleActive);
      bool onLine = fabsf(y) < RETURN_DONE_Y_CM && fabsf(theta) < RETURN_DONE_TH_DEG * DEG_TO_RAD;
      bool crossed = (AVOID_SIDE * y) < 0.0f;
      if (onLine || crossed) {
        sonarClearFilters();              // forget readings taken while turned
        obstacleReset();
        hInt = 0;
        enterState(ST_DRIVE);
      }
    } else {
      float lim = avoidAngleActive;
      if (state == ST_AVOID_OUT && x > avoidClearX - LATE_WINDOW_CM &&
          side < avoidLateralNeed - 2.0f) {
        lim = AVOID_ANGLE_MAX_DEG * DEG_TO_RAD;   // running late: steer harder
      }
      thetaRef = constrain(atan2(avoidAimY - y, lookAvoid), -lim, lim);
    }

    if (x - avoidStartX > AVOID_MAX_TRAVEL_CM) { finishRun(ST_FAULT, FAULT_AVOID); return; }
  }

  // ---- 4. Speed caps: brake into the next stop and into the finish ----
  if (runStops && stopsDone < NUMBER_OF_STOPS) {
    float remS = (float)(nextStopUs() - movingUs) * 1e-6f - STOP_LEAD_S;
    vTarget = fminf(vTarget, decelRate * fmaxf(remS, 0.0f));
  }
  float distLeft = fmaxf(remaining - FINISH_COAST_CM, 0.0f);
  vTarget = fminf(vTarget, fmaxf(sqrtf(2.0f * decelRate * distLeft), CREEP_SPEED));

  // ---- 5. Slew-rate limit (trapezoidal velocity profile, less slip) ----
  if (vTarget > vCmd) vCmd = fminf(vTarget, vCmd + accelRate * dt);
  else                vCmd = fmaxf(vTarget, vCmd - decelRate * dt);

  // ---- 6. Heading PID -> left/right speed difference ----
  float e = thetaRef - theta;
  if (driving && vCmd > 10.0f) {
    hInt += e * dt;
    hInt = constrain(hInt, -H_INT_LIMIT, H_INT_LIMIT);
  }
  float dv = hKp * e + hKi * hInt - hKd * yawRate;   // D on measurement: no kick
  float dvMax = DV_RATIO * vCmd;
  dv = constrain(dv, -dvMax, dvMax);

  // ---- 7. Wheel speed loops -> PWM ----
  int l = wheelPwm(vCmd + dv, vLm, iL, ffLOff, ffLSlope, dt);
  int r = wheelPwm(vCmd - dv, vRm, iR, ffROff, ffRSlope, dt);
  setMotors(l, r);

  // ---- 8. Stall detection (any moving state) ----
  if (vCmd > 10.0f && 0.5f * (vLm + vRm) < STALL_SPEED) {
    stallMs += dt * 1000.0f;
    if (stallMs > STALL_TIME_MS) { finishRun(ST_FAULT, FAULT_STALL); return; }
  } else {
    stallMs = 0;
  }

  // ---- 9. Collision guard during avoidance: a wheel held back by the cone
  //         means the position estimate can no longer be trusted -> stop ----
  if (!driving) {
    float errL = (vCmd + dv) - vLm;
    float errR = (vCmd - dv) - vRm;
    if (errL > COLLISION_ERR_CMS || errR > COLLISION_ERR_CMS) {
      collisionMs += dt * 1000.0f;
      if (collisionMs > COLLISION_MS) { finishRun(ST_FAULT, FAULT_COLLISION); return; }
    } else {
      collisionMs = 0;
    }
  }
}

// =====================================================================
// IDLE: hand-wave start / optional auto start
// =====================================================================
void handleIdle(unsigned long now) {
  if (state == ST_IDLE && AUTO_START_MS > 0 && !autoStartDone && now >= AUTO_START_MS) {
    autoStartDone = true;
    countdownStartMs = now;
    enterState(ST_COUNTDOWN);
    return;
  }
  if (!handArmed) {
    if (sonarRaw < HAND_START_CM) {
      if (handSinceMs == 0) handSinceMs = now;
      if (now - handSinceMs >= HAND_HOLD_MS) {
        handArmed = true;
        if (state != ST_IDLE) enterState(ST_IDLE);
        Serial.println(F("# Hand detected - take it away to start"));
      }
    } else {
      handSinceMs = 0;
    }
  } else if (sonarRaw > HAND_RELEASE_CM) {
    handArmed = false;
    handSinceMs = 0;
    countdownStartMs = now;
    enterState(ST_COUNTDOWN);
  }
}

// =====================================================================
// CONTROL TICK (100 Hz)
// =====================================================================
void controlTick(float dt) {
  updateOdometry();
  sonarPredict(dsTick);
  unsigned long now = millis();

  switch (state) {
    case ST_IDLE:
    case ST_FINISHED:
    case ST_FAULT:
      motorsOff();
      handleIdle(now);
      break;
    case ST_COUNTDOWN:
      motorsOff();
      if (now - countdownStartMs >= COUNTDOWN_MS) {
        startRun(COURSE_DISTANCE_CM, enableStops, enableAvoid, false);
      }
      break;
    case ST_STOP:
      motorsOff();
      if (now - stopStartMs >= STOP_DURATION_MS) resumeAfterStop();
      break;
    default:
      runMotion(dt);
      break;
  }

  if (isRunning()) {
    if (now - lastLogMs >= logPeriodMs) { lastLogMs = now; logSample(now); }
    if (liveLog && now - lastLiveMs >= LIVE_LOG_PERIOD_MS) {
      lastLiveMs = now;
      printTelemetry(now);
    }
  }
}

void finishRun(uint8_t endState, uint8_t code) {
  motorsOff();
  vCmd = 0;
  faultCode = code;
  unsigned long now = millis();
  logSample(now);
  enterState(endState);
  updateLeds(now);

  summary.magic      = LOG_MAGIC;
  summary.filterMode = sonarFilterMode;
  summary.stopsDone  = stopsDone;
  summary.avoidCount = avoidCount;
  summary.endState   = endState;
  summary.faultCode  = code;
  summary.maxAbsY_mm = (int16_t)(maxAbsY * 10.0f);
  summary.runTimeMs  = now - runStartMs;

  Serial.println(F("# Saving log to EEPROM..."));
  saveLogToEeprom();               // ~1-2 s, robot is stopped and coasts out
  updateOdometry();                // final resting pose after coasting
  summary.endX_mm    = (int16_t)(x * 10.0f);
  summary.endY_mm    = (int16_t)(y * 10.0f);
  summary.endTh_ddeg = (int16_t)(theta * RAD_TO_DEG * 10.0f);
  summary.count      = logCount;
  summary.periodMs   = logPeriodMs;
  EEPROM.put(0, summary);
  printSummary();
  if (detectConeX > 0) {
    Serial.print(F("# DETECT TEST: estimated gap after stopping = "));
    Serial.print(detectConeX - x - SENSOR_TO_CENTRE_CM, 1);
    Serial.println(F(" cm  (measure the real gap with a ruler and compare)"));
  }
}

// =====================================================================
// LOGGING
// =====================================================================
void logSample(unsigned long now) {
  if (logCount >= LOG_CAP) {       // full: keep every 2nd sample, halve the rate
    for (uint8_t i = 0; i < LOG_CAP / 2; i++) logBuf[i] = logBuf[2 * i + 1];
    logCount = LOG_CAP / 2;
    logPeriodMs *= 2;
  }
  LogRec &rec = logBuf[logCount++];
  float s = sonarSelected();
  rec.t_cs     = (uint16_t)((now - runStartMs) / 10UL);
  rec.x_mm     = (int16_t)constrain(x * 10.0f, -32000.0f, 32000.0f);
  rec.y_mm     = (int16_t)constrain(y * 10.0f, -32000.0f, 32000.0f);
  rec.th_ddeg  = (int16_t)(theta * RAD_TO_DEG * 10.0f);
  rec.sonar_cm = (s >= 255.0f) ? 255 : (uint8_t)s;
  rec.state    = state;
  rec.v_cms    = (uint8_t)constrain(vCmd, 0.0f, 255.0f);
}

void saveLogToEeprom() {
  int addr = sizeof(RunSummary);
  for (uint8_t i = 0; i < logCount; i++) {
    if (addr + (int)sizeof(LogRec) > (int)EEPROM.length()) break;
    EEPROM.put(addr, logBuf[i]);
    addr += sizeof(LogRec);
  }
}

void printSummary() {
  Serial.println(F("=========== RUN SUMMARY ==========="));
  Serial.print(F("End state: "));
  Serial.print(stateName(summary.endState));
  if (summary.faultCode == FAULT_STALL) Serial.print(F(" (stall)"));
  if (summary.faultCode == FAULT_AVOID) Serial.print(F(" (avoidance timeout)"));
  if (summary.faultCode == FAULT_ABORT) Serial.print(F(" (aborted)"));
  if (summary.faultCode == FAULT_COLLISION) Serial.print(F(" (wheel blocked during avoidance - collision?)"));
  Serial.println();
  Serial.print(F("Run time: "));
  Serial.print(summary.runTimeMs / 1000.0f, 2);
  Serial.println(F(" s"));
  for (uint8_t i = 0; i < summary.stopsDone && i < NUMBER_OF_STOPS; i++) {
    Serial.print(F("Stop "));
    Serial.print(i + 1);
    Serial.print(F(": x="));
    Serial.print(summary.stopX_mm[i] / 10.0f, 1);
    Serial.print(F(" cm  y="));
    Serial.print(summary.stopY_mm[i] / 10.0f, 1);
    Serial.println(F(" cm"));
  }
  Serial.print(F("End: x="));
  Serial.print(summary.endX_mm / 10.0f, 1);
  Serial.print(F(" cm  y="));
  Serial.print(summary.endY_mm / 10.0f, 1);
  Serial.print(F(" cm  heading="));
  Serial.print(summary.endTh_ddeg / 10.0f, 1);
  Serial.println(F(" deg"));
  Serial.print(F("Max drift outside avoidance: "));
  Serial.print(summary.maxAbsY_mm / 10.0f, 1);
  Serial.println(F(" cm"));
  Serial.print(F("Obstacles avoided: "));
  Serial.print(summary.avoidCount);
  Serial.print(F("   sonar filter: "));
  Serial.println(summary.filterMode);
  Serial.println(F("(type 'dump' for the full log)"));
  Serial.println(F("==================================="));
}

void dumpLog() {
  EEPROM.get(0, summary);
  if (summary.magic != LOG_MAGIC) {
    Serial.println(F("No saved run in EEPROM."));
    return;
  }
  printSummary();
  Serial.println(F("t_s,state,x_cm,y_cm,heading_deg,sonar_cm,v_cmd"));
  int addr = sizeof(RunSummary);
  for (uint8_t i = 0; i < summary.count; i++) {
    LogRec rec;
    EEPROM.get(addr, rec);
    addr += sizeof(LogRec);
    Serial.print(rec.t_cs / 100.0f, 2);       Serial.print(',');
    Serial.print(stateName(rec.state));       Serial.print(',');
    Serial.print(rec.x_mm / 10.0f, 1);        Serial.print(',');
    Serial.print(rec.y_mm / 10.0f, 1);        Serial.print(',');
    Serial.print(rec.th_ddeg / 10.0f, 1);     Serial.print(',');
    Serial.print(rec.sonar_cm);               Serial.print(',');
    Serial.println(rec.v_cms);
  }
}

void printTelemetryHeader() {
  Serial.println(F("t_ms,state,x,y,heading_deg,v_cmd,vL,vR,pwmL,pwmR,sonar_raw,sonar_sma,sonar_medema,sonar_fused,moving_s,stops"));
}

void printTelemetry(unsigned long now) {
  Serial.print(now - runStartMs);           Serial.print(',');
  Serial.print(state);                      Serial.print(',');
  Serial.print(x, 1);                       Serial.print(',');
  Serial.print(y, 1);                       Serial.print(',');
  Serial.print(theta * RAD_TO_DEG, 1);      Serial.print(',');
  Serial.print(vCmd, 1);                    Serial.print(',');
  Serial.print(vLm, 1);                     Serial.print(',');
  Serial.print(vRm, 1);                     Serial.print(',');
  Serial.print(pwmL);                       Serial.print(',');
  Serial.print(pwmR);                       Serial.print(',');
  Serial.print(sonarRaw, 0);                Serial.print(',');
  Serial.print(sonarSma, 0);                Serial.print(',');
  Serial.print(sonarMedEma, 0);             Serial.print(',');
  Serial.print(sonarFused, 0);              Serial.print(',');
  Serial.print(movingUs / 1e6f, 2);         Serial.print(',');
  Serial.println(stopsDone);
}

// =====================================================================
// SERIAL INTERFACE
// =====================================================================
bool setTunable(const char* name, float val) {
#define X_SET(n, v, d) if (strcmp_P(name, PSTR(#n)) == 0) { v = val; return true; }
  TUNABLES(X_SET)
#undef X_SET
  return false;
}

void printTunables() {
#define X_PRINT(n, v, d) Serial.print(F("  " #n " = ")); Serial.println(v, 3);
  TUNABLES(X_PRINT)
#undef X_PRINT
}

void printHelp() {
  Serial.println(F("Commands: go | line <cm> | detect | abort | stops <0|1> | avoid <0|1> |"));
  Serial.println(F("          filter <0 raw|1 SMA|2 median+EMA|3 fusion> | log <0|1> |"));
  Serial.println(F("          set <name> <value> | get | status | dump | cal | help"));
}

void printStatus() {
  Serial.print(F("state="));       Serial.print(stateName(state));
  Serial.print(F(" x="));          Serial.print(x, 1);
  Serial.print(F(" y="));          Serial.print(y, 1);
  Serial.print(F(" heading="));    Serial.print(theta * RAD_TO_DEG, 1);
  Serial.print(F(" stops="));      Serial.print(stopsDone);
  Serial.print(F(" moving_s="));   Serial.println(movingUs / 1e6f, 2);
  Serial.print(F("sonar raw="));   Serial.print(sonarRaw, 1);
  Serial.print(F(" sma="));        Serial.print(sonarSma, 1);
  Serial.print(F(" medema="));     Serial.print(sonarMedEma, 1);
  Serial.print(F(" fused="));      Serial.print(sonarFused, 1);
  Serial.print(F(" filter="));     Serial.println(sonarFilterMode);
  Serial.print(F("go uses: stops=")); Serial.print(enableStops);
  Serial.print(F(" avoid="));      Serial.println(enableAvoid);
}

// Measures steady wheel speed at several PWM values and fits
// PWM = offset + slope * speed for each wheel (the feedforward model).
void runMotorCalibration() {
  Serial.println(F("# MOTOR CALIBRATION - put the robot on a block, wheels OFF the ground"));
  Serial.println(F("# starting in 3 s"));
  delay(3000);
  float sv[2] = {0, 0}, sp[2] = {0, 0}, svv[2] = {0, 0}, svp[2] = {0, 0};
  int n[2] = {0, 0};
  Serial.println(F("pwm,vL_cms,vR_cms"));
  for (int pwm = 60; pwm <= 220; pwm += 20) {
    setMotors(pwm, pwm);
    delay(700);                     // let the speed settle
    long l0, r0, l1, r1;
    noInterrupts(); l0 = leftTicks; r0 = rightTicks; interrupts();
    unsigned long t0 = micros();
    delay(500);
    noInterrupts(); l1 = leftTicks; r1 = rightTicks; interrupts();
    float dt = (micros() - t0) * 1e-6f;
    float v[2];
    v[0] = (l1 - l0) / LEFT_TICKS_PER_CM * DISTANCE_CORRECTION / dt;
    v[1] = (r1 - r0) / RIGHT_TICKS_PER_CM * DISTANCE_CORRECTION / dt;
    Serial.print(pwm); Serial.print(',');
    Serial.print(v[0], 1); Serial.print(',');
    Serial.println(v[1], 1);
    for (uint8_t k = 0; k < 2; k++) {
      if (v[k] > 3.0f) {
        n[k]++; sv[k] += v[k]; sp[k] += pwm;
        svv[k] += v[k] * v[k]; svp[k] += v[k] * pwm;
      }
    }
  }
  motorsOff();
  for (uint8_t k = 0; k < 2; k++) {
    float den = n[k] * svv[k] - sv[k] * sv[k];
    if (n[k] < 3 || fabsf(den) < 1e-3f) {
      Serial.println(F("# not enough data for one wheel - check wiring/encoders"));
      continue;
    }
    float slope = (n[k] * svp[k] - sv[k] * sp[k]) / den;
    float off = (sp[k] - slope * sv[k]) / n[k];
    if (k == 0) { ffLOff = off; ffLSlope = slope; } else { ffROff = off; ffRSlope = slope; }
    Serial.print(k == 0 ? F("# LEFT ") : F("# RIGHT"));
    Serial.print(F("  offset="));
    Serial.print(off, 2);
    Serial.print(F("  slope="));
    Serial.print(slope, 3);
    Serial.println(F("   (applied - copy into the TUNABLES defaults)"));
  }
  resetOdometry();
}

void handleCommand(char* line) {
  char* cmd = strtok(line, " \t");
  char* a1  = strtok(NULL, " \t");
  char* a2  = strtok(NULL, " \t");
  if (!cmd) return;

  if (strcmp_P(cmd, PSTR("help")) == 0) {
    printHelp();
  } else if (strcmp_P(cmd, PSTR("go")) == 0) {
    if (!isRunning()) startRun(COURSE_DISTANCE_CM, enableStops, enableAvoid, false);
  } else if (strcmp_P(cmd, PSTR("line")) == 0) {
    if (!isRunning()) startRun(a1 ? atof(a1) : 200.0f, false, false, false);
  } else if (strcmp_P(cmd, PSTR("detect")) == 0) {
    if (!isRunning()) startRun(COURSE_DISTANCE_CM, false, false, true);
  } else if (strcmp_P(cmd, PSTR("abort")) == 0) {
    if (isRunning() || state == ST_COUNTDOWN) {
      if (state == ST_COUNTDOWN) { motorsOff(); enterState(ST_IDLE); }
      else finishRun(ST_FAULT, FAULT_ABORT);
    }
  } else if (strcmp_P(cmd, PSTR("stops")) == 0 && a1) {
    enableStops = atoi(a1) != 0;
    printStatus();
  } else if (strcmp_P(cmd, PSTR("avoid")) == 0 && a1) {
    enableAvoid = atoi(a1) != 0;
    printStatus();
  } else if (strcmp_P(cmd, PSTR("filter")) == 0 && a1) {
    sonarFilterMode = (uint8_t)constrain(atoi(a1), 0, 3);
    Serial.print(F("filter = "));
    Serial.println(sonarFilterMode);
  } else if (strcmp_P(cmd, PSTR("log")) == 0 && a1) {
    liveLog = atoi(a1) != 0;
    if (liveLog) printTelemetryHeader();
  } else if (strcmp_P(cmd, PSTR("set")) == 0 && a1 && a2) {
    if (setTunable(a1, atof(a2))) {
      Serial.print(F("ok "));
      Serial.print(a1);
      Serial.print(F(" = "));
      Serial.println(atof(a2), 3);
    } else {
      Serial.println(F("unknown name - type 'get'"));
    }
  } else if (strcmp_P(cmd, PSTR("get")) == 0) {
    printTunables();
  } else if (strcmp_P(cmd, PSTR("status")) == 0) {
    printStatus();
  } else if (strcmp_P(cmd, PSTR("dump")) == 0) {
    if (!isRunning()) dumpLog();
  } else if (strcmp_P(cmd, PSTR("cal")) == 0) {
    if (!isRunning()) runMotorCalibration();
  } else {
    Serial.println(F("? type 'help'"));
  }
}

void pollSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        handleCommand(cmdBuf);
        cmdLen = 0;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = c;
    }
  }
}

// =====================================================================
// SETUP & LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);

  pinMode(LEFT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);
  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(RED_LED, OUTPUT);
  pinMode(GREEN_LED, OUTPUT);
  pinMode(YELLOW_LED, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER),  leftEncoderISR,  RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER), rightEncoderISR, RISING);

  motorsOff();
  writeLeds(false, false, false);
  resetOdometry();
  lastControlUs = micros();
  lastPingMs = millis();

  Serial.println(F("PDE4446 CONTROLLER v3 READY"));
  Serial.println(F("Hold a hand in front of the sensor for 1 s (then remove) or type 'go'."));
  printHelp();
}

void loop() {
  pollSerial();

  unsigned long nowUs = micros();
  if (nowUs - lastControlUs >= CONTROL_PERIOD_US) {
    float dt = (nowUs - lastControlUs) * 1e-6f;
    lastControlUs = nowUs;
    if (dt > 0.05f) dt = 0.05f;
    controlTick(dt);
  }

  unsigned long nowMs = millis();
  if (nowMs - lastPingMs >= SONAR_PERIOD_MS) {
    lastPingMs = nowMs;
    sonarPing();
  }

  updateLeds(nowMs);
}
