#include <Arduino.h>
#include <math.h>

// =====================================================================
// PDE4446 MOTION CONTROL COURSEWORK  -  v2
// Pololu (TI-RSLK / Romi style) 2-wheel chassis, single-channel encoders,
// HC-SR04 ultrasonic, 3 LEDs.
//
// WHAT CHANGED vs v1 (and why)
//  1. Odometry pose (x, y, heading) is tracked for the WHOLE run and never
//     reset. v1 reset the encoders after every stop/avoid, so any heading
//     error picked up while braking/coasting was silently "accepted" and the
//     robot drifted further each segment -> worst at the end of the course.
//  2. Straight-line control now holds heading = 0 AND pulls the robot back
//     onto the original line (y = 0) - a cross-track outer loop. Holding
//     equal wheel distances alone keeps a constant angle, it doesn't fix
//     sideways offset.
//  3. The integral term actually works now. In v1 it decayed 3% per loop
//     (~200 loops/s) and was capped at 0.4 PWM, so it did nothing and a
//     steady motor mismatch left a permanent heading offset.
//  4. Fixed-rate control loop (10 ms) with filtered derivative -> less
//     encoder-quantisation jitter in the D term.
//  5. Obstacle avoidance re-designed geometrically. In v1 the robot started
//     a 45-deg diagonal only 10 cm from the cone, so it was still inside the
//     cone's width when it reached it -> head-on / corner hits. Now it:
//       - slows down early, triggers at 25 cm, stops, re-measures
//       - backs up if it is too close for a clean 45-deg escape
//       - pivots IN PLACE (no forward creep) to absolute headings
//       - drives each leg until the odometry says the lateral/forward
//         clearance is reached (not a blind leg length)
//       - computes the side-leg length so the chassis clears the cone's
//         FAR side before turning back (v1's 2 cm side leg was too short)
//  6. Course progress = distance along the ORIGINAL path (pose x). v1 added
//     the full diagonal-leg length, so it over-counted after an avoidance
//     and finished short.
//  7. Acceleration ramp at every start + smooth stops -> less wheel slip,
//     which is the one heading error encoders cannot see.
//  8. Explicit operating-mode state machine driving the LEDs.
// =====================================================================

// ---------------- MOTOR PINS ----------------
const int LEFT_DIR  = 7;
const int LEFT_PWM  = 5;
const int RIGHT_DIR = 8;
const int RIGHT_PWM = 6;

// ---------------- ENCODER PINS ----------------
const int LEFT_ENCODER  = 2;
const int RIGHT_ENCODER = 3;

// ---------------- ULTRASONIC SENSOR ----------------
const int TRIG_PIN = 9;
const int ECHO_PIN = 10;

// ---------------- LED PINS ----------------
const int RED_LED    = A2;
const int GREEN_LED  = A0;
const int YELLOW_LED = A1;

// =====================================================================
// COURSE SETTINGS
// =====================================================================
const float COURSE_DISTANCE_CM         = 446.8f; // <-- change when the real length is known
const float STOP_COAST_COMPENSATION_CM = 1.0f;   // robot decelerates before the end now, so small

const unsigned long DRIVE_TIME_MS = 3000;  // drive time between stops (avoidance time excluded)
const unsigned long STOP_TIME_MS  = 1000;
const int NUMBER_OF_STOPS = 3;

// =====================================================================
// ENCODER / GEOMETRY CALIBRATION
// =====================================================================
const float LEFT_TICKS_PER_CM  = 15.30f;
const float RIGHT_TICKS_PER_CM = 15.69f;
const float DISTANCE_CORRECTION_FACTOR = 1.00f; // tune total distance (0.97 - 1.03)

// Your measured L-R wheel difference for a 45-deg turn. Wheel base follows from it:
// diff = wheelBase * (pi/4)  ->  wheelBase = 11.5 / 0.785 = 14.6 cm.
// Tuning rule: pivots come out too SMALL (e.g. 40 deg) -> INCREASE this value;
// too BIG -> DECREASE it. It also scales how odometry measures heading.
const float DIFF_CM_PER_45_DEG = 11.5f;
const float WHEEL_BASE_CM      = DIFF_CM_PER_45_DEG / (PI / 4.0f);

// =====================================================================
// MOTOR SPEEDS
// =====================================================================
const int BASE_SPEED        = 135; // normal travelling speed
const int SLOW_SPEED        = 75;  // obstacle approach speed
const int AVOID_SPEED       = 110; // legs of the avoidance manoeuvre (still below BASE)
const int REVERSE_SPEED     = 65;  // backing up if too close to the cone
const int PIVOT_SPEED       = 75;  // in-place turn speed
const int PIVOT_SLOW_SPEED  = 58;  // last few degrees / correction nudges
const int MIN_ACTIVE_PWM    = 48;  // below this the wheels stall
const int MAX_DRIVE_PWM     = 170;
const int MIN_DECEL_SPEED   = 55;

const float ACCEL_PWM_PER_S = 450.0f;  // start-up ramp (0 -> 135 in ~0.3 s)
const unsigned long DECEL_TIME_MS = 550; // ramp down before each scheduled stop
const float DECEL_DISTANCE_CM = 25.0f;   // ramp down before the finish line

// Balance trims (feed-forward). The integral term now learns the rest.
const int LEFT_MOTOR_TRIM   = 7;
const int LEFT_BIAS_OFFSET  = 0;
const int RIGHT_BIAS_OFFSET = 0;

// =====================================================================
// HEADING / LINE-FOLLOWING CONTROLLER
// Error unit = cm of wheel-travel difference (same unit as your v1 KP)
// =====================================================================
const float KP = 2.85f;
const float KI = 1.20f;   // PWM per (cm * s)  - real integral now
const float KD = 0.40f;

const float INTEGRAL_TERM_LIMIT_PWM = 20.0f; // max PWM the integral may contribute
const float INTEGRAL_ACTIVE_BAND_CM = 3.0f;  // only integrate small errors (no wind-up after turns)
const float DERIV_FILTER_ALPHA      = 0.25f; // 0..1, lower = smoother D term
const float MAX_CORRECTION_RATIO    = 0.30f; // correction limit as fraction of base speed
const float MIN_CORRECTION_PWM      = 18.0f; // ...but always allow at least this much

// Cross-track (return-to-line) outer loop
const float CROSS_TRACK_GAIN      = 0.015f; // rad of heading per cm off the line
const float MAX_CROSS_TRACK_RAD   = 0.10f;  // max 5.7 deg correction angle

const unsigned long CONTROL_PERIOD_MS = 10;

// =====================================================================
// ULTRASONIC / OBSTACLE DETECTION
// =====================================================================
const unsigned long SONAR_PERIOD_MS = 35;  // >= 30 ms so old echoes die out
const int MIN_VALID_ECHO_CM = 2;
const int MAX_VALID_ECHO_CM = 130;
const unsigned long SONAR_TIMEOUT_US = (unsigned long)(MAX_VALID_ECHO_CM + 20) * 58UL;

const int SLOW_DISTANCE_CM  = 50;  // start slowing (was 35 - too late at full speed)
const int SLOW_RELEASE_CM   = 65;  // hysteresis for false alarms
const int DETECT_TRIGGER_CM = 25;  // start avoidance (was 10 - far too close for 45 deg)
const int EMERGENCY_CM      = 8;   // single reading this close -> avoid immediately

const int SLOW_CONFIRM            = 2;  // consecutive readings
const int TRIGGER_CONFIRM         = 2;
const int RELEASE_CONFIRM         = 4;
const int RELEASE_CONFIRM_NO_ECHO = 20; // no echo for ~0.7 s -> release slow mode

// Distance from the wheel-axle centre to the sensor face.
const float SENSOR_OFFSET_CM = 7.0f;
// The sonar sees the cone's sloped side at sensor height; the 13 cm base
// sticks out further than that. Subtract this to get the base edge.
const float CONE_BASE_ALLOWANCE_CM = 3.0f;

// =====================================================================
// AVOIDANCE GEOMETRY
// =====================================================================
const float CHASSIS_RADIUS_CM   = 7.0f;   // 14 cm chassis
const float CONE_HALF_WIDTH_CM  = 6.5f;   // 13 cm base
const float CONE_DEPTH_CM       = 13.0f;
const float MIN_OBSTACLE_GAP_CM = 4.0f;
const float SAFETY_MARGIN_CM    = 1.5f;
// One sonar can't tell if the cone is a little left/right of our line.
// Its beam is ~ +/-15 deg wide, so allow for some lateral uncertainty.
const float CONE_POSITION_UNCERTAINTY_CM = 3.0f;
const float AVOID_ANGLE_DEG     = 45.0f;
const float SIDE_TRAVEL_MIN_CM  = 2.0f;   // minimum parallel leg
const float AVOID_SIDE          = -1.0f;  // -1 = pass on the RIGHT, +1 = pass on the LEFT
const float RETURN_STOP_EARLY_CM = 0.8f;  // stop return leg slightly early (coast)

// Pivot tuning
const float PIVOT_EARLY_STOP_DEG = 4.0f;  // cut power this early to allow for coast
const float PIVOT_SLOWDOWN_DEG   = 15.0f;
const float PIVOT_TOLERANCE_DEG  = 1.5f;
const unsigned long PIVOT_SETTLE_MS = 120;
const unsigned long SETTLE_MS       = 100;

// Timeouts
const unsigned long PIVOT_TIMEOUT_MS = 4000;
const unsigned long LEG_TIMEOUT_MS   = 8000;

// Path line (original route) in odometry frame
const float PATH_Y = 0.0f;

// =====================================================================
// OPERATING MODES / LEDs
// =====================================================================
enum RobotMode { MODE_IDLE, MODE_DRIVE, MODE_SLOW, MODE_AVOID, MODE_STOP, MODE_DONE, MODE_FAULT };
RobotMode robotMode = MODE_IDLE;

// LED meaning (for the README / demo):
//   IDLE   : red blinking (start countdown)
//   DRIVE  : green
//   SLOW   : yellow           (obstacle seen, slowing)
//   AVOID  : yellow blinking  (avoidance manoeuvre)
//   STOP   : red              (scheduled stop)
//   DONE   : red + yellow + green
//   FAULT  : red fast blink

void writeLEDs(bool r, bool y, bool g) {
  digitalWrite(RED_LED,    r ? HIGH : LOW);
  digitalWrite(YELLOW_LED, y ? HIGH : LOW);
  digitalWrite(GREEN_LED,  g ? HIGH : LOW);
}

void updateLEDs() {
  unsigned long t = millis();
  bool blinkSlow = (t / 250) % 2;
  bool blinkFast = (t / 100) % 2;
  switch (robotMode) {
    case MODE_IDLE:  writeLEDs(blinkSlow, false, false); break;
    case MODE_DRIVE: writeLEDs(false, false, true);      break;
    case MODE_SLOW:  writeLEDs(false, true,  false);     break;
    case MODE_AVOID: writeLEDs(false, blinkFast, false); break;
    case MODE_STOP:  writeLEDs(true,  false, false);     break;
    case MODE_DONE:  writeLEDs(true,  true,  true);      break;
    case MODE_FAULT: writeLEDs(blinkFast, false, false); break;
  }
}

const char *modeName(RobotMode m) {
  switch (m) {
    case MODE_IDLE:  return "IDLE";
    case MODE_DRIVE: return "DRIVE";
    case MODE_SLOW:  return "SLOW";
    case MODE_AVOID: return "AVOID";
    case MODE_STOP:  return "STOP";
    case MODE_DONE:  return "DONE";
    case MODE_FAULT: return "FAULT";
  }
  return "?";
}

float poseX = 0.0f, poseY = 0.0f, poseTheta = 0.0f; // declared early for logging

void setMode(RobotMode m) {
  if (m != robotMode) {
    robotMode = m;
    Serial.print(F("[MODE] "));
    Serial.print(modeName(m));
    Serial.print(F("  x="));
    Serial.print(poseX, 1);
    Serial.print(F(" y="));
    Serial.print(poseY, 1);
    Serial.print(F(" th="));
    Serial.println(poseTheta * RAD_TO_DEG, 1);
  }
  updateLEDs();
}

// =====================================================================
// ENCODERS + ODOMETRY
// Single-channel encoders can't tell direction, so we use the last
// commanded direction of each wheel. We always stop + settle before
// reversing a wheel, so coasting ticks get the right sign.
// =====================================================================
volatile long leftTicks  = 0;
volatile long rightTicks = 0;

void leftEncoderISR()  { leftTicks++;  }
void rightEncoderISR() { rightTicks++; }

long odoLastLeft  = 0;
long odoLastRight = 0;
int  leftDirSign  = 1;
int  rightDirSign = 1;

void getEncoderCounts(long &left, long &right) {
  noInterrupts();
  left  = leftTicks;
  right = rightTicks;
  interrupts();
}

float wrapAngle(float a) {
  while (a >  PI) a -= 2.0f * PI;
  while (a < -PI) a += 2.0f * PI;
  return a;
}

void updateOdometry() {
  long l, r;
  getEncoderCounts(l, r);
  long dl = l - odoLastLeft;
  long dr = r - odoLastRight;
  if (dl == 0 && dr == 0) return;
  odoLastLeft  = l;
  odoLastRight = r;

  float dL = leftDirSign  * (dl / LEFT_TICKS_PER_CM)  * DISTANCE_CORRECTION_FACTOR;
  float dR = rightDirSign * (dr / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;

  float ds    = 0.5f * (dL + dR);
  float dTh   = (dR - dL) / WHEEL_BASE_CM;       // CCW (left) positive
  float midTh = poseTheta + 0.5f * dTh;

  poseX     += ds * cos(midTh);                  // along the original path
  poseY     += ds * sin(midTh);                  // left of the path is +
  poseTheta  = wrapAngle(poseTheta + dTh);
}

// =====================================================================
// MOTORS   (DIR LOW = FORWARD, HIGH = REVERSE)
// =====================================================================
int currentLeftPWM  = 0;
int currentRightPWM = 0;

void setMotorsRaw(int leftPwm, int rightPwm, bool leftReverse, bool rightReverse) {
  updateOdometry(); // book ticks with the OLD direction first

  leftPwm  = constrain(leftPwm,  0, 255);
  rightPwm = constrain(rightPwm, 0, 255);

  if (leftPwm > 0) {
    leftDirSign = leftReverse ? -1 : 1;
    digitalWrite(LEFT_DIR, leftReverse ? HIGH : LOW);
  }
  if (rightPwm > 0) {
    rightDirSign = rightReverse ? -1 : 1;
    digitalWrite(RIGHT_DIR, rightReverse ? HIGH : LOW);
  }

  analogWrite(LEFT_PWM,  leftPwm);
  analogWrite(RIGHT_PWM, rightPwm);
  currentLeftPWM  = leftPwm;
  currentRightPWM = rightPwm;
}

void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
  currentLeftPWM  = 0;
  currentRightPWM = 0;
}

// Wait while still counting coast ticks and blinking LEDs.
void waitMs(unsigned long ms) {
  unsigned long t0 = millis();
  while (millis() - t0 < ms) {
    updateOdometry();
    updateLEDs();
  }
}

// Ramp both wheels down together over ~100 ms, then let it settle.
void smoothStop() {
  const int steps = 5;
  int l0 = currentLeftPWM, r0 = currentRightPWM;
  if (l0 > 0 || r0 > 0) {
    for (int i = steps - 1; i >= 0; i--) {
      int l = (l0 * i) / steps;
      int r = (r0 * i) / steps;
      analogWrite(LEFT_PWM, l);
      analogWrite(RIGHT_PWM, r);
      currentLeftPWM = l;
      currentRightPWM = r;
      waitMs(20);
    }
  }
  stopMotors();
  waitMs(SETTLE_MS);
}

// =====================================================================
// ULTRASONIC
// =====================================================================
const int NO_ECHO = 999;

int readSonarCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, SONAR_TIMEOUT_US);
  if (duration == 0) return NO_ECHO;

  int d = (int)(duration * 0.0343f / 2.0f);
  if (d < MIN_VALID_ECHO_CM || d > MAX_VALID_ECHO_CM) return NO_ECHO;
  return d;
}

// Median of 3 readings (used when standing still before the manoeuvre)
int readSonarMedian3() {
  int a = readSonarCm(); waitMs(SONAR_PERIOD_MS);
  int b = readSonarCm(); waitMs(SONAR_PERIOD_MS);
  int c = readSonarCm();
  if (a > b) { int t = a; a = b; b = t; }
  if (b > c) { int t = b; b = c; c = t; }
  if (a > b) { int t = a; a = b; b = t; }
  return b;
}

bool slowMode = false;
int slowCount = 0, triggerCount = 0, releaseCount = 0, noEchoCount = 0;

void resetSonarState() {
  slowMode = false;
  slowCount = triggerCount = releaseCount = noEchoCount = 0;
}

// Returns true when avoidance should start.
bool processSonar(int d) {
  bool valid = (d != NO_ECHO);

  if (valid && d <= EMERGENCY_CM) return true;

  if (valid && d <= DETECT_TRIGGER_CM) {
    if (++triggerCount >= TRIGGER_CONFIRM) { triggerCount = 0; return true; }
  } else if (valid) {
    triggerCount = 0;     // a no-echo reading keeps the count (cones scatter sound)
  }

  if (valid && d <= SLOW_DISTANCE_CM) {
    releaseCount = noEchoCount = 0;
    if (++slowCount >= SLOW_CONFIRM) slowMode = true;
  } else {
    slowCount = 0;
    if (slowMode) {
      if (valid && d >= SLOW_RELEASE_CM) {
        if (++releaseCount >= RELEASE_CONFIRM) slowMode = false;
      } else if (!valid) {
        if (++noEchoCount >= RELEASE_CONFIRM_NO_ECHO) slowMode = false;
      }
    }
  }
  return false;
}

// =====================================================================
// HEADING CONTROLLER (PID on heading + cross-track outer loop)
// =====================================================================
struct HeadingController {
  float integral;
  float dFiltered;
  float lastTheta;
  unsigned long lastMicros;
  bool primed;
};

HeadingController mainCtrl; // straight path - keeps its integral for the whole run
HeadingController legCtrl;  // avoidance legs

void resetController(HeadingController &c, bool keepIntegral) {
  if (!keepIntegral) c.integral = 0.0f;
  c.dFiltered = 0.0f;
  c.lastTheta = poseTheta;
  c.lastMicros = micros();
  c.primed = false;
}

// thetaRef in rad (path frame). holdLine: also steer back onto y = lineY
// (only meaningful when thetaRef == 0).
void computeWheelPwm(HeadingController &c, float baseSpeed, float thetaRef,
                     bool holdLine, float lineY, bool reverse,
                     int &leftPwm, int &rightPwm) {
  unsigned long now = micros();
  float dt = (now - c.lastMicros) * 1e-6f;
  if (!c.primed || dt <= 0.0f || dt > 0.1f) dt = CONTROL_PERIOD_MS * 1e-3f;
  c.lastMicros = now;

  float ref = thetaRef;
  if (holdLine && !reverse) {
    float yErr = poseY - lineY;
    ref += constrain(-CROSS_TRACK_GAIN * yErr, -MAX_CROSS_TRACK_RAD, MAX_CROSS_TRACK_RAD);
  }

  // + error => robot must turn left (CCW) => right wheel faster
  float errCm = wrapAngle(ref - poseTheta) * WHEEL_BASE_CM;

  // derivative on measurement (no kick when ref changes), low-pass filtered
  float rateCm = c.primed ? (-wrapAngle(poseTheta - c.lastTheta) / dt) * WHEEL_BASE_CM : 0.0f;
  c.lastTheta = poseTheta;
  c.primed = true;
  c.dFiltered += DERIV_FILTER_ALPHA * (rateCm - c.dFiltered);

  if (fabs(errCm) < INTEGRAL_ACTIVE_BAND_CM && baseSpeed >= MIN_ACTIVE_PWM) {
    c.integral += errCm * dt;
    float lim = INTEGRAL_TERM_LIMIT_PWM / KI;
    c.integral = constrain(c.integral, -lim, lim);
  }

  float out = KP * errCm + KI * c.integral + KD * c.dFiltered;
  float maxCorr = max(baseSpeed * MAX_CORRECTION_RATIO, MIN_CORRECTION_PWM);
  float corr = constrain(out, -maxCorr, maxCorr);
  if (reverse) corr = -corr; // steering flips when driving backwards

  float l = baseSpeed - corr + LEFT_MOTOR_TRIM + LEFT_BIAS_OFFSET;
  float r = baseSpeed + corr + RIGHT_BIAS_OFFSET;

  leftPwm  = (int)constrain(l, (float)MIN_ACTIVE_PWM, (float)MAX_DRIVE_PWM);
  rightPwm = (int)constrain(r, (float)MIN_ACTIVE_PWM, (float)MAX_DRIVE_PWM);
}

// =====================================================================
// IN-PLACE PIVOT TO AN ABSOLUTE HEADING
// =====================================================================
bool courseFault = false;

bool pivotTo(float targetRad) {
  smoothStop();
  const float early = PIVOT_EARLY_STOP_DEG * DEG_TO_RAD;
  const float tol   = PIVOT_TOLERANCE_DEG * DEG_TO_RAD;
  const float slowB = PIVOT_SLOWDOWN_DEG * DEG_TO_RAD;

  for (int pass = 0; pass < 3; pass++) {
    updateOdometry();
    float err = wrapAngle(targetRad - poseTheta);
    if (fabs(err) <= tol) return true;

    bool turnLeft = (err > 0.0f);
    float stopBand = (pass == 0) ? early : tol * 0.5f;
    unsigned long t0 = millis();

    while (true) {
      updateOdometry();
      updateLEDs();
      err = wrapAngle(targetRad - poseTheta);
      if (turnLeft  && err <=  stopBand) break;
      if (!turnLeft && err >= -stopBand) break;
      if (millis() - t0 > PIVOT_TIMEOUT_MS) {
        stopMotors();
        Serial.println(F("ERROR: pivot timeout"));
        courseFault = true;
        return false;
      }
      int pwm = (pass == 0 && fabs(err) > slowB) ? PIVOT_SPEED : PIVOT_SLOW_SPEED;
      // turn left: left wheel back, right wheel forward
      setMotorsRaw(pwm, pwm, turnLeft, !turnLeft);
    }
    stopMotors();
    waitMs(PIVOT_SETTLE_MS);
  }
  return true; // any small residual is removed by the next leg's heading hold
}

// =====================================================================
// DRIVE ONE LEG AT A FIXED HEADING UNTIL A POSE CONDITION IS MET
// =====================================================================
enum LegStop { UNTIL_X_ABOVE, UNTIL_X_BELOW, UNTIL_SIDEY_ABOVE, UNTIL_SIDEY_BELOW };

bool driveLeg(float thetaRef, int speed, bool reverse, LegStop cond, float target,
              bool holdLine, float lineY) {
  resetController(legCtrl, false);
  unsigned long t0 = millis(), lastCtrl = 0;
  float ramp = 0.0f;

  while (true) {
    updateOdometry();
    updateLEDs();

    float m = (cond == UNTIL_X_ABOVE || cond == UNTIL_X_BELOW) ? poseX : AVOID_SIDE * poseY;
    bool done = (cond == UNTIL_X_ABOVE || cond == UNTIL_SIDEY_ABOVE) ? (m >= target) : (m <= target);
    if (done) break;

    if (millis() - t0 > LEG_TIMEOUT_MS) {
      stopMotors();
      Serial.println(F("ERROR: leg timeout"));
      courseFault = true;
      return false;
    }

    unsigned long now = millis();
    if (now - lastCtrl >= CONTROL_PERIOD_MS) {
      lastCtrl = now;
      ramp = (ramp < MIN_ACTIVE_PWM) ? MIN_ACTIVE_PWM : ramp + ACCEL_PWM_PER_S * CONTROL_PERIOD_MS * 1e-3f;
      if (ramp > speed) ramp = speed;
      int l, r;
      computeWheelPwm(legCtrl, ramp, thetaRef, holdLine, lineY, reverse, l, r);
      setMotorsRaw(l, r, reverse, reverse);
    }
  }
  smoothStop();
  return true;
}

// =====================================================================
// OBSTACLE AVOIDANCE (pose based, returns to the original line y = 0)
//
//          ________________ side leg ________________
//         /                                          \  return diagonal
//  pivot /                [ CONE ]                    \ pivot
//  ---->*-------------------------------------------------*----> continue
//   (back up first if closer than minFace)
//
// clearR    = chassis radius + 4 cm gap + 1.5 cm margin       = 12.5 cm
// halfW     = cone half width 6.5 + 3 cm position uncertainty  =  9.5 cm
// lateral   = halfW + clearR                                   = 22.0 cm
// minFace   = distance (robot centre -> cone base face) needed so the
//             45-deg diagonal passes the near corner with >= clearR
//           = (clearR + halfW*cos45) / sin45                   = 27.2 cm
// side leg  = runs until the return diagonal also clears the far corner
// =====================================================================
bool avoidObstacle(float coneNearX, float coneY) {
  setMode(MODE_AVOID);
  smoothStop();

  // Re-measure while standing still; keep the more conservative (closer) estimate
  int d = readSonarMedian3();
  if (d != NO_ECHO) {
    float x2 = poseX + SENSOR_OFFSET_CM + d - CONE_BASE_ALLOWANCE_CM;
    if (x2 < coneNearX) coneNearX = x2;
  }

  const float a        = AVOID_ANGLE_DEG * DEG_TO_RAD;
  const float clearR   = CHASSIS_RADIUS_CM + MIN_OBSTACLE_GAP_CM + SAFETY_MARGIN_CM;
  const float halfW    = CONE_HALF_WIDTH_CM + CONE_POSITION_UNCERTAINTY_CM;
  const float lateral  = halfW + clearR;
  const float minFace  = (clearR + halfW * cos(a)) / sin(a);
  const float diagFwd  = lateral / tan(a);
  const float coneFarX = coneNearX + CONE_DEPTH_CM;
  const float side     = AVOID_SIDE;

  Serial.print(F("OBSTACLE: base face at x="));
  Serial.print(coneNearX, 1);
  Serial.print(F(" (robot x="));
  Serial.print(poseX, 1);
  Serial.println(F(")"));

  // 0. Too close for a clean 45-deg escape? Back up straight first.
  float startX = coneNearX - minFace;
  if (poseX > startX) {
    Serial.println(F("  backing up"));
    if (!driveLeg(0.0f, REVERSE_SPEED, true, UNTIL_X_BELOW, startX, false, PATH_Y)) return false;
  }

  // 1. Pivot out to 45 deg
  if (!pivotTo(side * a)) return false;

  // 2. Diagonal out until the lateral offset is reached
  float outTarget = side * coneY + lateral;   // measured as side*y
  if (!driveLeg(side * a, AVOID_SPEED, false, UNTIL_SIDEY_ABOVE, outTarget, false, PATH_Y)) return false;

  // 3. Straighten parallel to the path
  if (!pivotTo(0.0f)) return false;

  // 4. Parallel leg past the cone, holding the offset line
  float sideEndX = coneFarX + minFace - diagFwd;
  if (sideEndX < poseX + SIDE_TRAVEL_MIN_CM) sideEndX = poseX + SIDE_TRAVEL_MIN_CM;
  float offsetLineY = coneY + side * lateral;
  if (!driveLeg(0.0f, AVOID_SPEED, false, UNTIL_X_ABOVE, sideEndX, true, offsetLineY)) return false;

  // 5. Pivot back toward the original path
  if (!pivotTo(-side * a)) return false;

  // 6. Diagonal back until we are on the original line
  if (!driveLeg(-side * a, AVOID_SPEED, false, UNTIL_SIDEY_BELOW,
                side * PATH_Y + RETURN_STOP_EARLY_CM, false, PATH_Y)) return false;

  // 7. Straighten onto the original path
  if (!pivotTo(0.0f)) return false;

  resetSonarState();
  Serial.print(F("BACK ON PATH  y="));
  Serial.println(poseY, 1);
  return true;
}

// =====================================================================
// MAIN STRAIGHT DRIVE SEGMENT
// timed = true  -> drive DRIVE_TIME_MS (avoidance time not counted)
// timed = false -> drive until the course distance
// Both stop early if the course end is reached.
// =====================================================================
bool courseComplete = false;

bool driveSegment(int n, bool timed) {
  Serial.print(F("\nSEGMENT "));
  Serial.println(n);

  const float targetX = COURSE_DISTANCE_CM - STOP_COAST_COMPENSATION_CM;
  unsigned long driveMs = 0;
  unsigned long lastMs = millis(), lastCtrl = 0, lastSonar = 0;
  float ramp = 0.0f;

  resetSonarState();
  resetController(mainCtrl, true);
  setMode(MODE_DRIVE);

  while (true) {
    updateOdometry();
    updateLEDs();

    unsigned long now = millis();
    driveMs += now - lastMs;
    lastMs = now;

    if (timed && driveMs >= DRIVE_TIME_MS) break;
    if (poseX >= targetX) { courseComplete = true; break; }

    // ---- obstacle sensing ----
    if (now - lastSonar >= SONAR_PERIOD_MS) {
      lastSonar = now;
      int d = readSonarCm();
      if (processSonar(d)) {
        float coneNearX = poseX + SENSOR_OFFSET_CM + d - CONE_BASE_ALLOWANCE_CM;
        if (!avoidObstacle(coneNearX, poseY)) return false;
        // resume: normal speed again, timer continues where it was
        ramp = 0.0f;
        lastMs = millis();
        resetController(mainCtrl, true);
        setMode(MODE_DRIVE);
        continue;
      }
    }

    // ---- speed + heading control ----
    if (now - lastCtrl >= CONTROL_PERIOD_MS) {
      lastCtrl = now;

      float target = slowMode ? SLOW_SPEED : BASE_SPEED;

      if (timed && driveMs < DRIVE_TIME_MS) {
        unsigned long rem = DRIVE_TIME_MS - driveMs;
        if (rem < DECEL_TIME_MS) {
          float s = (float)BASE_SPEED * rem / DECEL_TIME_MS;
          if (s < MIN_DECEL_SPEED) s = MIN_DECEL_SPEED;
          if (s < target) target = s;
        }
      }

      float remCm = targetX - poseX;
      if (remCm < DECEL_DISTANCE_CM) {
        float s = BASE_SPEED * remCm / DECEL_DISTANCE_CM;
        if (s < MIN_DECEL_SPEED) s = MIN_DECEL_SPEED;
        if (s < target) target = s;
      }

      // acceleration limit (deceleration is immediate)
      if (ramp < target) {
        ramp = (ramp < MIN_ACTIVE_PWM) ? MIN_ACTIVE_PWM : ramp + ACCEL_PWM_PER_S * CONTROL_PERIOD_MS * 1e-3f;
        if (ramp > target) ramp = target;
      } else {
        ramp = target;
      }

      int l, r;
      computeWheelPwm(mainCtrl, ramp, 0.0f, true, PATH_Y, false, l, r);
      setMotorsRaw(l, r, false, false);
      setMode(slowMode ? MODE_SLOW : MODE_DRIVE);
    }
  }

  smoothStop();
  Serial.print(F("Segment "));
  Serial.print(n);
  Serial.print(F(" done  x="));
  Serial.print(poseX, 1);
  Serial.print(F(" y="));
  Serial.print(poseY, 1);
  Serial.print(F(" th="));
  Serial.println(poseTheta * RAD_TO_DEG, 1);
  return true;
}

void scheduledStop(int n) {
  Serial.print(F("SCHEDULED STOP "));
  Serial.println(n);
  stopMotors();
  setMode(MODE_STOP);
  waitMs(STOP_TIME_MS);
}

// =====================================================================
// SETUP / LOOP
// =====================================================================
void setup() {
  Serial.begin(115200);  // 9600 baud printing can block the control loop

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

  stopMotors();
  Serial.println(F("PDE4446 CONTROLLER READY - place robot aligned with the path"));
  setMode(MODE_IDLE);
  waitMs(5000);

  // Start pose = origin, heading along the path
  getEncoderCounts(odoLastLeft, odoLastRight);
  poseX = poseY = poseTheta = 0.0f;
  resetController(mainCtrl, false);
}

void loop() {
  bool ok = true;

  for (int s = 1; s <= NUMBER_OF_STOPS && ok && !courseComplete; s++) {
    ok = driveSegment(s, true);
    if (ok && !courseComplete) scheduledStop(s);
  }
  if (ok && !courseComplete) {
    Serial.println(F("CONTINUING TO FINAL COURSE DISTANCE"));
    ok = driveSegment(NUMBER_OF_STOPS + 1, false);
  }

  stopMotors();
  setMode((ok && !courseFault) ? MODE_DONE : MODE_FAULT);

  Serial.print(F("FINAL x="));
  Serial.print(poseX, 1);
  Serial.print(F(" / "));
  Serial.print(COURSE_DISTANCE_CM, 1);
  Serial.print(F("  y="));
  Serial.print(poseY, 1);
  Serial.print(F("  th="));
  Serial.println(poseTheta * RAD_TO_DEG, 1);

  while (true) {
    stopMotors();
    updateLEDs();
  }
}
