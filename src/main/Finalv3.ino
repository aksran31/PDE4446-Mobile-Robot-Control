#include <Arduino.h>
#include <math.h>

// =====================================================
// PDE4446 MOTION CONTROL COURSEWORK  -  FINAL v6.8
// v6.8 (marked "v6.8"):
//  - slow mode starts earlier (95 cm instead of 70 cm) so the slow-down is
//    long enough to see before the curve starts (55 cm)
//    (note: the catch-up holds the robot to the planned stops, so the straight
//    speed is set by STOP_SPACING_CM, and the 3-stops rule caps it)
// v6.7 (marked "v6.7"):
//  - VISIBLE slow-down at the obstacle: slow mode 85, arc 95 (normal 120)
//  - FINAL DASH: after the 3rd stop the robot drives at FINAL_SPEED (150) to
//    the finish - wins back the time spent slowing for the obstacle without
//    moving the 3 stops. Slows down smoothly over the last FINISH_SLOW_CM.
//  - CATCH-UP: after slowing for the obstacle the robot speeds up (max
//    CATCHUP_MAX_SPEED) for the rest of that 3 s interval so the stops stay
//    near 105 / 210 / 315 cm wherever the box is - evenly spaced, less time
//    lost. If it is AHEAD of plan (fresh battery) it eases off a little, so
//    the 3rd stop can't drift onto the finish line.
// v6.6 (marked "v6.6") - course in ~16 s from switch-on:
//  - start delay 5 s -> 2 s (START_DELAY_MS)
//  - slow mode 90 -> 100 and obstacle arc 110 -> 115 (still slower than
//    normal driving at 120, as the brief asks)
//  - soft start 1.0 s -> 0.8 s
// v6.5 changes (marked "v6.5") - faster course:
//  - driving speed 110 -> 120. The 3 x (3 s + 1 s) is fixed by the brief, so
//    the only time to win is the last stretch after the 3rd stop: faster
//    driving puts the 3rd stop closer to the finish (~331 of 368 cm)
//  - safety: if the finish is reached before all 3 stops (e.g. a much faster
//    battery), the robot stops at the finish instead of driving past it
// v6.4 changes (marked "v6.4"):
//  - course +3 cm (368 cm)
//  - LINE HOLD: the robot also tracks how far it is sideways from the line
//    (from the encoder heading) and gently steers back onto it, so small
//    knocks at the stops no longer leave a 1-3 cm wander in the path
//  - fix: after the obstacle the drift correction was counted twice
// v6.3 changes (marked "v6.3") - smoother motion, no jerks:
//  - SPEED SLEW: every speed change (slow mode, obstacle arc, back to normal)
//    is now gradual instead of a jump
//  - STEERING at a fixed 100 Hz with a limit on how fast each wheel's power
//    may change -> no twitching from single encoder ticks
//  - gentler final cut-off when stopping
// v6.2 changes (all marked "v6.2"):
//  - SOFT START: speed builds up gradually and reaches full speed within 1 s,
//    at the start and after every stop (also a stop during the obstacle arc)
//  - SMOOTH STOPS: slows down gradually before every stop, also when a stop
//    falls during the obstacle arc (before: motors were cut at once), and
//    before the finish line
//  - DRIFT CORRECTION: the robot curved slowly right (20.4 cm over 360 cm).
//    The straight-line PID now steers a matching curve the other way.
// v6: the 3-second timer also runs during the obstacle arc. If the time is
//     up mid-arc, the robot stops right there for 1 s (red LED), counts it as
//     one of the 3 stops, then continues the same arc from where it stopped.
// v5 changes (marked "v5"):
//  - values MEASURED in Step 1C: LEFT_TICKS_PER_CM 15.70, LEFT_MOTOR_TRIM 2,
//    BASE_SPEED 110 (the speed they were calibrated at)
//  - HEADING_TRIM_DEG: deliberate aim correction if a consistent offset remains
//  - SMOOTH ARC AVOIDANCE: one continuous closed-loop curve (no stops):
//    the robot follows a planned heading-vs-distance profile
//    (arc out -> diagonal -> arc straight -> pass -> arc in -> diagonal -> arc straight)
//    and returns to the ORIGINAL heading
//  - obstacle detected earlier (55 cm) so the arcs have room
// Straight-line PID + 14cm chassis / 4cm gap / shallow-angle side bypass
// v4 changes (all marked "v4"):
//  - straightness: working integral (KI 2, no decay), heading kept across
//    the 3 stops, calibrated LEFT_TICKS_PER_CM, no slow-down below PWM 80
//  - obstacle = 10 x 10 x 12 cm box
//  - slow / leg / turn speeds above PWM 90 (left motor stalls below ~70)
//  - ultrasonic pinged every 40 ms (was every loop -> ghost echoes) and
//    avoidance only starts when 3 readings in a row are close AND agree
//    within 6 cm; the manoeuvre is planned from their middle value
// =====================================================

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

// ---------------- ENCODER & DISTANCE CALIBRATION ----------------
const float LEFT_TICKS_PER_CM  = 15.70;  // v5: MEASURED in Step 1C (15.40 -> 39R, 15.55 -> 35R,
                                         //     15.70 -> ~10R, 15.77 -> overshoot) = equal to the right wheel
const float RIGHT_TICKS_PER_CM = 15.69;

// Tune total distance around 446.8 cm
const float DISTANCE_CORRECTION_FACTOR = 1.00; // Multiply measured cm (e.g. 0.97 - 1.03)
const float STOP_COAST_COMPENSATION_CM = 2.50; // Stop early by cm to offset coasting

// ---------------- COURSE SETTINGS ----------------
const float COURSE_DISTANCE_CM = 368;   // v6.4: was 365 (+3 cm)

const unsigned long START_DELAY_MS = 2000;  // v6.6: red LED before the start (was 5 s)
const unsigned long DRIVE_TIME = 3000;
const unsigned long STOP_TIME  = 1000;

const int NUMBER_OF_STOPS = 3;

// ---------------- MOTOR SPEEDS & TUNING ----------------
const int BASE_SPEED  = 120; // v6.5: was 110 - faster course (stops ~109/220/331 cm).
                             //     125 = faster still, but the 3rd stop gets within ~20 cm of the finish.
                             //     Re-check RIGHT_DRIFT_CM after changing this.
const int SLOW_SPEED  = 85;  // v6.7: was 100 - clearly visible slow-down near the obstacle
const int LEG_SPEED   = 95;  // v6.7: was 115 - visibly slower round the obstacle (not lower: left motor stalls in the curve)
const int FINAL_SPEED = 150; // v6.7: speed after the 3rd stop (final dash to the finish)
// v6.7: catch-up after the obstacle
const float STOP_SPACING_CM   = 105.0f;  // planned stops 105/210/315 cm. THIS sets the straight-line
                                         //   speed (the robot speeds up / eases off to hit these).
                                         //   Do not raise: at 112 the 3rd stop reaches ~351-365 cm.
const int   CATCHUP_MAX_SPEED = 150;
const int   CATCHUP_MIN_SPEED = 100;     // when AHEAD of plan (e.g. fresh battery) ease off, not below this
// measured: PWM 110 -> 39 cm/s, PWM 135 -> 52 cm/s  =>  PWM ~ 35 + 1.92 * (cm/s)
const float PWM_OFFSET = 35.0f, PWM_PER_CMPS = 1.92f;
const int PIVOT_SPEED = 90;  // v4: was 72 - outer wheel must clearly turn

const int MIN_ACTIVE_PWM = 48;
const int MAX_DRIVE_PWM  = 165;

// Extra linear / additive / multiplicative tuning knobs
const float SPEED_SCALE_FACTOR = 1.00; // Scales target speed (e.g. 0.90 - 1.15)
const int   LEFT_MOTOR_TRIM    = 2;    // v5: was 7 - run log showed ~+2 is enough
const int   LEFT_BIAS_OFFSET   = 0;    // Direct + / - PWM on left motor
const int   RIGHT_BIAS_OFFSET  = 0;    // Direct + / - PWM on right motor

// ---------------- PID STRAIGHT-LINE CONTROL ----------------
const float KP = 2.85;
const float KI = 2.00;   // v4: was 0.04 - integral now removes the L-R error
const float KD = 0.40;

const float INTEGRAL_LIMIT       = 15.0;  // v4: KI 2 x 15 = 30 PWM max
const float INTEGRAL_DECAY       = 1.00;  // v4: was 0.97 per loop -> integral never built up
const float MAX_CORRECTION_RATIO = 0.28;

// ---------------- DECELERATION ----------------
const unsigned long DECEL_TIME = 800;   // v6.2: was 550 - gentler slow-down before each stop
const int MIN_DECEL_SPEED = 80;   // v4: was 55 - left motor stalls below ~70

// ---------------- v6.2: SOFT START ----------------
// From standstill the speed rises from START_PWM to the wanted speed over
// RAMP_UP_MS (no jump -> no wheel slip). START_PWM is just above the point
// where the left motor starts to turn (~70).
const unsigned long RAMP_UP_MS = 800;   // v6.6: was 1000 - full speed within 0.8 s
const int START_PWM = 78;
// slow down over the last FINISH_SLOW_CM before the finish line
const float FINISH_SLOW_CM = 35.0f;   // v6.7: was 20 - more room to slow down from the final dash

// ---------------- v6.3: SMOOTHING ----------------
const float SPEED_SLEW_PWM_PER_S = 80.0f;   // max change of the driving speed per second (speeding up)
const float SPEED_SLEW_DOWN_PWM_PER_S = 130.0f;  // v6.7: slowing down may be a bit quicker
const unsigned long PID_PERIOD_US = 10000;  // steering updates every 10 ms (100 Hz)
const int MAX_WHEEL_STEP_PWM = 8;           // max change of one wheel's PWM per update
float smoothSpeed = 0.0f;                   // the speed actually used (follows the wanted speed)

// ---------------- v6.4: LINE HOLD ----------------
// Sideways position is estimated from the heading: y += distance * angle.
// The robot steers back onto the line as if aiming at a point LINE_LOOKAHEAD_CM
// ahead on it (bigger = gentler). The correction is limited to a few degrees.
const float LINE_LOOKAHEAD_CM   = 50.0f;
const float LINE_MAX_CORR_CM    = 2.0f;     // max extra L-R steering (~8 deg)
float lateralCm = 0.0f;                     // estimated sideways offset, +ve = right of the line
unsigned long lastSlewMs = 0;

// ---------------- v6.2: DRIFT CORRECTION ----------------
// Run WITHOUT the box, robot centre on the start line, measure where the
// centre ends:  RIGHT of the line -> positive, LEFT -> negative.
// ADD that number to RIGHT_DRIFT_CM (e.g. 20.4 now; next run ends 3 cm
// left -> 17.4). Average 2-3 runs if they vary.
const float RIGHT_DRIFT_CM         = 20.4f;  // measured 14 Dec: slow right curve
const float DRIFT_MEASURED_OVER_CM = 360.0f;
// a slow curve: sideways y = k*s^2/2 -> k = 2y/L^2 (rad per cm); as a
// left-right wheel difference that is TRACK * k per cm driven (set below)

// ---------------- CHASSIS & CONE GEOMETRY ----------------
// Chassis diameter = 14.0 cm -> radius = 7.0 cm
// Obstacle (v4) = 10.0 cm x 10.0 cm x 12.0 cm box -> half-width = 5 cm, depth = 10 cm
// Minimum gap between chassis and obstacle = 4.0 cm (+ 1.5 cm safety margin)
// Required lateral shift = 7.0 + 5.0 + 4.0 + 4.0 (v6 margin) = 20.0 cm
//
// A shallower avoidance angle needs more forward distance to reach the same
// sideways shift, so detection now starts earlier (45 cm instead of 30 cm).
const int SLOW_DISTANCE_CM   = 95;  // v6.8: was 70 - slow down earlier, clearly visible
const int SLOW_RELEASE_CM    = 105; // v6.8: was 80
const int DETECT_TRIGGER_CM  = 55;  // v5: was 45 - the smooth arcs need ~44 cm to get 17.5 cm sideways
const int MIN_VALID_ECHO_CM  = 2;
const int MAX_VALID_ECHO_CM  = 130;

const float CHASSIS_RADIUS_CM    = 7.0f;  // Half of 14 cm chassis diameter
const float CONE_HALF_WIDTH_CM   = 5.0f;  // v4: half of the 10 cm obstacle width
const float CONE_DEPTH_CM        = 10.0f; // v4: obstacle length along the direction of travel
const float MIN_OBSTACLE_GAP_CM  = 4.0f;  // At least 4 cm gap between chassis and cone
const float SAFETY_MARGIN_CM     = 5.0f;  // v6.5: was 4.0 - a bit more room at the higher speed

// ---- Arc shape (main tuning knobs for the avoidance path) ----
// Smaller angle = flatter, less steep path. 45 = old behaviour. Try 25 - 35.
const float AVOID_ANGLE_DEG        = 35.0f;
// Side leg is calculated so the robot is fully past the cone before turning back.
// This is only the minimum length it is allowed to be.
const float MIN_SIDE_TRAVEL_CM     = 2.0f;
// Extra forward distance after the robot's rear clears the back of the cone.
const float RETURN_CLEAR_MARGIN_CM = 3.0f;
// Raise this to start the return earlier (shorter side leg) once testing shows room to spare.
const float RETURN_EARLY_CM        = 0.0f;

// Calibration multipliers for avoidance turns on your floor
const float DIFF_CM_PER_45_DEG   = 11.5f; // Wheel distance difference for a 45 deg turn
const float OUT_ANGLE_SCALE      = 1.00f; // Right turn away from path
const float STRAIGHTEN_SCALE     = 1.00f; // Left turn to straighten parallel
const float RETURN_AIM_SCALE     = 1.00f; // Left turn to aim back to original path
const float FINAL_ALIGN_SCALE    = 1.00f; // Right turn to straighten onto original path
const float INNER_WHEEL_SCALE    = 0.15f; // Gentle inner wheel factor during turn
const float LEG_LENGTH_SCALE     = 1.00f; // Multiplier for calculated diagonal leg length

// ---- Heading recovery after avoidance ----
// Pause after each turn so coasting finishes and is measured
const unsigned long TURN_SETTLE_MS = 250;  // v4: was 80 - robot still coasting, the rest of the turn was never counted
// Wheel-difference tolerance for the final heading check (0.4 cm ~ 1.6 deg)
const float HEADING_TOLERANCE_CM   = 0.4f;
// Maximum number of small correction turns after returning to the path
const int   MAX_HEADING_FIXES      = 2;

// Effective track width, derived from the 45 deg turn calibration:
// wheel distance difference = track * angle(rad)
const float TRACK_WIDTH_CM = DIFF_CM_PER_45_DEG / (PI / 4.0f);

// v6.2: left-right difference to add per cm driven, to cancel the slow curve
const float DRIFT_LR_PER_CM = TRACK_WIDTH_CM * 2.0f * RIGHT_DRIFT_CM
                            / (DRIFT_MEASURED_OVER_CM * DRIFT_MEASURED_OVER_CM);

// ---- v5: heading trim ----
// Leave at 0. If, started from the jig, the robot STILL ends consistently on
// one side, set: HEADING_TRIM_DEG = offset_cm / 7.8  (446.8 cm course)
//   ended RIGHT -> positive value (aims left) ; ended LEFT -> negative value
const float HEADING_TRIM_DEG = 0.0f;
const float HEADING_TRIM_CM  = -TRACK_WIDTH_CM * HEADING_TRIM_DEG * (PI / 180.0f);

// ---- v5: smooth arc avoidance ----
const float ARC_RADIUS_CM        = 30.0f;  // radius of each curve (bigger = gentler)
const float AVOID_MAX_CORR_RATIO = 0.45f;  // steering authority during the arcs
float pidFeedforward = 0.0f;               // added to the PID output (arcs)
float pidMaxCorrRatio = 0.28f;             // current correction limit

int obstacleConfidence = 0;   // kept for compatibility (not used for the trigger in v4)

// v4: obstacle confirmation
const unsigned long PING_INTERVAL_MS = 40;  // >= 40 ms between pings: no ghost echoes
const int OBS_AGREE_CM = 6;                 // the 3 readings must agree within this
int obsHist[3] = {999, 999, 999};
uint8_t obsHistIdx = 0;
unsigned long lastPingMs = 0;

void clearObstacleHistory() {
  obsHist[0] = obsHist[1] = obsHist[2] = 999;
  obsHistIdx = 0;
}

// ---------------- STOP RAMP ----------------
const int STOP_RAMP_STEPS = 8;
const int STOP_RAMP_DELAY = 8;   // v6.3: was 4 - gentler final cut-off (64 ms)

// ---------------- ENCODER COUNTS ----------------
volatile long leftTicks  = 0;
volatile long rightTicks = 0;

// ---------------- PID STATE ----------------
float pidIntegral         = 0.0;
float pidPrevError        = 0.0;
unsigned long lastPidMicros = 0;

// ---------------- HEADING REFERENCE (v4) ----------------
// After the first segment the encoders are NOT reset between segments, so
// the left-right difference (= heading) is held over the whole course.
bool headingRefValid = false;

// ---------------- COURSE PROGRESS ----------------
float courseProgressCm = 0.0;

// ---------------- MOTOR OUTPUT TRACKING ----------------
int currentLeftPWM  = 0;
int currentRightPWM = 0;

// ---------------- OBSTACLE STATE ----------------
bool slowMode = false;

// ---------------- STOP COUNTER (v6) ----------------
int  stopsDone  = 0;      // scheduled stops completed (also those taken mid-arc)
bool finalPhase = false;  // true once all 3 stops are done -> drive to the finish

// ---------------- SAFETY STATE ----------------
bool courseFault = false;

// ---------------- HEADING TRACKING ----------------
// Accumulated (left cm - right cm) during avoidance.
// 0 = facing the original direction, positive = rotated right.
float avoidHeadingCm = 0.0f;
// Leftover heading error handed to the main straight-line PID after avoidance
float headingBiasCm  = 0.0f;

// =====================================================
// ENCODER INTERRUPTS
// =====================================================

void leftEncoderISR() {
  leftTicks++;
}

void rightEncoderISR() {
  rightTicks++;
}

// =====================================================
// LED CONTROL
// =====================================================

void allLEDsOff() {
  digitalWrite(RED_LED, LOW);
  digitalWrite(GREEN_LED, LOW);
  digitalWrite(YELLOW_LED, LOW);
}

void setGreenLED() {
  allLEDsOff();
  digitalWrite(GREEN_LED, HIGH);
}

void setYellowLED() {
  allLEDsOff();
  digitalWrite(YELLOW_LED, HIGH);
}

void setRedLED() {
  allLEDsOff();
  digitalWrite(RED_LED, HIGH);
}

// =====================================================
// MOTOR CONTROL
// LOW = FORWARD, HIGH = REVERSE
// =====================================================

void setMotors(int leftSpeed, int rightSpeed,
               bool leftReverse = false,
               bool rightReverse = false) {

  digitalWrite(LEFT_DIR, leftReverse ? HIGH : LOW);
  digitalWrite(RIGHT_DIR, rightReverse ? HIGH : LOW);

  currentLeftPWM  = constrain(leftSpeed, 0, 255);
  currentRightPWM = constrain(rightSpeed, 0, 255);

  analogWrite(LEFT_PWM, currentLeftPWM);
  analogWrite(RIGHT_PWM, currentRightPWM);
}

void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
  currentLeftPWM  = 0;
  currentRightPWM = 0;
}

void smoothStopMotors() {
  int initialLeft  = currentLeftPWM;
  int initialRight = currentRightPWM;

  for (int i = 1; i <= STOP_RAMP_STEPS; i++) {
    float factor = (float)(STOP_RAMP_STEPS - i) / STOP_RAMP_STEPS;
    analogWrite(LEFT_PWM, (int)(initialLeft * factor));
    analogWrite(RIGHT_PWM, (int)(initialRight * factor));
    delay(STOP_RAMP_DELAY);
  }

  stopMotors();
}

// =====================================================
// ENCODER & DISTANCE HELPERS
// =====================================================

void resetEncoders() {
  noInterrupts();
  leftTicks  = 0;
  rightTicks = 0;
  interrupts();
}

void resetPID() {
  pidIntegral   = 0.0;
  pidPrevError  = 0.0;
  lastPidMicros = micros();
}

void getEncoderCounts(long &left, long &right) {
  noInterrupts();
  left  = leftTicks;
  right = rightTicks;
  interrupts();
}

float ticksToCorrectedCm(long left, long right) {
  float leftCm  = left / LEFT_TICKS_PER_CM;
  float rightCm = right / RIGHT_TICKS_PER_CM;
  return ((leftCm + rightCm) / 2.0f) * DISTANCE_CORRECTION_FACTOR;
}

float getTargetStopDistance() {
  float target = COURSE_DISTANCE_CM - STOP_COAST_COMPENSATION_CM;
  return max(0.0f, target);
}

// v6.2: how much the PID must "bend" the straight line at this point of the
// course (grows with distance driven, so the correction is a gentle curve)
float driftBiasCm() {
  return DRIFT_LR_PER_CM * courseProgressCm;
}

// v6.4: steering to bring the robot back onto the line (as an L-R difference)
// headingCm = estimated heading as L-R difference (+ve = pointing right)
float lineHoldCm(float headingCm, float dsCm) {
  lateralCm += dsCm * (headingCm / TRACK_WIDTH_CM);   // y += ds * angle
  float corr = TRACK_WIDTH_CM * lateralCm / LINE_LOOKAHEAD_CM;
  return constrain(corr, -LINE_MAX_CORR_CM, LINE_MAX_CORR_CM);
}

// v6.2: soft start - limit the speed while it builds up after standstill
int softStartSpeed(int wanted, unsigned long sinceStartMs) {
  if (sinceStartMs >= RAMP_UP_MS || wanted <= START_PWM) return wanted;
  return START_PWM + (int)((long)(wanted - START_PWM) * (long)sinceStartMs / (long)RAMP_UP_MS);
}

// v6.3: move the speed towards the wanted value gradually (no jumps)
void resetSlew(float startSpeed) {
  smoothSpeed = startSpeed;
  lastSlewMs  = millis();
}
int slewSpeed(int wanted) {
  unsigned long now = millis();
  float maxStep  = SPEED_SLEW_PWM_PER_S * (now - lastSlewMs) / 1000.0f;
  float maxDown  = SPEED_SLEW_DOWN_PWM_PER_S * (now - lastSlewMs) / 1000.0f;   // v6.7
  lastSlewMs = now;
  if (wanted > smoothSpeed + maxStep)      smoothSpeed += maxStep;
  else if (wanted < smoothSpeed - maxDown) smoothSpeed -= maxDown;
  else                                     smoothSpeed = wanted;
  return (int)(smoothSpeed + 0.5f);
}

// =====================================================
// ULTRASONIC SENSOR (CONTINUOUS POLLING)
// =====================================================

int getObstacleDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, 7000);
  if (duration == 0) {
    return 999;
  }

  int distCm = (int)(duration * 0.0343f / 2.0f);
  if (distCm < MIN_VALID_ECHO_CM || distCm > MAX_VALID_ECHO_CM) {
    return 999;
  }

  return distCm;
}

// v4: trigger only when the last 3 readings are all within range AND agree
// with each other (a spike or ghost echo cannot do that); report the median
bool shouldStartAvoidance(int distance, int &detectedDistCm) {
  obsHist[obsHistIdx] = distance;
  obsHistIdx = (obsHistIdx + 1) % 3;

  int a = obsHist[0], b = obsHist[1], c = obsHist[2];
  int hi = max(a, max(b, c));
  int lo = min(a, min(b, c));
  if (hi <= DETECT_TRIGGER_CM && (hi - lo) <= OBS_AGREE_CM) {
    detectedDistCm = a + b + c - hi - lo;     // median of the three
    clearObstacleHistory();
    return true;
  }
  return false;
}

void updateSlowMode(int distance) {
  if (!slowMode && distance <= SLOW_DISTANCE_CM) {
    slowMode = true;
  } else if (slowMode && distance >= SLOW_RELEASE_CM) {
    slowMode = false;
  }
}

// =====================================================
// PID STRAIGHT-LINE MOTOR BALANCING
// =====================================================

void calculateStraightSpeedsPID(
  float leftDistance,
  float rightDistance,
  int rawTargetSpeed,
  int &leftSpeed,
  int &rightSpeed
) {
  unsigned long now = micros();
  // v6.3: steer at a fixed 100 Hz; in between keep the current motor power
  if (now - lastPidMicros < PID_PERIOD_US && (currentLeftPWM > 0 || currentRightPWM > 0)) {
    leftSpeed  = currentLeftPWM;
    rightSpeed = currentRightPWM;
    return;
  }
  float dt = (now - lastPidMicros) / 1000000.0f;
  if (dt <= 0.0f || dt > 0.1f) {
    dt = 0.01f;
  }
  lastPidMicros = now;

  // Positive error => left wheel ahead of right wheel
  float error = leftDistance - rightDistance;

  pidIntegral = (pidIntegral * INTEGRAL_DECAY) + (error * dt);
  pidIntegral = constrain(pidIntegral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float derivative = (error - pidPrevError) / dt;
  pidPrevError = error;

  float scaledSpeed = rawTargetSpeed * SPEED_SCALE_FACTOR;
  float pidOutput   = (KP * error) + (KI * pidIntegral) + (KD * derivative) + pidFeedforward;  // v5

  float maxCorrection = scaledSpeed * pidMaxCorrRatio;   // v5: was MAX_CORRECTION_RATIO
  float correction    = constrain(pidOutput, -maxCorrection, maxCorrection);

  float rawLeft  = scaledSpeed - correction + LEFT_MOTOR_TRIM + LEFT_BIAS_OFFSET;
  float rawRight = scaledSpeed + correction + RIGHT_BIAS_OFFSET;

  if (rawLeft > 0.0f)  rawLeft  = constrain(rawLeft,  (float)MIN_ACTIVE_PWM, (float)MAX_DRIVE_PWM);
  if (rawRight > 0.0f) rawRight = constrain(rawRight, (float)MIN_ACTIVE_PWM, (float)MAX_DRIVE_PWM);

  leftSpeed  = (int)constrain(rawLeft,  0.0f, 255.0f);
  rightSpeed = (int)constrain(rawRight, 0.0f, 255.0f);

  // v6.3: each wheel's power may only change a little per update (when moving)
  if (currentLeftPWM > 0 && currentRightPWM > 0) {
    leftSpeed  = constrain(leftSpeed,  currentLeftPWM  - MAX_WHEEL_STEP_PWM, currentLeftPWM  + MAX_WHEEL_STEP_PWM);
    rightSpeed = constrain(rightSpeed, currentRightPWM - MAX_WHEEL_STEP_PWM, currentRightPWM + MAX_WHEEL_STEP_PWM);
  }
}

// =====================================================
// ANGLE TURN HELPER
// positive degrees = turn right (clockwise)
// negative degrees = turn left (counter-clockwise)
// =====================================================

bool turnAngle(float degrees, float scale = 1.0f) {
  if (fabs(degrees) < 0.5f) return true;

  bool turnRight = (degrees > 0.0f);
  float targetDiffCm = (fabs(degrees) / 45.0f) * DIFF_CM_PER_45_DEG * scale;

  resetEncoders();
  unsigned long startTime = millis();

  int outerPwm = (int)constrain(PIVOT_SPEED * SPEED_SCALE_FACTOR, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
  int innerPwm = (int)constrain(outerPwm * INNER_WHEEL_SCALE, 0, MAX_DRIVE_PWM);

  while (true) {
    if (millis() - startTime > 5000) {
      smoothStopMotors();
      Serial.println("ERROR: Angle turn timeout.");
      courseFault = true;
      return false;
    }

    // Keep ultrasonic sensor polled continuously
    (void)getObstacleDistance();

    long left, right;
    getEncoderCounts(left, right);

    float leftCm  = (left / LEFT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    float rightCm = (right / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;

    if (turnRight) {
      int lPwm = constrain(outerPwm + LEFT_MOTOR_TRIM + LEFT_BIAS_OFFSET, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
      int rPwm = constrain(innerPwm + RIGHT_BIAS_OFFSET, 0, MAX_DRIVE_PWM);
      setMotors(lPwm, rPwm, false, false);

      if ((leftCm - rightCm) >= targetDiffCm) {
        break;
      }
    } else {
      int lPwm = constrain(innerPwm + LEFT_BIAS_OFFSET, 0, MAX_DRIVE_PWM);
      int rPwm = constrain(outerPwm + RIGHT_BIAS_OFFSET, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
      setMotors(lPwm, rPwm, false, false);

      if ((rightCm - leftCm) >= targetDiffCm) {
        break;
      }
    }
  }

  // Stop and let the robot finish coasting so the overshoot is measured too
  stopMotors();
  delay(TURN_SETTLE_MS);

  long lEnd, rEnd;
  getEncoderCounts(lEnd, rEnd);

  // Record how much the robot really rotated (including overshoot)
  avoidHeadingCm += ((lEnd / LEFT_TICKS_PER_CM) - (rEnd / RIGHT_TICKS_PER_CM)) * DISTANCE_CORRECTION_FACTOR;

  float turnProgress = ticksToCorrectedCm(lEnd, rEnd);
  if (turnProgress > 0.0f) {
    courseProgressCm += turnProgress;
  }

  return true;
}

// =====================================================
// STRAIGHT LEG HELPER (WITH CONTINUOUS ULTRASONIC CHECK)
// =====================================================

bool driveLegStraight(float legCm, unsigned long &activeDrivingTime, bool distanceMode) {
  resetEncoders();
  resetPID();

  unsigned long startTime   = millis();
  unsigned long lastLegTime = millis();
  float targetLegCm = max(1.0f, legCm);

  while (true) {
    // Longer timeout because the shallow-angle legs are longer than before
    if (millis() - startTime > 8000) {
      smoothStopMotors();
      Serial.println("ERROR: Leg drive timeout.");
      courseFault = true;
      return false;
    }

    unsigned long nowMs = millis();
    if (!distanceMode) {
      activeDrivingTime += (nowMs - lastLegTime);
    }
    lastLegTime = nowMs;

    // Continuous ultrasonic monitoring during manoeuvre
    (void)getObstacleDistance();

    long left, right;
    getEncoderCounts(left, right);

    float avgCm = ticksToCorrectedCm(left, right);

    float leftCm  = (left / LEFT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    float rightCm = (right / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;

    if (avgCm >= targetLegCm) {
      courseProgressCm += avgCm;
      // Any small drift on the leg also changes the heading
      avoidHeadingCm += (leftCm - rightCm);
      break;
    }

    int lPwm, rPwm;
    calculateStraightSpeedsPID(leftCm, rightCm, LEG_SPEED, lPwm, rPwm);
    setMotors(lPwm, rPwm, false, false);
  }

  return true;
}

// =====================================================
// v5: SMOOTH ARC AVOIDANCE & RETURN TO ORIGINAL PATH
// One continuous, closed-loop curve - no stops. The robot follows a planned
// heading profile D(s) over the distance s driven since the obstacle:
//   1 arc right (0 -> +A)   2 diagonal (+A)   3 arc back (+A -> 0)
//   4 pass alongside (0)    5 arc left (0 -> -A)   6 diagonal (-A)
//   7 arc back (-A -> 0)  -> facing the ORIGINAL direction again
// D is expressed as the left-right wheel difference: D = track * angle.
// The same PID as straight driving tracks it; a feed-forward term supplies
// the steering needed for the arc radius so the curves stay smooth.
// Geometry: an arc of radius R through angle A moves the robot
//   forward R*sin(A) and sideways R*(1-cos(A)).
// =====================================================

bool avoidAndReturnToPath(int detectedDistCm, unsigned long &activeDrivingTime, bool distanceMode) {
  Serial.println();
  Serial.print("OBSTACLE AT ");
  Serial.print(detectedDistCm);
  Serial.println(" cm -> SMOOTH ARC AVOIDANCE");

  setYellowLED();

  const float A  = AVOID_ANGLE_DEG * DEG_TO_RAD;
  const float R  = ARC_RADIUS_CM;
  const float dA = TRACK_WIDTH_CM * A;                // L-R difference at angle A

  // Sideways offset needed: chassis radius + half obstacle + gap + margin
  float neededLateralCm = CHASSIS_RADIUS_CM + CONE_HALF_WIDTH_CM + MIN_OBSTACLE_GAP_CM + SAFETY_MARGIN_CM;

  float arcLenCm = R * A;
  float arcLatCm = R * (1.0f - cos(A));
  float arcFwdCm = R * sin(A);
  float diagLegCm = max(0.0f, (neededLateralCm - 2.0f * arcLatCm) / sin(A)) * LEG_LENGTH_SCALE;
  float outForwardCm = 2.0f * arcFwdCm + diagLegCm * cos(A);

  // Forward distance the robot centre must cover before turning back is safe
  float forwardToClearCm = detectedDistCm + CHASSIS_RADIUS_CM + CONE_DEPTH_CM
                         + CHASSIS_RADIUS_CM + RETURN_CLEAR_MARGIN_CM;
  float sideLegCm = max(MIN_SIDE_TRAVEL_CM, forwardToClearCm - outForwardCm - RETURN_EARLY_CM);

  // Profile: 7 segments, each with a start and end L-R target
  const float segLen[7] = { arcLenCm, diagLegCm, arcLenCm, sideLegCm, arcLenCm, diagLegCm, arcLenCm };
  const float segD0[7]  = { 0,   dA,  dA, 0, 0,   -dA, -dA };
  const float segD1[7]  = { dA,  dA,  0,  0, -dA, -dA,  0  };
  float totalCm = 0;
  for (int i = 0; i < 7; i++) totalCm += segLen[i];

  Serial.print("Arc R ");      Serial.print(R);
  Serial.print(" cm | diagonal "); Serial.print(diagLegCm);
  Serial.print(" cm | pass ");     Serial.print(sideLegCm);
  Serial.print(" cm | sideways "); Serial.print(2.0f * arcLatCm + diagLegCm * sin(A));
  Serial.println(" cm");

  // Heading at the start, relative to the target direction (incl. trim):
  // slowing down for the obstacle may have tilted the robot a little
  long l0, r0;
  getEncoderCounts(l0, r0);
  float h0 = ((l0 / LEFT_TICKS_PER_CM) - (r0 / RIGHT_TICKS_PER_CM)) * DISTANCE_CORRECTION_FACTOR
           + headingBiasCm + HEADING_TRIM_CM + driftBiasCm();   // v6.2: + drift

  float savedIntegral   = pidIntegral;                // learned motor mismatch
  float progressAtStart = courseProgressCm;
  float ffPwm = LEG_SPEED * SPEED_SCALE_FACTOR * TRACK_WIDTH_CM / (2.0f * R);

  pidMaxCorrRatio = AVOID_MAX_CORR_RATIO;
  pidPrevError    = h0;
  lastPidMicros   = micros();

  unsigned long startMs = millis();
  unsigned long lastMs  = startMs;
  float lc = 0, rc = 0;
  float arcPrevS = 0.0f;              // v6.4
  bool restarting = false;            // v6.2: soft start after a stop in the arc
  unsigned long restartMs = 0;
  resetSlew(currentLeftPWM > 0 ? (currentLeftPWM + currentRightPWM) / 2.0f : START_PWM);  // v6.3: continue from the current speed

  while (true) {
    if (millis() - startMs > 20000) {   // (real manoeuvre takes ~4 s)
      smoothStopMotors();
      pidFeedforward = 0; pidMaxCorrRatio = MAX_CORRECTION_RATIO;
      Serial.println("ERROR: Avoidance timeout.");
      courseFault = true;
      return false;
    }

    unsigned long nowMs = millis();
    if (!distanceMode) activeDrivingTime += (nowMs - lastMs);
    lastMs = nowMs;

    // v6: scheduled stop DURING the arc - stop where we are, wait 1 s, carry on
    if (!distanceMode && stopsDone < NUMBER_OF_STOPS && activeDrivingTime >= DRIVE_TIME) {
      smoothStopMotors();                    // v6.2: was stopMotors() (sudden)
      stopsDone++;
      Serial.println();
      Serial.print("SCHEDULED STOP ");
      Serial.print(stopsDone);
      Serial.println(" (during obstacle arc)");
      setRedLED();
      delay(STOP_TIME);
      setYellowLED();
      activeDrivingTime = 0;                 // next 3-second interval starts now
      if (stopsDone >= NUMBER_OF_STOPS) {    // that was the last stop
        finalPhase   = true;
        distanceMode = true;                 // the rest is the final distance phase
      }
      startMs += STOP_TIME;                  // the stop does not count towards the timeout
      lastMs        = millis();
      lastPidMicros = micros();              // no derivative spike after the pause
      restarting = true;                     // v6.2: build the speed up again
      restartMs  = millis();
      resetSlew(START_PWM);                  // v6.3
    }

    long l, r;
    getEncoderCounts(l, r);
    lc = ((l - l0) / LEFT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    rc = ((r - r0) / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    float sCm = 0.5f * (lc + rc);
    // v6.4: track the real sideways position through the arc too; the plan
    // ends on the line, so whatever is left over is corrected by the line hold
    float driftArc = DRIFT_LR_PER_CM * sCm;   // v6.4: the drift keeps acting during the arc
    lateralCm += (sCm - arcPrevS) * ((lc - rc + h0 + driftArc) / TRACK_WIDTH_CM);
    arcPrevS = sCm;
    if (sCm >= totalCm) break;

    // Where are we in the profile?
    float sLeft = sCm;
    int seg = 0;
    while (seg < 6 && sLeft >= segLen[seg]) { sLeft -= segLen[seg]; seg++; }
    float frac = (segLen[seg] > 0.01f) ? constrain(sLeft / segLen[seg], 0.0f, 1.0f) : 1.0f;
    float targetD = segD0[seg] + (segD1[seg] - segD0[seg]) * frac;

    // Feed-forward for the arcs: D rising = turning right = left wheel faster
    if (segD1[seg] > segD0[seg])      pidFeedforward = -ffPwm;
    else if (segD1[seg] < segD0[seg]) pidFeedforward =  ffPwm;
    else                              pidFeedforward = 0.0f;

    // v6.2: arc speed - slow down before a stop that falls in the arc,
    // build up again after it
    int arcSpeed = LEG_SPEED;
    if (!distanceMode && stopsDone < NUMBER_OF_STOPS && activeDrivingTime < DRIVE_TIME) {
      unsigned long remainingTime = DRIVE_TIME - activeDrivingTime;
      if (remainingTime <= DECEL_TIME) {
        int decelSpeed = (int)(((long)LEG_SPEED * remainingTime) / DECEL_TIME);
        arcSpeed = max(MIN_DECEL_SPEED, decelSpeed);
      }
    }
    if (restarting) arcSpeed = softStartSpeed(arcSpeed, millis() - restartMs);
    arcSpeed = slewSpeed(arcSpeed);          // v6.3: no speed jumps in the arc
    // the curve feed-forward scales with the speed
    pidFeedforward = pidFeedforward * arcSpeed / (float)LEG_SPEED;

    int lPwm, rPwm;
    calculateStraightSpeedsPID(lc + h0 + driftArc - targetD, rc, arcSpeed, lPwm, rPwm);   // v6.4: + drift
    setMotors(lPwm, rPwm, false, false);
  }

  pidFeedforward  = 0.0f;
  pidMaxCorrRatio = MAX_CORRECTION_RATIO;

  // Remaining heading error is handed to the straight-line PID
  float endErrCm = (lc - rc) + h0 + DRIFT_LR_PER_CM * arcPrevS;   // v6.4: + drift during the arc
  avoidHeadingCm = endErrCm;

  // Progress counts only FORWARD travel along the route
  courseProgressCm = progressAtStart + 2.0f * outForwardCm + sideLegCm;

  // v6.4: the drift term is added again by the straight-line PID, so take it
  // out here (it was counted twice before -> small turn after the obstacle)
  headingBiasCm  = endErrCm - HEADING_TRIM_CM - driftBiasCm();

  resetEncoders();
  resetPID();
  pidIntegral = savedIntegral;
  obstacleConfidence = 0;
  clearObstacleHistory();
  slowMode = false;

  Serial.print("BACK ON ORIGINAL HEADING (residual ");
  Serial.print(endErrCm);
  Serial.println(" cm L-R) -> CONTINUING");
  return true;
}

// =====================================================
// COURSE PROGRESS UPDATE
// =====================================================

void updateCourseProgress(long &previousLeft, long &previousRight) {
  long left, right;
  getEncoderCounts(left, right);

  long deltaLeft  = left - previousLeft;
  long deltaRight = right - previousRight;

  float deltaCm = ticksToCorrectedCm(deltaLeft, deltaRight);

  if (deltaCm > 0.0f) {
    courseProgressCm += deltaCm;
  }

  previousLeft  = left;
  previousRight = right;
}

// =====================================================
// COURSE DRIVING
// distanceMode false = scheduled 3-second interval
// distanceMode true  = drive until COURSE_DISTANCE_CM
// =====================================================

void driveCourse(int segmentNumber, bool distanceMode) {
  Serial.println();
  Serial.print("DRIVING SEGMENT ");
  Serial.println(segmentNumber);

  long previousLeft  = 0;
  long previousRight = 0;

  if (!headingRefValid) {
    // first segment: the heading reference starts here
    resetEncoders();
    resetPID();
    headingBiasCm = 0.0f;
    headingRefValid = true;
  } else {
    // v4: keep encoder counts, integral and heading bias across the stop;
    // continue progress from the current counts, no derivative spike
    getEncoderCounts(previousLeft, previousRight);
    float lc = (previousLeft / LEFT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    float rc = (previousRight / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    pidPrevError  = (lc + headingBiasCm + HEADING_TRIM_CM + driftBiasCm()) - rc;   // v6.2: + drift
    lastPidMicros = micros();
  }
  unsigned long segmentStartMs = millis();   // v6.2: soft start from here
  float linePrevS;                           // v6.4: distance at the last line-hold update
  {
    long l0, r0;
    getEncoderCounts(l0, r0);
    linePrevS = ticksToCorrectedCm(l0, r0);
  }
  resetSlew(currentLeftPWM > 0 ? (currentLeftPWM + currentRightPWM) / 2.0f : START_PWM);  // v6.3

  unsigned long activeDrivingTime = 0;
  unsigned long previousTime      = millis();

  float stopTargetCm = getTargetStopDistance();

  setGreenLED();

  while (true) {
    if (courseFault) return;

    if (distanceMode && courseProgressCm >= stopTargetCm) {
      break;
    }

    if (!distanceMode && activeDrivingTime >= DRIVE_TIME) {
      break;
    }

    // v4: ping at most every 40 ms; only fresh readings are used
    int obstacleDist = 999;
    bool freshReading = false;
    if (millis() - lastPingMs >= PING_INTERVAL_MS) {
      lastPingMs = millis();
      obstacleDist = getObstacleDistance();
      freshReading = true;
      updateSlowMode(obstacleDist);
    }

    int detectedDistCm = obstacleDist;
    if (freshReading && shouldStartAvoidance(obstacleDist, detectedDistCm)) {
      updateCourseProgress(previousLeft, previousRight);

      unsigned long nowBeforeAvoid = millis();
      if (!distanceMode) {
        activeDrivingTime += (nowBeforeAvoid - previousTime);
      }

      if (!avoidAndReturnToPath(detectedDistCm, activeDrivingTime, distanceMode)) {
        courseFault = true;
        return;
      }

      // v6: if the last scheduled stop happened during the arc, this segment
      // becomes the final distance phase
      if (finalPhase) distanceMode = true;

      if (distanceMode && courseProgressCm >= stopTargetCm) {
        break;
      }

      resetEncoders();
      previousLeft  = 0;
      previousRight = 0;
      previousTime  = millis();
      resetSlew((currentLeftPWM + currentRightPWM) / 2.0f);  // v6.3: carry on from the arc speed
      linePrevS = 0.0f;                      // v6.4: encoders were reset

      if (!distanceMode && activeDrivingTime >= DRIVE_TIME) {
        break;
      }
      continue;
    }

    unsigned long currentTime = millis();
    unsigned long elapsed     = currentTime - previousTime;
    previousTime = currentTime;

    if (!distanceMode) {
      activeDrivingTime += elapsed;
    }

    updateCourseProgress(previousLeft, previousRight);

    if (!distanceMode && activeDrivingTime >= DRIVE_TIME) {
      break;
    }

    if (distanceMode && courseProgressCm >= stopTargetCm) {
      break;
    }

    // v6.5: safety - finish line reached before all 3 stops: stop here
    if (!distanceMode && courseProgressCm >= stopTargetCm) {
      finalPhase = true;
      Serial.println("FINISH REACHED BEFORE ALL STOPS - lower BASE_SPEED");
      break;
    }

    int cruise = distanceMode ? FINAL_SPEED : BASE_SPEED;   // v6.7: final dash after the 3rd stop

    // v6.7: catch-up - keep the stops on plan: behind (obstacle) -> faster,
    // ahead (fresh battery) -> a little slower, so the 3rd stop never ends
    // up on the finish line
    if (!distanceMode && !slowMode && millis() - segmentStartMs > RAMP_UP_MS
        && activeDrivingTime + DECEL_TIME < DRIVE_TIME) {
      float plannedStopCm = STOP_SPACING_CM * (stopsDone + 1);
      float timeLeftS = (DRIVE_TIME - activeDrivingTime - DECEL_TIME / 2) / 1000.0f;
      float neededCmps = (plannedStopCm - courseProgressCm) / timeLeftS;
      int neededPwm = (int)(PWM_OFFSET + PWM_PER_CMPS * neededCmps);
      cruise = constrain(neededPwm, CATCHUP_MIN_SPEED, CATCHUP_MAX_SPEED);
    }
    int targetSpeed = cruise;
    if (slowMode) {
      targetSpeed = SLOW_SPEED;
      setYellowLED();
    } else {
      setGreenLED();
    }

    if (!distanceMode && activeDrivingTime <= DRIVE_TIME) {
      unsigned long remainingTime = DRIVE_TIME - activeDrivingTime;
      if (remainingTime <= DECEL_TIME) {
        int decelSpeed = (int)((BASE_SPEED * remainingTime) / DECEL_TIME);
        decelSpeed = max(MIN_DECEL_SPEED, decelSpeed);
        targetSpeed = min(targetSpeed, decelSpeed);
        setYellowLED();
      }
    }

    // v6.2: slow down smoothly before the finish line
    if (distanceMode) {
      float toGo = stopTargetCm - courseProgressCm;
      if (toGo < FINISH_SLOW_CM) {
        int finishSpeed = MIN_DECEL_SPEED + (int)((cruise - MIN_DECEL_SPEED) * max(0.0f, toGo) / FINISH_SLOW_CM);   // v6.7: from the dash speed
        targetSpeed = min(targetSpeed, finishSpeed);
        setYellowLED();
      }
    }

    // v6.2: soft start - reach the speed gradually within 1 s
    targetSpeed = softStartSpeed(targetSpeed, millis() - segmentStartMs);
    targetSpeed = slewSpeed(targetSpeed);   // v6.3: every speed change is gradual

    long left, right;
    getEncoderCounts(left, right);

    float leftCm  = (left / LEFT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    float rightCm = (right / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;

    // headingBiasCm makes the PID steer back to the ORIGINAL heading after
    // an avoidance, instead of holding whatever angle the robot ended at
    int leftSpeed, rightSpeed;
    // v6.4: estimated heading, and the extra steering back onto the line
    float headingCm = leftCm + headingBiasCm + HEADING_TRIM_CM + driftBiasCm() - rightCm;
    float sNow = 0.5f * (leftCm + rightCm);
    float lineCorr = lineHoldCm(headingCm, sNow - linePrevS);
    linePrevS = sNow;
    calculateStraightSpeedsPID(leftCm + headingBiasCm + HEADING_TRIM_CM + driftBiasCm() + lineCorr, rightCm, targetSpeed, leftSpeed, rightSpeed);  // v5: + trim, v6.2: + drift, v6.4: + line hold

    setMotors(leftSpeed, rightSpeed);
  }

  smoothStopMotors();

  Serial.print("Segment ");
  Serial.print(segmentNumber);
  Serial.print(" done. Progress: ");
  Serial.print(courseProgressCm);
  Serial.println(" cm");
}

// =====================================================
// SCHEDULED STOP
// =====================================================

void scheduledStop(int stopNumber) {
  Serial.println();
  Serial.print("SCHEDULED STOP ");
  Serial.println(stopNumber);

  setRedLED();
  stopMotors();
  delay(STOP_TIME);
}

// =====================================================
// SETUP
// =====================================================

void setup() {
  Serial.begin(9600);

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
  allLEDsOff();

  Serial.println("PDE4446 CONTROLLER READY");
  setRedLED();
  delay(START_DELAY_MS);   // v6.6: was 5000
  allLEDsOff();
}

// =====================================================
// MAIN COURSE
// =====================================================

void loop() {
  // v6: stops are counted globally, because one can happen during an arc
  int segment = 1;
  while (!courseFault && !finalPhase && stopsDone < NUMBER_OF_STOPS) {
    driveCourse(segment++, false);
    if (courseFault || finalPhase) break;      // finalPhase: last stop was mid-arc
    stopsDone++;
    scheduledStop(stopsDone);
    if (stopsDone >= NUMBER_OF_STOPS) finalPhase = true;
  }

  if (!courseFault) {
    Serial.println("CONTINUING TO FINAL COURSE DISTANCE");
    driveCourse(segment, true);   // returns at once if the finish was already reached
  }

  smoothStopMotors();
  setRedLED();

  Serial.print("FINAL PROGRESS: ");
  Serial.print(courseProgressCm);
  Serial.print(" / ");
  Serial.println(COURSE_DISTANCE_CM);

  while (true) {
    stopMotors();
    setRedLED();
    delay(50);
  }
}
