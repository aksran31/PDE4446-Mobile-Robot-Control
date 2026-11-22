#include <Arduino.h>
#include <math.h>

// =====================================================
// PDE4446 MOTION CONTROL COURSEWORK
// Straight-line PID + verified avoidance + 6-10cm drift trim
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
const float LEFT_TICKS_PER_CM  = 15.30;
const float RIGHT_TICKS_PER_CM = 15.69;

// Tune total distance around 446.8 cm
const float DISTANCE_CORRECTION_FACTOR = 1.00; // Multiply measured cm (e.g. 0.97 - 1.03)
const float STOP_COAST_COMPENSATION_CM = 2.50; // Stop early by cm to offset coasting

// ---------------- COURSE SETTINGS ----------------
const float COURSE_DISTANCE_CM = 446.8;

const unsigned long DRIVE_TIME = 3000;
const unsigned long STOP_TIME  = 1000;

const int NUMBER_OF_STOPS = 3;

// ---------------- MOTOR SPEEDS & TUNING ----------------
const int BASE_SPEED  = 135; // High speed for bonus time with straightness
const int SLOW_SPEED  = 75;  // Slow down when approaching cone
const int LEG_SPEED   = 80;  // Controlled speed on angled & side legs
const int PIVOT_SPEED = 72;  // Controlled speed for 45-deg turns

const int MIN_ACTIVE_PWM = 48;
const int MAX_DRIVE_PWM  = 165;

// Extra linear / additive / multiplicative tuning knobs
const float SPEED_SCALE_FACTOR = 1.00; // Scales target speed (e.g. 0.90 - 1.15)
const int   LEFT_MOTOR_TRIM    = 7;    // Base left/right balance trim
const int   LEFT_BIAS_OFFSET   = 0;    // Direct + / - PWM on left motor
const int   RIGHT_BIAS_OFFSET  = 0;    // Direct + / - PWM on right motor

// ---------------- PID STRAIGHT-LINE CONTROL ----------------
// Slightly tighter gains to eliminate the remaining 6-10 cm drift
const float KP = 3.25;
const float KI = 0.08;
const float KD = 0.50;

const float INTEGRAL_LIMIT       = 12.0;
const float INTEGRAL_DECAY       = 0.98;
const float MAX_CORRECTION_RATIO = 0.30;

// ---------------- DECELERATION ----------------
const unsigned long DECEL_TIME = 550;
const int MIN_DECEL_SPEED = 55;

// ---------------- VERIFIED GEOMETRIC CLEARANCE MATH ----------------
// Chassis diameter = 14.0 cm -> radius = 7.0 cm
// Obstacle = 13.0 cm x 13.0 cm x 16.5 cm -> half-width = 6.5 cm, length = 13.0 cm
const int SLOW_DISTANCE_CM   = 48;
const int SLOW_RELEASE_CM    = 58;
const int DETECT_TRIGGER_CM  = 25;
const int MIN_VALID_ECHO_CM  = 3;
const int MAX_VALID_ECHO_CM  = 130;

const float CHASSIS_RADIUS_CM   = 7.0f;  // Half of 14 cm chassis diameter
const float CONE_HALF_WIDTH_CM  = 6.5f;  // Half of 13 cm cone width
const float DESIRED_GAP_CM      = 7.5f;  // Edge-to-edge gap (7.0 + 6.5 + 7.5 = 21.0 cm shift)
const float SIDE_PASS_CM        = 14.0f; // Straight side travel to clear 13 cm cone length

// Calibration multipliers for 45-deg turns on your floor
const float DIFF_CM_PER_45_DEG  = 11.5f;
const float OUT_ANGLE_SCALE     = 1.00f; // +45 deg right turn scale
const float STRAIGHTEN_SCALE    = 1.00f; // -45 deg turn to straighten parallel
const float RETURN_AIM_SCALE    = 1.00f; // -45 deg turn to aim back to original path
const float FINAL_ALIGN_SCALE   = 1.00f; // +45 deg turn to straighten onto original path
const float INNER_WHEEL_SCALE   = 0.15f; // Gentle inner wheel factor during turn
const float LEG_LENGTH_SCALE    = 1.00f; // Multiplier for calculated 29.7 cm diagonal leg

// Fine post-avoidance offset correction (fixes ~6-10 cm residual offset after return)
// Positive PULL_LEFT_CM nudges slightly left if robot ends ~6-10 cm right of line;
// negative nudges slightly right if it ends ~6-10 cm left of line.
const float POST_AVOID_PULL_LEFT_CM = 0.0f; // e.g. 6.0f to pull ~6-8 cm left back onto line
const float POST_AVOID_PULL_RATIO   = 0.14f;

int obstacleConfidence = 0;
const int CONFIDENCE_TRIGGER = 2;
const int CONFIDENCE_MAX     = 6;

// ---------------- STOP RAMP ----------------
const int STOP_RAMP_STEPS = 8;
const int STOP_RAMP_DELAY = 4;

// ---------------- ENCODER COUNTS ----------------
volatile long leftTicks  = 0;
volatile long rightTicks = 0;

// ---------------- PID STATE ----------------
float pidIntegral         = 0.0;
float pidPrevError        = 0.0;
unsigned long lastPidMicros = 0;

// ---------------- COURSE PROGRESS ----------------
float courseProgressCm = 0.0;

// ---------------- MOTOR OUTPUT TRACKING ----------------
int currentLeftPWM  = 0;
int currentRightPWM = 0;

// ---------------- OBSTACLE STATE ----------------
bool slowMode = false;

// ---------------- SAFETY STATE ----------------
bool courseFault = false;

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

bool shouldStartAvoidance(int distance, int &detectedDistCm) {
  if (distance <= DETECT_TRIGGER_CM) {
    obstacleConfidence = min(obstacleConfidence + 2, CONFIDENCE_MAX);
    detectedDistCm = distance;
  } else {
    obstacleConfidence = max(obstacleConfidence - 1, 0);
  }

  if (obstacleConfidence >= CONFIDENCE_TRIGGER) {
    obstacleConfidence = 0;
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
  float dt = (now - lastPidMicros) / 1000000.0f;
  if (dt <= 0.0f || dt > 0.1f) {
    dt = 0.005f;
  }
  lastPidMicros = now;

  // Positive error => left wheel ahead of right wheel
  float error = leftDistance - rightDistance;

  pidIntegral = (pidIntegral * INTEGRAL_DECAY) + (error * dt);
  pidIntegral = constrain(pidIntegral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

  float derivative = (error - pidPrevError) / dt;
  pidPrevError = error;

  float scaledSpeed = rawTargetSpeed * SPEED_SCALE_FACTOR;
  float pidOutput   = (KP * error) + (KI * pidIntegral) + (KD * derivative);

  float maxCorrection = scaledSpeed * MAX_CORRECTION_RATIO;
  float correction    = constrain(pidOutput, -maxCorrection, maxCorrection);

  float rawLeft  = scaledSpeed - correction + LEFT_MOTOR_TRIM + LEFT_BIAS_OFFSET;
  float rawRight = scaledSpeed + correction + RIGHT_BIAS_OFFSET;

  if (rawLeft > 0.0f)  rawLeft  = constrain(rawLeft,  (float)MIN_ACTIVE_PWM, (float)MAX_DRIVE_PWM);
  if (rawRight > 0.0f) rawRight = constrain(rawRight, (float)MIN_ACTIVE_PWM, (float)MAX_DRIVE_PWM);

  leftSpeed  = (int)constrain(rawLeft,  0.0f, 255.0f);
  rightSpeed = (int)constrain(rawRight, 0.0f, 255.0f);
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

  long lEnd, rEnd;
  getEncoderCounts(lEnd, rEnd);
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
    if (millis() - startTime > 6000) {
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
    if (avgCm >= targetLegCm) {
      courseProgressCm += avgCm;
      break;
    }

    float leftCm  = (left / LEFT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    float rightCm = (right / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;

    int lPwm, rPwm;
    calculateStraightSpeedsPID(leftCm, rightCm, LEG_SPEED, lPwm, rPwm);
    setMotors(lPwm, rPwm, false, false);
  }

  return true;
}

// =====================================================
// OPTIONAL POST-AVOIDANCE LATERAL RE-CENTER NUDGE
// Smoothly pulls ~6-10 cm back onto the centerline if needed
// =====================================================

bool applyPostAvoidancePull(unsigned long &activeDrivingTime, bool distanceMode) {
  float absPullCm = fabs(POST_AVOID_PULL_LEFT_CM);
  if (absPullCm < 0.2f) return true;

  bool pullLeft = (POST_AVOID_PULL_LEFT_CM > 0.0f);
  resetEncoders();
  unsigned long startTime   = millis();
  unsigned long lastPullTime = millis();

  int basePull = (int)constrain(LEG_SPEED * SPEED_SCALE_FACTOR, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
  int delta    = (int)(basePull * POST_AVOID_PULL_RATIO);

  while (true) {
    if (millis() - startTime > 4000) {
      smoothStopMotors();
      Serial.println("ERROR: Post-avoidance pull timeout.");
      courseFault = true;
      return false;
    }

    unsigned long nowMs = millis();
    if (!distanceMode) {
      activeDrivingTime += (nowMs - lastPullTime);
    }
    lastPullTime = nowMs;

    (void)getObstacleDistance();

    long left, right;
    getEncoderCounts(left, right);
    float avgCm = ticksToCorrectedCm(left, right);

    if (avgCm >= absPullCm) {
      courseProgressCm += avgCm;
      break;
    }

    if (pullLeft) {
      // Slightly slower left, slightly faster right -> gentle pull left toward line
      int lPwm = constrain(basePull - delta + LEFT_MOTOR_TRIM + LEFT_BIAS_OFFSET, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
      int rPwm = constrain(basePull + delta + RIGHT_BIAS_OFFSET, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
      setMotors(lPwm, rPwm, false, false);
    } else {
      // Gentle pull right toward line
      int lPwm = constrain(basePull + delta + LEFT_MOTOR_TRIM + LEFT_BIAS_OFFSET, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
      int rPwm = constrain(basePull - delta + RIGHT_BIAS_OFFSET, MIN_ACTIVE_PWM, MAX_DRIVE_PWM);
      setMotors(lPwm, rPwm, false, false);
    }
  }

  return true;
}

// =====================================================
// VERIFIED 45-DEGREE AVOIDANCE & RETURN TO ORIGINAL PATH
// =====================================================

bool avoidAndReturnToPath(int detectedDistCm, unsigned long &activeDrivingTime, bool distanceMode) {
  Serial.println();
  Serial.print("OBSTACLE AT ");
  Serial.print(detectedDistCm);
  Serial.println(" cm -> 45 DEG AVOID, 14 CM SIDE PASS & RETURN");

  setYellowLED();

  float lateralShiftCm = CHASSIS_RADIUS_CM + CONE_HALF_WIDTH_CM + DESIRED_GAP_CM;
  const float INV_SIN_45 = 1.4142135f;
  float diagonalLegCm = lateralShiftCm * INV_SIN_45 * LEG_LENGTH_SCALE;

  unsigned long beforeTime = millis();

  // 1. Turn 45 degrees right away from original path
  if (!turnAngle(45.0f, OUT_ANGLE_SCALE)) return false;

  // 2. Travel diagonal leg to clear cone corner safely
  if (!driveLegStraight(diagonalLegCm, activeDrivingTime, distanceMode)) return false;

  // 3. Straighten out (-45 deg to 0 deg parallel) and travel past the 13 cm cone
  if (!turnAngle(-45.0f, STRAIGHTEN_SCALE)) return false;
  if (!driveLegStraight(SIDE_PASS_CM, activeDrivingTime, distanceMode)) return false;

  // 4. Turn -45 deg toward original path and drive return leg back to centerline
  if (!turnAngle(-45.0f, RETURN_AIM_SCALE)) return false;
  if (!driveLegStraight(diagonalLegCm, activeDrivingTime, distanceMode)) return false;

  // 5. Straighten out (+45 deg back to 0 deg along original path)
  if (!turnAngle(45.0f, FINAL_ALIGN_SCALE)) return false;

  // 6. Optional gentle pull if a small ~6-10 cm offset remains after return
  if (!applyPostAvoidancePull(activeDrivingTime, distanceMode)) return false;

  unsigned long afterTime = millis();
  if (!distanceMode) {
    activeDrivingTime += (afterTime - beforeTime) / 10;
  }

  resetEncoders();
  resetPID();
  obstacleConfidence = 0;
  slowMode           = false;

  Serial.println("STRAIGHTENED ON ORIGINAL PATH -> CONTINUING");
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

  resetEncoders();
  resetPID();

  long previousLeft  = 0;
  long previousRight = 0;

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

    int obstacleDist = getObstacleDistance();
    updateSlowMode(obstacleDist);

    int detectedDistCm = obstacleDist;
    if (shouldStartAvoidance(obstacleDist, detectedDistCm)) {
      updateCourseProgress(previousLeft, previousRight);

      unsigned long nowBeforeAvoid = millis();
      if (!distanceMode) {
        activeDrivingTime += (nowBeforeAvoid - previousTime);
      }

      if (!avoidAndReturnToPath(detectedDistCm, activeDrivingTime, distanceMode)) {
        courseFault = true;
        return;
      }

      if (distanceMode && courseProgressCm >= stopTargetCm) {
        break;
      }

      resetEncoders();
      previousLeft  = 0;
      previousRight = 0;
      previousTime  = millis();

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

    int targetSpeed = BASE_SPEED;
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

    long left, right;
    getEncoderCounts(left, right);

    float leftCm  = (left / LEFT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;
    float rightCm = (right / RIGHT_TICKS_PER_CM) * DISTANCE_CORRECTION_FACTOR;

    int leftSpeed, rightSpeed;
    calculateStraightSpeedsPID(leftCm, rightCm, targetSpeed, leftSpeed, rightSpeed);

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
  delay(5000);
  allLEDsOff();
}

// =====================================================
// MAIN COURSE
// =====================================================

void loop() {
  for (int segment = 1; segment <= NUMBER_OF_STOPS; segment++) {
    driveCourse(segment, false);
    if (courseFault) break;
    scheduledStop(segment);
  }

  if (!courseFault) {
    Serial.println("CONTINUING TO FINAL COURSE DISTANCE");
    driveCourse(4, true);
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