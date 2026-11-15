/*
  PDE4446 - Mobile Robot Motion Control
  Initial Arduino Uno scaffold

  IMPORTANT:
  - Verify the pin map and motor-driver interface against the physical chassis.
  - Verify forward direction polarity with the wheels raised.
  - Tune all speed, distance and avoidance parameters before floor testing.
  - The sequence clock pauses while obstacle avoidance is active.
*/

#include <Arduino.h>

// ------------------------- Pin configuration -------------------------

const uint8_t LEFT_DIR_PIN  = 7;
const uint8_t LEFT_PWM_PIN  = 5;
const uint8_t RIGHT_DIR_PIN = 8;
const uint8_t RIGHT_PWM_PIN = 6;

const uint8_t LEFT_ENCODER_A_PIN  = 2;
const uint8_t LEFT_ENCODER_B_PIN  = 4;
const uint8_t RIGHT_ENCODER_A_PIN = 3;
const uint8_t RIGHT_ENCODER_B_PIN = 12;

const uint8_t TRIG_PIN = 9;
const uint8_t ECHO_PIN = 10;

const uint8_t GREEN_LED_PIN  = 11;
const uint8_t YELLOW_LED_PIN = A0;
const uint8_t RED_LED_PIN    = A1;

// ------------------------- Tunable parameters -------------------------

const unsigned long DRIVE_INTERVAL_MS = 3000UL;
const unsigned long STOP_INTERVAL_MS  = 1000UL;
const unsigned long SPEED_SAMPLE_MS   = 100UL;

const int NORMAL_PWM = 130;
const int SLOW_PWM   = 85;
const float WHEEL_KP = 1.0f; // Starting value only; tune experimentally.

const float OBSTACLE_THRESHOLD_CM = 25.0f;
const unsigned long ECHO_TIMEOUT_US = 25000UL;

// Timed avoidance values are placeholders. Tune in a clear test area.
const unsigned long SLOW_APPROACH_MS = 250UL;
const unsigned long TURN_AWAY_MS     = 450UL;
const unsigned long CLEAR_OBSTACLE_MS = 800UL;
const unsigned long TURN_BACK_MS     = 450UL;

// Change these only after checking the physical motor wiring.
const uint8_t LEFT_FORWARD_LEVEL  = HIGH;
const uint8_t RIGHT_FORWARD_LEVEL = HIGH;

// ------------------------- State definitions -------------------------

enum RobotMode {
  MODE_DRIVING,
  MODE_STOPPING,
  MODE_AVOIDING,
  MODE_FINISHED
};

enum AvoidStep {
  AVOID_SLOW_APPROACH,
  AVOID_TURN_AWAY,
  AVOID_CLEAR,
  AVOID_TURN_BACK
};

RobotMode currentMode = MODE_DRIVING;
AvoidStep avoidStep = AVOID_SLOW_APPROACH;

// ------------------------- Encoder variables -------------------------

volatile unsigned long leftEncoderPulses = 0;
volatile unsigned long rightEncoderPulses = 0;

unsigned long previousLeftPulses = 0;
unsigned long previousRightPulses = 0;
unsigned long previousSpeedSample = 0;

// ------------------------- Sequence timing -------------------------

// Time accumulated only while the scheduled sequence is active.
// Obstacle avoidance pauses this clock in this starter implementation.
unsigned long sequenceElapsedMs = 0;
unsigned long previousSequenceTick = 0;

unsigned long modeStartedAt = 0;
unsigned long avoidStepStartedAt = 0;

// ------------------------- Interrupt service routines -------------------------

void leftEncoderISR() {
  leftEncoderPulses++;
}

void rightEncoderISR() {
  rightEncoderPulses++;
}

// ------------------------- Motor and LED helpers -------------------------

void setLeds(bool green, bool yellow, bool red) {
  digitalWrite(GREEN_LED_PIN, green ? HIGH : LOW);
  digitalWrite(YELLOW_LED_PIN, yellow ? HIGH : LOW);
  digitalWrite(RED_LED_PIN, red ? HIGH : LOW);
}

void setMotorSpeeds(int leftPwm, int rightPwm) {
  leftPwm = constrain(leftPwm, 0, 255);
  rightPwm = constrain(rightPwm, 0, 255);

  digitalWrite(LEFT_DIR_PIN, LEFT_FORWARD_LEVEL);
  digitalWrite(RIGHT_DIR_PIN, RIGHT_FORWARD_LEVEL);

  analogWrite(LEFT_PWM_PIN, leftPwm);
  analogWrite(RIGHT_PWM_PIN, rightPwm);
}

void stopMotors() {
  analogWrite(LEFT_PWM_PIN, 0);
  analogWrite(RIGHT_PWM_PIN, 0);
}

// Positive/negative turn directions may need to be swapped after a
// raised-wheel direction test.
void pivotLeft(int pwm) {
  digitalWrite(LEFT_DIR_PIN, !LEFT_FORWARD_LEVEL);
  digitalWrite(RIGHT_DIR_PIN, RIGHT_FORWARD_LEVEL);
  analogWrite(LEFT_PWM_PIN, pwm);
  analogWrite(RIGHT_PWM_PIN, pwm);
}

void pivotRight(int pwm) {
  digitalWrite(LEFT_DIR_PIN, LEFT_FORWARD_LEVEL);
  digitalWrite(RIGHT_DIR_PIN, !RIGHT_FORWARD_LEVEL);
  analogWrite(LEFT_PWM_PIN, pwm);
  analogWrite(RIGHT_PWM_PIN, pwm);
}

// ------------------------- Sensor helpers -------------------------

float readDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long duration = pulseIn(ECHO_PIN, HIGH, ECHO_TIMEOUT_US);

  if (duration == 0) {
    return -1.0f; // No valid echo received.
  }

  return (duration * 0.0343f) / 2.0f;
}

// ------------------------- Encoder-based straight correction -------------------------

void driveStraightWithEncoderCorrection() {
  unsigned long now = millis();

  if (now - previousSpeedSample < SPEED_SAMPLE_MS) {
    return;
  }

  unsigned long leftNow;
  unsigned long rightNow;

  noInterrupts();
  leftNow = leftEncoderPulses;
  rightNow = rightEncoderPulses;
  interrupts();

  unsigned long leftDelta = leftNow - previousLeftPulses;
  unsigned long rightDelta = rightNow - previousRightPulses;

  previousLeftPulses = leftNow;
  previousRightPulses = rightNow;
  previousSpeedSample = now;

  // If the left wheel produces more pulses, reduce its command.
  // Confirm the correction direction on the actual robot.
  float error = (float)leftDelta - (float)rightDelta;
  int correction = (int)(WHEEL_KP * error);

  int leftCommand = NORMAL_PWM - correction;
  int rightCommand = NORMAL_PWM + correction;

  setMotorSpeeds(leftCommand, rightCommand);
}

// ------------------------- Sequence helpers -------------------------

void beginObstacleAvoidance() {
  currentMode = MODE_AVOIDING;
  avoidStep = AVOID_SLOW_APPROACH;
  avoidStepStartedAt = millis();
  stopMotors();
  setLeds(false, false, true);
}

void updateObstacleAvoidance() {
  unsigned long now = millis();
  unsigned long stepTime = now - avoidStepStartedAt;

  switch (avoidStep) {
    case AVOID_SLOW_APPROACH:
      // Reduce speed before turning.
      setMotorSpeeds(SLOW_PWM, SLOW_PWM);
      if (stepTime >= SLOW_APPROACH_MS) {
        avoidStep = AVOID_TURN_AWAY;
        avoidStepStartedAt = now;
      }
      break;

    case AVOID_TURN_AWAY:
      pivotLeft(SLOW_PWM);
      if (stepTime >= TURN_AWAY_MS) {
        avoidStep = AVOID_CLEAR;
        avoidStepStartedAt = now;
      }
      break;

    case AVOID_CLEAR:
      setMotorSpeeds(SLOW_PWM, SLOW_PWM);
      if (stepTime >= CLEAR_OBSTACLE_MS) {
        avoidStep = AVOID_TURN_BACK;
        avoidStepStartedAt = now;
      }
      break;

    case AVOID_TURN_BACK:
      pivotRight(SLOW_PWM);
      if (stepTime >= TURN_BACK_MS) {
        stopMotors();
        currentMode = MODE_DRIVING;
        previousSequenceTick = millis();
        previousSpeedSample = millis();
        // Refresh encoder baselines to avoid a large correction on resume.
        noInterrupts();
        previousLeftPulses = leftEncoderPulses;
        previousRightPulses = rightEncoderPulses;
        interrupts();
      }
      break;
  }
}

void updateScheduledSequence() {
  unsigned long now = millis();

  // Do not advance the scheduled 12-second sequence during avoidance.
  if (currentMode != MODE_AVOIDING && currentMode != MODE_FINISHED) {
    sequenceElapsedMs += now - previousSequenceTick;
  }
  previousSequenceTick = now;

  const unsigned long totalDuration =
      3UL * DRIVE_INTERVAL_MS + 3UL * STOP_INTERVAL_MS;

  if (sequenceElapsedMs >= totalDuration) {
    currentMode = MODE_FINISHED;
    stopMotors();
    setLeds(false, false, false);
    return;
  }

  const unsigned long cycleLength = DRIVE_INTERVAL_MS + STOP_INTERVAL_MS;
  unsigned int cycle = sequenceElapsedMs / cycleLength;
  unsigned long positionInCycle = sequenceElapsedMs % cycleLength;

  if (cycle >= 3) {
    currentMode = MODE_FINISHED;
    stopMotors();
    setLeds(false, false, false);
    return;
  }

  if (positionInCycle < DRIVE_INTERVAL_MS) {
    currentMode = MODE_DRIVING;
    setLeds(true, false, false);

    float distance = readDistanceCm();

    // A valid close reading triggers avoidance. Invalid readings are ignored.
    if (distance > 0.0f && distance <= OBSTACLE_THRESHOLD_CM) {
      beginObstacleAvoidance();
      return;
    }

    driveStraightWithEncoderCorrection();
  } else {
    currentMode = MODE_STOPPING;
    stopMotors();
    setLeds(false, true, false);
  }
}

// ------------------------- Arduino setup and main loop -------------------------

void setup() {
  pinMode(LEFT_DIR_PIN, OUTPUT);
  pinMode(LEFT_PWM_PIN, OUTPUT);
  pinMode(RIGHT_DIR_PIN, OUTPUT);
  pinMode(RIGHT_PWM_PIN, OUTPUT);

  pinMode(LEFT_ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(LEFT_ENCODER_B_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER_B_PIN, INPUT_PULLUP);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(GREEN_LED_PIN, OUTPUT);
  pinMode(YELLOW_LED_PIN, OUTPUT);
  pinMode(RED_LED_PIN, OUTPUT);

  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A_PIN),
                  leftEncoderISR, RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A_PIN),
                  rightEncoderISR, RISING);

  stopMotors();
  setLeds(false, false, false);

  previousSequenceTick = millis();
  previousSpeedSample = millis();
}

void loop() {
  if (currentMode == MODE_FINISHED) {
    stopMotors();
    return;
  }

  if (currentMode == MODE_AVOIDING) {
    updateObstacleAvoidance();
    return;
  }

  updateScheduledSequence();
}
