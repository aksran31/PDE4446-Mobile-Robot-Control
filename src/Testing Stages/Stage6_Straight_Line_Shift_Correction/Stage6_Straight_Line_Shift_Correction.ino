
/*
  PDE4446 - MOTION CONTROL COURSEWORK
  STAGE 6: STRAIGHT-LINE CALIBRATION
  TEST: 100 CM WITH ENCODER CORRECTION
        AND GRADUAL DECELERATION

  Features:
  - Encoder-based proportional correction
  - Individual wheel speed control
  - Gradual slowdown near the target
  - Individual motor stopping at target
  - Serial Monitor diagnostics

  Motor direction:
  LOW  = Forward
  HIGH = Reverse
*/

const int LEFT_DIR = 7;
const int LEFT_PWM = 5;

const int RIGHT_DIR = 8;
const int RIGHT_PWM = 6;

const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 3;

// Encoder calibration
const float LEFT_TICKS_PER_CM = 15.30;
const float RIGHT_TICKS_PER_CM = 15.69;

// Test distance
const float TEST_DISTANCE_CM = 100.0;

// Motor settings
const int BASE_SPEED = 70;
const int MIN_SPEED = 50;
const int MAX_SPEED = 100;

// Proportional correction
const float KP = 2.0;

// Start deceleration this far from target
const float DECEL_DISTANCE_CM = 20.0;

// Encoder targets
const long LEFT_TARGET =
  TEST_DISTANCE_CM * LEFT_TICKS_PER_CM;

const long RIGHT_TARGET =
  TEST_DISTANCE_CM * RIGHT_TICKS_PER_CM;

const long LEFT_DECEL_TICKS =
  DECEL_DISTANCE_CM * LEFT_TICKS_PER_CM;

const long RIGHT_DECEL_TICKS =
  DECEL_DISTANCE_CM * RIGHT_TICKS_PER_CM;

volatile long leftCount = 0;
volatile long rightCount = 0;


// Encoder interrupts
void leftEncoderISR() {
  leftCount++;
}

void rightEncoderISR() {
  rightCount++;
}


// Stop both motors
void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}


// Reset encoders
void resetEncoders() {
  noInterrupts();
  leftCount = 0;
  rightCount = 0;
  interrupts();
}


// Read encoders safely
void readEncoders(long &left, long &right) {
  noInterrupts();
  left = leftCount;
  right = rightCount;
  interrupts();
}


// Calculate speed based on remaining distance
int calculateDeceleration(
  int requestedSpeed,
  long remainingTicks,
  long decelTicks
) {

  if (remainingTicks <= 0) {
    return 0;
  }

  // Before the deceleration zone
  if (remainingTicks >= decelTicks) {
    return min(requestedSpeed, BASE_SPEED);
  }

  // Gradually reduce the speed limit
  float progress =
    (float)remainingTicks / decelTicks;

  int speedLimit =
    MIN_SPEED +
    (BASE_SPEED - MIN_SPEED) * progress;

  speedLimit = constrain(
    speedLimit,
    MIN_SPEED,
    BASE_SPEED
  );

  return min(requestedSpeed, speedLimit);
}


// Encoder-based straight-line controller
void driveStraight(
  long left,
  long right,
  int &leftSpeed,
  int &rightSpeed
) {

  float leftDistance =
    left / LEFT_TICKS_PER_CM;

  float rightDistance =
    right / RIGHT_TICKS_PER_CM;

  // Positive error means left wheel is ahead
  float error = leftDistance - rightDistance;

  float correction = KP * error;

  // Requested speeds from proportional correction
  int requestedLeft =
    BASE_SPEED - correction;

  int requestedRight =
    BASE_SPEED + correction;

  requestedLeft = constrain(
    requestedLeft,
    MIN_SPEED,
    MAX_SPEED
  );

  requestedRight = constrain(
    requestedRight,
    MIN_SPEED,
    MAX_SPEED
  );

  // Calculate remaining encoder counts
  long leftRemaining = LEFT_TARGET - left;
  long rightRemaining = RIGHT_TARGET - right;

  // Apply gradual deceleration separately
  leftSpeed = calculateDeceleration(
    requestedLeft,
    leftRemaining,
    LEFT_DECEL_TICKS
  );

  rightSpeed = calculateDeceleration(
    requestedRight,
    rightRemaining,
    RIGHT_DECEL_TICKS
  );

  // Both motors forward
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);

  // Stop each motor once its target is reached
  analogWrite(LEFT_PWM, leftSpeed);
  analogWrite(RIGHT_PWM, rightSpeed);
}


void setup() {

  Serial.begin(9600);

  pinMode(LEFT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);

  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);

  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(LEFT_ENCODER),
    leftEncoderISR,
    RISING
  );

  attachInterrupt(
    digitalPinToInterrupt(RIGHT_ENCODER),
    rightEncoderISR,
    RISING
  );

  stopMotors();

  Serial.println("==============================");
  Serial.println("STAGE 6 - DECELERATION TEST");
  Serial.println("==============================");

  Serial.print("KP: ");
  Serial.println(KP);

  Serial.print("Deceleration zone: ");
  Serial.print(DECEL_DISTANCE_CM);
  Serial.println(" cm");

  Serial.print("Left target: ");
  Serial.println(LEFT_TARGET);

  Serial.print("Right target: ");
  Serial.println(RIGHT_TARGET);

  Serial.println("Place robot on starting line.");
  Serial.println("Starting in 5 seconds...");

  delay(5000);

  resetEncoders();

  unsigned long startTime = millis();
  unsigned long lastPrint = 0;

  Serial.println("ROBOT MOVING");

  while (true) {

    long left, right;
    readEncoders(left, right);

    // Both targets reached
    if (left >= LEFT_TARGET &&
        right >= RIGHT_TARGET) {
      break;
    }

    // Timeout protection
    if (millis() - startTime > 25000) {
      stopMotors();
      Serial.println("ERROR: MOVEMENT TIMEOUT");
      break;
    }

    int leftSpeed = 0;
    int rightSpeed = 0;

    driveStraight(
      left,
      right,
      leftSpeed,
      rightSpeed
    );

    // Print progress every 250 ms
    if (millis() - lastPrint >= 250) {

      Serial.print("Left: ");
      Serial.print(left / LEFT_TICKS_PER_CM);

      Serial.print(" cm | Right: ");
      Serial.print(right / RIGHT_TICKS_PER_CM);

      Serial.print(" cm | Left PWM: ");
      Serial.print(leftSpeed);

      Serial.print(" | Right PWM: ");
      Serial.println(rightSpeed);

      lastPrint = millis();
    }

    delay(10);
  }

  stopMotors();

  long finalLeft, finalRight;
  readEncoders(finalLeft, finalRight);

  Serial.println();
  Serial.println("==============================");
  Serial.println("FINAL CALIBRATION RESULTS");
  Serial.println("==============================");

  Serial.print("Final left encoder: ");
  Serial.println(finalLeft);

  Serial.print("Final right encoder: ");
  Serial.println(finalRight);

  Serial.print("Left distance: ");
  Serial.print(finalLeft / LEFT_TICKS_PER_CM);
  Serial.println(" cm");

  Serial.print("Right distance: ");
  Serial.print(finalRight / RIGHT_TICKS_PER_CM);
  Serial.println(" cm");

  Serial.println("TEST COMPLETED");
}


void loop() {
  // Run once
}
