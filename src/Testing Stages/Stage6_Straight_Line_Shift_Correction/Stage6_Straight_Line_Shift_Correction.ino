
/*
  PDE4446 - MOTION CONTROL COURSEWORK
  STAGE 6: STRAIGHT-LINE CALIBRATION
  TEST: 100 CM WITH ENCODER SPEED CORRECTION

  Purpose:
  Balance left and right wheel movement using
  real-time encoder feedback.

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

// Confirmed encoder calibration
const float LEFT_TICKS_PER_CM = 15.30;
const float RIGHT_TICKS_PER_CM = 15.69;

// Test distance
const float TEST_DISTANCE_CM = 100.0;

// Motor speed settings
const int BASE_SPEED = 70;
const int MIN_SPEED = 50;
const int MAX_SPEED = 100;

// Proportional correction strength
const float KP = 10.0;

// Encoder targets
const long LEFT_TARGET =
  TEST_DISTANCE_CM * LEFT_TICKS_PER_CM;

const long RIGHT_TARGET =
  TEST_DISTANCE_CM * RIGHT_TICKS_PER_CM;

volatile long leftCount = 0;
volatile long rightCount = 0;


// Encoder interrupts
void leftEncoderISR() {
  leftCount++;
}

void rightEncoderISR() {
  rightCount++;
}


// Stop both motors simultaneously
void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}


// Reset encoder counts
void resetEncoders() {
  noInterrupts();
  leftCount = 0;
  rightCount = 0;
  interrupts();
}


// Read encoder counts safely
void readEncoders(long &left, long &right) {
  noInterrupts();
  left = leftCount;
  right = rightCount;
  interrupts();
}


// Apply encoder-based speed correction
void driveStraight(long left, long right) {

  // Convert encoder counts into wheel distances
  float leftDistance = left / LEFT_TICKS_PER_CM;
  float rightDistance = right / RIGHT_TICKS_PER_CM;

  // Positive error means left wheel is ahead
  float error = leftDistance - rightDistance;

  // Calculate speed correction
  float correction = KP * error;

  // Adjust motor speeds
  int leftSpeed = BASE_SPEED - correction;
  int rightSpeed = BASE_SPEED + correction;

  // Keep speeds within safe limits
  leftSpeed = constrain(leftSpeed, MIN_SPEED, MAX_SPEED);
  rightSpeed = constrain(rightSpeed, MIN_SPEED, MAX_SPEED);

  // Both motors move forward
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);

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

  Serial.println("================================");
  Serial.println("STAGE 6 - STRAIGHT LINE CONTROL");
  Serial.println("100 CM ENCODER CORRECTION TEST");
  Serial.println("================================");

  Serial.print("Left target: ");
  Serial.println(LEFT_TARGET);

  Serial.print("Right target: ");
  Serial.println(RIGHT_TARGET);

  Serial.println("Place robot on starting line.");
  Serial.println("Starting in 5 seconds...");

  delay(5000);

  resetEncoders();

  Serial.println();
  Serial.println("ROBOT MOVING FORWARD");

  unsigned long startTime = millis();

  unsigned long lastPrint = 0;

  while (true) {

    long left, right;
    readEncoders(left, right);

    // Stop both motors when both targets are reached
    if (left >= LEFT_TARGET && right >= RIGHT_TARGET) {
      break;
    }

    // Timeout protection
    if (millis() - startTime > 20000) {
      stopMotors();
      Serial.println("ERROR: MOVEMENT TIMEOUT");
      break;
    }

    // Continuously balance wheel speeds
    driveStraight(left, right);

    // Print progress every 250 ms
    if (millis() - lastPrint >= 250) {

      float leftDistance = left / LEFT_TICKS_PER_CM;
      float rightDistance = right / RIGHT_TICKS_PER_CM;

      Serial.print("Left: ");
      Serial.print(leftDistance);

      Serial.print(" cm | Right: ");
      Serial.print(rightDistance);

      Serial.println(" cm");

      lastPrint = millis();
    }

    delay(10);
  }

  stopMotors();

  long finalLeft, finalRight;
  readEncoders(finalLeft, finalRight);

  Serial.println();
  Serial.println("================================");
  Serial.println("100 CM CALIBRATION RESULTS");
  Serial.println("================================");

  Serial.print("Final Left Encoder: ");
  Serial.println(finalLeft);

  Serial.print("Final Right Encoder: ");
  Serial.println(finalRight);

  Serial.print("Left measured distance: ");
  Serial.print(finalLeft / LEFT_TICKS_PER_CM);
  Serial.println(" cm");

  Serial.print("Right measured distance: ");
  Serial.print(finalRight / RIGHT_TICKS_PER_CM);
  Serial.println(" cm");

  Serial.print("Wheel distance difference: ");
  Serial.print(
    abs(
      (finalLeft / LEFT_TICKS_PER_CM) -
      (finalRight / RIGHT_TICKS_PER_CM)
    )
  );
  Serial.println(" cm");

  Serial.println("TEST COMPLETED");
}


void loop() {
  // Test runs once.
}
