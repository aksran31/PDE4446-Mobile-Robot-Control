
/*
  PDE4446 - MOTION CONTROL COURSEWORK
  50 CM STRAIGHT-LINE CALIBRATION

  Both motors move forward using encoder feedback.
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
const float TEST_DISTANCE_CM = 50.0;

// Initial motor speed
const int LEFT_SPEED = 70;
const int RIGHT_SPEED = 70;

const long LEFT_TARGET =
  TEST_DISTANCE_CM * LEFT_TICKS_PER_CM;

const long RIGHT_TARGET =
  TEST_DISTANCE_CM * RIGHT_TICKS_PER_CM;

volatile long leftCount = 0;
volatile long rightCount = 0;

void leftEncoderISR() {
  leftCount++;
}

void rightEncoderISR() {
  rightCount++;
}

void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}

void resetEncoders() {
  noInterrupts();
  leftCount = 0;
  rightCount = 0;
  interrupts();
}

void readEncoders(long &left, long &right) {
  noInterrupts();
  left = leftCount;
  right = rightCount;
  interrupts();
}

void driveForward() {
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);

  analogWrite(LEFT_PWM, LEFT_SPEED);
  analogWrite(RIGHT_PWM, RIGHT_SPEED);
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
  Serial.println("50 CM STRAIGHT LINE CALIBRATION");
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

  driveForward();

  bool leftStopped = false;
  bool rightStopped = false;

  while (!leftStopped || !rightStopped) {

    long left, right;
    readEncoders(left, right);

    if (left >= LEFT_TARGET && !leftStopped) {
      analogWrite(LEFT_PWM, 0);
      leftStopped = true;
      Serial.println("Left wheel target reached");
    }

    if (right >= RIGHT_TARGET && !rightStopped) {
      analogWrite(RIGHT_PWM, 0);
      rightStopped = true;
      Serial.println("Right wheel target reached");
    }

    if (millis() - startTime > 15000) {
      stopMotors();
      Serial.println("ERROR: MOVEMENT TIMEOUT");
      break;
    }

    delay(5);
  }

  stopMotors();

  long finalLeft, finalRight;
  readEncoders(finalLeft, finalRight);

  Serial.println();
  Serial.println("================================");
  Serial.println("CALIBRATION RESULTS");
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

  Serial.println("TEST COMPLETED");
}

void loop() {
  // Test runs once.
}
