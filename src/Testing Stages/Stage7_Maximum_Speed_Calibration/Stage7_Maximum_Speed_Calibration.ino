
// ==========================================
// STAGE 7A: MAXIMUM SPEED CALIBRATION
// ==========================================

// MOTOR PINS
const int LEFT_DIR = 7;
const int LEFT_PWM = 5;

const int RIGHT_DIR = 8;
const int RIGHT_PWM = 6;

// ENCODER PINS
const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 3;

// ENCODER CALIBRATION
const float LEFT_TICKS_PER_CM = 15.30;
const float RIGHT_TICKS_PER_CM = 15.69;

// TEST SETTINGS
const float TEST_DISTANCE_CM = 100.0;
const int TEST_SPEED = 100;
const float KP = 2.0;

// TARGET ENCODER COUNTS
const long LEFT_TARGET =
  TEST_DISTANCE_CM * LEFT_TICKS_PER_CM;

const long RIGHT_TARGET =
  TEST_DISTANCE_CM * RIGHT_TICKS_PER_CM;

// ENCODER COUNTERS
volatile long leftEncoderCount = 0;
volatile long rightEncoderCount = 0;


// ==========================================
// ENCODER INTERRUPTS
// ==========================================

void leftEncoderISR() {
  leftEncoderCount++;
}

void rightEncoderISR() {
  rightEncoderCount++;
}


// ==========================================
// MOTOR STOP
// ==========================================

void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}


// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(9600);

  pinMode(LEFT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);

  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);

  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);

  stopMotors();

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

  Serial.println("==============================");
  Serial.println("MAXIMUM SPEED CALIBRATION");
  Serial.println("==============================");

  Serial.print("Test distance: ");
  Serial.print(TEST_DISTANCE_CM);
  Serial.println(" cm");

  Serial.print("Motor PWM: ");
  Serial.println(TEST_SPEED);

  Serial.println("Place robot at starting line.");
  Serial.println("Starting in 5 seconds...");

  delay(5000);

  // Reset encoder counts before starting
  noInterrupts();
  leftEncoderCount = 0;
  rightEncoderCount = 0;
  interrupts();

  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, LOW);

  unsigned long startTime = millis();

  // ========================================
  // DRIVE UNTIL BOTH WHEELS REACH 100 CM
  // ========================================

  while (true) {

    long leftCount;
    long rightCount;

    noInterrupts();
    leftCount = leftEncoderCount;
    rightCount = rightEncoderCount;
    interrupts();

    bool leftFinished = leftCount >= LEFT_TARGET;
    bool rightFinished = rightCount >= RIGHT_TARGET;

    if (leftFinished && rightFinished) {
      break;
    }

    float leftDistance =
      leftCount / LEFT_TICKS_PER_CM;

    float rightDistance =
      rightCount / RIGHT_TICKS_PER_CM;

    float error = leftDistance - rightDistance;

    float correction = KP * error;

    int leftSpeed = TEST_SPEED - correction;
    int rightSpeed = TEST_SPEED + correction;

    leftSpeed = constrain(leftSpeed, 0, TEST_SPEED);
    rightSpeed = constrain(rightSpeed, 0, TEST_SPEED);

    // Stop each wheel independently at its target
    if (leftFinished) {
      leftSpeed = 0;
    }

    if (rightFinished) {
      rightSpeed = 0;
    }

    analogWrite(LEFT_PWM, leftSpeed);
    analogWrite(RIGHT_PWM, rightSpeed);
  }

  stopMotors();

  unsigned long finishTime = millis();
  unsigned long elapsedTime = finishTime - startTime;

  // ========================================
  // FINAL RESULTS
  // ========================================

  long finalLeft;
  long finalRight;

  noInterrupts();
  finalLeft = leftEncoderCount;
  finalRight = rightEncoderCount;
  interrupts();

  float leftDistance =
    finalLeft / LEFT_TICKS_PER_CM;

  float rightDistance =
    finalRight / RIGHT_TICKS_PER_CM;

  float averageDistance =
    (leftDistance + rightDistance) / 2.0;

  float elapsedSeconds =
    elapsedTime / 1000.0;

  float averageSpeed =
    averageDistance / elapsedSeconds;

  Serial.println();
  Serial.println("==============================");
  Serial.println("CALIBRATION RESULTS");
  Serial.println("==============================");

  Serial.print("Final Left Encoder: ");
  Serial.println(finalLeft);

  Serial.print("Final Right Encoder: ");
  Serial.println(finalRight);

  Serial.print("Left Distance: ");
  Serial.print(leftDistance);
  Serial.println(" cm");

  Serial.print("Right Distance: ");
  Serial.print(rightDistance);
  Serial.println(" cm");

  Serial.print("Average Distance: ");
  Serial.print(averageDistance);
  Serial.println(" cm");

  Serial.print("Elapsed Time: ");
  Serial.print(elapsedSeconds);
  Serial.println(" seconds");

  Serial.print("Average Speed: ");
  Serial.print(averageSpeed);
  Serial.println(" cm/s");

  Serial.println("==============================");
  Serial.println("TEST COMPLETED");
  Serial.println("==============================");
}


// ==========================================
// LOOP
// ==========================================

void loop() {
  // One calibration run only
}
