
/*
  PDE4446 - MOTION CONTROL COURSEWORK
  90 DEGREE RIGHT AND LEFT TURN CALIBRATION

  Test sequence:
  1. 90 degree right turn
  2. Wait 3 seconds
  3. 90 degree left turn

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

// Robot measurements
const float ROBOT_WIDTH_CM = 14.0;

// Initial 90 degree turn targets
const long LEFT_TICKS_PER_90 = 168;
const long RIGHT_TICKS_PER_90 = 173;

const int TURN_SPEED = 55;

volatile long leftCount = 0;
volatile long rightCount = 0;


// Encoder interrupt functions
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


// Right turn: left forward, right reverse
void turnRightMotors() {
  digitalWrite(LEFT_DIR, LOW);
  digitalWrite(RIGHT_DIR, HIGH);

  analogWrite(LEFT_PWM, TURN_SPEED);
  analogWrite(RIGHT_PWM, TURN_SPEED);
}


// Left turn: left reverse, right forward
void turnLeftMotors() {
  digitalWrite(LEFT_DIR, HIGH);
  digitalWrite(RIGHT_DIR, LOW);

  analogWrite(LEFT_PWM, TURN_SPEED);
  analogWrite(RIGHT_PWM, TURN_SPEED);
}


// Perform a 90 degree right turn
void turnRight90() {

  resetEncoders();

  Serial.println();
  Serial.println("================================");
  Serial.println("STARTING 90 DEGREE RIGHT TURN");
  Serial.println("================================");

  unsigned long startTime = millis();

  turnRightMotors();

  bool leftStopped = false;
  bool rightStopped = false;

  while (!leftStopped || !rightStopped) {

    long left, right;
    readEncoders(left, right);

    if (left >= LEFT_TICKS_PER_90 && !leftStopped) {
      analogWrite(LEFT_PWM, 0);
      leftStopped = true;
      Serial.println("Right turn: Left wheel target reached");
    }

    if (right >= RIGHT_TICKS_PER_90 && !rightStopped) {
      analogWrite(RIGHT_PWM, 0);
      rightStopped = true;
      Serial.println("Right turn: Right wheel target reached");
    }

    if (millis() - startTime > 8000) {
      stopMotors();
      Serial.println("ERROR: RIGHT TURN TIMEOUT");
      return;
    }

    delay(5);
  }

  stopMotors();

  long finalLeft, finalRight;
  readEncoders(finalLeft, finalRight);

  Serial.println("RIGHT TURN COMPLETED");

  Serial.print("Final Left Encoder: ");
  Serial.println(finalLeft);

  Serial.print("Final Right Encoder: ");
  Serial.println(finalRight);
}


// Perform a 90 degree left turn
void turnLeft90() {

  resetEncoders();

  Serial.println();
  Serial.println("================================");
  Serial.println("STARTING 90 DEGREE LEFT TURN");
  Serial.println("================================");

  unsigned long startTime = millis();

  turnLeftMotors();

  bool leftStopped = false;
  bool rightStopped = false;

  while (!leftStopped || !rightStopped) {

    long left, right;
    readEncoders(left, right);

    if (left >= LEFT_TICKS_PER_90 && !leftStopped) {
      analogWrite(LEFT_PWM, 0);
      leftStopped = true;
      Serial.println("Left turn: Left wheel target reached");
    }

    if (right >= RIGHT_TICKS_PER_90 && !rightStopped) {
      analogWrite(RIGHT_PWM, 0);
      rightStopped = true;
      Serial.println("Left turn: Right wheel target reached");
    }

    if (millis() - startTime > 8000) {
      stopMotors();
      Serial.println("ERROR: LEFT TURN TIMEOUT");
      return;
    }

    delay(5);
  }

  stopMotors();

  long finalLeft, finalRight;
  readEncoders(finalLeft, finalRight);

  Serial.println("LEFT TURN COMPLETED");

  Serial.print("Final Left Encoder: ");
  Serial.println(finalLeft);

  Serial.print("Final Right Encoder: ");
  Serial.println(finalRight);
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
  Serial.println("90 DEGREE TURN CALIBRATION");
  Serial.println("RIGHT TURN + LEFT TURN");
  Serial.println("================================");

  Serial.println("Place robot on starting line.");
  Serial.println("Both turns will begin in 5 seconds.");

  delay(5000);

  // TEST 1: RIGHT TURN
  turnRight90();

  stopMotors();

  Serial.println();
  Serial.println("Waiting 3 seconds before left turn...");
  delay(3000);

  // TEST 2: LEFT TURN
  turnLeft90();

  stopMotors();

  Serial.println();
  Serial.println("================================");
  Serial.println("BOTH TURN TESTS COMPLETED");
  Serial.println("================================");
}


void loop() {
  // Tests run once after startup.
}
