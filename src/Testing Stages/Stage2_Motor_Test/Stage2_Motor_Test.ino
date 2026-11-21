
/*
  PDE4446 MOTION CONTROL COURSEWORK
  STAGE 2: MOTOR TEST

  Controller: SparkFun RedBoard / Arduino Uno
  Chassis: TI-RSLK MAX

  LEFT MOTOR:
  DIR = D7
  PWM = D5

  RIGHT MOTOR:
  DIR = D8
  PWM = D6

  SAFETY:
  Keep robot wheels raised during testing.
*/

// ---------------- MOTOR PINS ----------------

const int LEFT_DIR = 7;
const int LEFT_PWM = 5;

const int RIGHT_DIR = 8;
const int RIGHT_PWM = 6;

// ---------------- TEST SPEED ----------------

// Low speed for initial testing
const int TEST_SPEED = 55;

// ---------------- MOTOR FUNCTIONS ----------------

void stopMotors() {

  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);

}

void leftMotor(int direction, int speed) {

  digitalWrite(LEFT_DIR, direction);

  analogWrite(
    LEFT_PWM,
    constrain(speed, 0, 255)
  );

}

void rightMotor(int direction, int speed) {

  digitalWrite(RIGHT_DIR, direction);

  analogWrite(
    RIGHT_PWM,
    constrain(speed, 0, 255)
  );

}

// ---------------- SETUP ----------------

void setup() {

  Serial.begin(9600);

  pinMode(LEFT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);

  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);

  stopMotors();

  Serial.println("==============================");
  Serial.println("PDE4446 MOTOR TEST");
  Serial.println("==============================");

  delay(2000);

}

// ---------------- MAIN TEST ----------------

void loop() {

  // TEST 1: LEFT MOTOR FORWARD

  Serial.println("TEST 1: LEFT MOTOR FORWARD");

  rightMotor(HIGH, 0);
  leftMotor(HIGH, TEST_SPEED);

  delay(1000);

  stopMotors();
  delay(1500);


  // TEST 2: LEFT MOTOR REVERSE

  Serial.println("TEST 2: LEFT MOTOR REVERSE");

  leftMotor(LOW, TEST_SPEED);

  delay(1000);

  stopMotors();
  delay(1500);


  // TEST 3: RIGHT MOTOR FORWARD

  Serial.println("TEST 3: RIGHT MOTOR FORWARD");

  leftMotor(HIGH, 0);
  rightMotor(HIGH, TEST_SPEED);

  delay(1000);

  stopMotors();
  delay(1500);


  // TEST 4: RIGHT MOTOR REVERSE

  Serial.println("TEST 4: RIGHT MOTOR REVERSE");

  rightMotor(LOW, TEST_SPEED);

  delay(1000);

  stopMotors();
  delay(1500);


  // TEST 5: BOTH MOTORS FORWARD

  Serial.println("TEST 5: BOTH MOTORS FORWARD");

  leftMotor(HIGH, TEST_SPEED);
  rightMotor(HIGH, TEST_SPEED);

  delay(1500);

  stopMotors();

  Serial.println("ALL MOTOR TESTS COMPLETED");

  Serial.println("Repeating in 5 seconds...");

  delay(5000);

}
