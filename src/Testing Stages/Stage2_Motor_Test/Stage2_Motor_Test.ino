//Final working Test
const int LEFT_DIR = 7;
const int LEFT_PWM = 5;

const int RIGHT_DIR = 8;
const int RIGHT_PWM = 6;

const int SPEED = 55;

void stopMotors() {
  analogWrite(LEFT_PWM, 0);
  analogWrite(RIGHT_PWM, 0);
}

void leftForward() {
  digitalWrite(LEFT_DIR, LOW);
  analogWrite(LEFT_PWM, SPEED);
}

void leftReverse() {
  digitalWrite(LEFT_DIR, HIGH);
  analogWrite(LEFT_PWM, SPEED);
}

void rightForward() {
  digitalWrite(RIGHT_DIR, LOW);
  analogWrite(RIGHT_PWM, SPEED);
}

void rightReverse() {
  digitalWrite(RIGHT_DIR, HIGH);
  analogWrite(RIGHT_PWM, SPEED);
}

void setup() {

  Serial.begin(9600);

  pinMode(LEFT_DIR, OUTPUT);
  pinMode(LEFT_PWM, OUTPUT);

  pinMode(RIGHT_DIR, OUTPUT);
  pinMode(RIGHT_PWM, OUTPUT);

  stopMotors();

  Serial.println("DIRECTION TEST READY");

}

void loop() {

  Serial.println("LEFT FORWARD");
  leftForward();
  delay(1000);
  stopMotors();
  delay(1500);

  Serial.println("LEFT REVERSE");
  leftReverse();
  delay(1000);
  stopMotors();
  delay(1500);

  Serial.println("RIGHT FORWARD");
  rightForward();
  delay(1000);
  stopMotors();
  delay(1500);

  Serial.println("RIGHT REVERSE");
  rightReverse();
  delay(1000);
  stopMotors();
  delay(1500);

Serial.println("BOTH FORWARD");

digitalWrite(LEFT_DIR, LOW);
digitalWrite(RIGHT_DIR, LOW);

analogWrite(LEFT_PWM, SPEED);
analogWrite(RIGHT_PWM, SPEED);

delay(1500);

stopMotors();

  delay(3000);

}
