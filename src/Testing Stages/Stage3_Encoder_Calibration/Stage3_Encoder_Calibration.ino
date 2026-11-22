
const int LEFT_ENCODER = 2;
const int RIGHT_ENCODER = 3;

volatile long leftCount = 0;
volatile long rightCount = 0;

void leftEncoderISR() {
  leftCount++;
}

void rightEncoderISR() {
  rightCount++;
}

void setup() {
  Serial.begin(9600);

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

  Serial.println("================================");
  Serial.println("   ENCODER CALIBRATION TEST");
  Serial.println("================================");
  Serial.println("Move the robot forward exactly 100 cm.");
  Serial.println("Record the final encoder readings.");
}

void loop() {
  static unsigned long previousTime = 0;

  if (millis() - previousTime >= 500) {
    previousTime = millis();

    noInterrupts();
    long left = leftCount;
    long right = rightCount;
    interrupts();

    Serial.print("Left Encoder: ");
    Serial.print(left);

    Serial.print(" | Right Encoder: ");
    Serial.println(right);
  }
}
