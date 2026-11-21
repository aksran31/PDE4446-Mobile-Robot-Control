
/*
  PDE4446 Motion Control Coursework
  Stage 1: Controller Communication Test

  Purpose:
  - Check that Arduino IDE can communicate
    with the robot controller.
  - Test the built-in LED.
  - Print status messages in Serial Monitor.

  This program DOES NOT move the robot.
*/

void setup() {

  pinMode(LED_BUILTIN, OUTPUT);

  Serial.begin(9600);

  Serial.println("================================");
  Serial.println("PDE4446 ROBOT CONTROL PROJECT");
  Serial.println("Controller communication test");
  Serial.println("================================");

}

void loop() {

  digitalWrite(LED_BUILTIN, HIGH);

  Serial.println("Controller is working");

  delay(1000);

  digitalWrite(LED_BUILTIN, LOW);

  Serial.println("Controller test running");

  delay(1000);

}
