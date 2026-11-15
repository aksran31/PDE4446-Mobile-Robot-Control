# Wiring Notes

## Provisional Arduino Uno pin map

The following mapping is based on the example provided in the coursework brief. Verify it against the actual chassis and controller connections before powering the robot.

| Signal | Arduino Uno pin | Notes |
|---|---:|---|
| DIRL | D7 | Left motor direction |
| PWML | D5 | Left motor PWM |
| DIRR | D8 | Right motor direction |
| PWMR | D6 | Right motor PWM |
| ELA | D2 | Left encoder channel A / interrupt |
| ELB | D4 | Left encoder channel B |
| ERA | D3 | Right encoder channel A / interrupt |
| ERB | D12 | Right encoder channel B |
| Ultrasonic TRIG | D9 | Assumes HC-SR04-style sensor |
| Ultrasonic ECHO | D10 | Assumes HC-SR04-style sensor |
| Green LED | D11 | Use a current-limiting resistor |
| Yellow LED | A0 | Use a current-limiting resistor |
| Red LED | A1 | Use a current-limiting resistor |

## Checks before power-up

- Confirm the motor driver model and its required power connections.
- Confirm common ground between the Arduino and the motor-driver logic.
- Confirm encoder output voltage is safe for the Arduino Uno.
- Confirm the motor battery voltage and polarity.
- Confirm the forward direction of each motor with the wheels raised.
- Confirm the encoder channel mapping by rotating one wheel at a time.
- Confirm the ultrasonic sensor model and pinout.
- Use a current-limiting resistor for each LED.

## Encoder note

The starter program counts rising edges on encoder channel A. Channel B is included in the wiring map but is not yet used for direction-aware quadrature decoding. Do not assume the current count represents signed distance until direction decoding and wheel calibration are implemented.
