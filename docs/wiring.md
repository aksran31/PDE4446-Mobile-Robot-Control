# Wiring Notes

## Arduino Uno pin mapping

The following table shows the pin assignments used in the current Arduino program. Verify the physical connections against the robot before powering it on.

| Signal | Arduino Uno pin | Notes |
|---|---:|---|
| Left motor direction | D7 | Controls left motor direction |
| Left motor PWM | D5 | Controls left motor speed |
| Right motor direction | D8 | Controls right motor direction |
| Right motor PWM | D6 | Controls right motor speed |
| Left encoder | D2 | Left encoder interrupt input |
| Right encoder | D3 | Right encoder interrupt input |
| Ultrasonic TRIG | D9 | Ultrasonic trigger signal |
| Ultrasonic ECHO | D10 | Ultrasonic echo signal |
| Green LED | A0 | Normal movement indication |
| Yellow LED | A1 | Slow movement, deceleration and avoidance |
| Red LED | A2 | Start delay, scheduled stops and finish |

## Checks before power-up

- Confirm the motor driver model and its required power connections.
- Confirm common ground between the Arduino and motor-driver logic.
- Confirm encoder output voltage is safe for the Arduino Uno.
- Check motor battery voltage and polarity.
- Raise the wheels before testing motor direction.
- Rotate each wheel separately and verify that its corresponding encoder counter changes.
- Confirm the ultrasonic sensor model and its pin connections.
- Ensure each LED has an appropriate current-limiting resistor.
- Check that all wiring connections are secure before powering the robot.

## Encoder notes

The current program uses encoder inputs on D2 and D3. Interrupts are configured to count rising edges from the encoder signals.

The current implementation uses the encoder counts to estimate wheel travel, heading (left − right) and the sideways position from the route, and to calculate steering corrections through the PID controller.

The program does not currently implement direction-aware quadrature decoding using separate A and B encoder channels. Therefore, the encoder measurements should not be treated as signed rotational measurements.

## Motor control notes

The motor driver is controlled using separate direction and PWM signals for each motor.

- Left motor: direction D7, PWM D5.
- Right motor: direction D8, PWM D6.
- LOW is configured as the forward direction.
- HIGH is configured as the reverse direction.

The program also applies a fixed left motor trim (+2 PWM) to compensate for differences between the two motors.

The left motor needs about PWM 70 to start turning from standstill (the right motor about 34), so the program never commands a moving speed below about PWM 80 and starts every run from PWM 78 (soft start).
