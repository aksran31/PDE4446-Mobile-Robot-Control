# PDE4446 – Mobile Robot Motion Control

**Module:** PDE4446 – Motion Control  
**Platform:** Two-wheel differential-drive mobile robot  
**Controller:** Arduino-compatible board (confirm the exact board supplied with the kit)  
**Language:** Arduino C++  
**Status:** Current control implementation prepared; hardware integration, calibration and testing must be verified on the physical robot.

## Overview

This group project develops a mobile-robot control system that travels along a defined course, performs three scheduled one-second stops, detects and avoids a plastic cone, and indicates its operating mode using LEDs.

The robot uses two independently driven DC motors. Wheel encoders provide motion feedback so the controller can compare left- and right-wheel travel and correct steering drift using PID control. A forward-facing ultrasonic sensor measures distance to obstacles.

The current implementation includes encoder-based wheel-distance measurement, PID straight-line correction, ultrasonic obstacle detection and distance validation, reduced-speed operation with hysteresis, a predefined geometric avoidance manoeuvre, PWM speed control and gradual motor stopping.

> **Hardware verification note:** The pin assignments and motor direction polarity below describe the current sketch, not a guarantee that they match every board or chassis revision. Confirm the actual board, motor-driver interface, encoder connections, sensor wiring and LED connections before powering the robot. Test with the wheels raised first.

## Required behaviour

### Scheduled driving and stops

The program is intended to perform three driving intervals, each followed by a one-second stop:

| Stage | Intended behaviour |
|---|---|
| Driving interval 1 | Drive for 3 seconds |
| Stop 1 | Stop for 1 second |
| Driving interval 2 | Drive for 3 seconds |
| Stop 2 | Stop for 1 second |
| Driving interval 3 | Drive for 3 seconds |
| Stop 3 | Stop for 1 second |
| Final course phase | Continue under distance-based control until the target course progress is reached, then stop |

The three timed driving intervals and three scheduled stops account for a nominal 12 seconds before the final distance-based phase. Therefore, the complete run is **not necessarily limited to 12 seconds**.

Obstacle avoidance and blocking sensor measurements can also affect the actual elapsed time. The current timing accounting during avoidance is not fully consistent, so the exact driving time should be measured during testing rather than assumed.

### Obstacle detection and avoidance

During driving, the ultrasonic sensor measures distance to an obstacle. The current sketch:
- Enters slow mode when the measured distance is at or below **35 cm**.
- Leaves slow mode when the measured distance reaches or exceeds **45 cm**.
- Triggers avoidance when a valid reading is at or below **10 cm**.
- Validates measured distances against configured minimum and maximum limits.

The separate 35 cm and 45 cm thresholds implement **hysteresis**, helping prevent rapid switching between normal and slow modes.

The avoidance routine uses a predefined sequence of approximately 45-degree turns and diagonal travel. Its calculated lateral clearance is based on the chassis radius, cone half-width, minimum gap and safety margin. The routine is geometric and predefined; it is not dynamic path planning.

> **Important limitation:** Sensor readings taken during avoidance turns and straight legs are not used to re-plan the manoeuvre. The robot therefore does not actively respond to a second obstacle encountered during that sequence. Test the manoeuvre in a clear area; it is not a guaranteed collision-free path.

## Hardware

The intended hardware includes:
- Two-wheel differential-drive chassis.
- Two DC gear motors and a compatible motor driver.
- Arduino-compatible controller.
- Left and right wheel encoders.
- Forward-facing ultrasonic distance sensor (the sketch uses TRIG and ECHO pins in an HC-SR04-style arrangement).
- Green, yellow and red LEDs with suitable current-limiting resistors.
- Suitable motor and controller power supplies, with a common ground where required by the wiring.

Confirm the exact kit and board documentation before connecting the system. Do not assume pin compatibility or motor-driver polarity is identical across board revisions.

## Current sketch pin map

The following table reflects the pin assignments in the current code:

| Function | Pin |
|---|---:|
| Left motor direction | D7 |
| Left motor PWM | D5 |
| Right motor direction | D8 |
| Right motor PWM | D6 |
| Left encoder input | D2 |
| Right encoder input | D3 |
| Ultrasonic TRIG | D9 |
| Ultrasonic ECHO | D10 |
| Green LED – normal driving | A0 |
| Yellow LED – slow mode / deceleration / avoidance | A1 |
| Red LED – scheduled stop / stopped state | A2 |

The current sketch counts rising edges on the two encoder inputs using interrupts. It does **not** implement full direction-aware quadrature decoding using both encoder channels. Confirm encoder output wiring and signal levels against the actual kit.

## Main control techniques

### Encoder feedback and PID control

Encoder pulse counts are converted into estimated wheel distances using separate left- and right-wheel calibration values. The controller compares wheel distances and uses a PID calculation to adjust motor PWM values.

A fixed left-motor trim is also applied as calibration compensation. It is separate from the dynamic PID correction.

### Ultrasonic obstacle detection

The sketch triggers the ultrasonic sensor and measures the echo pulse duration. Distance is estimated using the speed of sound and round-trip travel time:

\[
\text{Distance} = \frac{\text{Echo duration} \times 0.0343}{2}
\]

The code validates readings and uses a confidence counter for the close-obstacle trigger. In the current configuration, the counter increases by 2 for a valid reading at or below 10 cm, and the trigger threshold is 2. Therefore, one valid close reading is sufficient to trigger avoidance; several consecutive close readings are not required.

### Speed management

- Normal driving uses the configured base PWM speed.
- Slow mode uses a lower PWM speed.
- Hysteresis uses 35 cm to enter slow mode and 45 cm to leave it.
- The program gradually reduces PWM before scheduled stopping.
- The motor stop routine reduces PWM in steps.

**Filtering note:** The current code does not implement a moving-average filter. Range validation, the confidence counter and hysteresis are used instead. The stepped motor stop is not a moving-average filter.

### Obstacle-avoidance geometry

The current configuration calculates a required lateral offset from the chassis radius, cone half-width, minimum obstacle gap and safety margin. It then uses a sequence of 45-degree turns, diagonal travel and a short side movement to pass the obstacle and return towards the original heading.

The manoeuvre relies on calibrated wheel travel and turning behaviour. Actual clearance and return-to-path accuracy must be verified experimentally.

## Repository structure

```text
.
├── README.md
├── .gitignore
├── LICENSE
├── src/
│   └── main/
│       └── main.ino
├── docs/
│   ├── system-design.md
│   ├── wiring.md
│   └── testing.md
└── assets/
    ├── images/
    └── diagrams/
```

## Getting started

1. Install the Arduino IDE.
2. Clone or download this repository.
3. Open `src/main/main.ino`.
4. Select the correct board and serial port for the actual controller.
5. Verify every pin connection against the physical wiring.
6. Raise the robot so its wheels are clear of the floor.
7. Check motor direction and confirm that the emergency stop procedure is understood.
8. Turn each wheel by hand and verify that the corresponding encoder count changes.
9. Test the ultrasonic sensor and each LED independently.
10. Calibrate wheel distance and turning behaviour on a clear test surface.
11. Test straight-line PID correction at low speed.
12. Test the obstacle routine in a controlled, unobstructed area.
13. Record measured results, issues and changes in `docs/testing.md`.

Do not run the avoidance routine near people, furniture or fragile objects. Keep a hand near the power switch during initial tests.

## Operating modes and LED indication

| Mode | LED | Intended indication |
|---|---|---|
| Normal driving | Green (A0) | Normal forward movement |
| Slow mode / deceleration | Yellow (A1) | Reduced speed |
| Obstacle avoidance | Yellow (A1) | Avoidance manoeuvre in progress |
| Scheduled stop | Red (A2) | Motors stopped for the scheduled one-second interval |
| Startup / finished | Red (A2) | Startup indication or course completed and robot stopped |

The startup indication and final stopped state use the red LED in the current sketch. Verify physical LED wiring before testing.

## Testing and evaluation

Testing should be carried out incrementally:

1. Motor direction and PWM test.
2. Encoder pulse-count and wheel-distance calibration.
3. Straight-line PID correction test.
4. Three scheduled driving intervals and stop test.
5. Ultrasonic distance and valid-reading test.
6. Slow-mode entry and release test.
7. Obstacle-avoidance geometry and clearance test.
8. Final distance-based phase test.
9. Integrated repeated-run test.

For each test, record the test setup and surface, parameter values, expected behaviour, measured result, observed errors and changes made.

Enter actual measured values in [`docs/testing.md`](docs/testing.md). Do not report illustrative, calculated or expected values as measured experimental results.

## Known limitations

- The actual controller, motor driver and wiring must be verified against the physical kit.
- Encoder counts are based on rising edges from the two encoder inputs; full direction-aware quadrature decoding is not implemented.
- PID gains and wheel calibration values require physical tuning and may behave differently with changes in battery voltage, wheel friction and floor surface.
- Ultrasonic readings can be inconsistent depending on cone angle, shape, distance and nearby surfaces.
- No moving-average filter is implemented for ultrasonic readings.
- A single valid reading at or below 10 cm can trigger avoidance in the current confidence-counter configuration.
- Slow mode uses fixed distance thresholds rather than adapting to robot speed or measured stopping distance.
- The avoidance manoeuvre follows predefined geometry and does not dynamically calculate a path around the cone.
- Sensor readings during avoidance turns and legs are discarded, so the robot does not re-plan around additional obstacles during the manoeuvre.
- Course progress is accumulated from average wheel travel, including turning and avoidance movement. It is therefore not a pure measurement of progress along the original straight route.
- Obstacle-avoidance timing is not accounted for consistently across all turns and legs. Actual elapsed time and driving time may differ from the nominal schedule.
- The ultrasonic `pulseIn()` measurement is blocking and can temporarily interrupt regular control-loop updates.
- The manoeuvre and stopping distances require repeated physical testing; the code does not guarantee collision avoidance or exact return to the original path.

## Contributors

- [Akamksha Ranil](https://github.com/Yaksran31)
- [Mohammed Irfas M.](https://github.com/mohdirfas920)

## Academic context

Developed as a group coursework project for **PDE4446 – Motion Control**.
