# PDE4446 – System Design

## 1. System objective

The system controls a two-wheel differential-drive mobile robot. Its intended task is to travel along a defined course, complete three scheduled one-second stops, detect a plastic cone, reduce speed, manoeuvre around the obstacle and return towards its original route. LEDs indicate the robot's operating state.

The current Arduino implementation uses wheel-encoder feedback and PID correction to help maintain straight-line motion. A forward-facing ultrasonic sensor measures obstacle distance. When the obstacle thresholds are met, the robot performs a predefined geometric avoidance sequence.

## 2. Hardware architecture

| Subsystem | Component | Purpose |
|---|---|---|
| Controller | Arduino-compatible board; confirm exact kit board | Executes the control program |
| Drive | Two DC gear motors | Produces differential-drive motion |
| Motor interface | Compatible motor driver | Controls motor direction and PWM |
| Motion feedback | Left and right wheel encoders | Measures wheel rotation for distance estimation and straight-line correction |
| Obstacle sensing | Forward-facing ultrasonic sensor | Measures distance to an obstacle |
| Status indication | Green, yellow and red LEDs | Indicates normal driving, slow/avoidance operation and stopped state |
| Power | Chassis battery supply | Powers the motors and electronics as specified by the kit |

### 2.1 Current sketch pin map

The following assignments reflect the current Arduino code and must be checked against the physical chassis wiring.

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

The current sketch counts rising edges on the two encoder inputs using interrupts. It does not implement full direction-aware quadrature decoding using both encoder channels. Confirm the actual controller, motor-driver interface, encoder output wiring, sensor model, LED wiring and voltage levels before powering the robot.

## 3. Software architecture and control approach

The program is organised into setup, motion-control, sensing, obstacle-handling and main-sequence functions.

- **Setup:** Configures motor, encoder, ultrasonic sensor and LED pins; attaches encoder interrupts; and places the motors in a stopped state.
- **Driving:** Uses encoder measurements and PID correction to adjust the left and right motor PWM values and reduce wheel-travel differences.
- **Scheduled stopping:** Stops both motors for one second after each of the three timed driving intervals.
- **Obstacle sensing:** Measures ultrasonic echo duration, validates the resulting distance and updates the slow-mode and obstacle-trigger logic.
- **Slow mode:** Enters reduced-speed operation at 35 cm or less and returns to normal mode at 45 cm or more. These separate thresholds implement hysteresis.
- **Obstacle avoidance:** Uses a predefined sequence of approximately 45-degree turns, diagonal travel and a short side movement to pass the cone and return towards the original heading.
- **Finished state:** Stops the motors after the final distance-based phase.

### 3.1 Motion feedback and PID correction

The left and right encoder pulse counts are converted into estimated wheel distances using separate calibration values. The controller calculates the difference between the wheel distances and applies PID correction to the motor commands.

A fixed left-motor trim is also applied as a calibration compensation. This trim is separate from the dynamic PID correction.

The encoder inputs are counted using rising-edge interrupts. The current sketch does not perform full quadrature decoding, so it does not use both encoder channels to determine wheel direction.

### 3.2 Obstacle sensing and speed management

The ultrasonic sensor estimates distance from the measured echo pulse duration:

\[
\text{Distance} = \frac{\text{Echo duration} \times 0.0343}{2}
\]

The current configuration uses:
- **35 cm:** enter slow mode at or below this distance.
- **45 cm:** leave slow mode at or above this distance.
- **10 cm:** trigger the obstacle-avoidance routine for a valid close reading.

The confidence counter increases by 2 for a valid reading at or below 10 cm, and its trigger threshold is 2. Consequently, one valid close reading is sufficient to trigger avoidance; multiple consecutive readings are not required.

The code validates ultrasonic readings but does not implement a moving-average filter. The confidence counter and hysteresis are not moving-average filters.

### 3.3 Obstacle-avoidance geometry

The avoidance routine uses a calculated lateral offset based on the chassis radius, cone half-width, minimum obstacle gap and safety margin. It then performs a predefined sequence of 45-degree turns, diagonal travel and a short side movement before turning back towards the original heading.

This is a predefined geometric manoeuvre, not dynamic path planning. Ultrasonic readings taken during the avoidance turns and straight legs are discarded rather than used to re-plan the path. Actual clearance and return-to-path accuracy must be established through controlled physical testing.

## 4. Nominal driving schedule

The obstacle-free sequence is three repetitions of a three-second driving interval followed by a one-second stop.

| Stage | Intended behaviour | Duration |
|---|---|---:|
| 1 | Drive | 3 s |
| 2 | Stop 1 | 1 s |
| 3 | Drive | 3 s |
| 4 | Stop 2 | 1 s |
| 5 | Drive | 3 s |
| 6 | Stop 3 | 1 s |

The three timed driving intervals and three scheduled stops total 12 seconds. However, the current program then enters a separate distance-based final phase before its final stop. Therefore, the complete program is not necessarily finished after 12 seconds.

Obstacle avoidance also affects elapsed time. The current timing accounting during avoidance is not consistent across all turns and legs, so the actual driving time and total elapsed time must be measured during testing. Do not describe the current implementation as reliably pausing the sequence clock during avoidance.

## 5. LED operating-state indication

| Operating state | LED | Pin |
|---|---|---:|
| Normal driving | Green | A0 |
| Slow mode / deceleration / avoidance | Yellow | A1 |
| Scheduled stop | Red | A2 |
| Startup / finished stopped state | Red | A2 |

The LED wiring and colours should be checked on the physical robot.

## 6. System mind map

```mermaid
mindmap
  root((Mobile Robot Control))
    Setup
      Configure motor pins
      Configure encoder pins
      Configure ultrasonic sensor
      Configure LEDs
      Attach encoder interrupts
    Main Sequence
      Drive for 3 seconds
      Stop for 1 second
      Repeat 3 times
      Final distance-based phase
      Final stop
    Motor Control
      Differential drive
      PWM speed control
      Left motor trim
      Smooth stopping ramp
    Feedback
      Wheel encoders
      Distance calculation
      PID correction
    Obstacle Detection
      Ultrasonic sensor
      Distance validation
      Confidence counter
      Slow mode
    Obstacle Avoidance
      45-degree turns
      Diagonal movement
      Short side movement
      Return towards original heading
    LED Indicators
      Green normal
      Yellow slow or avoidance
      Red stopped
```

## 7. Techniques mind map

```mermaid
mindmap
  root((Control Techniques))
    Motion Control
      Differential drive
      PWM motor control
      Encoder feedback
      Wheel distance calculation
    Straight-Line Control
      PID controller
        Proportional
        Integral
        Derivative
      Fixed left motor trim
      Encoder comparison
    Obstacle Detection
      Ultrasonic ranging
      Echo pulse timing
      Valid distance limits
      Confidence counter
    Speed Management
      Distance thresholds
      Hysteresis
      Gradual deceleration
      Stepped motor stop
    Navigation
      Predefined geometric avoidance
      Differential wheel movement
      Timed movement
      Distance-based movement
    Reliability Measures
      PWM limits
      Turn timeout
      Straight-leg timeout
      Sensor reading validation
```

## 8. Techniques summary

| Technique | How it is used |
|---|---|
| PID control | Compares left and right wheel travel and adjusts motor commands to help the robot travel straight. |
| Encoder feedback | Counts wheel-encoder pulses to estimate wheel rotation and distance. |
| Differential drive | Changes robot direction by commanding different speeds to the two wheels. |
| Ultrasonic ranging | Estimates obstacle distance from the echo pulse duration. |
| Confidence counter | Updates a counter based on close readings; with the current values, one valid close reading triggers avoidance. |
| Hysteresis | Enters slow mode at 35 cm and exits at 45 cm to reduce rapid switching. |
| PWM control | Controls motor drive through pulse-width modulation. |
| Gradual deceleration | Reduces PWM before a scheduled stop. |
| Geometric obstacle avoidance | Uses predefined angles and travel distances to pass the cone and turn back towards the original heading. |
| Timeout protection | Stops a turn or straight leg if its time limit is exceeded. |

**Filtering clarification:** No moving-average filter is implemented in the current code. The `smoothStopMotors()` routine reduces PWM in steps; it does not average sensor readings.

## 9. Design limitations

- The actual controller, motor driver, pin mapping and wiring must be verified against the physical kit.
- Encoder counts use rising edges from the two encoder inputs; full direction-aware quadrature decoding is not implemented.
- PID gains and wheel calibration values require physical tuning and may behave differently with battery voltage, wheel friction and floor-surface changes.
- Ultrasonic readings can be inconsistent depending on cone angle, shape, distance and nearby surfaces.
- No moving-average filter is implemented for ultrasonic readings.
- A single valid reading at or below 10 cm can trigger avoidance in the current confidence-counter configuration.
- Slow mode uses fixed distance thresholds rather than adapting to robot speed or measured stopping distance.
- The avoidance manoeuvre follows predefined geometry and does not dynamically calculate a path around the cone.
- Sensor readings during avoidance turns and legs are discarded, so the robot does not re-plan around additional obstacles during the manoeuvre.
- Course progress is accumulated from average wheel travel, including turning and avoidance movement; it is not a pure measurement of progress along the original straight route.
- Obstacle-avoidance timing is not accounted for consistently across all turns and legs.
- The ultrasonic `pulseIn()` measurement is blocking and can temporarily interrupt regular control-loop updates.
- The manoeuvre and stopping distances require repeated physical testing; the code does not guarantee collision avoidance or exact return to the original path.

## 10. Hardware photographs

Add the photographs to the repository's `assets/images/` directory and use the exact filenames below (or update the paths if the actual filenames differ).

### Chassis before component mounting

![Chassis setup before components were mounted](../assets/images/a.jpeg)

### Ultrasonic sensor test

![Ultrasonic sensor during testing](../assets/images/b.jpeg)

The ultrasonic sensor photograph should be rotated 90 degrees clockwise before it is committed, so that it displays in the correct orientation on GitHub.

## 11. Testing and evaluation

Testing should be performed incrementally:

1. Motor direction and PWM test.
2. Encoder pulse-count and wheel-distance calibration.
3. Straight-line PID correction test.
4. Three scheduled driving intervals and stop test.
5. Ultrasonic distance and valid-reading test.
6. Slow-mode entry and release test.
7. Obstacle-avoidance geometry and clearance test.
8. Final distance-based phase test.
9. Integrated repeated-run test.

Record the test setup, surface, parameter values, expected behaviour, measured results, observed errors and changes made in `testing.md`. Do not report illustrative, calculated or expected values as measured experimental results.
