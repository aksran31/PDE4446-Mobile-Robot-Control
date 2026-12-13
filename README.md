# PDE4446 – Mobile Robot Motion Control

**Module:** PDE4446 – Motion Control (Coursework 1, group project)
**Platform:** Pololu TI-RSLK MAX two-wheel differential-drive chassis
**Controller:** Arduino Uno (powered from the chassis)
**Sensors:** two wheel encoders (one channel each), HC-SR04 ultrasonic sensor
**Indicators:** green, yellow and red LEDs
**Language:** Arduino C++

![Robot](assets/images/a.jpeg)

## Overview

The robot drives a straight 446.8 cm route. Along the way it:

- drives straight using encoder feedback and a PID heading controller;
- stops three times, for 1 second each, after every 3 seconds of driving;
- detects a 10 × 10 × 12 cm obstacle, slows down, and drives around it in **one smooth, continuous arc**;
- returns to its original heading after the obstacle and goes back to normal speed;
- shows its operating mode with LEDs.

The 3-second stop timer also runs **during** the obstacle arc. If a stop is due mid-arc, the robot stops where it is for 1 second, then finishes the same arc.

## Final program

`src/main/main.ino` (final version **v6**)

| Feature | How it works |
|---|---|
| Straight-line control | PID on the left−right wheel distance difference, with a working integral (KI 2, no decay) that removes the steady error |
| Calibration | `LEFT_TICKS_PER_CM` measured by repeated 400 cm test runs (see [testing](docs/testing.md)) |
| Heading memory | The heading reference is kept through all three stops instead of being reset each segment |
| Scheduled stops | 3 × (3 s drive + 1 s stop), counted globally so a stop can happen inside the obstacle arc |
| Obstacle detection | Ultrasonic pinged every 40 ms; avoidance starts only when 3 readings in a row are within 55 cm **and** agree within 6 cm |
| Obstacle avoidance | Closed-loop arc: the robot follows a planned heading-vs-distance profile (arc out → diagonal → arc straight → pass → arc in → diagonal → arc straight) |
| Return to path | The arc profile ends at the original heading; the remaining error is handed to the straight-line PID |
| Speed control | Normal 110 PWM, slow 90 PWM from 70 cm, arc 110 PWM, deceleration before each stop (never below PWM 80) |

The full design is in [docs/system-design.md](docs/system-design.md).

## Repository structure

```text
.
├── README.md
├── src/
│   ├── main/
│   │   └── main.ino                     final program (v6)
│   └── Testing Stages/
│       ├── Stage1 ... Stage8            earlier stage tests
│       └── Stage9_Straight_Calibration  Step 1C calibration sketch (left / trim / speed commands, EEPROM run log)
├── docs/
│   ├── system-design.md
│   ├── testing.md
│   ├── calibration_log.csv
│   └── wiring.md
└── assets/
    └── images/
```

## How to run

1. Open `src/main/main.ino` in the Arduino IDE, select **Arduino Uno** and the right port, then upload.
2. Place the robot on the start line using a **start jig**: a book or box laid square across the route, with the robot's back pressed flat against it. This makes the starting direction repeatable (1° of misalignment is about 7 cm off at the finish).
3. Switch on. The red LED shows for 5 s, then the robot starts.
4. Serial Monitor (optional): **9600 baud**. It prints each segment, stop, obstacle detection and the final progress.

### Tuning parameters (top of `main.ino`)

| Parameter | Value | Use |
|---|---|---|
| `LEFT_TICKS_PER_CM` | 15.70 | Left/right encoder ratio; the main straightness calibration |
| `HEADING_TRIM_DEG` | 0.0 | If the robot still ends consistently to one side from the jig: offset_cm ÷ 7.8 (positive if it ends right) |
| `STOP_COAST_COMPENSATION_CM` | 2.5 | Stops this far early to allow for coasting; adjust from the measured finish distance |
| `BASE_SPEED` | 110 | Speed used during calibration; recheck straightness if you raise it |
| `ARC_RADIUS_CM` | 30 | Radius of the avoidance curves (bigger = gentler, needs earlier detection) |
| `SAFETY_MARGIN_CM` | 4.0 | Extra sideways clearance on top of the 4 cm minimum gap |
| `DETECT_TRIGGER_CM` | 55 | Obstacle distance that starts the avoidance |

## Results summary

Measured results are in [docs/testing.md](docs/testing.md). In short:

- The left/right ticks-per-cm values from the original hand-push calibration (15.30 / 15.69) made the robot curve noticeably over 4 m. Measured 400 cm runs gave **15.70 / 15.69**, practically equal, as expected for identical motors and encoders.
- The original PID integral could never act (decay 0.97 per loop), so a constant left−right error of about 2.5 cm remained, and every run ended differently. With a working integral, the logged left−right difference stays within ±0.3 cm for the whole run.
- With the measured calibration at PWM 110, 400 cm runs ended about **1–14 cm right** of the line (5 runs).

## Known limitations

- Only wheel encoders sense heading (no gyroscope or compass). Wheel slip, floor joints, caster drag and start misalignment are invisible to them, which leaves a run-to-run spread of roughly ±10 cm over 4 m.
- Encoders count rising edges on one channel only, so direction is not sensed. The robot only drives forward.
- The ultrasonic sensor cannot tell where the obstacle sits sideways. The robot always passes on the right, and assumes the obstacle is roughly on the route.
- `pulseIn()` blocks for up to 7 ms per reading.
- Calibration depends on battery level and speed. Recheck after changing either.

## Contributors

- [Akamksha Ranil](https://github.com/Yaksran31)
- [Mohammed Irfas M.](https://github.com/mohdirfas920)

## Academic context

Developed as a group coursework project for **PDE4446 – Motion Control**, Middlesex University Dubai.