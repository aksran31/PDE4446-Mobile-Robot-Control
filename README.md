# PDE4446 – Mobile Robot Motion Control

**Module:** PDE4446 – Motion Control  
**Platform:** Two-wheel differential-drive mobile robot  
**Controller:** Arduino Uno (planned configuration; verify against the actual kit)  
**Language:** Arduino C++  
**Status:** Initial project scaffold – hardware integration and testing in progress

## Overview

This group project develops a mobile-robot control system that can travel along a defined route, perform three timed stops, detect and avoid a plastic cone, and indicate its operating mode using LEDs.

The robot uses two independently driven DC motors. Wheel encoders provide motion feedback so the controller can compare left- and right-wheel activity and correct steering drift. A forward-facing distance sensor is used for obstacle detection.

> **Development note:** This repository is an initial scaffold. Pin assignments, motor direction polarity, encoder behaviour, sensor model, avoidance timings and controller gains must be checked on the physical robot before the program is treated as a working implementation. Test with the wheels raised before placing the robot on the floor.

## Required behaviour

### Nominal 12-second sequence

In an obstacle-free run, the intended sequence is:

| Elapsed time | Behaviour | Duration |
|---|---|---:|
| 0–3 s | Drive straight | 3 s |
| 3–4 s | Stop 1 | 1 s |
| 4–7 s | Drive straight | 3 s |
| 7–8 s | Stop 2 | 1 s |
| 8–11 s | Drive straight | 3 s |
| 11–12 s | Stop 3, then finish | 1 s |

The three stops are scheduled at the end of each driving interval. The sequence ends after the third one-second stop.

### Obstacle behaviour

During a driving interval, the distance sensor is monitored. When an obstacle is detected, the intended response is to reduce speed, perform an avoidance manoeuvre, return towards the original route and restore normal speed.

**Timing policy to confirm with the group/lecturer:** the starter sketch pauses the 12-second sequence clock while an avoidance manoeuvre is running. Therefore, a run with an obstacle may take longer than 12 seconds. This preserves the full three driving intervals and three stops. If the assessment requires a strict 12-second wall-clock limit even when an obstacle is present, the control strategy must be redesigned and tested accordingly.

## Hardware

Planned components:

- Two-wheel differential-drive chassis and two DC gear motors
- Compatible motor driver
- Arduino Uno
- Left and right wheel encoders
- Forward-facing ultrasonic distance sensor (HC-SR04 pinout is assumed in the starter sketch)
- Three LEDs with suitable current-limiting resistors
- Suitable battery and common ground

The coursework handout describes a TI-RSLK MAX chassis and provides an Arduino wiring example. The sketch uses that example as a **provisional pin map**. Confirm the actual board revision, motor-driver interface and encoder signal connections before powering the system.

## Provisional Arduino pin map

| Function | Arduino pin |
|---|---:|
| Left motor direction | D7 |
| Left motor PWM | D5 |
| Right motor direction | D8 |
| Right motor PWM | D6 |
| Left encoder channel A | D2 (external interrupt) |
| Left encoder channel B | D4 |
| Right encoder channel A | D3 (external interrupt) |
| Right encoder channel B | D12 |
| Ultrasonic TRIG | D9 |
| Ultrasonic ECHO | D10 |
| Green LED – normal drive | D11 |
| Yellow LED – scheduled stop | A0 |
| Red LED – obstacle handling | A1 |

The encoder sketch currently counts channel-A pulses. Channel-B pins are reserved for a later direction-aware quadrature implementation. Verify the actual signal mapping and voltage levels against the kit documentation.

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
2. Open `src/main/main.ino`.
3. Select the correct Arduino board and serial port.
4. Verify the pin map against the actual chassis wiring.
5. Check motor direction polarity with the wheels raised.
6. Check that encoder counts change when each wheel is turned.
7. Test the ultrasonic sensor and LEDs independently.
8. Tune the motor correction and obstacle manoeuvre parameters on a clear test area.
9. Record actual results in `docs/testing.md`.

Do not run the initial avoidance timings near people, furniture or fragile objects. The current manoeuvre is a timed prototype, not a guaranteed geometric path planner.

## Operating modes and LED indication

| Mode | LED | Intended indication |
|---|---|---|
| Normal driving | Green | Scheduled forward movement |
| Scheduled stop | Yellow | Motors stopped for one second |
| Obstacle handling | Red | Slowing down and manoeuvring |
| Finished | All off | Sequence completed |

## Testing and evaluation

Testing should be carried out incrementally:

1. Motor direction and PWM test
2. Encoder pulse-count test
3. Straight-line correction test
4. Three-stop timing test
5. Obstacle distance test
6. Obstacle avoidance test
7. Integrated repeated-run test

Enter measured values, observed issues and corrections in [`docs/testing.md`](docs/testing.md). Do not report illustrative or expected values as measured results.

## Known limitations of the initial scaffold

- Motor direction polarity is hardware-dependent and must be verified.
- Encoder counts are currently pulse counts from channel A; direction-aware quadrature decoding is not yet implemented.
- The proportional wheel correction is a starting point and requires tuning.
- Obstacle avoidance uses timed motor actions. It does not yet verify the robot's exact position relative to the cone or measure whether it has fully returned to the original path.
- Ultrasonic readings can be affected by cone angle, sensor placement and nearby surfaces.
- The 12-second sequence pauses during obstacle handling in this initial implementation.

## Contributors
- [Akamksha Ranil](https://github.com/Yaksran31)
- [Mohammed Irfas M.](https://github.com/mohdirfas920)

## Academic context

Developed as a group coursework project for PDE4446 – Motion Control.
