# PDE4446 – Mobile Robot Motion Control
 
| | |
|---|---|
| **Repository** | https://github.com/aksran31/PDE4446-Mobile-Robot-Control |
| **Module** | PDE4446 – Motion Control, Coursework 1 (group project) |
| **University** | Middlesex University Dubai |
 
**Team**
- [Akamksha Ranil](https://github.com/Yaksran31)
- [Mohammed Irfas M.](https://github.com/mohdirfas920)
 
![Robot](assets/images/a.jpeg)
 
## Overview
 
This project is a control system for a two-wheel mobile robot that travels along a straight 446.8 cm route. Along the route the robot:
 
- drives in a straight line;
- stops three times, for 1 second each, after every 3 seconds of driving;
- detects an obstacle placed on the route, reduces its speed, and drives around it;
- returns to its original path and normal speed after the obstacle;
- shows its current operating mode with LEDs (normal driving, slowing/avoiding, stopping).
 
The full design, control methods, calibration and test results are in the technical documentation:
**➜ [Technical Report](docs/technical-report.md)**
 
## Hardware
 
| Component | Details |
|---|---|
| Chassis | Pololu TI-RSLK MAX, two-wheel differential drive with ball caster |
| Controller | Arduino Uno, powered from the chassis battery |
| Motion sensing | Wheel encoders on both drive wheels |
| Obstacle sensing | HC-SR04 ultrasonic distance sensor |
| Indication | Green, yellow and red LEDs |
 
Pin connections: [docs/wiring.md](docs/wiring.md)
 
## Test environment
 
| Parameter | Details |
|---|---|
| Route | Straight line, 446.8 cm, marked with tape |
| Floor | Indoor tiled floor |
| Obstacle | 10 × 10 × 12 cm box |
| Start position | Robot placed against a fixed start jig at the start line |
| Power | Chassis battery pack (fully charged before testing) |
| Measurement | Tape measure: sideways offset from the route at the end, distance travelled, gap to the obstacle |
| Logging | Serial Monitor output and on-board run logs |
 
## Repository structure
 
```text
.
├── README.md
├── src/
│   ├── main/
│   │   ├── final_main.ino        final program (upload this one)
│   │   └── Building Stages/      calibration and development sketches
│   └── Testing Stages/           stage-by-stage component tests
├── docs/
│   ├── technical-report.md       design, control methods, calibration, testing
│   ├── system-design.md
│   ├── testing.md
│   └── wiring.md
└── assets/
    ├── images/
    └── diagrams/
```
 
## How to run
 
1. Open `src/main/final_main.ino` in the Arduino IDE.
2. Select **Arduino Uno** and the correct port, then upload.
3. Place the robot at the start line against the start jig, facing along the route.
4. Switch on. The red LED shows during a short start delay, then the robot starts the course.
5. Optional: open the Serial Monitor at **9600 baud** to follow the run.
 
## Development approach
 
The system was developed in stages: each component (motors, encoders, straight-line driving, stops, obstacle detection, avoidance) was built and tested on its own before being integrated. Test results were used to find problems and improve the design. The full test log is in the [Technical Report](docs/technical-report.md).
 
## Academic context
 
Developed as a group coursework project for **PDE4446 – Motion Control**, Middlesex University Dubai.
 