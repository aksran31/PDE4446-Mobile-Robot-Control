# System Design

## 1. System objective

The system controls a two-wheel differential-drive robot. It must travel forward, complete three scheduled one-second stops, detect a cone, reduce speed, manoeuvre around the obstacle and return towards its original route. LEDs indicate the operating mode.

## 2. Hardware architecture

| Subsystem | Planned component | Purpose |
|---|---|---|
| Controller | Arduino Uno | Executes the control program |
| Drive | Two DC gear motors | Produces differential-drive motion |
| Motor interface | Compatible motor driver | Controls motor direction and PWM |
| Motion feedback | Left and right wheel encoders | Measures wheel rotation |
| Obstacle sensing | Forward-facing ultrasonic sensor | Measures distance to an obstacle |
| Status indication | Green, yellow and red LEDs | Displays operating mode |
| Power | Chassis battery supply | Powers the motors and electronics as specified by the kit |

## 3. Control approach

The software is organised around operating modes:

- **Driving:** both motors are commanded forward. Encoder pulse counts are compared over a fixed sampling interval to make a proportional speed correction.
- **Stopping:** both motor PWM outputs are set to zero for one second.
- **Avoiding:** the robot uses reduced speed and a timed prototype manoeuvre to pass the obstacle and turn back towards its original direction.
- **Finished:** the motors are stopped and the LEDs are turned off.

## 4. Nominal timing

The obstacle-free schedule is three repetitions of:

1. Drive for 3 seconds.
2. Stop for 1 second.

The total nominal duration is 12 seconds.

## 5. Obstacle timing policy

The initial sketch pauses the scheduled sequence clock while the avoidance manoeuvre runs. This means an obstacle can extend the total elapsed run time. Confirm whether the lecturer expects a strict 12-second wall-clock duration even when an obstacle is present. If so, revise the timing strategy and demonstrate that the avoidance manoeuvre can safely complete within the available time.

## 6. Design limitations

The timed avoidance sequence is an initial prototype. It is not closed-loop path planning. Its turning durations must be calibrated for the actual chassis, surface, battery and cone placement. A more robust design could use additional distance measurements, encoder-based turn distances, or a servo-mounted distance sensor.
