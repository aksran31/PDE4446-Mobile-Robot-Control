# System Design
 
## 1. Requirements
 
| Requirement (coursework brief) | Implementation |
|---|---|
| Drive in a straight line along the route | Encoder PID heading control, measured calibration, heading kept across stops |
| Stop 3 times, every 3 seconds | 3 × (3 s of driving + 1 s stop), counted globally |
| Wait 1 second at each stop | `STOP_TIME` = 1000 ms, red LED |
| Detect an obstacle, slow down, go around it | Ultrasonic with 3-reading confirmation, slow mode from 70 cm, closed-loop arc avoidance |
| Return to the original path and normal speed | Arc profile ends at the original heading, speed returns to `BASE_SPEED` |
| LED indication of operating modes | Green / yellow / red, see section 8 |
 
## 2. Hardware and component selection
 
| Component | Choice | Why |
|---|---|---|
| Chassis | Pololu TI-RSLK MAX, two drive wheels + ball caster | Kit platform; differential drive steers by wheel speed difference |
| Controller | Arduino Uno | Two external interrupt pins (D2, D3) for the encoders, PWM on D5/D6 |
| Motion sensing | Wheel encoders, rising edges on one channel each | Measures each wheel's travel, so distance and heading come from (left − right) |
| Obstacle sensing | HC-SR04 ultrasonic | Non-contact range 2–130 cm, enough to detect a 10 cm obstacle in time to plan a smooth path |
| Indication | Green, yellow and red LEDs | One colour per operating mode |
 
Pin mapping: see [wiring.md](wiring.md).
 
**Measured hardware behaviour that shaped the design:**
- With the wheels off the ground at PWM 120 for 1.2 s: left 423 ticks, right 433 ticks. The encoders and motors are healthy and closely matched.
- From standstill, the left motor barely moved at PWM 68 (4 ticks), while the right motor already turned at PWM 34. Every speed the code uses while moving therefore stays at **PWM 80 or above** (slow mode 90, deceleration floor 80, arcs 110).
- Speed on the floor: about 39 cm/s at PWM 110 and about 52 cm/s at PWM 135.
 
## 3. Software structure
 
```text
setup()  -> pins, encoder interrupts, 5 s red LED start delay
loop()
  while stops < 3:
      driveCourse(segment, timed)      3 s of driving (time also counts during an obstacle arc)
      scheduledStop()                  1 s, red LED
  driveCourse(final, distance)         drive until 446.8 cm of forward progress
  stop, red LED
 
driveCourse()
  every loop pass : straight-line PID on (left cm + heading bias + trim) - right cm
  every 40 ms     : ultrasonic reading -> slow mode / obstacle confirmation
  obstacle        : avoidAndReturnToPath()  (smooth arc, may contain a scheduled stop)
  last 550 ms of a timed segment : decelerate (not below PWM 80)
```
 
## 4. Straight-line control
 
### 4.1 Controller
 
The heading error is the difference in counted distance between the wheels:
 
```
error = left_cm - right_cm      (heading in radians = error / track width)
correction = KP*error + KI*integral(error) + KD*d(error)/dt
left PWM  = speed - correction + LEFT_MOTOR_TRIM
right PWM = speed + correction
```
 
| Gain | Value | Note |
|---|---|---|
| KP | 2.85 | From the original tuning |
| KI | 2.00 | Was 0.04 |
| KD | 0.40 | From the original tuning |
| Integral decay | 1.00 (none) | Was 0.97 per loop |
| Integral limit | 15 (max 30 PWM) | Anti-windup |
| Correction limit | 28% of speed | 45% during the obstacle arcs |
 
**Why the integral was changed.** The original code multiplied the integral by 0.97 on every loop pass. At about 100 passes per second, the integral lost most of its value within a third of a second, so it never built up. The P term alone then had to supply the PWM difference the motors need, and it can only do that while an error exists. Run logs showed a **constant left−right difference of +2.4 to +2.7 cm**, a fixed heading offset whose size depended on how each run started. With no decay and KI 2, the logged difference stays within **±0.3 cm** for the whole run.
 
### 4.2 Calibration of the encoder ratio
 
The controller makes the *counted* left and right distances equal. If `LEFT_TICKS_PER_CM / RIGHT_TICKS_PER_CM` does not match the real wheels, equal counts do not mean equal distance, and the robot drives a gentle arc. The sideways error of an arc grows with distance squared:
 
```
y ≈ ε · L² / (2 · track)       ε = ratio error, L = distance driven
```
 
A 0.5% ratio error is about 1.8 cm at 100 cm, but about 35 cm at 446.8 cm. That is why the original 50 cm and 100 cm tests looked correct (they also used the encoders to measure themselves). Long runs exposed the curve.
 
The final value was found by **measurement, not calculation**: 400 cm runs at fixed settings, changing one value at a time and measuring the end offset (see [testing.md](testing.md)). The result, 15.70 left vs 15.69 right, is what you'd expect for two identical motor/encoder/wheel sets.
 
### 4.3 Heading kept across stops
 
The original `driveCourse()` reset the encoders and the PID at the start of each of the four segments. Any small turn during a stop or restart then became the new "straight". Now the encoder counts, the integral and the heading bias are **kept** after the first segment. Only progress tracking restarts, from the current counts, and the derivative term is re-seeded to avoid a spike after the pause.
 
### 4.4 Heading trim
 
`HEADING_TRIM_DEG` deliberately aims the robot slightly to one side, as a fixed offset in the PID input (`-track · angle`). It's for errors the encoders cannot see but which repeat every run. It's set from the measured end offset: offset_cm ÷ 7.8 over 446.8 cm. Default 0.
 
## 5. Scheduled stops
 
- `activeDrivingTime` counts moving time. When it reaches 3000 ms, the segment ends with a deceleration over the last 550 ms (floor PWM 80), then a 1 s stop with the red LED.
- A global `stopsDone` counter replaces the old fixed `for` loop, so a stop can also happen inside the obstacle arc (section 7.4).
- After the third stop, the final segment drives on distance until 446.8 cm of forward progress, minus `STOP_COAST_COMPENSATION_CM`.
 
## 6. Obstacle detection and speed control
 
| Stage | Rule |
|---|---|
| Ping rate | One reading every 40 ms. The original pinged on every loop pass; an HC-SR04 then receives echoes from its previous ping and returns false short distances. |
| Validity | 2–130 cm, otherwise "no obstacle" (999) |
| Slow mode | Enter at ≤ 70 cm, leave at ≥ 80 cm (hysteresis), speed 90 PWM, yellow LED |
| Confirmation | The last **3 readings** must all be ≤ 55 cm **and** agree within 6 cm |
| Distance used | Median of the 3 readings |
 
**Why confirmation matters.** In testing, and in simulation with injected noise, a single short reading (for example 12 cm while the box was really 61 cm away) started the avoidance. The path was then planned for an obstacle at the wrong place, and the robot turned back into it. Requiring three agreeing readings rejects spikes and ghost echoes. The median gives the planning distance.
 
## 7. Smooth arc avoidance
 
### 7.1 Required sideways offset
 
```
chassis radius 7.0 + obstacle half-width 5.0 + minimum gap 4.0 + safety margin 4.0 = 20.0 cm
```
 
### 7.2 Path
 
![Avoidance path](../assets/diagrams/avoidance_path.png)
 
The path is planned in terms of `s` (distance driven since the obstacle was confirmed) and the target heading, written as a left−right wheel difference `D = track · angle`:
 
| Segment | Length | Heading |
|---|---|---|
| 1 Arc out | R·A = 18.3 cm | 0 → +35° (right) |
| 2 Diagonal | 15.9 cm | +35° |
| 3 Arc | 18.3 cm | +35° → 0 |
| 4 Pass alongside | computed (~35 cm) | 0 |
| 5 Arc in | 18.3 cm | 0 → −35° |
| 6 Diagonal | 15.9 cm | −35° |
| 7 Arc | 18.3 cm | −35° → 0 (original heading) |
 
With arc radius R = 30 cm and angle A = 35°, each arc moves the robot `R(1−cos A)` = 5.4 cm sideways and `R·sin A` = 17.2 cm forward. The diagonal provides the rest of the 20 cm. Moving out uses about 47 cm of forward distance, which is less than the 55 cm detection distance. The pass segment ends once the robot's rear is 3 cm past the back of the obstacle:
 
```
pass = detected distance + 7 + 10 + 7 + 3 − (forward distance used moving out)
```
 
### 7.3 Control
 
The straight-line PID tracks the moving heading target (`error = left − right + start heading − D(s)`). During the arcs, a **feed-forward** term supplies the steering needed for a radius of 30 cm (`speed · track / (2R)`), so the PID only corrects the remainder. The correction limit is raised to 45% during the manoeuvre. There are **no stops between segments**: it's one continuous curve at PWM 110.
 
Additional details:
- **Start heading:** slowing down for the obstacle can tilt the robot a few degrees. The manoeuvre starts from the measured heading, not an assumed zero, so it returns to the true original direction.
- **Learned motor mismatch:** the integral value is restored after the manoeuvre.
- **Progress:** only the manoeuvre's forward distance (`2 × out + pass`) is added to course progress. Adding the full path length made the robot stop about 14 cm short of the finish.
- **Hand-over:** any remaining heading error goes to the straight-line PID as `headingBiasCm`, which steers it out.
 
### 7.4 Scheduled stop during the arc
 
The 3-second timer keeps running during the manoeuvre. When it expires, the robot stops at once, shows red for 1 s, counts the stop, starts the next 3-second interval, and continues the same arc from where it stopped. If it was the third stop, the rest of the course runs in final-distance mode.
 
## 8. Operating modes and LEDs
 
| Mode | LED |
|---|---|
| Start delay (5 s) | Red |
| Normal driving | Green |
| Slow mode / deceleration before a stop | Yellow |
| Obstacle avoidance arc | Yellow |
| Scheduled stop (including mid-arc) | Red |
| Course finished | Red |
 
## 9. Test tools developed
 
| Tool | Purpose |
|---|---|
| Straight-line calibration sketch (Step 1C) | Straight runs only; `left`, `trim` and `speed` commands saved in EEPROM, so tuning needs no re-upload |
| EEPROM run log | Encoder counts and PWMs logged every 0.3 s during a run, readable after the run with `dump` (survives the USB reset) |
| Encoder self-test | Spins each wheel alone and checks that the matching encoder counts |
| PC simulation | The Arduino code compiled on a PC with a differential-drive, motor and ultrasonic model, used to check logic before floor tests (results clearly labelled as simulation in testing.md) |