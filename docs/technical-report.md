# Technical Report – PDE4446 Mobile Robot Motion Control
 
| | |
|---|---|
| **Repository** | https://github.com/aksran31/PDE4446-Mobile-Robot-Control |
| **Team** | Akamksha Ranil, Mohammed Irfas M. |
| **Module** | PDE4446 – Motion Control, Coursework 1, Middlesex University Dubai |
| **Final program** | `src/main/final_main.ino` (v6) |
 
This document describes how the robot works (Part A), how it was tested and improved (Part B), and the full calibration record (Part C). It accompanies the project [README](../README.md).
 
## Contents
 
- **Part A – System design:** requirements, hardware, software structure, straight-line control, calibration, scheduled stops, obstacle detection, smooth arc avoidance, LED modes, test tools
- **Part B – Testing and evaluation:** test cases, calibration tests, problems found and changes made, simulation checks, evaluation and limitations
- **Part C – Calibration record:** every straight-line calibration run
 
---
 
# Part A – System Design
 
## A1. Requirements
 
| Requirement (coursework brief) | Implementation |
|---|---|
| Drive in a straight line along the route | Encoder PID heading control, measured calibration, heading kept across stops |
| Stop 3 times, every 3 seconds | 3 × (3 s of driving + 1 s stop), counted globally |
| Wait 1 second at each stop | `STOP_TIME` = 1000 ms, red LED |
| Detect an obstacle, slow down, go around it | Ultrasonic with 3-reading confirmation, slow mode from 70 cm, closed-loop arc avoidance |
| Return to the original path and normal speed | Arc profile ends at the original heading, speed returns to `BASE_SPEED` |
| LED indication of operating modes | Green / yellow / red, see section A8 |
 
## A2. Hardware and component selection
 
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
 
## A3. Software structure
 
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
 
## A4. Straight-line control
 
### A4.1 Controller
 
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
 
### A4.2 Calibration of the encoder ratio
 
The controller makes the *counted* left and right distances equal. If `LEFT_TICKS_PER_CM / RIGHT_TICKS_PER_CM` does not match the real wheels, equal counts do not mean equal distance, and the robot drives a gentle arc. The sideways error of an arc grows with distance squared:
 
```
y ≈ ε · L² / (2 · track)       ε = ratio error, L = distance driven
```
 
A 0.5% ratio error is about 1.8 cm at 100 cm, but about 35 cm at 446.8 cm. That is why the original 50 cm and 100 cm tests looked correct (they also used the encoders to measure themselves). Long runs exposed the curve.
 
The final value was found by **measurement, not calculation**: 400 cm runs at fixed settings, changing one value at a time and measuring the end offset (see Part B, section B5.5). The result, 15.70 left vs 15.69 right, is what you'd expect for two identical motor/encoder/wheel sets.
 
### A4.3 Heading kept across stops
 
The original `driveCourse()` reset the encoders and the PID at the start of each of the four segments. Any small turn during a stop or restart then became the new "straight". Now the encoder counts, the integral and the heading bias are **kept** after the first segment. Only progress tracking restarts, from the current counts, and the derivative term is re-seeded to avoid a spike after the pause.
 
### A4.4 Heading trim
 
`HEADING_TRIM_DEG` deliberately aims the robot slightly to one side, as a fixed offset in the PID input (`-track · angle`). It's for errors the encoders cannot see but which repeat every run. It's set from the measured end offset: offset_cm ÷ 7.8 over 446.8 cm. Default 0.
 
## A5. Scheduled stops
 
- `activeDrivingTime` counts moving time. When it reaches 3000 ms, the segment ends with a deceleration over the last 550 ms (floor PWM 80), then a 1 s stop with the red LED.
- A global `stopsDone` counter replaces the old fixed `for` loop, so a stop can also happen inside the obstacle arc (section A7.4).
- After the third stop, the final segment drives on distance until 446.8 cm of forward progress, minus `STOP_COAST_COMPENSATION_CM`.
 
## A6. Obstacle detection and speed control
 
| Stage | Rule |
|---|---|
| Ping rate | One reading every 40 ms. The original pinged on every loop pass; an HC-SR04 then receives echoes from its previous ping and returns false short distances. |
| Validity | 2–130 cm, otherwise "no obstacle" (999) |
| Slow mode | Enter at ≤ 70 cm, leave at ≥ 80 cm (hysteresis), speed 90 PWM, yellow LED |
| Confirmation | The last **3 readings** must all be ≤ 55 cm **and** agree within 6 cm |
| Distance used | Median of the 3 readings |
 
**Why confirmation matters.** In testing, and in simulation with injected noise, a single short reading (for example 12 cm while the box was really 61 cm away) started the avoidance. The path was then planned for an obstacle at the wrong place, and the robot turned back into it. Requiring three agreeing readings rejects spikes and ghost echoes. The median gives the planning distance.
 
## A7. Smooth arc avoidance
 
### A7.1 Required sideways offset
 
```
chassis radius 7.0 + obstacle half-width 5.0 + minimum gap 4.0 + safety margin 4.0 = 20.0 cm
```
 
### A7.2 Path
 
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
 
### A7.3 Control
 
The straight-line PID tracks the moving heading target (`error = left − right + start heading − D(s)`). During the arcs, a **feed-forward** term supplies the steering needed for a radius of 30 cm (`speed · track / (2R)`), so the PID only corrects the remainder. The correction limit is raised to 45% during the manoeuvre. There are **no stops between segments**: it's one continuous curve at PWM 110.
 
Additional details:
- **Start heading:** slowing down for the obstacle can tilt the robot a few degrees. The manoeuvre starts from the measured heading, not an assumed zero, so it returns to the true original direction.
- **Learned motor mismatch:** the integral value is restored after the manoeuvre.
- **Progress:** only the manoeuvre's forward distance (`2 × out + pass`) is added to course progress. Adding the full path length made the robot stop about 14 cm short of the finish.
- **Hand-over:** any remaining heading error goes to the straight-line PID as `headingBiasCm`, which steers it out.
 
### A7.4 Scheduled stop during the arc
 
The 3-second timer keeps running during the manoeuvre. When it expires, the robot stops at once, shows red for 1 s, counts the stop, starts the next 3-second interval, and continues the same arc from where it stopped. If it was the third stop, the rest of the course runs in final-distance mode.
 
## A8. Operating modes and LEDs
 
| Mode | LED |
|---|---|
| Start delay (5 s) | Red |
| Normal driving | Green |
| Slow mode / deceleration before a stop | Yellow |
| Obstacle avoidance arc | Yellow |
| Scheduled stop (including mid-arc) | Red |
| Course finished | Red |
 
## A9. Test tools developed
 
| Tool | Purpose |
|---|---|
| Straight-line calibration sketch (Step 1C) | Straight runs only; `left`, `trim` and `speed` commands saved in EEPROM, so tuning needs no re-upload |
| EEPROM run log | Encoder counts and PWMs logged every 0.3 s during a run, readable after the run with `dump` (survives the USB reset) |
| Encoder self-test | Spins each wheel alone and checks that the matching encoder counts |
| PC simulation | The Arduino code compiled on a PC with a differential-drive, motor and ultrasonic model, used to check logic before floor tests (results clearly labelled as simulation in Part B) |
 
---
 
# Part B – Testing and Evaluation
 
All results in sections B3–B6 are **physical measurements** on the robot. Section B7 contains **simulation** results, labelled as such; they were used to check the logic before floor tests, not as evidence of real performance.
 
## B1. Test environment
 
| Parameter | Details |
|---|---|
| Dates | 12–13 December 2026 |
| Robot | Pololu TI-RSLK MAX chassis, Arduino Uno, HC-SR04, 3 LEDs |
| Floor | Tiled floor with tile joints |
| Route | Straight line marked with tape; 400 cm calibration runs, 446.8 cm full course |
| Battery | Replaced with new batteries during the session (13 Dec, about 02:30) |
| Obstacle | 10 × 10 × 12 cm box |
| Measurement | Tape measure: sideways offset of the robot centre from the tape line at the end of the run |
 
## B2. Test cases
 
| ID | Test | Expected | Result | Status |
|---|---|---|---|---|
| T01 | Left motor (wheels raised) | Left wheel turns forward | Self-test: left motor only → left encoder 423, right 0 | Pass |
| T02 | Right motor (wheels raised) | Right wheel turns forward | Self-test: right motor only → right encoder 433, left 0 | Pass |
| T03 | Encoders | Each counts only its own wheel | See T01/T02; motors matched within ~2% | Pass |
| T04 | Straight line, 400 cm | Small, repeatable offset | 1–14 cm right with final calibration (section B5.5) | Pass with limitation |
| T05 | Scheduled stops | 3 × 1 s stops after every 3 s | Stops and timing observed working in full-course runs | Pass |
| T06 | Ultrasonic readings | Consistent distance to obstacle | False short readings caused early avoidance (section B6) → fixed | Fixed in v4 |
| T07 | Slow mode | Slows near the obstacle, resumes after | Implemented (70/80 cm hysteresis) | To record |
| T08 | Obstacle avoidance | Passes 10 × 10 cm box with ≥ 4 cm gap | Early versions hit the box (section B6); v5 smooth arc avoided it | To record gap |
| T09 | Return to path | Original heading after avoidance | v5 returned to the path | To record offset |
| T10 | LEDs | Colour matches mode | Implemented per design | To record |
| T11 | Final distance | Stops at 446.8 cm | Adjust `STOP_COAST_COMPENSATION_CM` from measurement | To record |
| T12 | Integrated runs | Repeatable full course | v6 (stop during arc) to be tested | To complete |
 
## B3. Encoder calibration (before this session)
 
| Test | Result |
|---|---|
| Robot pushed 100 cm by hand (Stage 4) | Left 1532 ticks, right 1573 ticks → values used: 15.30 / 15.69 ticks/cm |
| 50 cm drive (Stage 6) | Left 765, right 784 ticks → 50.00 / 49.97 cm |
 
**Finding:** the 50 cm test uses the same encoders to measure the distance, so it always agrees with itself. It cannot show a left/right **ratio** error, and a hand push that isn't perfectly straight distorts the ratio. These values caused the curved paths in section B4.
 
## B4. Straight line with the original controller (KP 2.85, KI 0.04, integral decay 0.97)
 
| Run | LEFT_TICKS_PER_CM | Observation |
|---|---|---|
| 1 | 15.30 | Straight at first, ~42 cm **left** after 250 cm (stopped by hand) |
| 2 | 15.59 | 17 cm **right** after 400 cm |
| 3 | 15.5433 | S-shaped path: drifted right early, then left; ended ~3 cm off |
| 4–8 | 15.5433 | Repeated runs all different (one about 64 cm right; best about 2 cm) |
 
**Run log analysis:** the logged left−right difference settled at a **constant +2.4 to +2.7 cm** and never returned to zero. Cause: the integral decayed by 0.97 per loop (about 100 loops/s), so it could never build up, and the P term alone held a permanent error whose size depended on how the run started. The log also showed the **left motor barely moving at PWM 68 from standstill, while the right moved at PWM 34**.
 
**Changes:** integral decay removed, KI 0.04 → 2.0, start at PWM 90, never slow below PWM 80.
 
## B5. Straight line with the working integral
 
### B5.1 Result of the integral fix
Run logs showed the left−right difference within **−0.1 to +0.3 cm for the whole 400 cm run** (counted). The control loop now holds what the encoders consider straight. Any remaining curve is therefore a calibration issue or an effect the encoders cannot sense.
 
### B5.2 Single-run corrections (not reliable)
| LEFT_TICKS_PER_CM | Result |
|---|---|
| 15.5433 | 17 cm left |
| 15.5899 | 35, 52 and 14 cm left (three runs) |
 
**Finding:** the same setting gave results spread over ±20 cm, so correcting from single runs chased random variation. After this, every setting was tested with repeated runs.
 
### B5.3 Logging tool issue (found and fixed)
The first EEPROM run log recorded samples far too often because of a timer wrap in the code. Its time axis was wrong by about 10×, and it only covered the first ~4 s of each run. After the fix, a full 400 cm run at PWM 135 took about **7.8 s (about 52 cm/s)**.
 
### B5.4 Course code resetting the heading at every stop
`main_v3`, with the heading kept across stops, at 15.66: about 42 cm left on every run (consistent, so it could be calibrated). The earlier course code reset the heading at the start of each segment, so every stop/restart nudge became the new "straight".
 
### B5.5 Calibration by measurement (Step 1C sketch, PWM 110, 400 cm, one value changed at a time)
 
| LEFT_TICKS_PER_CM | Left trim | End offset (cm) |
|---|---|---|
| 15.40 | 7 | 39 R |
| 15.55 | 7 | 35 R |
| 15.70 | 7 | 1 R, 14 R, 14 R, 8 R (mean 9 R) |
| 15.70 | 2 | 14 R |
| 15.705 | 2 | 19 R |
| 15.71 | 2 | 12 R |
| 15.73 | 2 | about 23 R (approximate) |
| 15.75 | 2 | about 23 R (approximate) |
| 15.77 | 2 | 23 (direction not recorded) |
 
Data: [calibration_log.csv](calibration_log.csv)
 
**Findings:**
- Raising the value from 15.40 to 15.70 moved the end point from 39 cm to about 9 cm right.
- Above 15.70, the result no longer changed consistently. The remaining ~10–20 cm right offset does not respond to the encoder ratio.
- **15.70** (left) vs 15.69 (right) was chosen. The two values being nearly equal matches the identical hardware on both sides.
- Changing the trim from 7 to 2 gave no significant change (within run-to-run spread). The run log shows +2 is enough, so 2 was kept.
- The remaining offset is consistent with **start alignment**: 1° of misalignment gives about 7 cm at 400 cm, and the encoders hold the starting direction precisely. A start jig was introduced, and `HEADING_TRIM_DEG` was added to cancel any offset that still repeats.
 
## B6. Obstacle detection and avoidance
 
| Version | Observation | Cause | Change |
|---|---|---|---|
| v3 (first rewrite) | Started avoiding early, hit the obstacle while returning, then drove off course | One short/false reading set the plan; turning back was based on it | Obstacle position confirmed from several readings |
| v4 (simulation check) | A 12 cm spike triggered avoidance while the box was 61 cm away | Ultrasonic pinged on every loop pass (ghost echoes); 2 readings enough | 40 ms ping interval; 3 agreeing readings; plan from the median |
| v4 | After avoidance, heading ~7° off | Avoidance assumed the robot was straight at the start; slowing down tilted it | Start from the measured heading; keep the learned integral |
| v4 | Stopped ~14 cm short of the finish after avoiding | Full diagonal path length counted as forward progress | Count only the forward distance of the manoeuvre |
| v5 | Turn–stop–turn path replaced | Requirement: smooth arc | Closed-loop arc profile with feed-forward, no stops |
| v5 (on robot) | Avoided the box and continued ("it works") | — | — |
| v6 | 3 s timer must include the arc | Requirement | Stop can happen mid-arc; global stop counter |
 
**To record for v6:** gap to the box, end offset, finish distance and stop positions, over 3 runs, including at least one run where a stop falls inside the arc (box at about 160–170 cm or 270–280 cm).
 
## B7. Simulation verification (not physical results)
 
The Arduino code was compiled on a PC and run against a model of the robot: differential-drive kinematics, motor dead-band and speed taken from the run logs (left motor starts late; ~39 cm/s at PWM 110), encoder quantisation, and an ultrasonic model with 15° beam, noise, 5% spikes and 8% dropouts.
 
| Simulated case (v6, full course) | Gap to box | End offset | Stops |
|---|---|---|---|
| No obstacle | – | 3.4 cm | 3 |
| Box at 160 cm (two stops during the arc) | 4.4 cm | 1.6 cm | 3 |
| Box at 200 cm (stop 2 during the arc) | 4.5 cm | 0.2 cm | 3 |
| Box at 260 cm (stop 2 during the arc) | 5.1 cm | 1.9 cm | 3 |
| Box at 300 cm (stop 3 during the arc) | 5.9 cm | 2.3 cm | 3 |
| Box at 360 cm (stop 3 during the arc) | 5.1 cm | 2.7 cm | 3 |
 
The simulation cannot model the real floor, slip or start misalignment, so real offsets are larger (section B5.5).
 
## B8. Evaluation
 
### What worked
- Systematic, one-variable-at-a-time testing with repeated runs found the real causes: a misleading encoder calibration, an integral that could not act, and heading resets at every stop.
- The working integral holds the counted heading within ±0.3 cm over 400 cm.
- Obstacle confirmation removed the false triggers that caused collisions.
- The smooth arc avoidance returns to the original heading and keeps the 3-second stop schedule.
 
### Limitations
- **Encoder-only heading:** slip, tile joints, caster drag and start misalignment are invisible to the encoders. Remaining spread is about ±10 cm over 4 m at PWM 110.
- **Speed vs straightness:** calibration was done at PWM 110. Higher speed (for the time bonus) needs re-checking.
- **Battery dependence:** motor behaviour changed noticeably after the battery change, and calibration has to be repeated after one.
- The ultrasonic sensor cannot locate the obstacle sideways. The robot always passes on the right.
 
### Possible improvements (not implemented, would need hardware)
A gyroscope (IMU) for absolute heading, two-channel quadrature encoders, and side-facing distance sensors to measure the gap while passing.
 
## B9. Evidence files
 
| Evidence | Shows |
|---|---|
| `calibration_log.csv` | Calibration series of section B5.5 (Part C) |
| Serial / EEPROM run logs | Left/right counts and PWMs per run |
| `test_setup.jpg` | Robot, tape line and start jig |
| `obstacle_avoidance.mp4` | Smooth arc around the box, including a stop during the arc |
| `final_run.mp4` | Full course run |
 
---
 
# Part C – Calibration Record
 
All straight-line calibration runs (13 December 2026). Offsets are the sideways distance of the robot centre from the route at the end of the run (R = right, L = left). Raw data: [calibration_log.csv](calibration_log.csv).
 
| # | Sketch | Speed | Trim | LEFT_TICKS_PER_CM | Run (cm) | End offset | Note |
|---|---|---|---|---|---|---|---|
| 1 | Step 1 | 135 | 7 | 15.3000 | 250 | 42 L | stopped by hand at 250 cm |
| 2 | Step 1 | 135 | 7 | 15.5900 | 400 | 17 R |  |
| 3 | Step 1 | 135 | 7 | 15.5433 | 400 | 3 | S-shaped path; best of several inconsistent runs |
| 4 | Step 1B | 135 | 7 | 15.5433 | 400 | 17 L |  |
| 5 | Step 1B | 135 | 7 | 15.5899 | 400 | 35 L |  |
| 6 | Step 1B | 135 | 7 | 15.5899 | 400 | 52 L | veered from about 170 cm |
| 7 | Step 1B | 135 | 7 | 15.5899 | 400 | 14 L |  |
| 8 | Step 1C | 110 | 7 | 15.4000 | 400 | 39 R |  |
| 9 | Step 1C | 110 | 7 | 15.5500 | 400 | 35 R |  |
| 10 | Step 1C | 110 | 7 | 15.7000 | 400 | 1 R |  |
| 11 | Step 1C | 110 | 7 | 15.7000 | 400 | 14 R |  |
| 12 | Step 1C | 110 | 7 | 15.7000 | 400 | 14 R |  |
| 13 | Step 1C | 110 | 7 | 15.7000 | 400 | 8 R |  |
| 14 | Step 1C | 110 | 2 | 15.7000 | 400 | 14 R | trim 7 -> 2 |
| 15 | Step 1C | 110 | 2 | 15.7700 | 400 | 23 | direction not recorded |
| 16 | Step 1C | 110 | 2 | 15.7100 | 400 | 12 R |  |
| 17 | Step 1C | 110 | 2 | 15.7300 | 400 | 23 R | approximate |
| 18 | Step 1C | 110 | 2 | 15.7500 | 400 | 23 R | approximate |
| 19 | Step 1C | 110 | 2 | 15.7050 | 400 | 19 R |  |
 