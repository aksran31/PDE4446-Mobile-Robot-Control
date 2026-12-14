# Technical Report – PDE4446 Mobile Robot Motion Control

| | |
|---|---|
| **Repository** | https://github.com/aksran31/PDE4446-Mobile-Robot-Control |
| **Team** | Akamksha Ranil, Mohammed Irfas M. |
| **Module** | PDE4446 – Motion Control, Coursework 1, Middlesex University Dubai |
| **Final program** | `src/main/final_main.ino` (v6.8) |
| **Course** | 360 cm straight route, 3 timed stops, 10 × 10 × 12 cm obstacle |

This document describes how the robot works (Part A), how it was tested and improved (Part B), and the full calibration record (Part C). It accompanies the project [README](../README.md). The same content is also split into [system-design.md](system-design.md) and [testing.md](testing.md).

## Contents

- **Part A – System design:** requirements, hardware, software structure, straight-line control (PID, calibration, drift correction, line hold), speed management, scheduled stops, obstacle detection, smooth avoidance, LED modes, tuning parameters, test tools
- **Part B – Testing and evaluation:** test environment, test cases, calibration tests, obstacle tests, development on the final floor, simulation checks, evaluation and limitations
- **Part C – Calibration record**
- **AI use declaration**

---

# Part A – System Design

## A1. Requirements

| Requirement (coursework brief) | Implementation in `final_main.ino` (v6.8) |
|---|---|
| Drive in a straight line along the 360 cm route | Encoder PID heading control with a working integral, drift correction, and line hold (steers back onto the line, not only to the right heading) |
| Stop 3 times, every 3 seconds | 3 × (3 s of driving + 1 s stop); the timer also runs while going round the obstacle |
| Wait 1 second at each stop | `STOP_TIME` = 1000 ms, red LED |
| Detect an obstacle, reduce speed, go around it | Ultrasonic with 3-reading confirmation; slow mode from 95 cm (PWM 85); smooth S-curve avoidance at PWM 95 |
| Return to the original path and normal speed | The avoidance path ends on the original line; line hold removes any leftover sideways offset; speed ramps back up |
| Show the operating mode with LEDs | Green / yellow / red, see section A9 |
| Bonus: shortest time | Speed management in section A5: soft start, catch-up after the obstacle, final dash after the 3rd stop |

## A2. Hardware and component selection

| Component | Choice | Why |
|---|---|---|
| Chassis | Pololu TI-RSLK MAX, two drive wheels + ball caster | Differential drive: steering comes from the speed difference between the wheels |
| Controller | Arduino Uno | Two external interrupt pins (D2, D3) for the encoders, PWM outputs on D5/D6 |
| Motion sensing | Wheel encoders, one channel each, rising edges counted | Each wheel's travel → distance (average) and heading (left − right) |
| Obstacle sensing | HC-SR04 ultrasonic | Non-contact range up to about 1.2 m with the timeout used; sees the box early enough to slow down and plan a smooth path |
| Indication | Green, yellow and red LEDs | One colour per operating mode |

Pin mapping: [wiring.md](wiring.md). The hardware was not modified.

**Measured hardware behaviour that shaped the design**

- Wheels off the ground, PWM 120 for 1.2 s: left 423 ticks, right 433 ticks. Encoders and motors are healthy and closely matched.
- From standstill, the left motor barely moved at PWM 68 while the right motor already turned at PWM 34. Every speed used while moving therefore stays at or above about **PWM 80** (stop ramp floor 80, slow mode 85, start of the soft start 78).
- Floor speed: about **39 cm/s at PWM 110** and **52 cm/s at PWM 135**. Used for the speed model `PWM ≈ 35 + 1.92 × (cm/s)` in the catch-up (section A5.4).

## A3. Software structure

```text
setup()   pins, encoder interrupts, red LED for START_DELAY_MS (2 s)
loop()
  while stopsDone < 3:
      driveCourse(segment, timed)     3 s of driving (the timer also runs during the avoidance)
      scheduledStop()                 1 s, red LED
  driveCourse(final, distance)        final dash until 368 cm of forward progress
  stop, red LED

driveCourse()  every loop pass
  ultrasonic every 40 ms   -> slow mode / obstacle confirmation -> avoidAndReturnToPath()
  speed                    = base / catch-up / slow / final dash
                             -> stop ramp, finish ramp, soft start, slew limit
  steering (100 Hz)        = PID on [left - right + heading bias + drift correction + line hold]

avoidAndReturnToPath()
  planned heading profile (S-curve out, pass, S-curve back) tracked by the same PID
  a scheduled stop can happen inside it (smooth stop, 1 s, soft restart)
```

## A4. Straight-line control

### A4.1 Heading PID

```
error      = left_cm - right_cm (+ heading bias + drift correction + line hold)
correction = KP*error + KI*integral(error) + KD*d(error)/dt
left PWM   = speed - correction + LEFT_MOTOR_TRIM
right PWM  = speed + correction
```

| Parameter | Value | Note |
|---|---|---|
| KP / KI / KD | 2.85 / 2.00 / 0.40 | KI was 0.04 in the original code |
| Integral decay | none (1.00) | Was 0.97 per loop, see below |
| Integral limit | 15 (max 30 PWM) | Anti-windup |
| Correction limit | 28% of the speed | 45% during the avoidance |
| Update rate | fixed 100 Hz | See section A4.6 |

**Why the integral was changed.** The original code multiplied the integral by 0.97 on every loop pass. At about 100 passes per second it lost most of its value within a third of a second, so it never built up. The P term alone then had to hold the PWM difference the motors need, and it can only do that while an error exists. Run logs showed a constant left−right difference of +2.4 to +2.7 cm. With no decay and KI 2, the logged difference stays within ±0.3 cm over a 400 cm run.

### A4.2 Encoder ratio calibration

The PID makes the *counted* left and right distances equal. If `LEFT_TICKS_PER_CM / RIGHT_TICKS_PER_CM` does not match the real wheels, equal counts are not equal distances, and the robot drives a gentle arc whose sideways error grows with the square of the distance:

```
y ≈ ε · L² / (2 · track)        ε = ratio error, L = distance driven
```

A 0.5% ratio error is about 1.7 cm after 100 cm, but about 22 cm after 360 cm. That is why the early 50 cm and 100 cm tests looked perfect: only long runs show the curve. The values **15.70 (left) / 15.69 (right)** were found by measurement on 400 cm runs, changing one value at a time (section B5.5). Only the left value was calibrated: the robot was drifting left in the first runs, so the right value was kept as the reference and the left value adjusted. Because the controller uses the ratio, one wheel is enough.

### A4.3 Heading kept across stops

The original code reset the encoders and the PID at every segment, so any small turn during a stop or restart became the new "straight". The encoder counts, the integral and the heading bias are now kept for the whole course. Only progress tracking restarts, and the derivative term is re-seeded so there is no kick after a pause.

### A4.4 Drift correction (v6.2)

On the 14 December floor, the robot (v6, PWM 110, no obstacle) drove a **slow curve to the right, ending 20.4 cm right after 360 cm**, while the encoders reported straight. A curve that grows with distance is cancelled by bending the controller's "straight" by the same amount the other way. From `y = k·s²/2`:

```
k               = 2 · RIGHT_DRIFT_CM / 360²            (curvature, rad per cm)
DRIFT_LR_PER_CM = TRACK_WIDTH_CM · k                    (as a left-right difference per cm)
drift bias      = DRIFT_LR_PER_CM · distance driven     (added to the PID input)
```

`RIGHT_DRIFT_CM = 20.4` is the measured value. Re-calibration: run without the obstacle, measure where the robot's centre ends (right +, left −) and **add** that number to `RIGHT_DRIFT_CM`. The correction keeps acting during the avoidance as well, because the wheels keep their size there too.

### A4.5 Line hold (v6.4)

Holding the heading is not the same as holding the line. A brief disturbance (a restart, a tile joint) turns the robot slightly. The PID turns it back to the right heading, but the robot then runs **parallel** to the route, slightly to one side. The robot now also estimates its sideways position from its heading and steers back onto the line:

```
lateral   += distance step × (estimated heading / track)
line hold  = TRACK_WIDTH_CM × lateral / LINE_LOOKAHEAD_CM     (limited to ±2 cm L−R, about ±8°)
```

`LINE_LOOKAHEAD_CM = 50` makes the return gentle (larger = gentler). The lateral estimate is also updated during the avoidance, so whatever offset the S-curve leaves behind is corrected afterwards. Line hold uses the encoders, so it removes everything the encoders can see; a curve they cannot see is the job of the drift correction.

### A4.6 Fixed-rate steering and smoothing (v6.3)

The PID used to run on every loop pass (every 1–2 ms). At that rate, one encoder tick looked like a sudden heading change and the derivative term made the motors twitch. Steering now updates at a **fixed 100 Hz**, and each wheel's PWM may change by at most **8 per update**. In simulation this removed all sudden PWM jumps larger than 15 (about 37,000 per run before, none after; section B8).

## A5. Speed management

### A5.1 Speeds

| Mode | PWM | Approx. speed |
|---|---|---|
| Normal driving (`BASE_SPEED`) | 120 | ~44 cm/s |
| Catch-up range | 100 – 150 | see section A5.4 |
| Slow mode near the obstacle (`SLOW_SPEED`) | 85 | ~26 cm/s |
| Avoidance curve (`LEG_SPEED`) | 95 | ~31 cm/s |
| Final dash after the 3rd stop (`FINAL_SPEED`) | 150 | ~60 cm/s |
| Lowest moving value (stop ramp floor) | 80 | left motor stalls below ~70 |

### A5.2 Soft start and smooth changes

- **Soft start:** from standstill the speed rises from PWM 78 (just above where the left motor starts) to the wanted speed over **0.8 s** (`RAMP_UP_MS`). It applies at the start, after every stop, and after a stop inside the avoidance. A hard launch made the wheels slip, which the encoders cannot see.
- **Speed slew:** every speed change (into slow mode, into the curve, back to normal) is limited to **80 PWM/s up** and **130 PWM/s down**, so no change is a jump.

### A5.3 Slowing before stops and the finish

- In the last **800 ms** of every 3 s interval the speed ramps down to PWM 80, then the motors are ramped to zero over 64 ms. This also happens when the stop falls inside the avoidance (before v6.2 the motors were cut at once there).
- In the final dash the speed ramps from 150 down to 80 over the last **35 cm** before the finish.

### A5.4 Catch-up after the obstacle (v6.7)

The 3 × (3 s + 1 s) schedule is fixed by the brief, so the time that can be won is in the final stretch. Slowing for the obstacle shortens the 3 s intervals in distance, which moves the stops earlier and lengthens the final stretch. The catch-up keeps the stops near a plan of **105 / 210 / 315 cm** (`STOP_SPACING_CM`):

```
needed speed = (planned stop position - progress) / (time left in the interval - 0.4 s)
PWM          = 35 + 1.92 × needed speed,  limited to 100 … 150
```

It is active only on straight driving (not in slow mode, the soft start or the stop ramp). If the robot is **behind** (after the obstacle) it speeds up. If it is **ahead**, for example on a fresh battery, it eases off, so the 3rd stop cannot drift onto the finish line. In simulation, a battery 20% stronger still put the 3rd stop at 354 cm; without the ease-off it would have been missed (section B8). Because the catch-up holds the robot to the plan, **`STOP_SPACING_CM` sets the straight-line speed, not `BASE_SPEED`**. 105 cm is the highest safe value: at 112 cm the 3rd stop reached 351–365 cm.

### A5.5 Safety

If the finish is reached before all 3 stops (a much faster battery), the robot stops at the finish and prints a warning instead of driving past it.

## A6. Scheduled stops

- `activeDrivingTime` counts moving time only. At 3000 ms the segment ends (after the 800 ms slow-down), the robot stops for 1 s with the red LED, and the next interval starts.
- A global `stopsDone` counter allows a stop to happen inside the avoidance: the robot slows down smoothly, stops where it is for 1 s (red LED), counts the stop, soft-starts and continues the same curve. If that was the 3rd stop, the rest of the course runs as the final dash.
- After the 3rd stop the robot drives on distance to `COURSE_DISTANCE_CM` (368 cm) minus `STOP_COAST_COMPENSATION_CM` (2.5 cm). The 368 cm was tuned on the floor (360 → 365 → 368) so that the robot stops at the 360 cm finish mark: the encoder distance and the measured distance differ slightly.

## A7. Obstacle detection and slow mode

| Stage | Rule |
|---|---|
| Ping rate | One reading every 40 ms. The original pinged on every loop pass, so the HC-SR04 received echoes of its previous ping and returned false short distances. |
| Valid reading | 2–130 cm (the 7 ms echo timeout limits it to about 120 cm); anything else counts as "no obstacle" |
| Slow mode | Enter at ≤ **95 cm**, leave at ≥ 105 cm (hysteresis); PWM 85, yellow LED |
| Confirmation | The last **3 readings** all ≤ 55 cm **and** within 6 cm of each other |
| Planning distance | Median of the 3 readings |

**Why confirmation matters.** In testing, a single false reading (12 cm while the box was 61 cm away) started the avoidance at the wrong place and the robot hit the box on the way back. Three agreeing readings reject spikes and ghost echoes.

**Why 95 cm (v6.8).** With slow mode starting at 70 cm and the curve at 55 cm, the robot was slow for only about 15 cm, which was not visible. Starting at 95 cm gives about 40 cm of clearly slower driving before the curve.

## A8. Smooth avoidance and return

### A8.1 Sideways offset

```
chassis radius 7 + half box width 5 + minimum gap 4 + safety margin 5 = 21 cm   (planned gap 9 cm)
```

### A8.2 Path

![Avoidance path](../assets/diagrams/avoidance_path.png)

The path is a heading profile over `s`, the distance driven since the obstacle was confirmed (arc radius R = 30 cm, angle A = 35°):

| Segment | Length | Heading |
|---|---|---|
| 1 Arc out | R·A = 18.3 cm | 0 → 35° right |
| 2 Diagonal | 17.7 cm | 35° |
| 3 Arc | 18.3 cm | 35° → 0 |
| 4 Pass alongside | computed (33 cm for a box confirmed at 55 cm) | 0 |
| 5 Arc in | 18.3 cm | 0 → 35° left |
| 6 Diagonal | 17.7 cm | 35° |
| 7 Arc | 18.3 cm | 35° → 0 (original heading) |

Each arc moves the robot R(1 − cos A) = 5.4 cm sideways and R·sin A = 17.2 cm forward; the diagonal provides the rest of the 21 cm. Moving out uses 48.9 cm of forward distance, less than the 55 cm detection distance. The pass ends when the robot's rear is 3 cm past the back of the box:

```
pass = detected distance + 7 + 10 + 7 + 3 − 48.9
```

### A8.3 Control during the avoidance

- The same PID tracks the moving heading target, with the drift correction included.
- A **feed-forward** term supplies the steering a 30 cm radius needs (`speed · track / 2R`, scaled with the current speed), so the PID only corrects the remainder. The correction limit is raised to 45%.
- The manoeuvre starts from the **measured** heading (slowing down can tilt the robot a little), and the learned integral is restored afterwards.
- Only the **forward** distance of the manoeuvre (2 × 48.9 cm + pass) is added to the course progress, so the robot finishes at the same line with or without the obstacle. Counting the full curved path made it stop about 14 cm short.
- At the end, the remaining heading error is handed to the straight-line PID, with the drift term taken out once (it was counted twice before v6.4, which left a small turn after the box). The sideways position tracked through the curve is handed to the line hold.

## A9. Operating modes and LEDs

| Mode | LED |
|---|---|
| Start delay (2 s) | Red |
| Normal driving, catch-up, final dash | Green |
| Slow mode (obstacle ahead) | Yellow |
| Avoidance curve | Yellow |
| Slowing down before a stop or the finish | Yellow |
| Scheduled stop (also inside the avoidance) | Red |
| Course finished | Red |

## A10. Tuning parameters

| Parameter | Value | Effect |
|---|---|---|
| `COURSE_DISTANCE_CM` | 368 | Where the robot stops; tuned so it stops at the 360 cm mark |
| `RIGHT_DRIFT_CM` | 20.4 | Straightness: add the measured end offset (right +, left −) |
| `STOP_SPACING_CM` | 105 | Planned stop spacing = straight-line speed; do not raise above ~105 |
| `BASE_SPEED` | 120 | Normal driving before the catch-up takes over |
| `SLOW_SPEED` / `LEG_SPEED` | 85 / 95 | Visible slow-down at the obstacle; keep ≥ 85 (left motor stalls lower) |
| `FINAL_SPEED` | 150 | Speed after the 3rd stop |
| `START_DELAY_MS` | 2000 | Red-LED wait before the start; every 1000 less saves 1 s |
| `RAMP_UP_MS` | 800 | Soft start time |
| `SLOW_DISTANCE_CM` | 95 | Where the slow-down starts; keep the route clear of furniture within ~30 cm |
| `LINE_LOOKAHEAD_CM` | 50 | Line hold: larger = gentler return to the line |

## A11. Test tools developed

| Tool | Purpose |
|---|---|
| Straight-line calibration sketch (Step 1C) | Straight runs only; `left`, `trim` and `speed` set over serial and saved in EEPROM, so tuning needs no re-upload |
| EEPROM run log | Encoder counts and PWMs logged during a run, read afterwards (survives the USB reset) |
| Encoder self-test | Spins each wheel alone and checks that only its own encoder counts |
| PC simulation | The Arduino code compiled on a PC against a model of the robot, motors, encoders and ultrasonic sensor; used to check logic and timing before floor tests (section B8) |
| Video analysis | Frames from test videos compared against a floor tile seam to measure sideways drift along the run |


---

# Part B – Testing and Evaluation

All results in this part are **physical observations and measurements** on the robot, except the **simulation** results in section B8, which are labelled as such: they were used to check logic and timing before floor tests, not as evidence of real performance. Where a result was observed but not measured with a tape, the table says so.

## B1. Test environment

| Parameter | 12–13 December | 14 December (final) |
|---|---|---|
| Floor | Tiled floor with tile joints | Textured vinyl floor tiles with seams; more grip than the first floor |
| Route | Tape line; 400 cm calibration runs, 446.8 cm course | 360 cm straight line along a floor tile seam, start and finish marked with tape |
| Battery | Replaced with new batteries on 13 Dec (about 02:30) | New batteries |
| Obstacle | 10 × 10 × 12 cm box | 10 × 10 × 12 cm box, placed anywhere along the route |
| Measurement | Tape measure: sideways offset of the robot centre at the end | Tape measure / phone measuring app; offsets from the seam; test videos analysed frame by frame |
| Robot | Pololu TI-RSLK MAX, Arduino Uno, HC-SR04, 3 LEDs (unchanged) | Same |

## B2. Test cases

| ID | Test | Expected | Result | Status |
|---|---|---|---|---|
| T01 | Left motor (wheels raised) | Left wheel turns forward | Self-test: left 423 ticks, right 0 | Pass |
| T02 | Right motor (wheels raised) | Right wheel turns forward | Self-test: right 433 ticks, left 0 | Pass |
| T03 | Encoders | Each counts only its own wheel | See T01/T02; motors matched within ~2% | Pass |
| T04 | Straight line, 360 cm, no obstacle | Ends on the line | v6 at PWM 110: slow right curve, **20.4 cm right** → drift correction (v6.2). v6.3: start and end close to the line, path wandered 1–3 cm → line hold (v6.4). v6.7 (faster): slightly less straight | Improved (drift correction + line hold) |
| T05 | Scheduled stops | 3 × 1 s stops after every 3 s of driving | Observed working in full runs; smooth slow-down and restart from v6.2 | Pass (observed) |
| T06 | Ultrasonic readings | Consistent distance to the obstacle | False short readings caused early avoidance (section B6) | Fixed (40 ms pings, 3-reading confirmation) |
| T07 | Slow mode | Visibly slower near the obstacle | v6.7: slow-down not visible (only ~15 cm long) → v6.8 starts it at 95 cm | Improved in v6.8 |
| T08 | Obstacle avoidance | Passes the box with ≥ 4 cm gap | Avoided the box on the robot (v5, v6, later versions); simulation of v6.8: 4.7–8.7 cm gap at 14 positions | Pass (observed) |
| T09 | Return to path | Back on the original line | 14 Dec, v6: came back to the line, then ended up a few cm right and drifted slowly → line hold and a double-count fix (v6.4) | Improved in v6.4 |
| T10 | LEDs | Colour matches the mode | Green while driving, yellow when slowing or avoiding, red at the start, the stops and the finish | Pass (observed) |
| T11 | Final distance | Stops at the 360 cm finish mark | `COURSE_DISTANCE_CM` tuned on the floor 360 → 365 → 368 | Pass (tuned) |
| T12 | Stop during the avoidance | Stops where it is for 1 s, then continues the curve | Implemented; verified in simulation (box at 200–260 cm) | Verified in simulation |
| T13 | Smooth motion | No jerks at start, stops or speed changes | Team observation after v6.2 / v6.3: smooth; hard launch and twitching removed | Pass (observed) |
| T14 | Course time (bonus) | As short as possible; target ~16 s from switch-on | Simulation: 15.6 s without obstacle, 16.0–17.1 s with it | Simulation estimate |

## B3. Encoder calibration (before 12 December)

| Test | Result |
|---|---|
| Robot pushed 100 cm by hand (Stage 4) | Left 1532, right 1573 ticks → 15.30 / 15.69 ticks/cm |
| 50 cm drive (Stage 6) | Left 765, right 784 ticks → 50.00 / 49.97 cm |

**Finding:** the 50 cm test uses the same encoders to measure the distance, so it always agrees with itself. It cannot show a left/right **ratio** error, and a hand push that is not perfectly straight distorts the ratio. These values caused the curved paths in section B4.

## B4. Straight line with the original controller (KP 2.85, KI 0.04, integral decay 0.97)

| Run | LEFT_TICKS_PER_CM | Observation |
|---|---|---|
| 1 | 15.30 | Straight at first, ~42 cm **left** after 250 cm (stopped by hand) |
| 2 | 15.59 | 17 cm **right** after 400 cm |
| 3 | 15.5433 | S-shaped path; ended ~3 cm off |
| 4–8 | 15.5433 | Every run different (one about 64 cm right, best about 2 cm) |

**Run log analysis:** the left−right difference settled at a constant +2.4 to +2.7 cm and never returned to zero: the decaying integral could not build up (section A4.1). The log also showed the left motor barely moving at PWM 68 from standstill while the right moved at PWM 34.

**Changes:** integral decay removed, KI 0.04 → 2.0, never slow below PWM 80.

## B5. Straight line with the working integral (13 December)

### B5.1 Result of the integral fix
Run logs showed the left−right difference within −0.1 to +0.3 cm for a whole 400 cm run. The controller now holds what the encoders consider straight; any remaining curve is a calibration effect or something the encoders cannot sense.

### B5.2 Single-run corrections (not reliable)
At 15.5899 the same setting gave 35, 52 and 14 cm left. Correcting from single runs chased random variation, so from here every setting was tested with repeated runs.

### B5.3 Logging tool issue (found and fixed)
The first EEPROM run log recorded samples far too often because of a timer wrap in the code; its time axis was wrong by about 10×. After the fix, a full 400 cm run at PWM 135 took about 7.8 s (~52 cm/s).

### B5.4 Heading reset at every stop
With the heading kept across stops, the result became consistent (about 42 cm left on every run at 15.66), so it could be calibrated. The earlier course code made every stop/restart nudge the new "straight".

### B5.5 Calibration by measurement (Step 1C, PWM 110, 400 cm, one value changed at a time)

Only the **left** value was calibrated. The robot was drifting to the **left** in the first runs (section B4, section B5.2), so the right value (15.69 ticks/cm from the 100 cm push) was kept as the fixed reference and the left value was adjusted. The controller only uses the left/right **ratio**, so changing one wheel is enough to correct it.

| LEFT_TICKS_PER_CM | Left trim | End offset (cm) |
|---|---|---|
| 15.40 | 7 | 39 R |
| 15.55 | 7 | 35 R |
| 15.70 | 7 | 1 R, 14 R, 14 R, 8 R (mean 9 R) |
| 15.70 | 2 | 14 R |
| 15.705 | 2 | 19 R |
| 15.71 | 2 | 12 R |
| 15.73 / 15.75 | 2 | about 23 R (approximate) |

**Findings:** 15.40 → 15.70 moved the end point from 39 cm to about 9 cm right; above 15.70 the result no longer changed consistently. 15.70 (left) vs 15.69 (right) was kept: nearly equal values match the identical hardware on both sides. The remaining offset did not respond to the encoder ratio, which pointed at effects the encoders cannot see (start alignment, wheel/floor contact). This was solved on 14 December with the drift correction (section B7).

## B6. Obstacle detection and avoidance (12–13 December)

| Version | Observation | Cause | Change |
|---|---|---|---|
| v3 | Started avoiding early, hit the box while returning | One false reading set the plan | Confirm the obstacle from several readings |
| v4 (simulation) | A 12 cm spike triggered avoidance while the box was 61 cm away | Ultrasonic pinged every loop (ghost echoes) | 40 ms ping interval; 3 agreeing readings; median |
| v4 | Heading ~7° off after avoiding | Avoidance assumed a straight start | Start from the measured heading; keep the integral |
| v4 | Stopped ~14 cm short after avoiding | Curved path counted as forward progress | Count only forward distance |
| v5 | Turn–stop–turn path replaced | Requirement: smooth path | Closed-loop arc profile with feed-forward |
| v5 (robot) | Avoided the box and continued | — | — |
| v6 | 3 s timer must include the avoidance | Requirement | Stop can happen inside the curve; global stop counter |

## B7. Development on the final floor (14 December)

The route changed to 360 cm on a new floor. Each row is a physical observation, the cause that was found, and the change made.

| Version | Observation on the robot | Cause | Change |
|---|---|---|---|
| v6 (360 cm, PWM 110) | With the box: avoided it and came back to the line, then ended up a few cm right and kept drifting slowly right | Heading-only return leaves a sideways offset; plus an unseen slow curve | Led to line hold and drift correction below |
| v6, no box | **Slow curve to the right along the whole run, 20.4 cm right at 360 cm** | Wheels/floor make a curve the encoders cannot see (the counts say straight) | **v6.2:** drift correction (`RIGHT_DRIFT_CM = 20.4`) |
| v6 | Robot jumps to full speed at the start; possible slip | Hard launch from standstill | **v6.2:** soft start; smooth slow-down before every stop, also inside the avoidance |
| Alternative rewrite (position-tracking controller, not kept) | Video analysis (section B7.1): ~6 cm shift right in the first ~1.5 m, then parallel to the seam. A later version oscillated left and right | Hard launch; tuning of the new controller | Rewrite dropped; the team returned to the proven v6 and added the ideas step by step |
| v6.2 | Team: runs smooth and straight | — | — |
| v6.3 | Remaining small jerks at speed changes; twitching | Speed jumps between modes; PID running every 1–2 ms | Speed slew limit; steering at 100 Hz with a per-update PWM limit |
| v6.3 | Start and end close to the line, but the path wandered 1–3 cm | Small heading knocks leave the robot parallel to the line | **v6.4:** line hold; fix for the drift term counted twice after the obstacle |
| v6.3 / v6.4 | Robot stopped a few cm short of the finish | Encoder distance vs real distance; coasting | `COURSE_DISTANCE_CM` 360 → 365 → 368 |
| v6.5 / v6.6 | Faster course wanted (bonus) | 12 s of the run is fixed by the stops | `BASE_SPEED` 110 → 120; start delay 5 → 2 s; soft start 1.0 → 0.8 s |
| v6.7 | Team: **no visible change in speed**, straightness slightly worse | The catch-up holds the robot to the planned stops, so the straight speed barely changed; slow mode was only ~15 cm long; drift was calibrated at PWM 110 | **v6.8:** slow mode from 95 cm (visible ~40 cm slow stretch); spacing kept at 105 cm (112 cm put the 3rd stop at 351–365 cm in simulation) |

### B7.1 Video analysis (alternative rewrite, 14 December)

The robot's centre was measured against the floor seam in 14 video frames, using the robot's width (14 cm) as the scale:

| Video time | 6.5 s | 8 s | 9.5 s | 11 s | 12.5 s | 14 s | 17–26 s |
|---|---|---|---|---|---|---|---|
| Robot centre from the seam | ~6 cm | 5 | 4 | 3 | 2.5 | 1.4 | ~0, steady |

The shift happened at the start, not as a slow curve, which pointed at the launch. This led to the soft start that was later added to v6.

## B8. Simulation verification (not physical results)

The Arduino code was compiled on a PC and run against a model: differential-drive kinematics, motors matched to the logs (left motor starts late; ~39 cm/s at PWM 110), encoder quantisation, an ultrasonic model with beam width, noise, spikes and dropouts, and a hidden wheel mismatch that makes the robot curve about 20 cm right (like the real robot). Times include the 2 s start delay.

### B8.1 Final code (v6.8), obstacle at different positions

| Box position | Stops at (cm) | Gap to box | End offset | Time from switch-on |
|---|---|---|---|---|
| none | 114 / 222 / 331 | – | 0.2 cm | 15.6 s |
| 60 cm | 76 / 161 / 297 | 8.2 cm | 0.6 cm | 16.0 s |
| 100 cm | 70 / 148 / 274 | 6.2 cm | 1.0 cm | 16.4 s |
| 140 cm | 87 / 163 / 255 | 7.4 cm | 1.4 cm | 16.7 s |
| 180 cm | 107 / 181 / 259 | 7.4 cm | 1.7 cm | 16.7 s |
| 220 cm | 114 / 186 / 264 | 4.7 cm | 1.7 cm | 16.9 s |
| 260 cm | 114 / 205 / 282 | 6.5 cm | 0.4 cm | 17.1 s |
| 300 cm | 114 / 221 / 297 | 7.1 cm | 0.2 cm | 17.0 s |

No collisions at any of the 14 positions tested (60–300 cm in 20 cm steps); the smallest gap was 4.7 cm.

### B8.2 Effect of the individual changes

| Check | Before | After |
|---|---|---|
| Drift correction, robot curving ~20 cm right (v6.2) | 22.9 cm off at the end | 1.3 cm |
| Sudden wheel-PWM jumps > 15 per run (v6.3) | ~37,000 | 0 (largest step 14) |
| Largest sideways wander along the path, no box (v6.4) | 1.4 cm | 0.6 cm |
| 3rd stop with a battery 10% / 20% stronger (catch-up ease-off) | 365 cm / only 2 stops | 337 cm / 354 cm |

The simulation cannot model the real floor, wheel slip or start misalignment, so real offsets are larger. It was used to find logic errors (for example the drift term counted twice after the obstacle) before floor testing.

## B9. Evaluation

### What worked
- One-variable-at-a-time testing with repeated runs found the real causes: a misleading encoder calibration, an integral that could not act, heading resets at every stop, false ultrasonic echoes, and a curve the encoders cannot see.
- The drift correction turned a measured 20.4 cm curve into a single calibration number that can be re-measured in one run.
- Line hold returns the robot to the line, not just to the right heading.
- Motion is smooth: soft start, slow-down before every stop, no speed jumps, no twitching.
- The 3-stop schedule works everywhere, including inside the avoidance.

### Limitations
- **Encoder-only sensing:** slip, tile seams, caster drag and start misalignment are invisible. The drift correction cancels a repeatable curve, not random variation.
- **Speed dependence:** `RIGHT_DRIFT_CM` was measured at PWM 110; the final code drives faster, so it should be re-measured.
- **Time:** about 12 s of the run is fixed by the stops. With a visible slow-down at the obstacle the course takes about 16–17 s from switch-on (simulation); 16 s is reached without the obstacle or with a 1 s start delay.
- **Obstacle near the finish:** if the box is less than about 60 cm before the finish, the return curve is still running when the robot reaches the line.
- **Ultrasonic:** cannot see where the box is sideways (the robot always passes on the right), and furniture within ~30 cm of the route can trigger slow mode.

### Possible improvements (would need hardware changes)
A gyroscope (IMU) for absolute heading, two-channel quadrature encoders, and a side-facing distance sensor to measure the gap while passing.

## B10. Evidence files

| Evidence | Shows |
|---|---|
| [calibration_log.csv](calibration_log.csv) | All straight-line calibration runs (Part C) |
| `src/Testing Stages/` result images | Ticks-per-cm test, 90° turn test, 50 cm straight-line test |
| `assets/images/` | The robot and test setup |
| `assets/diagrams/avoidance_path.png` | Planned avoidance path of the final code |
| Test videos (team recordings) | Full runs; frame analysis in section B7.1 |


---

# Part C – Calibration Record

All straight-line calibration runs. Offsets are the sideways distance of the robot centre from the route at the end of the run (R = right, L = left). Raw data: [calibration_log.csv](calibration_log.csv).

| # | Date (Dec) | Sketch | Speed | Trim | LEFT_TICKS_PER_CM | Run (cm) | End offset | Note |
|---|---|---|---|---|---|---|---|---|
| 1 | 12-13 | Step 1 | 135 | 7 | 15.3000 | 250 | 42 L | stopped by hand at 250 cm |
| 2 | 12-13 | Step 1 | 135 | 7 | 15.5900 | 400 | 17 R |  |
| 3 | 12-13 | Step 1 | 135 | 7 | 15.5433 | 400 | 3 | S-shaped path; best of several inconsistent runs |
| 4 | 12-13 | Step 1B | 135 | 7 | 15.5433 | 400 | 17 L |  |
| 5 | 12-13 | Step 1B | 135 | 7 | 15.5899 | 400 | 35 L |  |
| 6 | 12-13 | Step 1B | 135 | 7 | 15.5899 | 400 | 52 L | veered from about 170 cm |
| 7 | 12-13 | Step 1B | 135 | 7 | 15.5899 | 400 | 14 L |  |
| 8 | 12-13 | Step 1C | 110 | 7 | 15.4000 | 400 | 39 R |  |
| 9 | 12-13 | Step 1C | 110 | 7 | 15.5500 | 400 | 35 R |  |
| 10 | 12-13 | Step 1C | 110 | 7 | 15.7000 | 400 | 1 R |  |
| 11 | 12-13 | Step 1C | 110 | 7 | 15.7000 | 400 | 14 R |  |
| 12 | 12-13 | Step 1C | 110 | 7 | 15.7000 | 400 | 14 R |  |
| 13 | 12-13 | Step 1C | 110 | 7 | 15.7000 | 400 | 8 R |  |
| 14 | 12-13 | Step 1C | 110 | 2 | 15.7000 | 400 | 14 R | trim 7 -> 2 |
| 15 | 12-13 | Step 1C | 110 | 2 | 15.7700 | 400 | 23 | direction not recorded |
| 16 | 12-13 | Step 1C | 110 | 2 | 15.7100 | 400 | 12 R |  |
| 17 | 12-13 | Step 1C | 110 | 2 | 15.7300 | 400 | 23 R | approximate |
| 18 | 12-13 | Step 1C | 110 | 2 | 15.7500 | 400 | 23 R | approximate |
| 19 | 12-13 | Step 1C | 110 | 2 | 15.7050 | 400 | 19 R |  |
| 20 | 12-14 | final_main v6 (course code) | 110 | 2 | 15.7000 | 360 | 20.4 R | new floor; no obstacle; slow curve along the whole run -> RIGHT_DRIFT_CM = 20.4 (v6.2) |

Runs 1–19 were on the first floor (12–13 December). Run 20 was on the final floor (14 December) and is the measurement behind `RIGHT_DRIFT_CM`. New runs with the final code should be added here: run without the obstacle, measure the end offset, add it to `RIGHT_DRIFT_CM`, repeat until it ends within a few cm.

---

# AI use declaration

See the [README](../README.md#ai-use-declaration).
