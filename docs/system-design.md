# System Design

Design of the final program `src/main/final_main.ino` (**v6.8**). Testing and results: [testing.md](testing.md). Combined report: [technical-report.md](technical-report.md).

## 1. Requirements

| Requirement (coursework brief) | Implementation in `final_main.ino` (v6.8) |
|---|---|
| Drive in a straight line along the 360 cm route | Encoder PID heading control with a working integral, drift correction, and line hold (steers back onto the line, not only to the right heading) |
| Stop 3 times, every 3 seconds | 3 × (3 s of driving + 1 s stop); the timer also runs while going round the obstacle |
| Wait 1 second at each stop | `STOP_TIME` = 1000 ms, red LED |
| Detect an obstacle, reduce speed, go around it | Ultrasonic with 3-reading confirmation; slow mode from 95 cm (PWM 85); smooth S-curve avoidance at PWM 95 |
| Return to the original path and normal speed | The avoidance path ends on the original line; line hold removes any leftover sideways offset; speed ramps back up |
| Show the operating mode with LEDs | Green / yellow / red, see section 9 |
| Bonus: shortest time | Speed management in section 5: soft start, catch-up after the obstacle, final dash after the 3rd stop |

## 2. Hardware and component selection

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
- Floor speed: about **39 cm/s at PWM 110** and **52 cm/s at PWM 135**. Used for the speed model `PWM ≈ 35 + 1.92 × (cm/s)` in the catch-up (section 5.4).

## 3. Software structure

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

## 4. Straight-line control

### 4.1 Heading PID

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
| Update rate | fixed 100 Hz | See section 4.6 |

**Why the integral was changed.** The original code multiplied the integral by 0.97 on every loop pass. At about 100 passes per second it lost most of its value within a third of a second, so it never built up. The P term alone then had to hold the PWM difference the motors need, and it can only do that while an error exists. Run logs showed a constant left−right difference of +2.4 to +2.7 cm. With no decay and KI 2, the logged difference stays within ±0.3 cm over a 400 cm run.

### 4.2 Encoder ratio calibration

The PID makes the *counted* left and right distances equal. If `LEFT_TICKS_PER_CM / RIGHT_TICKS_PER_CM` does not match the real wheels, equal counts are not equal distances, and the robot drives a gentle arc whose sideways error grows with the square of the distance:

```
y ≈ ε · L² / (2 · track)        ε = ratio error, L = distance driven
```

A 0.5% ratio error is about 1.7 cm after 100 cm, but about 22 cm after 360 cm. That is why the early 50 cm and 100 cm tests looked perfect: only long runs show the curve. The values **15.70 (left) / 15.69 (right)** were found by measurement on 400 cm runs, changing one value at a time ([testing.md](testing.md), section 5.5). Only the left value was calibrated: the robot was drifting left in the first runs, so the right value was kept as the reference and the left value adjusted. Because the controller uses the ratio, one wheel is enough.

### 4.3 Heading kept across stops

The original code reset the encoders and the PID at every segment, so any small turn during a stop or restart became the new "straight". The encoder counts, the integral and the heading bias are now kept for the whole course. Only progress tracking restarts, and the derivative term is re-seeded so there is no kick after a pause.

### 4.4 Drift correction (v6.2)

On the 14 December floor, the robot (v6, PWM 110, no obstacle) drove a **slow curve to the right, ending 20.4 cm right after 360 cm**, while the encoders reported straight. A curve that grows with distance is cancelled by bending the controller's "straight" by the same amount the other way. From `y = k·s²/2`:

```
k               = 2 · RIGHT_DRIFT_CM / 360²            (curvature, rad per cm)
DRIFT_LR_PER_CM = TRACK_WIDTH_CM · k                    (as a left-right difference per cm)
drift bias      = DRIFT_LR_PER_CM · distance driven     (added to the PID input)
```

`RIGHT_DRIFT_CM = 20.4` is the measured value. Re-calibration: run without the obstacle, measure where the robot's centre ends (right +, left −) and **add** that number to `RIGHT_DRIFT_CM`. The correction keeps acting during the avoidance as well, because the wheels keep their size there too.

### 4.5 Line hold (v6.4)

Holding the heading is not the same as holding the line. A brief disturbance (a restart, a tile joint) turns the robot slightly. The PID turns it back to the right heading, but the robot then runs **parallel** to the route, slightly to one side. The robot now also estimates its sideways position from its heading and steers back onto the line:

```
lateral   += distance step × (estimated heading / track)
line hold  = TRACK_WIDTH_CM × lateral / LINE_LOOKAHEAD_CM     (limited to ±2 cm L−R, about ±8°)
```

`LINE_LOOKAHEAD_CM = 50` makes the return gentle (larger = gentler). The lateral estimate is also updated during the avoidance, so whatever offset the S-curve leaves behind is corrected afterwards. Line hold uses the encoders, so it removes everything the encoders can see; a curve they cannot see is the job of the drift correction.

### 4.6 Fixed-rate steering and smoothing (v6.3)

The PID used to run on every loop pass (every 1–2 ms). At that rate, one encoder tick looked like a sudden heading change and the derivative term made the motors twitch. Steering now updates at a **fixed 100 Hz**, and each wheel's PWM may change by at most **8 per update**. In simulation this removed all sudden PWM jumps larger than 15 (about 37,000 per run before, none after; [testing.md](testing.md), section 8).

## 5. Speed management

### 5.1 Speeds

| Mode | PWM | Approx. speed |
|---|---|---|
| Normal driving (`BASE_SPEED`) | 120 | ~44 cm/s |
| Catch-up range | 100 – 150 | see section 5.4 |
| Slow mode near the obstacle (`SLOW_SPEED`) | 85 | ~26 cm/s |
| Avoidance curve (`LEG_SPEED`) | 95 | ~31 cm/s |
| Final dash after the 3rd stop (`FINAL_SPEED`) | 150 | ~60 cm/s |
| Lowest moving value (stop ramp floor) | 80 | left motor stalls below ~70 |

### 5.2 Soft start and smooth changes

- **Soft start:** from standstill the speed rises from PWM 78 (just above where the left motor starts) to the wanted speed over **0.8 s** (`RAMP_UP_MS`). It applies at the start, after every stop, and after a stop inside the avoidance. A hard launch made the wheels slip, which the encoders cannot see.
- **Speed slew:** every speed change (into slow mode, into the curve, back to normal) is limited to **80 PWM/s up** and **130 PWM/s down**, so no change is a jump.

### 5.3 Slowing before stops and the finish

- In the last **800 ms** of every 3 s interval the speed ramps down to PWM 80, then the motors are ramped to zero over 64 ms. This also happens when the stop falls inside the avoidance (before v6.2 the motors were cut at once there).
- In the final dash the speed ramps from 150 down to 80 over the last **35 cm** before the finish.

### 5.4 Catch-up after the obstacle (v6.7)

The 3 × (3 s + 1 s) schedule is fixed by the brief, so the time that can be won is in the final stretch. Slowing for the obstacle shortens the 3 s intervals in distance, which moves the stops earlier and lengthens the final stretch. The catch-up keeps the stops near a plan of **105 / 210 / 315 cm** (`STOP_SPACING_CM`):

```
needed speed = (planned stop position - progress) / (time left in the interval - 0.4 s)
PWM          = 35 + 1.92 × needed speed,  limited to 100 … 150
```

It is active only on straight driving (not in slow mode, the soft start or the stop ramp). If the robot is **behind** (after the obstacle) it speeds up. If it is **ahead**, for example on a fresh battery, it eases off, so the 3rd stop cannot drift onto the finish line. In simulation, a battery 20% stronger still put the 3rd stop at 354 cm; without the ease-off it would have been missed ([testing.md](testing.md), section 8). Because the catch-up holds the robot to the plan, **`STOP_SPACING_CM` sets the straight-line speed, not `BASE_SPEED`**. 105 cm is the highest safe value: at 112 cm the 3rd stop reached 351–365 cm.

### 5.5 Safety

If the finish is reached before all 3 stops (a much faster battery), the robot stops at the finish and prints a warning instead of driving past it.

## 6. Scheduled stops

- `activeDrivingTime` counts moving time only. At 3000 ms the segment ends (after the 800 ms slow-down), the robot stops for 1 s with the red LED, and the next interval starts.
- A global `stopsDone` counter allows a stop to happen inside the avoidance: the robot slows down smoothly, stops where it is for 1 s (red LED), counts the stop, soft-starts and continues the same curve. If that was the 3rd stop, the rest of the course runs as the final dash.
- After the 3rd stop the robot drives on distance to `COURSE_DISTANCE_CM` (368 cm) minus `STOP_COAST_COMPENSATION_CM` (2.5 cm). The 368 cm was tuned on the floor (360 → 365 → 368) so that the robot stops at the 360 cm finish mark: the encoder distance and the measured distance differ slightly.

## 7. Obstacle detection and slow mode

| Stage | Rule |
|---|---|
| Ping rate | One reading every 40 ms. The original pinged on every loop pass, so the HC-SR04 received echoes of its previous ping and returned false short distances. |
| Valid reading | 2–130 cm (the 7 ms echo timeout limits it to about 120 cm); anything else counts as "no obstacle" |
| Slow mode | Enter at ≤ **95 cm**, leave at ≥ 105 cm (hysteresis); PWM 85, yellow LED |
| Confirmation | The last **3 readings** all ≤ 55 cm **and** within 6 cm of each other |
| Planning distance | Median of the 3 readings |

**Why confirmation matters.** In testing, a single false reading (12 cm while the box was 61 cm away) started the avoidance at the wrong place and the robot hit the box on the way back. Three agreeing readings reject spikes and ghost echoes.

**Why 95 cm (v6.8).** With slow mode starting at 70 cm and the curve at 55 cm, the robot was slow for only about 15 cm, which was not visible. Starting at 95 cm gives about 40 cm of clearly slower driving before the curve.

## 8. Smooth avoidance and return

### 8.1 Sideways offset

```
chassis radius 7 + half box width 5 + minimum gap 4 + safety margin 5 = 21 cm   (planned gap 9 cm)
```

### 8.2 Path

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

### 8.3 Control during the avoidance

- The same PID tracks the moving heading target, with the drift correction included.
- A **feed-forward** term supplies the steering a 30 cm radius needs (`speed · track / 2R`, scaled with the current speed), so the PID only corrects the remainder. The correction limit is raised to 45%.
- The manoeuvre starts from the **measured** heading (slowing down can tilt the robot a little), and the learned integral is restored afterwards.
- Only the **forward** distance of the manoeuvre (2 × 48.9 cm + pass) is added to the course progress, so the robot finishes at the same line with or without the obstacle. Counting the full curved path made it stop about 14 cm short.
- At the end, the remaining heading error is handed to the straight-line PID, with the drift term taken out once (it was counted twice before v6.4, which left a small turn after the box). The sideways position tracked through the curve is handed to the line hold.

## 9. Operating modes and LEDs

| Mode | LED |
|---|---|
| Start delay (2 s) | Red |
| Normal driving, catch-up, final dash | Green |
| Slow mode (obstacle ahead) | Yellow |
| Avoidance curve | Yellow |
| Slowing down before a stop or the finish | Yellow |
| Scheduled stop (also inside the avoidance) | Red |
| Course finished | Red |

## 10. Tuning parameters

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

## 11. Test tools developed

| Tool | Purpose |
|---|---|
| Straight-line calibration sketch (Step 1C) | Straight runs only; `left`, `trim` and `speed` set over serial and saved in EEPROM, so tuning needs no re-upload |
| EEPROM run log | Encoder counts and PWMs logged during a run, read afterwards (survives the USB reset) |
| Encoder self-test | Spins each wheel alone and checks that only its own encoder counts |
| PC simulation | The Arduino code compiled on a PC against a model of the robot, motors, encoders and ultrasonic sensor; used to check logic and timing before floor tests ([testing.md](testing.md), section 8) |
| Video analysis | Frames from test videos compared against a floor tile seam to measure sideways drift along the run |
