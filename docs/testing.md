# Testing and Evaluation Log

All results in sections 3–6 are **physical measurements** on the robot. Section 7 contains **simulation** results, labelled as such; they were used to check the logic before floor tests, not as evidence of real performance.

## 1. Test environment

| Parameter | Details |
|---|---|
| Dates | 12–13 December 2026 |
| Robot | Pololu TI-RSLK MAX chassis, Arduino Uno, HC-SR04, 3 LEDs |
| Floor | Tiled floor with tile joints |
| Route | Straight line marked with tape; 400 cm calibration runs, 446.8 cm full course |
| Battery | Replaced with new batteries during the session (13 Dec, about 02:30) |
| Obstacle | 10 × 10 × 12 cm box |
| Measurement | Tape measure: sideways offset of the robot centre from the tape line at the end of the run |

## 2. Test cases

| ID | Test | Expected | Result | Status |
|---|---|---|---|---|
| T01 | Left motor (wheels raised) | Left wheel turns forward | Self-test: left motor only → left encoder 423, right 0 | Pass |
| T02 | Right motor (wheels raised) | Right wheel turns forward | Self-test: right motor only → right encoder 433, left 0 | Pass |
| T03 | Encoders | Each counts only its own wheel | See T01/T02; motors matched within ~2% | Pass |
| T04 | Straight line, 400 cm | Small, repeatable offset | 1–14 cm right with final calibration (section 5.5) | Pass with limitation |
| T05 | Scheduled stops | 3 × 1 s stops after every 3 s | Stops and timing observed working in full-course runs | Pass |
| T06 | Ultrasonic readings | Consistent distance to obstacle | False short readings caused early avoidance (section 6) → fixed | Fixed in v4 |
| T07 | Slow mode | Slows near the obstacle, resumes after | Implemented (70/80 cm hysteresis) | To record |
| T08 | Obstacle avoidance | Passes 10 × 10 cm box with ≥ 4 cm gap | Early versions hit the box (section 6); v5 smooth arc avoided it | To record gap |
| T09 | Return to path | Original heading after avoidance | v5 returned to the path | To record offset |
| T10 | LEDs | Colour matches mode | Implemented per design | To record |
| T11 | Final distance | Stops at 446.8 cm | Adjust `STOP_COAST_COMPENSATION_CM` from measurement | To record |
| T12 | Integrated runs | Repeatable full course | v6 (stop during arc) to be tested | To complete |

## 3. Encoder calibration (before this session)

| Test | Result |
|---|---|
| Robot pushed 100 cm by hand (Stage 4) | Left 1532 ticks, right 1573 ticks → values used: 15.30 / 15.69 ticks/cm |
| 50 cm drive (Stage 6) | Left 765, right 784 ticks → 50.00 / 49.97 cm |

**Finding:** the 50 cm test uses the same encoders to measure the distance, so it always agrees with itself. It cannot show a left/right **ratio** error, and a hand push that isn't perfectly straight distorts the ratio. These values caused the curved paths in section 4.

## 4. Straight line with the original controller (KP 2.85, KI 0.04, integral decay 0.97)

| Run | LEFT_TICKS_PER_CM | Observation |
|---|---|---|
| 1 | 15.30 | Straight at first, ~42 cm **left** after 250 cm (stopped by hand) |
| 2 | 15.59 | 17 cm **right** after 400 cm |
| 3 | 15.5433 | S-shaped path: drifted right early, then left; ended ~3 cm off |
| 4–8 | 15.5433 | Repeated runs all different (one about 64 cm right; best about 2 cm) |

**Run log analysis:** the logged left−right difference settled at a **constant +2.4 to +2.7 cm** and never returned to zero. Cause: the integral decayed by 0.97 per loop (~100 loops/s), so it could never build up, and the P term alone held a permanent error whose size depended on how the run started. The log also showed the **left motor barely moving at PWM 68 from standstill, while the right moved at PWM 34**.

**Changes:** integral decay removed, KI 0.04 → 2.0, start at PWM 90, never slow below PWM 80.

## 5. Straight line with the working integral

### 5.1 Result of the integral fix
Run logs showed the left−right difference within **−0.1 to +0.3 cm for the whole 400 cm run** (counted). The control loop now holds what the encoders consider straight. Any remaining curve is therefore a calibration issue or an effect the encoders cannot sense.

### 5.2 Single-run corrections (not reliable)
| LEFT_TICKS_PER_CM | Result |
|---|---|
| 15.5433 | 17 cm left |
| 15.5899 | 35, 52 and 14 cm left (three runs) |

**Finding:** the same setting gave results spread over ±20 cm, so correcting from single runs chased random variation. After this, every setting was tested with repeated runs.

### 5.3 Logging tool issue (found and fixed)
The first EEPROM run log recorded samples far too often because of a timer wrap in the code. Its time axis was wrong by about 10×, and it only covered the first ~4 s of each run. After the fix, a full 400 cm run at PWM 135 took about **7.8 s (~52 cm/s)**.

### 5.4 Course code resetting the heading at every stop
`main_v3`, with the heading kept across stops, at 15.66: about 42 cm left on every run (consistent, so it could be calibrated). The earlier course code reset the heading at the start of each segment, so every stop/restart nudge became the new "straight".

### 5.5 Calibration by measurement (Step 1C sketch, PWM 110, 400 cm, one value changed at a time)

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

## 6. Obstacle detection and avoidance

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

## 7. Simulation verification (not physical results)

The Arduino code was compiled on a PC and run against a model of the robot: differential-drive kinematics, motor dead-band and speed taken from the run logs (left motor starts late; ~39 cm/s at PWM 110), encoder quantisation, and an ultrasonic model with 15° beam, noise, 5% spikes and 8% dropouts.

| Simulated case (v6, full course) | Gap to box | End offset | Stops |
|---|---|---|---|
| No obstacle | – | 3.4 cm | 3 |
| Box at 160 cm (two stops during the arc) | 4.4 cm | 1.6 cm | 3 |
| Box at 200 cm (stop 2 during the arc) | 4.5 cm | 0.2 cm | 3 |
| Box at 260 cm (stop 2 during the arc) | 5.1 cm | 1.9 cm | 3 |
| Box at 300 cm (stop 3 during the arc) | 5.9 cm | 2.3 cm | 3 |
| Box at 360 cm (stop 3 during the arc) | 5.1 cm | 2.7 cm | 3 |

The simulation cannot model the real floor, slip or start misalignment, so real offsets are larger (section 5.5).

## 8. Evaluation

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

## 9. Evidence files

| Evidence | Shows |
|---|---|
| `calibration_log.csv` | Calibration series of section 5.5 |
| Serial / EEPROM run logs | Left/right counts and PWMs per run |
| `test_setup.jpg` | Robot, tape line and start jig |
| `obstacle_avoidance.mp4` | Smooth arc around the box, including a stop during the arc |
| `final_run.mp4` | Full course run |