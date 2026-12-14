# Testing and Evaluation

Tests of the final program `src/main/final_main.ino` (**v6.8**) and the versions before it. Design: [system-design.md](system-design.md). Combined report: [technical-report.md](technical-report.md).

All results in this part are **physical observations and measurements** on the robot, except the **simulation** results in section 8, which are labelled as such: they were used to check logic and timing before floor tests, not as evidence of real performance. Where a result was observed but not measured with a tape, the table says so.

## 1. Test environment

| Parameter | 12–13 December | 14 December (final) |
|---|---|---|
| Floor | Tiled floor with tile joints | Textured vinyl floor tiles with seams; more grip than the first floor |
| Route | Tape line; 400 cm calibration runs, 446.8 cm course | 360 cm straight line along a floor tile seam, start and finish marked with tape |
| Battery | Replaced with new batteries on 13 Dec (about 02:30) | New batteries |
| Obstacle | 10 × 10 × 12 cm box | 10 × 10 × 12 cm box, placed anywhere along the route |
| Measurement | Tape measure: sideways offset of the robot centre at the end | Tape measure / phone measuring app; offsets from the seam; test videos analysed frame by frame |
| Robot | Pololu TI-RSLK MAX, Arduino Uno, HC-SR04, 3 LEDs (unchanged) | Same |

## 2. Test cases

| ID | Test | Expected | Result | Status |
|---|---|---|---|---|
| T01 | Left motor (wheels raised) | Left wheel turns forward | Self-test: left 423 ticks, right 0 | Pass |
| T02 | Right motor (wheels raised) | Right wheel turns forward | Self-test: right 433 ticks, left 0 | Pass |
| T03 | Encoders | Each counts only its own wheel | See T01/T02; motors matched within ~2% | Pass |
| T04 | Straight line, 360 cm, no obstacle | Ends on the line | v6 at PWM 110: slow right curve, **20.4 cm right** → drift correction (v6.2). v6.3: start and end close to the line, path wandered 1–3 cm → line hold (v6.4). v6.7 (faster): slightly less straight | Improved (drift correction + line hold) |
| T05 | Scheduled stops | 3 × 1 s stops after every 3 s of driving | Observed working in full runs; smooth slow-down and restart from v6.2 | Pass (observed) |
| T06 | Ultrasonic readings | Consistent distance to the obstacle | False short readings caused early avoidance (section 6) | Fixed (40 ms pings, 3-reading confirmation) |
| T07 | Slow mode | Visibly slower near the obstacle | v6.7: slow-down not visible (only ~15 cm long) → v6.8 starts it at 95 cm | Improved in v6.8 |
| T08 | Obstacle avoidance | Passes the box with ≥ 4 cm gap | Avoided the box on the robot (v5, v6, later versions); simulation of v6.8: 4.7–8.7 cm gap at 14 positions | Pass (observed) |
| T09 | Return to path | Back on the original line | 14 Dec, v6: came back to the line, then ended up a few cm right and drifted slowly → line hold and a double-count fix (v6.4) | Improved in v6.4 |
| T10 | LEDs | Colour matches the mode | Green while driving, yellow when slowing or avoiding, red at the start, the stops and the finish | Pass (observed) |
| T11 | Final distance | Stops at the 360 cm finish mark | `COURSE_DISTANCE_CM` tuned on the floor 360 → 365 → 368 | Pass (tuned) |
| T12 | Stop during the avoidance | Stops where it is for 1 s, then continues the curve | Implemented; verified in simulation (box at 200–260 cm) | Verified in simulation |
| T13 | Smooth motion | No jerks at start, stops or speed changes | Team observation after v6.2 / v6.3: smooth; hard launch and twitching removed | Pass (observed) |
| T14 | Course time (bonus) | As short as possible; target ~16 s from switch-on | Simulation: 15.6 s without obstacle, 16.0–17.1 s with it | Simulation estimate |

## 3. Encoder calibration (before 12 December)

| Test | Result |
|---|---|
| Robot pushed 100 cm by hand (Stage 4) | Left 1532, right 1573 ticks → 15.30 / 15.69 ticks/cm |
| 50 cm drive (Stage 6) | Left 765, right 784 ticks → 50.00 / 49.97 cm |

**Finding:** the 50 cm test uses the same encoders to measure the distance, so it always agrees with itself. It cannot show a left/right **ratio** error, and a hand push that is not perfectly straight distorts the ratio. These values caused the curved paths in section 4.

## 4. Straight line with the original controller (KP 2.85, KI 0.04, integral decay 0.97)

| Run | LEFT_TICKS_PER_CM | Observation |
|---|---|---|
| 1 | 15.30 | Straight at first, ~42 cm **left** after 250 cm (stopped by hand) |
| 2 | 15.59 | 17 cm **right** after 400 cm |
| 3 | 15.5433 | S-shaped path; ended ~3 cm off |
| 4–8 | 15.5433 | Every run different (one about 64 cm right, best about 2 cm) |

**Run log analysis:** the left−right difference settled at a constant +2.4 to +2.7 cm and never returned to zero: the decaying integral could not build up ([system-design.md](system-design.md), section 4.1). The log also showed the left motor barely moving at PWM 68 from standstill while the right moved at PWM 34.

**Changes:** integral decay removed, KI 0.04 → 2.0, never slow below PWM 80.

## 5. Straight line with the working integral (13 December)

### 5.1 Result of the integral fix
Run logs showed the left−right difference within −0.1 to +0.3 cm for a whole 400 cm run. The controller now holds what the encoders consider straight; any remaining curve is a calibration effect or something the encoders cannot sense.

### 5.2 Single-run corrections (not reliable)
At 15.5899 the same setting gave 35, 52 and 14 cm left. Correcting from single runs chased random variation, so from here every setting was tested with repeated runs.

### 5.3 Logging tool issue (found and fixed)
The first EEPROM run log recorded samples far too often because of a timer wrap in the code; its time axis was wrong by about 10×. After the fix, a full 400 cm run at PWM 135 took about 7.8 s (~52 cm/s).

### 5.4 Heading reset at every stop
With the heading kept across stops, the result became consistent (about 42 cm left on every run at 15.66), so it could be calibrated. The earlier course code made every stop/restart nudge the new "straight".

### 5.5 Calibration by measurement (Step 1C, PWM 110, 400 cm, one value changed at a time)

Only the **left** value was calibrated. The robot was drifting to the **left** in the first runs (section 4, section 5.2), so the right value (15.69 ticks/cm from the 100 cm push) was kept as the fixed reference and the left value was adjusted. The controller only uses the left/right **ratio**, so changing one wheel is enough to correct it.

| LEFT_TICKS_PER_CM | Left trim | End offset (cm) |
|---|---|---|
| 15.40 | 7 | 39 R |
| 15.55 | 7 | 35 R |
| 15.70 | 7 | 1 R, 14 R, 14 R, 8 R (mean 9 R) |
| 15.70 | 2 | 14 R |
| 15.705 | 2 | 19 R |
| 15.71 | 2 | 12 R |
| 15.73 / 15.75 | 2 | about 23 R (approximate) |

**Findings:** 15.40 → 15.70 moved the end point from 39 cm to about 9 cm right; above 15.70 the result no longer changed consistently. 15.70 (left) vs 15.69 (right) was kept: nearly equal values match the identical hardware on both sides. The remaining offset did not respond to the encoder ratio, which pointed at effects the encoders cannot see (start alignment, wheel/floor contact). This was solved on 14 December with the drift correction (section 7).

## 6. Obstacle detection and avoidance (12–13 December)

| Version | Observation | Cause | Change |
|---|---|---|---|
| v3 | Started avoiding early, hit the box while returning | One false reading set the plan | Confirm the obstacle from several readings |
| v4 (simulation) | A 12 cm spike triggered avoidance while the box was 61 cm away | Ultrasonic pinged every loop (ghost echoes) | 40 ms ping interval; 3 agreeing readings; median |
| v4 | Heading ~7° off after avoiding | Avoidance assumed a straight start | Start from the measured heading; keep the integral |
| v4 | Stopped ~14 cm short after avoiding | Curved path counted as forward progress | Count only forward distance |
| v5 | Turn–stop–turn path replaced | Requirement: smooth path | Closed-loop arc profile with feed-forward |
| v5 (robot) | Avoided the box and continued | — | — |
| v6 | 3 s timer must include the avoidance | Requirement | Stop can happen inside the curve; global stop counter |

## 7. Development on the final floor (14 December)

The route changed to 360 cm on a new floor. Each row is a physical observation, the cause that was found, and the change made.

| Version | Observation on the robot | Cause | Change |
|---|---|---|---|
| v6 (360 cm, PWM 110) | With the box: avoided it and came back to the line, then ended up a few cm right and kept drifting slowly right | Heading-only return leaves a sideways offset; plus an unseen slow curve | Led to line hold and drift correction below |
| v6, no box | **Slow curve to the right along the whole run, 20.4 cm right at 360 cm** | Wheels/floor make a curve the encoders cannot see (the counts say straight) | **v6.2:** drift correction (`RIGHT_DRIFT_CM = 20.4`) |
| v6 | Robot jumps to full speed at the start; possible slip | Hard launch from standstill | **v6.2:** soft start; smooth slow-down before every stop, also inside the avoidance |
| Alternative rewrite (position-tracking controller, not kept) | Video analysis (section 7.1): ~6 cm shift right in the first ~1.5 m, then parallel to the seam. A later version oscillated left and right | Hard launch; tuning of the new controller | Rewrite dropped; the team returned to the proven v6 and added the ideas step by step |
| v6.2 | Team: runs smooth and straight | — | — |
| v6.3 | Remaining small jerks at speed changes; twitching | Speed jumps between modes; PID running every 1–2 ms | Speed slew limit; steering at 100 Hz with a per-update PWM limit |
| v6.3 | Start and end close to the line, but the path wandered 1–3 cm | Small heading knocks leave the robot parallel to the line | **v6.4:** line hold; fix for the drift term counted twice after the obstacle |
| v6.3 / v6.4 | Robot stopped a few cm short of the finish | Encoder distance vs real distance; coasting | `COURSE_DISTANCE_CM` 360 → 365 → 368 |
| v6.5 / v6.6 | Faster course wanted (bonus) | 12 s of the run is fixed by the stops | `BASE_SPEED` 110 → 120; start delay 5 → 2 s; soft start 1.0 → 0.8 s |
| v6.7 | Team: **no visible change in speed**, straightness slightly worse | The catch-up holds the robot to the planned stops, so the straight speed barely changed; slow mode was only ~15 cm long; drift was calibrated at PWM 110 | **v6.8:** slow mode from 95 cm (visible ~40 cm slow stretch); spacing kept at 105 cm (112 cm put the 3rd stop at 351–365 cm in simulation) |

### 7.1 Video analysis (alternative rewrite, 14 December)

The robot's centre was measured against the floor seam in 14 video frames, using the robot's width (14 cm) as the scale:

| Video time | 6.5 s | 8 s | 9.5 s | 11 s | 12.5 s | 14 s | 17–26 s |
|---|---|---|---|---|---|---|---|
| Robot centre from the seam | ~6 cm | 5 | 4 | 3 | 2.5 | 1.4 | ~0, steady |

The shift happened at the start, not as a slow curve, which pointed at the launch. This led to the soft start that was later added to v6.

## 8. Simulation verification (not physical results)

The Arduino code was compiled on a PC and run against a model: differential-drive kinematics, motors matched to the logs (left motor starts late; ~39 cm/s at PWM 110), encoder quantisation, an ultrasonic model with beam width, noise, spikes and dropouts, and a hidden wheel mismatch that makes the robot curve about 20 cm right (like the real robot). Times include the 2 s start delay.

### 8.1 Final code (v6.8), obstacle at different positions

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

### 8.2 Effect of the individual changes

| Check | Before | After |
|---|---|---|
| Drift correction, robot curving ~20 cm right (v6.2) | 22.9 cm off at the end | 1.3 cm |
| Sudden wheel-PWM jumps > 15 per run (v6.3) | ~37,000 | 0 (largest step 14) |
| Largest sideways wander along the path, no box (v6.4) | 1.4 cm | 0.6 cm |
| 3rd stop with a battery 10% / 20% stronger (catch-up ease-off) | 365 cm / only 2 stops | 337 cm / 354 cm |

The simulation cannot model the real floor, wheel slip or start misalignment, so real offsets are larger. It was used to find logic errors (for example the drift term counted twice after the obstacle) before floor testing.

## 9. Evaluation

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

## 10. Evidence files

| Evidence | Shows |
|---|---|
| [calibration_log.csv](calibration_log.csv) | All straight-line calibration runs (Part C) |
| `src/Testing Stages/` result images | Ticks-per-cm test, 90° turn test, 50 cm straight-line test |
| `assets/images/` | The robot and test setup |
| `assets/diagrams/avoidance_path.png` | Planned avoidance path of the final code |
| Test videos (team recordings) | Full runs; frame analysis in section 7.1 |


## 11. Calibration record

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
