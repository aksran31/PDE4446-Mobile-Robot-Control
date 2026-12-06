# Testing and Evaluation Log

This section records the physical testing and evaluation of the differential-drive robot. Results should be based on actual observations during testing. Expected or estimated values must not be presented as measured results.

## 1. Test environment

| Parameter | Recorded details |
|---|---|
| Date | To be completed |
| Chassis / controller | To be confirmed |
| Battery condition | To be completed |
| Floor surface | To be completed |
| Sensor mounting position | To be completed |
| Cone position and distance | To be completed |
| Team members present | To be completed |

## 2. Test cases

| ID | Test | Procedure | Expected result | Actual result / evidence | Pass? |
|---|---|---|---|---|---|
| T01 | Left motor | Raise the robot's wheels and test the left motor in forward and reverse directions | Left wheel responds correctly to the motor commands | To be completed | |
| T02 | Right motor | Raise the robot's wheels and test the right motor in forward and reverse directions | Right wheel responds correctly to the motor commands | To be completed | |
| T03 | Encoder operation | Rotate each wheel separately and observe the encoder counters | The corresponding encoder counter increases when its wheel rotates | To be completed | |
| T04 | Straight-line movement | Run the robot on a clear, level surface | Robot travels reasonably straight without significant deviation | To be completed | |
| T05 | Scheduled stops | Run the robot without an obstacle and observe the timed driving sequence | Robot completes three 3-second driving periods, each followed by a 1-second stop | To be completed | |
| T06 | Ultrasonic sensor | Place a cone at several measured distances and compare the readings | Sensor provides valid and reasonably consistent distance readings within its operating range | To be completed | |
| T07 | Slow-speed response | Move the cone into the sensor's detection range while the robot is moving | Robot switches to slow mode at approximately 35 cm and returns to normal mode when the distance reaches approximately 45 cm | To be completed | |
| T08 | Obstacle avoidance | Place a cone in the robot's route and observe its response | Robot detects a close obstacle and attempts the programmed avoidance manoeuvre | To be completed | |
| T09 | Return to original direction | Observe the robot after completing the avoidance manoeuvre | Robot turns back towards its original direction and continues moving | To be completed | |
| T10 | LED indication | Observe the LEDs during normal movement, slow movement, avoidance and stopping | Green indicates normal movement, yellow indicates slow movement / deceleration / avoidance, and red indicates stopping | To be completed | |
| T11 | Final distance-based movement | Allow the robot to complete the three timed driving periods and continue into the final movement phase | Robot continues until the programmed course-distance target is reached | To be completed | |
| T12 | Integrated run | Run the complete programme and repeat the test | Robot completes the sequence consistently, including stopping and obstacle response | To be completed | |

## 3. Results and improvements

### Test run 1

- **Observation:** Record what the robot actually did during the first complete test.
- **Problem identified:** Describe any unexpected movement, incorrect sensor reading, stopping issue or obstacle response.
- **Change made:** Record any adjustments made to the code, motor calibration, sensor position or hardware.

### Test run 2

- **Observation:** Record how the robot behaved after the first set of changes.
- **Problem identified:** Identify any remaining issues or new problems.
- **Change made:** Record any further modifications made before the final test.

### Final test run

- **Observation:** Describe the robot's overall performance during the final test.
- **Problem identified:** Record any issues that remained.
- **Change made:** Record the final adjustments, if any.

## 4. Final evaluation

### What worked

- Record which functions operated successfully during physical testing.
- Describe the motor and encoder response.
- Record whether the scheduled stops and LED indications worked correctly.
- Describe the ultrasonic sensor's performance and obstacle response.

### What did not work as expected

- Record any inaccurate sensor readings or inconsistent obstacle detection.
- Describe any deviation from the intended straight-line movement.
- Record any difficulties completing the avoidance manoeuvre or returning to the original route.

### Remaining limitations

- Describe any limitations observed during testing, such as sensitivity to cone position, sensor readings, floor conditions or motor differences.
- Identify any behaviours that could not be reliably demonstrated.

### Evidence files

Store photographs and videos of the physical tests in `assets/images/`.

| Evidence | What it should demonstrate |
|---|---|
| `test_setup.jpg` | Complete physical robot and test environment |
| `motor_test.jpg` | Motor testing setup |
| `sensor_test.jpg` | Ultrasonic sensor facing the cone |
| `normal_movement.jpg` | Robot during normal operation |
| `obstacle_avoidance.jpg` | Robot performing the avoidance manoeuvre |
| `scheduled_stop.jpg` | Robot during a scheduled stop |
| `final_test.jpg` | Robot during the final integrated test |

Replace the suggested filenames with the actual filenames used in the repository.
