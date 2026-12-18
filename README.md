# WHEELSON | ME 4305 Romi Course Robot

**Team:** Logan Ribarich and Arina Vetrova  
**Start Here:** [ME 4305 Project Page](https://l0g007.github.io/ME-4305-ROMI/index.html) · [Diagrams and Evidence](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html) · [Demonstration Videos](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#demonstration-videos)

WHEELSON built an untethered Romi for the ME 4305 final course. It follows tape with an infrared array, estimates its position from wheel encoders and IMU heading, and uses a physical bumper to detect the garage wall. The course coordinator assigns one maneuver at a time, while two velocity controllers regulate the wheels.

## Demonstration Videos

[Watch all four runs on the portfolio](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#demonstration-videos) or open the MP4s below. Use **View raw** or **Download raw file** if GitHub only displays file details.

| Recording | What to Watch For | MP4 in This Repository |
| --- | --- | --- |
| [Official Run](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#official-run) | Scored attempt: garage recovery and the first CP4A crossing. | [WHEELSON_OfficialRUN.mp4](https://github.com/L0G007/ME-4305-ROMI/blob/main/WHEELSON_OfficialRUN.mp4) |
| [Practice Run 1](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#practice-run-1) | First CP4A to CP4D: 1:24 to 1:52 (28 s). | [WHEELSON_1.mp4](https://github.com/L0G007/ME-4305-ROMI/blob/main/WHEELSON_1.mp4) |
| [Practice Run 2](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#practice-run-2) | First CP4A to CP4D: 1:31 to 1:58 (27 s). | [WHEELSON_2.mp4](https://github.com/L0G007/ME-4305-ROMI/blob/main/WHEELSON_2.mp4) |
| [Practice Run 3](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#practice-run-3) | First CP4A to CP4D: 1:32 to 2:00 (28 s). | [WHEELSON_3.mp4](https://github.com/L0G007/ME-4305-ROMI/blob/main/WHEELSON_3.mp4) |

Practice times start at first motion. The three practice runs missed the cup and reached CP4A a second time. CP5–CP8 were not recorded. [Compare the checkpoint times](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#video-checkpoint-timings).

## Course Strategy

Romi launches at CP0, **(100, 800) mm facing +X**, changes tape lanes, and stops at CP2. It enters the garage, uses bumper contact to trigger a stop, backs away, and turns toward the exit. The next phase attempts the cup maneuver, passes CP3, and approaches CP4A. The circle counts CP4B, CP4C, and CP4D in order before accepting the return to CP4A; this prevents early tape reacquisition from being counted as a completed lap. The programmed return then pivots out of the circle, reacquires tape across a gap, follows the slalom, and finishes in reverse near CP8.

## What the Runs Showed

The spread in first-pass CP4A–CP4D times was **one second**. That short interval measures only part of the circle; it is not the full lap time.

| Practice Run | First CP4A | First CP4D | CP4A to CP4D |
| --- | ---: | ---: | ---: |
| 1 | 1:24 | 1:52 | 28 s |
| 2 | 1:31 | 1:58 | 27 s |
| 3 | 1:32 | 2:00 | 28 s |

The [onboard practice report](docs/evidence/run-report.txt) records **all three intermediate circle gates** and **1,176 mm of estimated wheel travel** at the last distance update. It logged the row 16 handoff at **127.86 s on the firmware clock**, then a **136-byte `MemoryError`** while importing `TaskTurn` in `_attach_motion()`. The last nonzero command was in row 15, during the circle. The log therefore shows a completed lap followed by a controller load failure before the exit pivot started. **The supplied records do not establish a CP5–CP8 run or a full course finish.** The firmware clock and the practice video clock use different starting events.

## How the Firmware Is Organized

| Layer | Responsibility | Entry Points |
| --- | --- | --- |
| Startup and supervision | Initialize hardware and calibration, wait for a fresh B1 press and release, and load the next motion phase with the wheel drivers stopped. | [`boot.py`](firmware/boot.py), [`main.py`](firmware/main.py) |
| Scheduling and task ownership | Service the left and right wheels as a pair. Run the bumper poll at a nominal 10 ms and stagger pose and steering at nominal 20 ms. `SharedData` allows one active motion behavior to issue wheel requests. These periods are release targets. | [`cotask.py`](firmware/cotask.py), [`share.py`](firmware/share.py), [Task Diagram](docs/evidence/figures/task-diagram.svg) |
| Pose and course coordination | `GPS.py` is local dead reckoning from wheel displacement and BNO055 heading. It advances the route only when the motion result meets its acceptance checks. The circle and return are loaded as a later phase. | [`GPS.py`](firmware/GPS.py), [`course_return.py`](firmware/course_return.py) |
| Tape, turn, and straight motion | Use the tape centroid for lane capture and tracking, yaw and heading for turns, and the pose estimate for straight drive and endpoint checks. Behaviors issue left and right velocity setpoints. | [`taskIMU.py`](firmware/taskIMU.py), [`tasktape.py`](firmware/tasktape.py), [`taskturn.py`](firmware/taskturn.py), [`taskstraight.py`](firmware/taskstraight.py), [`straight_motion.py`](firmware/straight_motion.py) |
| Bumper and user inputs | `SwitchDriver._callback()` queues PC12 bumper edges. `poll_wall()` calls `TaskWall.update()` and checks the blue B1 user button while the robot is running. | [`SwitchDriver.py`](firmware/SwitchDriver.py), [`taskwall.py`](firmware/taskwall.py), [`main.py`](firmware/main.py) |
| Wheel feedback and actuation | Sample the quadrature encoders, filter speed or use an observer estimate, then apply PI control with anti-windup and voltage limits. The motor driver converts the signed request to PWM and direction. | [`EncoderDriver.py`](firmware/EncoderDriver.py), [`observer.py`](firmware/observer.py), [`taskmotor.py`](firmware/taskmotor.py), [`ClosedLoop.py`](firmware/ClosedLoop.py), [`MotorDriver.py`](firmware/MotorDriver.py) |
| Run records | Save lightweight start, handoff, and stop markers, then append the final result and available diagnostics. | [`runmark.py`](firmware/runmark.py), [`runresult.py`](firmware/runresult.py) |

## Install and Run on Romi

**Hardware:** STM32 **NUCLEO-L476RG** running the course MicroPython build, Shoe of Brian carrier board, external **BNO055**, two quadrature encoders, two driven wheels, eight active analog QTR channels (3–10), and the bumper on active-low **PC12**. See [`HARDWARE.md`](HARDWARE.md) for wiring, polarity, and calibration details. Motor commands are capped at **±3.0 V**, using **7.65 V** as the nominal voltage reference for duty conversion.

1. Support the chassis with its wheels clear. Back up the MicroPython volume, its calibrations, and any `RUN_REPORT.TXT` before replacing files.
2. Copy the **contents** of [`firmware/`](firmware/) to the volume root, so `boot.py` and `main.py` are at the top level. Use `imu_calibration.json` and `line_calibration.json` that match the robot and sensor ordering. Eject the volume, reset, and keep Romi still during initialization.
3. Wait for `Track startup ready`. Check that the drivers stay idle before B1 and verify wheel direction and the operator stop with the wheels raised. For a supervised track trial, reset, place Romi at CP0 facing +X with the bumper released, and press and release B1. The archive defaults to `TEST_SEGMENT = "full"`.
4. To request a stop, hold B1 during motion. After shutdown, LED1 indicates that a report was saved, including when the run ended in an error. Copy `RUN_REPORT.TXT` off the board before starting again; the next start overwrites it.

## Evidence and Release Files

- [Evidence Source Index](docs/evidence/README.md): board log, three practice timing records, historical Lab 0x09 profiler snapshot, and the script that extracts the report results.
- [Editable Draw.io Diagrams](docs/evidence/diagram-source/Romi_Final_Diagrams.drawio): task and state diagrams with callable names that match the firmware.
- [Firmware SHA-256 Manifest](FIRMWARE_SHA256.txt): hashes of the **28 archived firmware and configuration files**.
- [Checkpoint Times](docs/evidence/checkpoint-times.csv): the three recorded trials, cup outcomes and video links.

To reproduce the evidence summary on a computer with Python 3, run from the repository root:

```sh
python3 docs/evidence/audit_run.py
```

Compare the result with [`audit_run_output.txt`](docs/evidence/audit_run_output.txt). The script reads the archived evidence files and does not require Romi hardware.
