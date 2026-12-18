# Hardware and setup

This guide describes the archived December 17 firmware in `firmware/`. Preserve a backup of the board and the calibration files before replacing any files. The board type is **NUCLEO-L476RG** with course MicroPython and the `pyb` API. The archive contains the Python application and calibration, not a board firmware image; no host compiler, frozen modules or `.mpy` files are required.

## Pins and conventions

| Device | Final firmware configuration |
| --- | --- |
| Left motor driver | PWM **PB14**, TIM15 CH1; direction **PC10**; active-high enable **PC6** |
| Right motor driver | PWM **PB3**, TIM2 CH2; direction **PC11**; active-high enable **PC7** |
| PWM | 20 kHz; command voltage limited to ±3 V, converted to duty using a nominal 7.65 V reference. This reference is not a live battery measurement. |
| Left encoder | TIM1 CH1 **PA8**, CH2 **PA9**; software polarity −1 |
| Right encoder | TIM3 CH1 **PB4**, CH2 **PB5**; software polarity +1 |
| Encoder scale | 1,440 decoded counts per wheel revolution; the odometry wheel radius is 35 mm |
| BNO055 | Address `0x28`, board-defined `I2C(2)`, 100 kHz, IMUPLUS; heading sign −1, yaw-rate sign +1. Follow the I2C2 pin mapping of the installed course build. |
| Wall contact | **PC12**, pull-up, active low; interrupt/debounce and polled contact handling |
| Tape array | Eight active sensor channels, printed QTR indices 3–10 in ascending order; see mapping below |
| User interface | Nucleo blue **B1** for start/stop; LED1 lights after a short or full report is saved |

| QTR channel | 3 | 4 | 5 | 6 | 7 | 8 | 9 | 10 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| ADC pin | PC2 | PC3 | PC4 | PA0 | PA1 | PA4 | PA6 | PA7 |
| Lateral position (mm; left positive) | 16 | 12 | 8 | 4 | 0 | −4 | −8 | −12 |

Negative wheel requests drive forward with the archived signs. Map X increases east and Y north; heading is counterclockwise positive with 0° east. At start, the current heading reading is referenced to +X, so placement matters. The onboard code refers to its local pose as “GPS”; it uses encoder and IMU dead reckoning.

## Calibration and first run

1. Transfer the files from `firmware/` to the root of an existing Romi MicroPython volume. Keep `boot.py` and `main.py` at that root. Save any previous `RUN_REPORT.TXT` to your computer before the next start. Copy only this snapshot, including its two JSON files.
2. Keep Romi still during boot. `imu_calibration.json` stores a 22-byte BNO055 profile with its mode and axis mapping. The archived profile is for this setup; if it is missing or incompatible, the code attempts calibration before its startup-ready message. Use appropriate gyro and accelerometer calibration if moving the IMU to another chassis. The heading sign used by the run is set in `main.py`; the profile's metadata does not override that software sign.
3. `line_calibration.json` stores black and white ADC levels for the eight configured channels. Recalibrate if the sensor array, height, or surface changes. Do not substitute calibration from a different channel order.
4. With the wheels raised, confirm the startup-ready message and that the wheels stay disabled until a fresh B1 press and release. Briefly check direction and that B1 can stop the run. Keep the robot supervised on the track.
5. For a track trial, set `TEST_SEGMENT = "full"` (the archived default), place Romi at CP0 (100, 800) mm facing +X, keep the wall switch released, and press/release B1 once. Other source modes are `cp2`, `cage`, `launch_to_cage`, and `cp4`; treat any edits as separate local test copies.
6. After the run, allow the report to save before power-down, then copy `RUN_REPORT.TXT` off Romi. The earlier saved report is kept on boot until a new B1 start. The log records internal milestones, which are separate from scored video crossings.

## Known hardware result

The [saved practice report](docs/evidence/run-report.txt) records a completed CP4 circle, followed by an allocation failure while importing `taskturn` from `_attach_motion()`. Both drivers are stopped at the handoff. The return pivot, gap pickup, slalom and reverse finish are not validated by that report. Test any future changes to the reverse finish on open floor before testing near the track edge.
