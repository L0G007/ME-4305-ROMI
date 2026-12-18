<img width="2350" height="2331" alt="IMG_6584" src="https://github.com/user-attachments/assets/068661d9-72c5-429c-b5ef-0cfeb009bfea" />


# Romi autonomous track robot · ME 4305

**Portfolio:** [ME 4305 project page](https://l0g007.github.io/me4305-romi/)

Logan Ribarich and Arina Vetrova built a differential-drive robot for the ME 4305 final course. It combines wheel encoder and IMU dead reckoning with tape sensing and a physical wall switch. The official run reached the first crossing of CP4A, as reported by the team. The three practice recordings reached the second CP4A crossing. A saved hardware report shows a completed circle and a memory allocation error while loading the next pivot. CP5–CP8 are programmed; this release has no demonstrated full course finish.

## Run the archived firmware

1. Use the Romi wiring and an STM32 NUCLEO-L476RG running the course MicroPython build. See [hardware, calibration, and bench checks](HARDWARE.md). The firmware uses on-board Python source imports.
2. Back up the Romi drive and any existing run report. Copy the **contents** of [`firmware/`](firmware/) to the drive root. Keep the two calibration JSON files with this robot, eject the drive, and reset with wheels raised.
3. Wait for `Track startup ready`. For a supervised track run, place Romi at CP0, at (100, 800) mm facing +X. Press and release the blue **B1** button. Hold B1 briefly during a run to request a stop. Save `RUN_REPORT.TXT` before starting again; a new run overwrites it.

## Where to look

| Area | Files |
| --- | --- |
| Boot, task scheduling, and route | [`main.py`](firmware/main.py), [`cotask.py`](firmware/cotask.py), [`GPS.py`](firmware/GPS.py), [`share.py`](firmware/share.py) |
| Steering, wall recovery, and ordered circle gates | [`taskIMU.py`](firmware/taskIMU.py), [`tasktape.py`](firmware/tasktape.py), [`taskturn.py`](firmware/taskturn.py), [`taskstraight.py`](firmware/taskstraight.py), [`straight_motion.py`](firmware/straight_motion.py), [`course_return.py`](firmware/course_return.py) |
| Inner wheel loop and feedback | [`taskmotor.py`](firmware/taskmotor.py), [`ClosedLoop.py`](firmware/ClosedLoop.py), [`observer.py`](firmware/observer.py) |
| Static portfolio and original evidence | [`docs/`](docs/), [hardware log](docs/evidence/run-report.txt), [practice timing data](docs/evidence/checkpoint-times.csv) |
| Run entry and publishing | [Spreadsheet instructions](trials/SHEET_ENTRY.md), [Publishing checklist](PUBLISH.md) |

Release contents: **28 unmodified firmware and configuration files** from the team's final Thursday archive. [Firmware hashes](FIRMWARE_SHA256.txt) identify the snapshot. This is the full-course program as archived, including the known CP4 exit limitation.
