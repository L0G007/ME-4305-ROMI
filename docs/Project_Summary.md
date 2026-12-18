---
title: "Romi Autonomous Course Navigation"
subtitle: "Engineering Memorandum and Verification Evidence"
author: "WHEELSON · Logan Ribarich and Arina Vetrova"
date: "December 18, 2026"
geometry: margin=0.78in
fontsize: 10pt
mainfont: "DejaVu Serif"
sansfont: "DejaVu Sans"
monofont: "DejaVu Sans Mono"
colorlinks: true
---

**To:** ME 4305 term project reviewers  
**Subject:** Final control architecture, course strategy, and validation of the full-route firmware  
**Configuration:** Final Thursday source archive, `TEST_SEGMENT = "full"`

[Official run and three practice videos](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#demonstration-videos) · [Checkpoint times](https://l0g007.github.io/ME-4305-ROMI/evidence/index.html#video-checkpoint-timings)

## Executive Findings

Romi was designed to run the marked course untethered from CP0 to CP8. The controller uses infrared tape steering, estimates position from wheel encoders and IMU heading, and uses a bumper event to detect the garage wall. The reported official run reached the first crossing of CP4A. The three practice recordings reached the second crossing of CP4A. A separate on-board practice log records all three intermediate circle gates and a completed lap, then a 136-byte allocation failure while importing the next pivot controller. **The saved run verifies the circle and the attempted handoff. The pivot, slalom, and finish remain unverified.**

The key architecture decision was to let GPS manage the route without making it the continuous steering controller. GPS posts one maneuver request; the active behavior computes the left and right velocity references; each wheel's PI loop drives its own motor. Tape, estimated position, heading and wall contact each answer a different transition question. This division also gave the team a practical way to distinguish a steering problem from a controller that never loaded.

| Finding | Recorded evidence | Limit of the claim |
|---|---|---|
| Official Progress | First CP4A crossing, team-reported demonstration | No second crossing or official checkpoint time is claimed here. |
| Repeatable Practice Progress | Three trial videos through the second CP4A crossing; first CP4A to CP4D took 28, 27 and 28 s | The measured section ends at CP4D. Those times do not represent full laps or finishes. |
| Circle Execution and Stop | Run report: 3/3 gates, 1,176 mm estimated wheel travel; row 16 handoff at 127.86 s | The firmware clock differs from the video clock. The next turn never started. |
| Full-Course Result | No supported CP8 finish in the supplied records | No adjusted finish time or speed result is reported. |

# Project and Strategy

## Course Objective and Transition Criteria

The robot starts at map **(100, 800) mm** facing **+X**. The route is a table of behavior types and parameters, with CP coordinates as targets rather than timing delays. Rows are one-based in the report; `gps.index` is zero-based in code.

| Route rows | Maneuver and decision to move on |
|---|---|
| 1 · CP0–CP2 | Hold launch heading to the mapped departure gate at (400, 800) mm. At the gate require tape, steer toward the lane at Y = 600 mm, and confirm capture with heading and tape readings. The tape task must confirm CP1 before braking and checking the CP2 endpoint. |
| 2–5 · Garage | Pivot toward the garage entry, drive toward a point short of it, then pivot to aim at the wall. Approach at up to 2.0 rad/s with a 400 mm travel bound. PC12 bumper contact triggers brake, reverse 50 mm, and a relative +90° turn. An unexpected contact or a failure to contact within the programmed approach halts the run. |
| 6–14 · Cup and CP4A approach | Reorient toward the garage exit gate, drive to it, and align east. Command 300 mm forward and 300 mm reverse, then turn and drive toward CP3 before approaching CP4A westbound. The forward distance is chassis travel for the cup maneuver; there is no sensor confirming cup displacement. The practice records report the cup was missed. |
| 15 · CP4 circle | Enter near CP4A heading west. While on tape, accept B, C and D in order using the expected position and heading at each gate. Require at least 1.08 m estimated wheel travel before braking on the return to A. Verify the stopped pose before completing the row. |
| 16–21 · Programmed return | Pivot toward CP5, travel straight through the tape gap and confirm tape before following the slalom to CP6. Pivot toward CP7, drive there, then turn away from the finish point and reverse to (125, 775) mm. The move is capped at 2.5 rad/s and guarded by an inside-edge pose limit. None of these rows was confirmed in the archived run. |

The first lane change uses a projected position gate. The controller switches from the departure bias to turning back when travel reaches the lane offset minus 160 mm. It requires three consecutive valid target observations before handing over to ordinary tape following. A capture band of ±25 mm around the target map Y, heading error of at most 0.42 rad, and evidence that the original lane was left reduce the chance of locking onto the launch tape. At CP2 an optional Y correction is allowed only after sustained target tape following and a bounded position and heading check. The conditional CP4 tape-anchor helper exists in the source, but the archived CP4A approach is a straight waypoint. We do not count that helper as an observed CP4 position correction.

The circle check prevents an early return to CP4A from being mistaken for a lap. A gate is accepted only on tape within 85 mm and within ±50° of its reference heading. At the second A, the code slows inside 110 mm and starts braking inside 70 mm if within ±18° of west. Wheel speed and drift must settle for 100 ms before GPS checks the final radius.

# Theory and Implementation

## Hardware and Firmware Interfaces

The Pololu Romi chassis carries two independently driven wheels. The Nucleo runs the same MicroPython program from boot through report saving. A connected computer is useful for transferring files and reading logs; the track run takes commands from the route table and the onboard blue user button (B1).

![Figure 1. Team WHEELSON’s Romi. The electronics stack and wiring harness connect the Nucleo to the chassis sensors and motor hardware.](evidence/figures/romi-robot.webp)

| Hardware Feature | How the Firmware Uses It |
|---|---|
| **NUCLEO-L476RG and STM32L476RG** | The Nucleo executes MicroPython and hosts the ADC inputs, I²C bus, encoder and PWM timers, and GPIO/interrupts. `boot.py` holds both driver enables and PWM outputs low. `main.py` configures the peripherals and starts the scheduler after calibration and B1. |
| **Shoe of Brian** | The carrier board routes connections and exposes the board's native USB connection for MicroPython file transfer and development diagnostics. The Shoe has no separate firmware task. This project uses an external BNO055; it does not read an optional IMU on the Shoe. See the [carrier board documentation](https://spluttflob.github.io/ME405-Support/shoe_info.html). |
| **BNO055 IMU** | `main.py` initializes `I2C(2)` at 100 kHz; the BNO055 driver uses address `0x28` in IMUPLUS mode. `IMU_calibration.py` restores a validated calibration profile or runs calibration with the wheels disabled. `GPS._sample_imu()` reads heading and yaw rate. Heading orients the map displacement and pivots; yaw rate damps steering. The run references initial heading to the launch pose. |
| **Infrared (IR) Tape Array** | `LineSensor` samples eight analog reflectance channels, QTR 3–10, on PC2, PC3, PC4, PA0, PA1, PA4, PA6 and PA7. The black/white calibration converts voltages to a tape centroid or a missing-tape indication. `TaskIMU` uses it for target-lane capture; `TaskTape` uses it in the circle, gap and slalom. |
| **Left and Right Quadrature Encoders** | `EncoderDriver` reads TIM1 (PA8/PA9) and TIM3 (PB4/PB5). Signed count deltas, corrected for timer rollover, provide speed for the wheel PI. Unwrapped counts give `Observer` and `GPS` wheel displacement for pose, gate progress and measured settling. The two hardware polarities are normalized separately. |
| **Bump Switches and PC12** | The installed bumper hardware provides the mechanical contact. This firmware registers **one** active-low GPIO input: Port C, pin 12 (PC12), with pull-up; it has no separate left/right bumper channel in the route. `SwitchDriver._callback()` enqueues the edge; `TaskWall.update()` also reads the pin level and latches contact. `poll_wall()` immediately calls `GPS.service_contact()`, which initiates recovery on the expected wall row. |
| **DC Gearmotors, Motor Drivers, and Power Distribution** | The driver board switches battery power to the two motors. `MotorDriver` drives PWM, direction and sleep/enable for each side. Left uses TIM15 CH1 at PB14, DIR PC10, nSLP PC6; right uses TIM2 CH2 at PB3, DIR PC11, nSLP PC7. Both use 20 kHz PWM. PB14 avoids the PA15 debug pull-up noted in the archived source. |
| **Battery Supply and Chassis** | The battery powers the untethered drivetrain. The code uses a nominal 7.65 V reference to turn voltage requests into duty; it does not read battery voltage live. Opposite wheel commands pivot the differential-drive chassis; equal forward commands translate it. The 35 mm wheel radius is a kinematic parameter, so slip still affects dead reckoning. |
| **Blue User Button (B1), LED1, and Onboard Filesystem** | `wait_for_b1()` gates launch; `poll_wall()` sees a held B1 during a run and raises `KeyboardInterrupt`. `runmark.py` and `runresult.py` record the run in `RUN_REPORT.TXT`. B1 is hardware read through `pyb.Switch()`; it does not have its own task. LED1 lights when a report was saved, including an error result. It does not signal a completed course. |

The [NUCLEO-L476RG reference](https://www.st.com/en/evaluation-tools/nucleo-l476rg.html) and the Shoe documentation describe the hardware platforms. The specific pin assignments and feature choices above come from this team's firmware, particularly `main.py` and `boot.py`.

## Scheduling, Ownership, and Memory

[B1 startup and the route supervisor](https://github.com/L0G007/ME-4305-ROMI/blob/main/firmware/main.py) initialize the robot and wait for a fresh debounced press and release. The task diagram distinguishes this supervisor from the periodic callbacks. The scheduling contract is:

| Service | Release target | Dispatch and interface |
|---|---|---|
| PC12 switch ISR | Enabled rising or falling edge | Writes a packed 16-bit event to a preallocated 16-element queue. Bit 4 encodes release. The ISR masks its line until the debounce service reenables it. |
| Wall and B1 poll | 10 ms | Pops the queue with interrupts temporarily masked and also reads the current PC12 level. A contact can therefore be seen even while its interrupt is masked. Calls `gps.service_contact()` in the same callback; B1 is polled here during the run. |
| Pose and GPS route | 20 ms | Uses a 1.5 ms release offset. Samples the BNO055, updates wheel-based pose, and supervises the active maneuver and its completion guards. |
| Steering dispatch | 20 ms | Uses an 11.5 ms release offset, placing it in the alternate wheel frame from pose. Calls at most one active or requested behavior per service. |
| Left and right wheel service | 10 ms shared release | Checked first when due, left then right. The left wrapper checks freshness of pose and steering before allowing nonzero requests. |

The normal cooperative scan is wall, pose, then steering. The scheduler checks deadlines and estimated slack, permits an overdue job after the motor pair under its guard, and can defer normal jobs for urgent garbage collection. The listed periods are **release targets**. The firmware defines a dispatch order and timing checks; it does not assign numerical task priorities.

The course planning diagram used independent run/done flags. The final [SharedData protocol](https://github.com/L0G007/ME-4305-ROMI/blob/main/firmware/share.py) instead permits one pending request or one active owner. GPS checks `last_started_task` so an unclaimed or wrong request cannot masquerade as completion. Behaviors release the claim on termination; GPS reads completion/error and applies its own route guards before advancing.

```python
# main.py: steer() — scheduler dispatch excerpt
name = shared.active_task or shared.requested_task
if name is not None:
    next(steering_steps[name])
last_steer_ms = ticks_ms()
```

The scheduler operates on one loaded route segment at a time. At a completed phase, `main.py` disables both motors, clears the old behavior references, removes selected module entries, collects garbage, and records the next row before importing its controllers. `gps.continue_route(...)` extends the route without resetting pose. This reduces simultaneous source/compiler allocations, but the recorded failure shows it did not eliminate memory risk at the post-circle transition. The saved report does **not** identify whether heap fragmentation, insufficient total free space, or import-time peak allocation dominated.

## Pose and Physical Measurements

The [EncoderDriver](https://github.com/L0G007/ME-4305-ROMI/blob/main/firmware/EncoderDriver.py) handles timer rollover and accumulates signed wheel counts. With 1,440 ticks per wheel revolution and a 35 mm wheel radius, the conversion is 0.00436 rad/tick or approximately 0.153 mm/tick of ideal wheel travel. Those increments describe quantization, not ground-position accuracy. Wheel slip and heading drift still affect a dead-reckoned position.

[GPS.py](https://github.com/L0G007/ME-4305-ROMI/blob/main/firmware/GPS.py) is local odometry, not a satellite receiver. It averages left/right displacement after limiting the observer's correction to ±1 mm per wheel. Forward motor speed is negative in this firmware convention, so `forward_sign = -1` makes the distance advance in the map's forward direction. At each update it uses the wrapped midpoint of the old and new IMU headings to project the distance into X and Y. When the active action is a turn, it refreshes the references without integrating translation.

```python
# GPS._update_position() — midpoint projection excerpt
travel = self.forward_sign * (wheel_m - self.previous_wheel_m)
if travel:
    midpoint = self.previous_heading + 0.5 * self._wrap_pi(heading - self.previous_heading)
    self.x_m += travel * cos(midpoint)
    self.y_m += travel * sin(midpoint)
```

## From Tape Offset to Wheel Voltage

The final bar uses eight analog QTR channels, 3–10 of the 13-position array. It maps each raw reading to a clipped weight using the channel's black and white calibration. In robust mode it rejects weak contrast, then computes the weighted centroid over a contiguous group around the strongest sensor. A peak threshold prevents white background from becoming a steering command; the selected group helps reject isolated stray readings.

In [TaskTape](https://github.com/L0G007/ME-4305-ROMI/blob/main/firmware/tasktape.py), the centroid is filtered and given a deadband. The controller damps measured yaw rate and lowers the common speed when the projected centroid offset or yaw indicates a tight bend. It clamps the differential correction and limits its change between updates. The same sign convention gives the wheel requests:

```python
# TaskTape._smooth_requests() — differential steering
self.left_data.velocity_setpoint = -speed + correction
self.right_data.velocity_setpoint = -speed - correction
```

[TaskMotor](https://github.com/L0G007/ME-4305-ROMI/blob/main/firmware/taskmotor.py) converts raw encoder velocity to rad/s and maintains a 45 ms low-pass time scale using the measured interval. It also advances a fixed 10 ms observer with wheel position and the voltage inferred from PWM. Tape mode uses filtered encoder feedback for PI because that is what the steering was tuned against; the observer still advances for navigation. Other modes can select the observer and blend toward the filtered encoder at low speeds when directional drive is enabled. If a wheel update arrives at least two nominal periods late, the code resets the observer rather than replaying the same measurement.

The wheel PI uses proportional gain 2.0 and a discrete integral gain per update of 0.027 in the default mode. Tape mode changes the latter to 0.018. The commanded voltage is limited to ±3.0 V and may be restricted to the requested direction. The 7.65 V nominal battery reference maps voltage to PWM; it is not a run battery measurement. The integrator accepts a sample only when unsaturated or when the error would unwind the saturation.

```python
# ClosedLoop.update() — saturation-aware PI excerpt
voltage = self.kp * self.error_now + self.ki * self.integral
voltage_sat = max(self.v_min, min(voltage, self.v_max))
residual = voltage_sat - voltage
if residual == 0 or residual * self.error_now > 0:
    self.integral += self.error_now
```

Straight motion closes another outer loop on remaining distance, wrapped heading error and cross-track displacement. It commands a braking lead, checks four slow samples, then verifies the stopped pose. The pivot instead integrates wrapped yaw increments in an in-place turn, uses opposite wheel requests, brakes or trims near the target, and requires heading, yaw and wheel speed to remain within tolerance for 180 ms. These separate completion rules prevent a momentary pose crossing from immediately handing off while the chassis is still moving.

## Firmware File Guide

The table covers the 28 files in the final snapshot. The files in `firmware/` are the MicroPython application and its two calibrations; the evidence tools are desktop analysis scripts.

### Startup, Scheduling, and Diagnostics

| File | Responsibility in the Archived Build |
|---|---|
| `boot.py` | Drives the two PWM and nSLP pins low before the application initializes them. |
| `main.py` | Selects the route, wires hardware and tasks, checks the B1 start/stop, registers callbacks, loads controllers at stopped handoffs, and invokes the report writers. |
| `cotask.py` | Services the 10 ms wheel pair, dispatches other jobs by deadline and available slack, records timing counters, and schedules garbage collection. |
| `share.py` | Defines `SharedData`: pose, bumper flags, one requested behavior, its arguments, and exclusive ownership/acknowledgment. |
| `runmark.py` | Writes and syncs small start, handoff, and stop markers so the on-board file can retain useful context if a larger report fails. |
| `runresult.py` | Appends pose, result, traceback, progress and sample diagnostics after shutdown. It can also append scheduler/heap statistics when that part of the report is reached. |

### Sensors, Actuators, and Calibration

| File | Responsibility in the Archived Build |
|---|---|
| `BNO055.py` | Implements the IMU's register transport, mode/axis configuration, heading and yaw-rate reads, and calibration byte access. |
| `IMUDriver.py` | Re-exports the shared BNO055 implementation so the application and calibration helper can import it under the expected name. |
| `IMU_calibration.py` | Validates, loads, or creates the 22-byte BNO055 profile and checks gyro/accelerometer calibration before the scheduler starts. |
| `imu_calibration.json` | The stored IMUPLUS calibration bytes and configuration metadata. The runtime heading sign comes from `main.py`, not from this file alone. |
| `line_sensor.py` | Samples the eight ADC channels, normalizes contrast, rejects weak readings, and computes the lateral tape centroid. |
| `line_calibration.py` | Validates the tape calibration's channel order, count limits, and black/white span before loading it. |
| `line_calibration.json` | The measured black and white reference counts for QTR channels 3–10 in their configured order. |
| `EncoderDriver.py` | Configures the quadrature timers, unwraps rollovers, and reports signed wheel counts and velocity. |
| `MotorDriver.py` | Applies signed voltage-domain requests with PWM, direction and driver sleep/enable. Returns the effective voltage implied by integer duty. |
| `SwitchDriver.py` | Configures edge interrupts, writes packed events, masks bouncing lines, and reenables them through the two-pass debounce service. |
| `taskwall.py` | Defines `WallEventQueue` and `TaskWall`; merges event or live level into the wall latch and rearms it after release. |

### Control, Navigation, and Maneuvers

| File | Responsibility in the Archived Build |
|---|---|
| `ClosedLoop.py` | Computes discrete PI plus output saturation and an anti-windup integral update. |
| `observer.py` | Updates wheel angular position and velocity estimates using the encoder and PWM-equivalent applied voltage. |
| `taskmotor.py` | Defines each wheel's `MotorData` and executes the 10 ms velocity service: encoder/filter, source selection, slew, PI, PWM and observer. |
| `GPS.py` | Estimates map pose, defines the first route segment, requests maneuvers and accepts measured completion guards, and services the wall recovery used by this route. |
| `taskIMU.py` | Extends `TaskTape` for the outbound launch, lane departure and capture. The active lane implementation is its own `update()` / `_lane_step()`. |
| `lane_change.py` | Contains split-out lane helpers and is imported during startup. The archived `TaskIMU` dispatch calls the methods in `taskIMU.py`, not these free functions. |
| `tasktape.py` | Handles calibrated tape following, loss and reacquisition, bend-dependent steering, wheel requests, and the scheduled line behavior generator. |
| `taskturn.py` | Owns requests during relative turns, integrates wrapped heading changes, commands opposite wheel velocities, and requires settled angle/yaw/speed. |
| `taskstraight.py` | Defines the straight-drive class, validates motion arguments, owns wheel commands, manages settle state, and binds the update function from `straight_motion.py`. |
| `straight_motion.py` | Implements straight tracking, overspeed/direction checks, and endpoint validation. It also defines a wall helper, but `GPS.update()` calls `GPS._service_wall()` in the archived route. |
| `course_return.py` | Supplies late-loaded circle and return waypoints, ordered lap and gap guards, and the finish pose limit. |

# Diagrams and Evidence

## Course Map and Control Diagrams

The map shows programmed coordinates and the intended path. It is not a measured trajectory. Each task box is named for a callable in the firmware. The bumper pin PC12 and user button B1 are inputs, and B1 is handled by an existing callback rather than by a separate scheduled task. `PER` is the configured release period and `PRI` describes the actual dispatch precedence. Ovals show state actions; arrow labels show guards. A loop that returns to the same oval means the state is retained across scheduled calls or relevant events. It does not rerun entry initialization. Where a single function uses branches instead of a numerical state, the S-labels describe those branches.

![Figure 2. Course Map. Programmed checkpoints and schematic paths. The saved log verified the lap through the second CP4A crossing; the route from row 16 onward is design intent.](evidence/figures/course-map.svg)

![Figure 3. Final Runtime Task Diagram.](evidence/figures/task-diagram.svg)

PER gives a release target. PRI gives the real dispatch policy: the wheel pair runs first when due; the other jobs are checked in the listed scan order if due and there is slack. An overdue job may run after the wheel pair; urgent GC can defer the scan. PC12 is GPIO Port C, pin 12, the bumper input. B1 is the blue Nucleo user button. The hardware interrupt dispatches SwitchDriver._callback(); poll_wall() also reads B1. The matching state diagrams appear in the evidence section.

![Figure 4. SwitchDriver._callback(): Bumper Interrupt and Debounce.](evidence/figures/wall-isr-std.svg)

Diagram states describe an ISR invocation and the time between calls. PC12 is configured for rising and falling edges. Bit 4 is 1 for release and 0 for press. The queue is preallocated; put() returns False if full, and the ISR does not retry. Two debounce passes, advanced by TaskWall.update(), reenable the interrupt. A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 5. poll_wall(): Bumper Poll and User Button Stop.](evidence/figures/wall-poll-std.svg)

States describe one scheduled invocation. When pressed is true, contact may be detected from the physical level even while the ISR is masked. get_nowait() protects its pop by masking IRQs. Debounce service advances only after ticks_diff(now, last_debounce_ms) >= 30. GPS.service_contact() runs in this callback, so contact handling does not wait for the next pose tick. contact = pressed or (event is not None and (event & 0x10) == 0). A clear interval of at least 30 ms rearms the latch.

![Figure 6. GPS.update(): Pose and Route Dispatch.](evidence/figures/gps-route-std.svg)

For the running state, read the outgoing guards in firmware if/elif order: recovery, contact, active action, available row, otherwise segment done. _motion_done() waits for the correct task to claim its request, then checks completion or tape/settle guards. A request unclaimed after 1000 ms is an error. Completed stops the loaded segment only; main() handles phase loading separately. S1–S3 each return after one call; the self-loop is the next scheduled invocation while running. Any exception from S0–S3 takes S5. A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 7. steer(): Behavior Generator Dispatch.](evidence/figures/steering-dispatch-std.svg)

One generator per service call. The owner takes precedence over a pending request. last_wheels is the diagnostic snapshot read before calling the generator; it is not a sampled time series. See TaskIMU, TaskTape, TaskTurn and straight_motion for the behavior-specific states.

![Figure 8. TaskMotor.velocity_control(): Wheel Service.](evidence/figures/motor-std.svg)

States are code blocks in one motor callback, not a state attribute. The scheduler invokes left then right. The left wrapper rejects driving if pose or steering updates are stale for more than 150 ms. In S1 a zero effort holds an already enabled driver only when brake_at_zero is set. The observer is updated after either voltage path; an external stop() disables the driver and resets PI.

![Figure 9. main(): Startup, Phase Loading, and Shutdown.](evidence/figures/start-stop-std.svg)

This is the main program supervisor, outside the periodic task list. wait_for_b1() requires stable False, True, then False, 30 ms for each. When a segment finishes, the chassis is stopped before the next attachment. The practice report records a MemoryError importing TaskTurn at the row 16 handoff; no request for that pivot was issued. Continue uses gps.continue_route(...) and preserves pose; it does not call gps.start() again.

![Figure 10. TaskIMU.update(): Mapped Lane Change.](evidence/figures/lane-std.svg)

S0 and S5 are inherited TaskTape states. The plotted full-mode request uses lane_change=True, departure waypoint (400, 800) mm and reacquire Y=600 mm. The code's projected map gate, not its 800 ms fallback, activates DEPART. The capture counter requires in_capture_zone, separated, |relative_heading| <= 0.42 rad, and valid centroid. Exceptions from any running state go to DONE via stop('error'). A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 11. TaskTape.update(): Tape Following and Gap Capture.](evidence/figures/slalom-gap-std.svg)

FOLLOW_TARGET is also used for the CP4 lap. For the planned gap, use course_return's heading/corridor guards and require gap_saw_white before counting hits at x <= GAP_TAPE_START_WINDOW_M (1.200 m). In S4, loss recovery is an inner code branch (120 ms centered, 420 ms at edge); it is not another TaskTape.state. The archived run did not execute the CP5 gap. A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 12. course_return.poll_lap(): Circle Gates and Braking.](evidence/figures/circle-std.svg)

Each gate increment requires task.state == FOLLOW_TARGET, task.on_line, radius <= 85 mm and |wrapped heading error| <= 50°. Gate references are north (B), east (C), south (D). These are control phases indexed by lap_gate_count, not separate TaskTape constants. Aborts include distance >= 1.48 m, lack of progress, tape loss, timeouts, and failed final position check. A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 13. GPS._service_wall(): Garage Wall Recovery.](evidence/figures/garage-wall-std.svg)

The block is driven by GPS.recovery. The approach straight request has until_wall=True, a 400 mm distance bound, and 2.0 rad/s cap. Unexpected or repeated contact faults the full-run logic. A held bumper at motion completion, a bad backup endpoint, and a settle timeout also fault. The firmware calls GPS._service_wall() on this route; do not substitute the alternative helper. ¹ Options are shown inline for space; _request() actually receives an argument dict and now. A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 14. TaskTurn.update(): Relative Heading Control.](evidence/figures/pivot-std.svg)

S0–S4 match TaskTurn.state constants. The trim/brake logic runs inside S1. prev_heading denotes heading_previous_rad. settle_ok means in_tolerance, abs(yaw_rate) <= 2°/s, and wheel_speed <= 0.45 rad/s. If any test fails the timer is reset. Another claimed request can start a new turn after release. A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 15. TaskStraight.update(): Straight Drive and Endpoint Verification.](evidence/figures/straight-std.svg)

S0–S5 match TaskStraight.state constants. Bumper recovery stops the approach externally; until_wall and remaining_m <= 0 without contact is an error. Other error causes include timeouts, direction/overspeed checks, failed endpoint verify, and the CP8 edge guard. Another request can start a new drive after release. A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.

![Figure 16. TaskTape._smooth_requests() to ClosedLoop.update(): Feedback Path.](evidence/figures/feedback-block.svg)

This is a control block diagram rather than a scheduled task list. Tape uses filtered encoder feedback for PI while the observer still advances. Other modes can use the observer, with low-speed blending in directional drive. GPS uses wheel displacement independently of the feedback value selected by PI.

[Editable Draw.io source](evidence/diagram-source/Romi_Final_Diagrams.drawio) · [Diagram generation and evidence inputs](evidence/README.md)



## Evidence Sources and Time Bases

| Record | Provenance and use |
|---|---|
| `run-report.txt` | Original board-produced practice report saved with the final Thursday archive workflow; records scheduler-clock handoffs, lap state, actual traceback and one command sample. |
| `checkpoint-times.csv` | Team-entered first-passage times from three practice videos. Each starts its clock at first visible motion. Unreached checkpoints are blank. |
| `lab09-step6-profiler.txt` | Earlier Lab 0x09 12 rad/s observer-PI trial, retained as historical timing evidence and clearly separated from the final route. |
| `audit_run.py` and `audit_run_output.txt` | Deterministic desktop parser and actual output. The script reads only the supplied evidence and does not run firmware or simulate a lap. |

## What the Robot Actually Reported

Selected verbatim lines from the board report:

```text
Route handoff | next row 15 | pose (1301.6, 95.4) mm | 93.09 s
Route handoff | next row 16 | pose (1368.9, 96.0) mm | 127.86 s
Result ERROR | row 16 (turn) | pose (1368.9, 96.0) mm | heading -165.1 deg
Reason: memory allocation failed, allocating 136 bytes
Error type: MemoryError
Traceback (most recent call last):
  File "main.py", line 373, in main
  File "main.py", line 94, in _attach_motion
MemoryError: memory allocation failed, allocating 136 bytes
CP4 lap: complete; 3/3 intermediate gates; 1176 mm at last distance update
CP4 lap exit heading -165.1 deg
```

In the archived source, the line at the bottom of the traceback is `from taskturn import TaskTurn`. It precedes the registration of the new turn and the call that resumes GPS. The report also labels its last nonzero request **row 15**, with requested L/R −1.45/−0.55 rad/s, measured L/R −1.33/−0.44 rad/s and estimated output −0.61/−0.54 V. This one snapshot is consistent with the circle task being the last task to command motion. It is not a row 16 sample, a speed-error average, or a measurement of supply voltage.

## Video Checkpoint Timings

![Figure 17. First-Passage Circle Timings. From CP4A to CP4D the three practice trials took 28, 27 and 28 seconds.](evidence/figures/practice-checkpoint-times.svg)

| Run | CP1 | CP2 | CP3 | CP4A, first | CP4B | CP4C | CP4D | A to D |
|---|---|---|---|---|---|---|---|---|
| 1 | 0:13 | 0:30 | 1:16 | 1:24 | 1:33 | 1:42 | 1:52 | 28 s |
| 2 | 0:14 | 0:37 | 1:22 | 1:31 | 1:40 | 1:48 | 1:58 | 27 s |
| 3 | 0:16 | 0:40 | 1:24 | 1:32 | 1:41 | 1:50 | 2:00 | 28 s |

CP0 is 0:00 for each row. Only the **first** crossings are tabulated for CP4A–CP4D; the recorded second crossing of A is qualitative evidence of lap completion. CP5–CP8 have no entries. Each run reports the cup was missed; these are not penalty-adjusted finish records. The scoring record and video clips belong to distinct runs. **Official Demo** shows the scored attempt. **Practice Run 1**, **Practice Run 2**, and **Practice Run 3** support the elapsed times above; look for the first CP4A–CP4D passes and, when visible, the second CP4A crossing.

## Scheduler Timing Evidence

The earlier Lab 0x09 trial profile reports nominal 10.0 ms periods for the left and right motor tasks. It lists left maximum duration **9.965 ms** and right maximum latency **9.809 ms**. These are separate measurements and should not be added as a simultaneous wheel-pair execution time. The profile helps explain why the final scheduler protects a paired release and measures wheel gaps, but it is not proof that the course run met every release target. The final board report supports route and fault conclusions. The supplied file ends after the row 15 command snapshot and does not include a complete timing footer, so no final-course jitter distribution is available.

## Reproduce the Extracted Results

```sh
python3 audit_run.py run-report.txt checkpoint-times.csv
```

Actual output from the review's supplied files:

```text
Firmware handoffs (scheduler clock)
  next row  2:  40.33 s   pose (2054.9, 803.5) mm
  next row  3:  44.04 s   pose (2054.9, 803.5) mm
  next row 15:  93.09 s   pose (1301.6, 95.4) mm
  next row 16: 127.86 s   pose (1368.9, 96.0) mm
  row 15 to row 16 markers: 34.77 s
  Result ERROR | row 16 (turn) | pose (1368.9, 96.0) mm | heading -165.1 deg
  Error type: MemoryError
  CP4 lap: complete; 3/3 intermediate gates; 1176 mm at last distance update
  CP4 lap exit heading -165.1 deg
Practice spreadsheet (first-motion clock)
  run 1: first CP4A to CP4D = 28 s; blank: CP5, CP6, CP7, CP8
  run 2: first CP4A to CP4D = 27 s; blank: CP5, CP6, CP7, CP8
  run 3: first CP4A to CP4D = 28 s; blank: CP5, CP6, CP7, CP8
```

The [original board report](evidence/run-report.txt), [trial data](evidence/checkpoint-times.csv), [profiler snapshot](evidence/lab09-step6-profiler.txt), [analysis script](evidence/audit_run.py), and [actual parser output](evidence/audit_run_output.txt) are retained in the evidence folder. The [evidence source index](evidence/README.md) explains how to regenerate the figures and output.

## Results and Next Verification

The row 15 to row 16 handoff markers are **34.77 s apart** on the scheduler clock. That interval spans controller setup and the run until the following handoff; it is not a separately instrumented lap duration. The later diagnostic pose is about 69 mm from map CP4A, within the 85 mm configured final lap radius. This is a consistency check on the onboard estimate and guard, not an independent measurement of chassis position.

The most useful follow-up is a stopped CP4 handoff test. In a diagnostic build, record the heap before and after clearing modules and collecting, then import `taskturn` separately from `taskstraight`. Record the first successful row 16 claim and log its measured heading and settled pose. After the pivot is repeatable, validate gap acquisition and reverse braking as individual maneuvers before attempting a complete run. Keep new results identified by firmware version and test conditions so they cannot be mistaken for this submission's demonstration.

## References and Source Notes

- Final firmware: [project repository](https://github.com/L0G007/ME-4305-ROMI), with the observer, motion tasks, and configuration under `firmware/`.
- Diagram conventions: ME 4305 state-transition example, task-diagram lecture reference, Lab 0x02 state transitions, Lab 0x05 task diagram, and the team's term-project planning figures. The updated editable source adopts actual final-call structure and preserves the class notation.
- Project scope and evidence requirements: [TP 0x03 submission instructions](https://canvas.calpoly.edu/courses/192460/assignments/1777300); track strategy from TP 0x01.
- Hardware references: [Shoe of Brian carrier board](https://spluttflob.github.io/ME405-Support/shoe_info.html) and [STMicroelectronics NUCLEO-L476RG](https://www.st.com/en/evaluation-tools/nucleo-l476rg.html).
