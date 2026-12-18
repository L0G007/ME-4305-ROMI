"""Romi track firmware. Place the robot at CP0 facing increasing map X."""

import gc
import sys

from pyb import Pin, Timer, I2C, Switch, LED, delay
from time import ticks_diff, ticks_ms

# Other modes are "full", "cp2", "cage" and "launch_to_cage".
TEST_SEGMENT = "full"

IMU_HEADING_SIGN = -1   # BNO055 Euler heading is CW-positive.
IMU_YAW_RATE_SIGN = 1
LINE_SENSOR_PINS = (
    Pin.cpu.C2, Pin.cpu.C3, Pin.cpu.C4, Pin.cpu.A0,
    Pin.cpu.A1, Pin.cpu.A4, Pin.cpu.A6, Pin.cpu.A7,
)
WALL_SWITCH_PIN = Pin.cpu.C12
BUTTON_DEBOUNCE_MS = 30
MOTION_UPDATE_TIMEOUT_MS = 150
MOTOR_KP = 2.0
MOTOR_KI = 0.027
MOTOR_LIMIT_V = 3.0
BATTERY_REFERENCE_V = 7.65
LEFT_ENCODER_POLARITY = -1
RIGHT_ENCODER_POLARITY = 1
_boot_stage = "entry"


def wait_for_b1(button):
    """Require a fresh, debounced press and release before enabling motion."""
    for state in (False, True, False):
        stable_from = None
        while True:
            now = ticks_ms()
            if button.value() == state:
                if stable_from is None:
                    stable_from = now
                elif ticks_diff(now, stable_from) >= BUTTON_DEBOUNCE_MS:
                    break
            else:
                stable_from = None
            delay(5)


def _motor_hardware():
    gc.collect()
    from MotorDriver import MotorDriver
    gc.collect()
    from EncoderDriver import EncoderDriver

    # PB14 uses TIM15_CH1 and avoids the PA15 debug pull-up during reset.
    left_pwm_timer = Timer(15, freq=20_000)
    right_pwm_timer = Timer(2, freq=20_000)
    left_motor = MotorDriver(Pin.cpu.B14, Pin.cpu.C10, Pin.cpu.C6,
                             left_pwm_timer, 1, polarity=1)
    right_motor = MotorDriver(Pin.cpu.B3, Pin.cpu.C11, Pin.cpu.C7,
                              right_pwm_timer, 2, polarity=1)
    left_encoder = EncoderDriver(1, Pin.cpu.A8, Pin.cpu.A9,
                                 polarity=LEFT_ENCODER_POLARITY)
    right_encoder = EncoderDriver(3, Pin.cpu.B4, Pin.cpu.B5,
                                  polarity=RIGHT_ENCODER_POLARITY)
    left_motor.battery_voltage = BATTERY_REFERENCE_V
    right_motor.battery_voltage = BATTERY_REFERENCE_V
    return left_motor, right_motor, left_encoder, right_encoder


def _attach_line(gps, left_data, right_data, shared, behaviors, steering_steps,
                 after_circle=False, sensor=None):
    gc.collect()
    if after_circle:
        from tasktape import TaskTape as LineTask
    else:
        from taskIMU import TaskIMU as LineTask
    gc.collect()
    if sensor is None:
        from line_sensor import LineSensor, CHANNELS
        gc.collect()
        from line_calibration import load_calibration

        calibration = load_calibration("line_calibration.json", CHANNELS, min_span=10)
        sensor = LineSensor(LINE_SENSOR_PINS, calibration["black"], calibration["white"])
        del calibration, load_calibration
        sys.modules.pop("line_calibration", None)
    line = LineTask(gps, sensor, left_data, right_data, shared)
    behaviors["imu"] = line
    steering_steps["imu"] = line.taskimu_gen_fcn()
    return line


def _attach_motion(gps, left_data, right_data, shared, behaviors, steering_steps,
                   turn_only=False):
    gc.collect()
    from taskturn import TaskTurn
    if not turn_only:
        gc.collect()
        # Keep source compiler peaks separate for the two straight modules.
        from straight_motion import service_wall
        gc.collect()
        from taskstraight import TaskStraight
        gc.collect()
        straight = TaskStraight(gps, left_data, right_data, shared)
        gps.wall_step = service_wall
        behaviors["straight"] = straight
        steering_steps["straight"] = straight.taskstraight_gen_fcn()
    turn = TaskTurn(gps, left_data, right_data, shared)
    behaviors["turn"] = turn
    steering_steps["turn"] = turn.taskturn_gen_fcn()


def _phase_end(route, start):
    """Group consecutive tape rows or motion rows for staged imports."""
    # The first CP2 pivot only needs TaskTurn. Load straight driving after
    # the pivot has settled while the wheels are off again.
    if start == 1 and route[0][0] == "imu" and route[start][0] == "turn":
        return start + 1
    uses_tape = route[start][0] == "imu"
    end = start + 1
    while end < len(route) and (route[end][0] == "imu") == uses_tape:
        end += 1
    return end


def _load_launch_code():
    # Load and collect each dependency before importing the task that uses it.
    # Leave the hardware and scheduler setup until the source imports finish.
    global _boot_stage
    _boot_stage = "tape controller"
    import tasktape
    del tasktape
    gc.collect()
    _boot_stage = "lane-change steps"
    import lane_change
    del lane_change
    gc.collect()
    _boot_stage = "launch controller"
    import taskIMU
    del taskIMU
    gc.collect()


def main():
    global _boot_stage
    cage_only = TEST_SEGMENT == "cage"
    cp2_only = TEST_SEGMENT == "cp2"
    launch_to_cage = TEST_SEGMENT == "launch_to_cage"
    if TEST_SEGMENT not in ("cage", "cp2", "launch_to_cage", "cp4", "full"):
        raise ValueError("Unknown test segment")
    Pin(Pin.cpu.C6, Pin.OUT_PP, value=0)
    Pin(Pin.cpu.C7, Pin.OUT_PP, value=0)
    # Initialize before the navigation modules occupy heap. The live IMU
    # retains its driver, while the calibration helper can be reclaimed.
    _boot_stage = "IMU"
    gc.collect()
    import IMUDriver
    del IMUDriver
    gc.collect()
    from IMU_calibration import initialize_imu
    gc.collect()
    i2c = I2C(2, I2C.MASTER, baudrate=100_000)
    imu = initialize_imu(i2c, heading_sign=IMU_HEADING_SIGN, yaw_rate_sign=IMU_YAW_RATE_SIGN)
    del initialize_imu
    sys.modules.pop("IMU_calibration", None)
    gc.collect()
    _boot_stage = "navigation"
    from GPS import (CAGE_TEST_WAYPOINTS, CP2, CP2_TEST_WAYPOINTS,
                     GPS, GPS_PERIOD_MS, LAUNCH_TO_CAGE_WAYPOINTS, MAP_ORIGIN_MM, TRACK_WAYPOINTS)
    gc.collect()
    # Load the feedback dependencies independently, before the lane modules.
    _boot_stage = "motor feedback"
    import ClosedLoop
    del ClosedLoop
    gc.collect()
    from observer import Observer
    gc.collect()
    _boot_stage = "motor controller"
    from taskmotor import (MotorData, TaskMotor, MOTOR_PERIOD_MS, MOTOR_PERIOD_US,
                           TICKS_PER_WHEEL_REVOLUTION)
    gc.collect()
    if not cage_only:
        _load_launch_code()
    _boot_stage = "bumper"
    from taskwall import TaskWall, WallEventQueue
    gc.collect()
    from SwitchDriver import SwitchDriver
    gc.collect()
    _boot_stage = "scheduler and motor hardware"
    from cotask import Scheduler, Task
    gc.collect()
    from share import SharedData
    left, right, left_enc, right_enc = _motor_hardware()
    left_obs = Observer(left_enc, TICKS_PER_WHEEL_REVOLUTION)
    right_obs = Observer(right_enc, TICKS_PER_WHEEL_REVOLUTION)
    left_data, right_data = MotorData(MOTOR_KI), MotorData(MOTOR_KI)
    left_task = TaskMotor(left, left_enc, left_data, left_obs, MOTOR_KP, MOTOR_LIMIT_V)
    right_task = TaskMotor(right, right_enc, right_data, right_obs, MOTOR_KP, MOTOR_LIMIT_V)

    shared = SharedData()
    if cage_only:
        route = CAGE_TEST_WAYPOINTS
    elif cp2_only:
        route = CP2_TEST_WAYPOINTS
    elif launch_to_cage:
        route = LAUNCH_TO_CAGE_WAYPOINTS
    else:
        route = TRACK_WAYPOINTS
    origin_mm = CP2 if cage_only else MAP_ORIGIN_MM
    phase_end = _phase_end(route, 0)
    uses_tape = route[0][0] == "imu"
    gps = GPS(imu, left_obs, right_obs, shared, (left_data, right_data),
              waypoints=route[:phase_end], origin_mm=origin_mm, recover_on_wall=not cp2_only,
              recover_unexpected_wall=False)
    line = None
    behaviors = {}
    steering_steps = {}
    _boot_stage = "line sensor" if uses_tape else "cage motion controllers"
    if uses_tape:
        line = _attach_line(gps, left_data, right_data, shared, behaviors, steering_steps)
    else:
        _attach_motion(gps, left_data, right_data, shared, behaviors, steering_steps)

    pin = Pin(WALL_SWITCH_PIN, Pin.IN, Pin.PULL_UP)
    queue = WallEventQueue()
    wall = TaskWall(SwitchDriver(queue, (pin,)), queue, shared, pin)
    button = Switch()
    stop_pressed_ms = None
    last_wheels = [0] * 7  # row, L/R request, L/R encoder speed, L/R output volts

    def poll_wall():
        nonlocal stop_pressed_ms
        wall.update()
        gps.service_contact()
        if button.value():
            now = ticks_ms()
            if stop_pressed_ms is None:
                stop_pressed_ms = now
            elif ticks_diff(now, stop_pressed_ms) >= BUTTON_DEBOUNCE_MS:
                raise KeyboardInterrupt
        else:
            stop_pressed_ms = None

    last_steer_ms = last_pose_ms = None

    def update_pose():
        nonlocal last_pose_ms
        gps.update()
        last_pose_ms = ticks_ms()

    def steer():
        nonlocal last_steer_ms
        if left_data.velocity_setpoint or right_data.velocity_setpoint:
            last_wheels[0] = gps.index + 1
            last_wheels[1] = left_data.velocity_setpoint
            last_wheels[2] = right_data.velocity_setpoint
            last_wheels[3] = left_data.measured_speed_rad_s
            last_wheels[4] = right_data.measured_speed_rad_s
            last_wheels[5] = left_data.limited_voltage_V
            last_wheels[6] = right_data.limited_voltage_V
        name = shared.active_task or shared.requested_task
        if name is not None:
            next(steering_steps[name])
        last_steer_ms = ticks_ms()

    def drive_left():
        if left_data.velocity_setpoint or right_data.velocity_setpoint:
            now = ticks_ms()
            if last_steer_ms is None or ticks_diff(now, last_steer_ms) > MOTION_UPDATE_TIMEOUT_MS:
                raise RuntimeError("Steering update stalled while driving")
            if last_pose_ms is None or ticks_diff(now, last_pose_ms) > MOTION_UPDATE_TIMEOUT_MS:
                raise RuntimeError("GPS pose update stalled while driving")
        left_task.velocity_control()

    # Service wall contact every motor frame. IMU acquisition and the active
    # steering task occupy different frames, each at 20 ms.
    jobs = (
        Task(poll_wall, MOTOR_PERIOD_MS, 0, 800),
        Task(update_pose, GPS_PERIOD_MS, 1500, 4500),
        Task(steer, GPS_PERIOD_MS, MOTOR_PERIOD_US + 1500, 2800),
    )
    scheduler = Scheduler(drive_left, right_task.velocity_control,
                          MOTOR_PERIOD_US, jobs)
    interrupted = False
    after_circle = False
    return_sensor = None
    start_ms = None
    free_before_run = None
    report_started = False
    saved = False
    status_led = LED(1)
    status_led.off()
    gc.collect()
    print("Track startup ready | free heap:", gc.mem_free(), "bytes")
    try:
        import runmark
        runmark.note_unfinished()
        if cage_only:
            print("CP2 to cage wall recovery test")
        elif launch_to_cage:
            print("Launch through CP2 to cage wall recovery test")
        elif cp2_only:
            print("CP2 segment test")
        elif TEST_SEGMENT == "cp4":
            print("CP0 to CP4 approach test")
        else:
            print("Full course through cage, circle and CP8")
        print("Launch at", origin_mm, "mm facing +X. Press and release USER B1.")
        wait_for_b1(button)
        gc.collect()
        runmark.begin(TEST_SEGMENT, origin_mm, MOTOR_LIMIT_V, BATTERY_REFERENCE_V,
                      line.YAW_KP if uses_tape else None)
        report_started = True
        gc.collect()
        wall.update()
        left_enc.update()
        right_enc.update()
        left_obs.reset()
        right_obs.reset()
        gps.start(behaviors)
        gc.collect()
        free_before_run = gc.mem_free()
        start_ms = ticks_ms()
        scheduler.run(gps)
        while gps.completed:
            load_return = gps.index == len(route)
            if load_return and (TEST_SEGMENT != "full" or after_circle):
                break
            left_task.stop()
            right_task.stop()
            steering_steps.clear()
            behaviors.clear()
            if uses_tape:
                # Keep the calibrated sensor and tape code across the brief
                # alignment turn so there is no second tape import in the lap.
                keep_return_tape = (after_circle and not load_return and
                                    gps.index + 1 < len(route) and
                                    route[gps.index + 1][1].get("gap_from_cp4", False))
                if keep_return_tape:
                    return_sensor = line.sensor
                    old_modules = ()
                else:
                    old_modules = ("line_sensor", "line_calibration", "tasktape")
                    if not after_circle:
                        old_modules += ("taskIMU", "lane_change")
                line = None
            else:
                gps.wall_step = None
                old_modules = ("taskstraight", "straight_motion")
                if load_return or route[gps.index][0] == "imu":
                    old_modules += ("taskturn",)
            for name in old_modules:
                sys.modules.pop(name, None)
            gc.collect()
            cp2_handoff = gps.index == len(CP2_TEST_WAYPOINTS) and not cage_only
            x, y = gps.get_coordinates()
            runmark.checkpoint("CP2 handoff" if cp2_handoff else "Route handoff",
                               gps.index + 1, x, y, ticks_diff(ticks_ms(), start_ms))
            gc.collect()
            if load_return:
                gc.collect()
                import course_return
                gps.return_course = course_return
                route += course_return.RETURN_WAYPOINTS
                after_circle = True
            uses_tape = route[gps.index][0] == "imu"
            phase_end = _phase_end(route, gps.index)
            if uses_tape:
                line = _attach_line(gps, left_data, right_data, shared, behaviors, steering_steps,
                                    after_circle=after_circle, sensor=return_sensor)
                return_sensor = None
            else:
                # The CP2 and CP4 pivots do not need the straight driving module.
                turn_only = phase_end == gps.index + 1 and route[gps.index][0] == "turn"
                _attach_motion(gps, left_data, right_data, shared, behaviors, steering_steps,
                               turn_only)
            wall.update()
            gps.continue_route(route[:phase_end])
            gc.collect()
            if cp2_handoff:
                print("CP2 handoff. Free heap before cage", gc.mem_free())
            else:
                print("Route handoff before row %d. Free heap %d" % (gps.index + 1, gc.mem_free()))
            last_steer_ms = last_pose_ms = None
            scheduler.run(gps)
    except KeyboardInterrupt:
        interrupted = True
    except Exception as exc:
        gps.error = exc
    finally:
        try:
            left_task.stop()
        finally:
            right_task.stop()
        line_state = line.state if line is not None else None
        if report_started:
            gc.collect()
            try:
                runmark.short_result(gps, interrupted, line if not after_circle else None)
                saved = True
            except (OSError, MemoryError):
                pass
        try:
            gps.stop("shutdown")
        finally:
            wall.stop()

    steering_steps.clear()
    behaviors.clear()
    gc.collect()
    if report_started:
        try:
            from runresult import save
            save(gps, route, interrupted, start_ms, free_before_run, scheduler,
                 line, line_state, after_circle, last_wheels)
            saved = True
        except Exception as exc:
            print("Full run report unavailable:", exc)
        if saved:
            status_led.on()
    elif gps.error is not None:
        print("Run not started:", gps.error)


if __name__ == "__main__":
    try:
        main()
    except MemoryError:
        gc.collect()
        print("Out of memory | stage:", _boot_stage, "| free heap:", gc.mem_free())
        raise
