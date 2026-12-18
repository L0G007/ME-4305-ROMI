"""Tape steering for the circle and slalom, with no lane-change code.

The wheel requests and tape-loss checks match the line-following behavior
in TaskIMU. This smaller task is loaded only after reaching CP4A.
"""

from math import isfinite
from time import ticks_ms, ticks_diff


class TaskTape:
    IDLE = 0
    FOLLOW_TARGET = 4
    DONE = 5
    CROSS_GAP = 6
    CRUISE_RAD_S = 8.0
    KP_LINE = -0.065
    CENTROID_DEADBAND_MM = 6.5
    MAX_CORRECTION_RAD_S = 1.2
    YAW_DAMPING = 0.20
    LINE_MOTOR_KI = 0.018
    WHEEL_SLEW_RAD_S2 = 6.0
    EDGE_MM = 8.0
    SEARCH_MS = 420
    CENTER_LOSS_MS = 120
    SEARCH_WHEEL_RAD_S = 1.35
    TIGHT_BEND_SPEED_RAD_S = 1.0

    def __init__(self, gps, sensor, left_data, right_data, shared):
        self.gps = gps
        self.sensor = sensor
        self.left_data = left_data
        self.right_data = right_data
        self.wheels = left_data, right_data
        self.shared = shared
        self.wheel_ki = left_data.ki, right_data.ki
        self.wheel_slew = left_data.velocity_slew_rad_s2, right_data.velocity_slew_rad_s2
        self.state = self.IDLE
        self.running = False
        self.on_line = False
        self.stop_reason = None
        self.error = None
        self.kp_line = self.KP_LINE
        self.max_correction = self.MAX_CORRECTION_RAD_S
        self.yaw_damping = self.YAW_DAMPING

    def start(self, lane_change=False, centroid_deadband_mm=CENTROID_DEADBAND_MM,
              cruise_rad_s=None, gap_from_cp4=False):
        if self.running or lane_change:
            raise ValueError("Invalid line-follow request")
        if not isfinite(centroid_deadband_mm) or centroid_deadband_mm < 0:
            raise ValueError("Invalid line-follow deadband")
        if cruise_rad_s is None:
            cruise_rad_s = self.CRUISE_RAD_S
        if not isfinite(cruise_rad_s) or cruise_rad_s <= 0:
            raise ValueError("Invalid line-follow cruise speed")
        if gap_from_cp4:
            self.gps.return_course.begin_gap(self, ticks_ms())
        if not self.shared.begin_task("imu"):
            raise RuntimeError("Another behavior owns the wheel requests")
        self.running = True
        self.centroid_deadband_mm = centroid_deadband_mm
        self.error = None
        self.stop_reason = None
        self.on_line = False
        self.cruise_speed = self.base_speed = cruise_rad_s
        self.filtered_centroid = None
        self.filtered_yaw_rate = 0.0
        self.previous_correction = 0.0
        self.last_seen_centroid = None
        self.loss_started_ms = None
        self.reacquire_samples = 0
        self.edge_demand = 0.0
        self.sensor.centroid_mm = None
        self.sensor.robust_centroid = True
        self.state = self.CROSS_GAP if gap_from_cp4 else self.FOLLOW_TARGET
        for wheel in self.wheels:
            wheel.brake_at_zero = True
            wheel.drive_in_request_direction = True
        self._use_tape_tracking_feedback()

    def _use_tape_tracking_feedback(self):
        self.normal_slew = self.WHEEL_SLEW_RAD_S2
        for wheel in self.wheels:
            wheel.ki = self.LINE_MOTOR_KI
            wheel.velocity_slew_rad_s2 = self.normal_slew
            # Preserve the filtered encoder feedback used to tune tape steering.
            # The observers still run for GPS dead reckoning.
            wheel.use_observer_feedback = False

    def limit_line_speed(self, speed):
        self.base_speed = min(self.cruise_speed, speed)

    def stop(self, reason="operator", brake=False):
        self.running = False
        self.on_line = False
        self.state = self.DONE
        self.stop_reason = reason
        for index, wheel in enumerate(self.wheels):
            wheel.velocity_setpoint = 0.0
            wheel.brake_at_zero = brake
            wheel.drive_in_request_direction = False
            wheel.use_observer_feedback = True
            wheel.ki = self.wheel_ki[index]
            wheel.velocity_slew_rad_s2 = self.wheel_slew[index]
        self.shared.complete_task("imu")

    def update(self):
        if not self.running:
            return
        try:
            now = ticks_ms()
            centroid = self.sensor.update()
            if self.state == self.CROSS_GAP:
                self.gps.return_course.poll_gap(self, centroid, now)
            else:
                self._follow_sample(centroid, now)
        except Exception as exc:
            self.error = str(exc)
            self.stop("error")

    def taskimu_gen_fcn(self):
        while True:
            if not self.running and self.shared.is_task_requested("imu"):
                try:
                    self.start(**self.shared.get_requested_args("imu"))
                except Exception as exc:
                    self.error = str(exc)
                    self.stop("error")
            self.update()
            yield self.state

    def _smooth_requests(self, centroid):
        # At the 20 ms steering period, reject brief changes without holding
        # stale full steering through a bend.
        if self.filtered_centroid is None:
            self.filtered_centroid = centroid
            centroid_change = 0.0
        else:
            centroid_change = 0.4 * (centroid - self.filtered_centroid)
            self.filtered_centroid += centroid_change
        error = self.filtered_centroid
        deadband = self.centroid_deadband_mm
        error = max(0.0, error - deadband) + min(0.0, error + deadband)
        yaw_rate = self.gps.yaw_rate_rad_s()
        if not isfinite(yaw_rate):
            raise ValueError("Invalid IMU yaw rate during line follow")
        self.filtered_yaw_rate += 0.35 * (yaw_rate - self.filtered_yaw_rate)
        projected_offset = self.filtered_centroid + 2.0 * centroid_change
        offset_edge = (max(abs(centroid), abs(projected_offset)) - 2.9) / 5.0
        yaw_edge = (abs(self.filtered_yaw_rate) - 0.15) / 0.40
        edge = min(1.0, max(0.0, offset_edge, yaw_edge))
        # Enter bend speed promptly and return to cruise gradually.
        self.edge_demand += (0.65 if edge > self.edge_demand else 0.25) * (edge - self.edge_demand)
        # Slow on large tape offsets, retaining more relative steering authority.
        tight_bend_speed = min(0.55 * self.base_speed, self.TIGHT_BEND_SPEED_RAD_S)
        speed = self.base_speed - (self.base_speed - tight_bend_speed) * self.edge_demand
        correction = -self.kp_line * error * (1.0 + 0.85 * edge) * max(1.0, speed / 2.2)
        correction -= self.yaw_damping * self.filtered_yaw_rate
        self._set_curve_slew(max(edge, self.edge_demand))
        limit = min(self.max_correction, (0.60 + 0.28 * edge) * speed)
        correction = max(-limit, min(limit, correction))
        change = max(-0.16, min(0.16, correction - self.previous_correction))
        correction = max(-limit, min(limit, self.previous_correction + change))
        self.previous_correction = correction
        self.left_data.velocity_setpoint = -speed + correction
        self.right_data.velocity_setpoint = -speed - correction

    def _set_curve_slew(self, edge):
        if self.normal_slew:
            rate = self.normal_slew * (1.0 + 1.5 * edge)
            self.left_data.velocity_slew_rad_s2 = rate
            self.right_data.velocity_slew_rad_s2 = rate

    def _follow_sample(self, centroid, now):
        valid = centroid is not None
        if valid and self.loss_started_ms is None:
            self.on_line = True
            self.last_seen_centroid = centroid
            self._smooth_requests(centroid)
            return

        self.on_line = False
        if self.loss_started_ms is None:
            self.loss_started_ms = now
        last = self.last_seen_centroid
        at_edge = last is not None and abs(last) >= self.EDGE_MM
        timeout = self.SEARCH_MS if at_edge else self.CENTER_LOSS_MS
        if ticks_diff(now, self.loss_started_ms) >= timeout:
            self.error = "Tape not reacquired (last centroid %s mm, peak %s)" % (
                last, getattr(self.sensor, "peak_weight", None))
            self.stop("line_lost")
            return
        if valid:
            self.reacquire_samples += 1
            if self.reacquire_samples >= 2:
                self.loss_started_ms = None
                self.on_line = True
                self.last_seen_centroid = centroid
                self.filtered_centroid = centroid
                self.previous_correction = 0.0
                self._smooth_requests(centroid)
                return
        else:
            self.reacquire_samples = 0
        # Arc toward the last known edge. Brake while confirming a new reading
        # or when the last reading gave no clear direction for a search.
        left = right = 0.0
        if at_edge and not valid:
            self._set_curve_slew(1.0)
            if last * self.kp_line < 0:
                right = -self.SEARCH_WHEEL_RAD_S
            else:
                left = -self.SEARCH_WHEEL_RAD_S
        self.left_data.velocity_setpoint = left
        self.right_data.velocity_setpoint = right
