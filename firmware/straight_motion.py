"""Straight driving and feedback checks, imported separately to lower compiler RAM."""

import math
from time import ticks_ms, ticks_diff


def _drive_control(self, remaining_m, cross_track_m):
    speed = self.max_forward_speed_rad_s if self.until_wall else (
        self.MIN_FORWARD_SPEED_RAD_S + self.DISTANCE_KP * remaining_m
    )
    speed = min(self.max_forward_speed_rad_s, max(self.MIN_FORWARD_SPEED_RAD_S, speed))

    # Hold the starting heading and correct accumulated cross-track drift.
    heading_error = self._wrap_pi(self.start_heading - self.shared.heading_rad)
    yaw_rate = self.gps.yaw_rate_rad_s()
    if not math.isfinite(yaw_rate):
        raise ValueError("Invalid IMU yaw-rate measurement")
    if abs(heading_error) > self.MAX_HEADING_ERROR_RAD:
        raise RuntimeError("Straight task exceeded maximum heading error")

    steer = (self.HEADING_KP * heading_error -
             self.YAW_DAMPING * yaw_rate -
             self.travel_sign * self.CROSS_TRACK_KP * cross_track_m)
    # Preserve both wheel requests through a steering correction.
    steer_limit = min(self.MAX_STEER_RAD_S, speed * self.MAX_STEER_FRACTION)
    steer = max(-steer_limit, min(steer_limit, steer))
    scale = min(1.0, self.max_forward_speed_rad_s / (speed + abs(steer)))
    common = self.gps.forward_sign * self.travel_sign * speed * scale
    differential = -self.gps.forward_sign * steer * scale
    self.left_data.velocity_setpoint = common + differential
    self.right_data.velocity_setpoint = common - differential


def _check_wheel_direction(self, name, wheel, samples):
    request = wheel.velocity_setpoint
    speed = wheel.measured_speed_rad_s
    voltage = wheel.limited_voltage_V
    # Count opposing motion only while PWM is driving in the requested direction.
    if (request * voltage > 0.0 and request * speed < 0.0 and
            abs(speed) >= self.OPPOSITE_FEEDBACK_RAD_S):
        samples += 1
        if samples >= self.OPPOSITE_FEEDBACK_SAMPLES:
            raise RuntimeError(name + " wheel feedback opposes its command. "
                               "Check motor direction and encoder polarity.")
        return samples
    return 0


def _check_wheel_overspeed(self):
    left_speed = self.left_data.measured_speed_rad_s
    right_speed = self.right_data.measured_speed_rad_s
    ceiling = self.max_forward_speed_rad_s + self.OVERSPEED_MARGIN_RAD_S
    direction = self.gps.forward_sign * self.travel_sign
    if max(direction * left_speed, direction * right_speed) <= ceiling:
        self.overspeed_samples = 0
        return
    self.overspeed_samples += 1
    if self.overspeed_samples >= self.OVERSPEED_SAMPLES:
        raise RuntimeError("Straight wheel overspeed (L %.2f, R %.2f rad/s)"
                           % (left_speed, right_speed))


def _gps_delta_m(self):
    if not self.gps.shared.gps_valid:
        raise RuntimeError("GPS became invalid before endpoint verification")
    gps_x, gps_y = self.gps.get_coordinates()
    if not math.isfinite(gps_x) or not math.isfinite(gps_y):
        raise RuntimeError("GPS returned a non-finite endpoint")
    return self.target_gps_x_m - gps_x, self.target_gps_y_m - gps_y


def _verify_gps_endpoint(self):
    dx, dy = self._gps_delta_m()
    self.gps_endpoint_error_mm = 1000.0 * math.sqrt(dx * dx + dy * dy)
    radius_mm = self.allowable_error_mm
    if self.gps_endpoint_error_mm > radius_mm:
        raise RuntimeError(
            "GPS endpoint error %.1f mm exceeds %.1f mm radius" %
            (self.gps_endpoint_error_mm, radius_mm)
        )
    self._complete()


def update(self):
    """Run one odometry/control/settle pass without blocking cotask."""
    if not self.running:
        return self.state
    try:
        now = ticks_ms()
        if ticks_diff(now, self.start_ms) > self.timeout_ms:
            raise RuntimeError("Straight maneuver timed out")
        if self.finish_cp8 and self.gps.return_course.finish_at_limit(self.gps):
            self._fail("CP8 reverse reached the inside edge limit")
            self._zero_wheel_requests(brake=True)
            return self.state

        if self.state == self.S_DRIVE:
            self._check_wheel_overspeed()
            self.left_opposite_samples = self._check_wheel_direction(
                "Left", self.left_data, self.left_opposite_samples)
            self.right_opposite_samples = self._check_wheel_direction(
                "Right", self.right_data, self.right_opposite_samples)
            tolerance_m = self.allowable_error_mm / 1000.0
            dx, dy = self._gps_delta_m()
            remaining_m = self.travel_sign * (dx * self.track_x + dy * self.track_y)
            cross_track_m = dx * self.track_y - dy * self.track_x
            if self.until_wall and remaining_m <= 0:
                raise RuntimeError("No bumper contact within wall approach distance")
            in_radius = dx * dx + dy * dy <= tolerance_m * tolerance_m
            if remaining_m <= 0 and not in_radius:
                raise RuntimeError("Passed the GPS target outside its stopping radius")
            if not self.until_wall and in_radius and remaining_m <= self._gps_stop_lead_m(tolerance_m):
                self._begin_settle()
            else:
                self._drive_control(remaining_m, cross_track_m)

        elif self.state == self.S_SETTLE:
            peak_speed = max(abs(self.left_data.measured_speed_rad_s),
                             abs(self.right_data.measured_speed_rad_s),
                             abs(self.left_data.estimated_speed_rad_s),
                             abs(self.right_data.estimated_speed_rad_s))
            if peak_speed <= self.GPS_SETTLE_SPEED_RAD_S:
                self.settle_count += 1
            else:
                self.settle_count = 0

            settle_elapsed = ticks_diff(now, self.settle_start_ms)
            if self.settle_count >= self.GPS_SETTLE_SAMPLES:
                self._verify_gps_endpoint()
            elif settle_elapsed > self.GPS_SETTLE_TIMEOUT_MS:
                raise RuntimeError(
                    "Robot did not settle before GPS endpoint verification"
                )
    except Exception as exc:
        self._fail(exc)
    return self.state


def service_wall(self, now):
    if self.shared.wall:
        raise RuntimeError("Second bumper contact during recovery")
    if self.recovery == "brake":
        elapsed = ticks_diff(now, self.phase_ms)
        if elapsed >= self.WALL_STOP_MS and self._wheels_settled():
            self.wall_backup_start_x = self.x_m
            self.wall_backup_start_y = self.y_m
            self._request("straight", {
                "distance_mm": self.WALL_BACKUP_MM,
                "allowable_error_mm": self.WALL_BACKUP_ERROR_MM,
                "backwards": True,
            }, now)
            self.recovery = "backup"
        elif elapsed >= self.SETTLE_TIMEOUT_MS:
            raise RuntimeError("Wheels did not settle at the wall")
    elif self._motion_done(now):
        if self.shared.wall_pressed:
            raise RuntimeError("Bumper remained pressed during wall recovery")
        if self.recovery == "backup":
            dx = self.x_m - self.wall_backup_start_x
            dy = self.y_m - self.wall_backup_start_y
            self.wall_backup_mm = 1000 * math.sqrt(dx * dx + dy * dy)
            if self.expected_wall and not self._near(
                    self.waypoints[self.index][1]["exit_mm"], self.VIA_RADIUS_MM):
                raise RuntimeError("Wall backup ended outside the cage line corridor")
            turn = {"desired_angle_deg": self.WALL_TURN_DEG,
                    "trim_pulse_ms": self.NAV_TRIM_PULSE_MS,
                    "trim_brake_ms": self.NAV_TRIM_BRAKE_MS}
            if self.expected_wall:
                target = self.waypoints[self.index][1].get("recovery_toward_mm")
                if target is not None:
                    self.wall_aim_heading_rad = self._bearing(target)
                    turn["desired_angle_deg"] = math.degrees(self._wrap_pi(
                        self.wall_aim_heading_rad - self.shared.heading_rad))
                    turn["angle_tolerance_deg"] = self.WALL_EXIT_TOL_DEG
                    turn["timeout_ms"] = 6500
            self._request("turn", turn, now)
            self.recovery = "turn"
        else:
            self.wall_turn_deg = math.degrees(self.tasks["turn"].turn_progress_rad)
            self.recovery = None
            if not self.expected_wall:
                raise RuntimeError("Unexpected bumper contact; recovery completed")
            self._advance()
