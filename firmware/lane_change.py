"""Lane-change motion steps, kept separate to limit boot compiler memory."""

from math import cos, pi, sin
from time import ticks_ms, ticks_diff


def lane_step(self, now, centroid):
    dt_ms = ticks_diff(now, self.previous_ms)
    if dt_ms <= 0 or dt_ms > 200:
        raise RuntimeError("Missed lane-change steering deadline")
    self.previous_ms = now
    relative_heading = (self.gps.heading_rad() - self.heading_start + pi) % (2 * pi) - pi
    if self.reacquire_y_m is None:
        forward_speed = 0.5 * self.gps.forward_sign * self.gps.wheel_radius_m * (
            self.left_data.measured_speed_rad_s + self.right_data.measured_speed_rad_s
        )
        self.y_estimate_m += forward_speed * sin(relative_heading) * dt_ms / 1000
        lateral_travel = self.lane_direction * self.y_estimate_m
        in_capture_band = lateral_travel >= self.TARGET_REACQUIRE_MIN_M
    else:
        map_y = self.shared.y_m
        lateral_travel = self.map_y_direction * (map_y - self.depart_y_m)
        in_capture_band = abs(self.reacquire_y_m - map_y) <= self.MAP_CAPTURE_TOL_M
    self.lane_lateral_m = lateral_travel
    self.lane_heading_rad = relative_heading
    if ticks_diff(now, self.turn_start_ms) >= self.lane_timeout_ms:
        phase = "departure" if self.state == self.DEPART else (
            "return scan" if self.return_scan else "target approach")
        raise RuntimeError("Lane tape not acquired during %s: lateral %.0f mm, heading %.1f deg, cleared %s, QTR peak %.2f" %
                           (phase, 1000 * lateral_travel, relative_heading * 180 / pi,
                            self.cleared_start_line, self.search_peak))

    if not self.cleared_start_line:
        self.white_count = self.white_count + 1 if centroid is None else 0
        self.cleared_start_line = self.white_count >= self.WHITE_CONFIRM_SAMPLES
    if self.state == self.DEPART and lateral_travel >= self.turn_back_at_m:
        self.state = self.TURN_BACK

    in_capture_zone = self.state == self.TURN_BACK and in_capture_band
    if in_capture_zone:
        self.search_peak = max(self.search_peak, self.sensor.peak_weight)

    # GPS separation can establish that the launch tape is behind us
    # even when weak reflections prevented a clean white interval.
    separated = self.cleared_start_line or (
        self.reacquire_y_m is not None and lateral_travel >= self.TARGET_REACQUIRE_MIN_M
        and self.sensor.peak_weight >= self.TARGET_PEAK_WITHOUT_WHITE
    )
    if (in_capture_zone and separated and
            abs(relative_heading) <= self.TARGET_ALIGN_MAX_RAD and centroid is not None):
        self.target_count += 1
    else:
        self.target_count = 0

    if self.target_count >= self.TARGET_CONFIRM_SAMPLES:
        self.state = self.FOLLOW_TARGET
        self.lane_capture_m = self.gps.get_coordinates()
        self.filtered_centroid = centroid
        self.filtered_yaw_rate = self.gps.yaw_rate_rad_s()
        self.previous_correction = self.edge_demand = 0.0
        self.loss_started_ms = None
        self.reacquire_samples = 0
        self._use_tape_tracking_feedback()
        self._follow_sample(centroid, now)
        return

    if self.state == self.DEPART:
        if self.lane_direction * relative_heading < -self.WRONG_DEPARTURE_RAD:
            raise RuntimeError("Lane departure heading moved opposite to the requested turn")
        # Keep the departure bias in the requested direction even if
        # the gyro transiently reports a yaw rate with the opposite sign.
        remaining = max(0.0, self.DEPART_HEADING_RAD - self.lane_direction * relative_heading)
        self._steer_forward(self.lane_direction * min(1.0, self.LANE_HEADING_KP * remaining))
        return
    elif self.target_count:
        desired_heading = 0.0
    else:
        # Scan across the expected lane, then make one shallow return
        # pass if the first crossing did not yield a usable centroid.
        if lateral_travel >= self.search_outer_m:
            self.return_scan = True
        if self.return_scan and lateral_travel <= self.search_inner_m:
            raise RuntimeError("Lane tape missed on both passes: lateral %.0f mm, cleared %s, QTR peak %.2f" %
                               (1000 * lateral_travel, self.cleared_start_line, self.search_peak))
        direction = -self.lane_direction if self.return_scan else self.lane_direction
        desired_heading = direction * self.APPROACH_HEADING_RAD
    rate = self.LANE_HEADING_KP * (desired_heading - relative_heading)
    rate = max(-self.YAW_RATE_RAD_S, min(self.YAW_RATE_RAD_S, rate))
    self._steer_forward(self.YAW_KP * (rate - self.gps.yaw_rate_rad_s()))


def update_lane(self):
    if not self.running:
        return
    try:
        now = ticks_ms()
        centroid = self.sensor.update()
        if self.state == self.FOLLOW_START:
            ready = self._ready_to_depart(now)
            if not ready and self.depart_gate_m is not None:
                self._launch_straight()
            elif ready and (centroid is not None or self.depart_gate_m is not None):
                if centroid is None:
                    raise RuntimeError("Launch tape missing at GPS departure point")
                self.state = self.DEPART
                self.heading_start = self.gps.heading_rad()
                self.turn_back_at_m = self.TURN_BACK_AT_M
                self.search_outer_m = self.SEARCH_OUTER_M
                self.search_inner_m = self.SEARCH_INNER_M
                self.lane_timeout_ms = self.MANEUVER_TIMEOUT_MS
                if self.reacquire_y_m is not None:
                    self.depart_y_m = self.shared.y_m
                    self.map_y_direction = self.lane_direction if cos(self.shared.heading_rad) >= 0 else -self.lane_direction
                    offset = self.map_y_direction * (self.reacquire_y_m - self.depart_y_m)
                    if offset <= self.MAP_CAPTURE_TOL_M:
                        raise ValueError("Lane target Y must be on the departure side of the launch tape")
                    self.turn_back_at_m = max(0.0, offset - self.MAP_TURN_BACK_LEAD_M)
                    self.search_outer_m = offset + 0.012
                    self.search_inner_m = offset - self.MAP_CAPTURE_TOL_M
                    self.lane_timeout_ms = self.MAP_LANE_TIMEOUT_MS
                self.y_estimate_m = 0.0
                self.lane_lateral_m = self.lane_heading_rad = self.search_peak = 0.0
                self.return_scan = False
                self.turn_start_ms = self.previous_ms = now
                self.white_count = self.target_count = 0
                self.cleared_start_line = self.on_line = False
                self.sensor.robust_centroid = True
                self.sensor.centroid_mm = None
                self._steer_forward(self.lane_direction)
            else:
                self._follow_sample(centroid, now)
        elif self.state == self.FOLLOW_TARGET:
            self._follow_sample(centroid, now)
        else:
            self._lane_step(now, centroid)
    except Exception as exc:
        self.error = str(exc)
        self.stop("error")
