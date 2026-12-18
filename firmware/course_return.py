"""Late-loaded route and lap checks for the CP4A to CP8 return."""
from math import atan2, isfinite, pi, radians
from time import ticks_diff
from GPS import CP4A, CP4B, CP4C, CP4D, CP5, CP6, CP7

# A point inside the printed finish circle, 35 mm from the dot along the
# incoming reverse diagonal. Preserve room for the chassis at the mat edges.
FINISH_POINT = (125, 775)
RETURN_WAYPOINTS = (
    ("imu", {"until_mm": CP4A, "radius_mm": 85, "circle_lap": True,
             "cruise_rad_s": 3.5}),
    ("turn", {"toward_mm": CP5, "angle_tolerance_deg": 2.5, "timeout_ms": 6500}),
    ("imu", {"until_mm": CP6, "via_mm": (CP5,), "radius_mm": 50,
             "stop_on_pass": True, "gap_from_cp4": True, "cruise_rad_s": 3.5}),
    ("turn", {"toward_mm": CP7, "angle_tolerance_deg": 2.5, "timeout_ms": 8500}),
    ("straight", {"target_map_mm": CP7, "allowable_error_mm": 36}),
    ("turn", {"away_from_mm": FINISH_POINT, "angle_tolerance_deg": 2.0, "timeout_ms": 8500}),
    ("straight", {"target_map_mm": FINISH_POINT, "allowable_error_mm": 20,
                  "backwards": True, "max_forward_speed_rad_s": 2.5, "finish_cp8": True}),
)

LAP_GATES = ((CP4B, pi / 2), (CP4C, 0.0), (CP4D, -pi / 2))
LAP_EXIT_MIN_M = 1.08
LAP_LIMIT_M = 1.48
# The slalom tape starts near X=1150 mm and runs through CP5 at Y=100 mm.
# Allow the forward sensor bar to see the tape before the axle gets there.
GAP_TAPE_START_WINDOW_M = 1.200
GAP_MIN_X_M = 1.065


def begin_lap(gps, now):
    if (not gps._near(CP4A, 85) or
            abs(gps._wrap_pi(gps.shared.heading_rad - pi)) > radians(32)):
        raise RuntimeError("CP4 lap needs a westbound start near CP4A")
    gps.lap_start_wheel_m = gps.previous_wheel_m
    gps.lap_progress_m = 0.0
    gps.lap_gate_count = 0
    gps.lap_done = False
    gps.lap_last_progress_ms = now
    gps.lap_progress_mark = 0.0


def poll_lap(gps, task, now):
    progress = gps.forward_sign * (gps.previous_wheel_m - gps.lap_start_wheel_m)
    gps.lap_progress_m = progress
    if not task.running:
        raise RuntimeError("Circle tape lost (%s)" % (task.error or task.stop_reason))
    if progress < -0.025 or progress >= LAP_LIMIT_M:
        raise RuntimeError("Circle distance outside lap limit: %.0f mm, %d of 3 gates" %
                           (progress * 1000, gps.lap_gate_count))
    if progress - gps.lap_progress_mark >= 0.012:
        gps.lap_progress_mark = progress
        gps.lap_last_progress_ms = now
    elif ticks_diff(now, gps.lap_last_progress_ms) >= gps.LINE_PROGRESS_TIMEOUT_MS:
        raise RuntimeError("Circle made less than 12 mm progress in 5 s")
    if ticks_diff(now, gps.phase_ms) >= gps.LINE_TIMEOUT_MS:
        raise RuntimeError("Circle timed out")
    if task.state != task.FOLLOW_TARGET or not task.on_line:
        return False
    gate = gps.lap_gate_count
    heading = gps.shared.heading_rad
    if gate < len(LAP_GATES):
        point, heading_at_gate = LAP_GATES[gate]
        if gps._near(point, 85) and abs(gps._wrap_pi(heading - heading_at_gate)) <= radians(50):
            gps.lap_gate_count += 1
    elif progress >= LAP_EXIT_MIN_M and gps._near(CP4A, 110):
        task.limit_line_speed(2.0)
        if (gps._near(CP4A, 70) and
                abs(gps._wrap_pi(heading - pi)) <= radians(18)):
            task.stop("gps_handoff", brake=True)
            gps.line_brake_ms = now
            gps.line_still_ms = None
    return False


def begin_gap(task, now):
    x, y = task.gps.get_coordinates()
    if not 1.22 <= x <= 1.38 or abs(y - 0.1) > 0.075:
        raise RuntimeError("CP5 gap start is outside CP4A")
    heading = task.shared.heading_rad
    aim = atan2(CP5[1] / 1000 - y, CP5[0] / 1000 - x)
    if abs(task.gps._wrap_pi(heading - aim)) > radians(12):
        raise RuntimeError("CP5 gap started without alignment toward the tape")
    task.gps.gap_entry_heading_rad = heading
    task.gps.gap_saw_white = False
    task.gps.gap_peak_weight = 0.0
    task.gap_start_x = x
    task.gap_start_ms = now
    task.gap_heading_rad = aim
    task.gap_white = task.gap_hits = 0


def poll_gap(self, centroid, now):
    gps = self.gps
    x, y = gps.get_coordinates()
    if (self.gap_start_x - x >= 0.310 or x <= GAP_MIN_X_M or
            ticks_diff(now, self.gap_start_ms) >= 7500):
        raise RuntimeError("CP5 tape was not reacquired within the gap limit")
    heading = self.shared.heading_rad
    yaw = gps.yaw_rate_rad_s()
    if abs(y - 0.1) > 0.080 or abs(gps._wrap_pi(pi - heading)) > 0.50 or not isfinite(yaw):
        raise RuntimeError("CP5 gap left the westbound approach corridor")
    if not gps.gap_saw_white:
        self.gap_white = self.gap_white + 1 if centroid is None else 0
        gps.gap_saw_white = self.gap_white >= 3
    in_window = gps.gap_saw_white and x <= GAP_TAPE_START_WINDOW_M
    if in_window:
        gps.gap_peak_weight = max(gps.gap_peak_weight, self.sensor.peak_weight)
    # Do not steer from tape until three consecutive readings confirm the
    # far side of the gap. The calibrated array edges count toward this.
    if in_window and centroid is not None:
        self.gap_hits += 1
        if self.gap_hits >= 3:
            self.state = self.FOLLOW_TARGET
            gps.cp5_tape_reacquired = True
            self._follow_sample(centroid, now)
            return
    else:
        self.gap_hits = 0
    steer = 3.0 * gps._wrap_pi(self.gap_heading_rad - heading) - 0.35 * yaw
    speed = min(1.8, self.base_speed)
    steer = max(-0.70, min(0.70, steer))
    self.left_data.velocity_setpoint = -speed + steer
    self.right_data.velocity_setpoint = -speed - steer


def check_finish_start(x, y, distance_mm, backwards, until_wall, target_mm, speed):
    if (not backwards or until_wall or target_mm != FINISH_POINT or speed > 2.5 or
            not 300 <= distance_mm <= 480 or abs(x - 0.400) > 0.065 or abs(y - 0.500) > 0.065):
        raise RuntimeError("CP8 reverse must start in the CP7 corridor")


def finish_at_limit(gps):
    x, y = gps.get_coordinates()
    return x <= 0.105 or y >= 0.795
