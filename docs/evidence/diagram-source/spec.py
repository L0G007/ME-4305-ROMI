"""Code-oriented diagram specification for the final Thursday firmware."""
from dataclasses import dataclass, field

@dataclass
class Diagram:
    slug: str
    title: str
    original: str
    source: str
    note: str
    layout: str = "TB"
    nodes: dict = field(default_factory=dict)
    edges: list = field(default_factory=list)
    rows: list = field(default_factory=list)

    def n(self, key, title, *actions, kind="state"):
        self.nodes[key] = (title, actions, kind)
        return self
    def e(self, src, dst, guard="", *, back=False):
        self.edges.append((src,dst,guard,back))
        return self
    def loop(self, key, guard):
        return self.e(key,key,guard,back=True)
    def row(self,*keys):
        self.rows.append(keys); return self

D=[]
def make(slug,title,base,source,note,layout="TB",entry=True):
    orig=f"ME4305TPST_{base}(1).txt" if base else "ME4305LAB0x05TD.drawio"
    d=Diagram(slug,title,orig,source,note,layout)
    D.append(d)
    if entry:
        d.n("start","START",kind="entry")
    return d

d=make("task-diagram","Task diagram: final Romi runtime",None,
       "main.py: poll_wall(), update_pose(), steer(), drive_left(); cotask.py; SwitchDriver.py; taskwall.py",
       "PER gives a release target. PRI gives the real dispatch policy: the wheel pair runs first when due; the other jobs are checked in the listed scan order if due and there is slack. An overdue job may run after the wheel pair; urgent GC can defer the scan. The PC12 ISR is hardware dispatched. B1 is polled. See pages 2–7 for the corresponding state diagrams and startup.",entry=False)
d.n("irq","PC12 ISR","PER: N/A (enabled edge)","PRI: hardware interrupt","SwitchDriver._callback()",kind="task")
d.n("poll","WALL + B1 POLL","PER: 10 ms","PRI: normal scan 1","poll_wall()",kind="task")
d.n("pose","POSE + ROUTE","PER: 20 ms","PRI: normal scan 2","update_pose() → GPS.update()",kind="task")
d.n("steer","ACTIVE STEERING","PER: 20 ms","PRI: normal scan 3","steer() → one active generator",kind="task")
d.n("wheel","WHEEL PAIR (L, R)","PER: 10 ms","PRI: first when due; L then R","TaskMotor.velocity_control() × 2",kind="task")
d.e("irq","poll","WallEventQueue\nFIFO<uint16>[16]").e("poll","pose","SharedData.wall, wall_pressed\nbool, bool")
d.e("pose","steer","requested_task\nstr | None\nrequested_args\ndict | None\npose / yaw (float)")
d.e("steer","pose","last_started_task\nstr | None\nrunning / completed\nbool",back=True)
d.e("steer","wheel","MotorData per wheel\nvelocity_setpoint\nfloat (rad/s)\nbrake_at_zero: bool")
d.e("wheel","steer","measured_speed_rad_s\nestimated_speed_rad_s\nlimited_voltage_V\nfloat fields",back=True)
d.e("wheel","pose","Observer.get_displacement_rad(): float\nObserver.position_rad: float; measured_speed_rad_s: float",back=True)

d=make("wall-isr-std","PC12 edge callback","WALL",
       "SwitchDriver.py: _callback(), run(); taskwall.py: WallEventQueue.put()",
       "Diagram states describe an ISR invocation and the time between calls. PC12 is configured for rising and falling edges. Bit 4 is 1 for release and 0 for press. The queue is preallocated; put() returns False if full, and the ISR does not retry. Two debounce passes, advanced by TaskWall.update(), reenable the interrupt.")
d.n("s0","S0: ARMED","ExtInt enabled")
d.n("s1","S1: _callback(ISR_src)","_db_mask[0] |= 1 << ISR_src","_callbacks[ISR_src].disable()","value = ISR_src | (pin.value() << 4)","_event_queue.put(value, in_ISR=True)")
d.n("s2","S2: MASKED","return from _callback()","PC12 level remains readable")
d.e("start","s0","ExtInt(...) configured").e("s0","s1","enabled rising or falling edge")
d.e("s1","s2","always").e("s2","s0","run(): reenable_mask & (1 << ISR_src)",back=True)
d.loop("s2","line still masked")

d=make("wall-poll-std","Wall and B1 poll","WALL",
       "main.py: poll_wall(); taskwall.py: TaskWall.update(); GPS.py: service_contact()",
       "States describe one scheduled invocation. When pressed is true, contact may be detected from the physical level even while the ISR is masked. get_nowait() protects its pop by masking IRQs. Debounce service advances only after ticks_diff(now, last_debounce_ms) >= 30. GPS.service_contact() runs in this callback, so contact handling does not wait for the next pose tick.")
d.n("s0","S0: SAMPLE + LATCH","pressed = pin.value() == 0","event = event_queue.get_nowait()","shared.wall_pressed = pressed","if contact and armed: latch wall; armed = False","on contact: released_since_ms = None")
d.n("s1","S1: SERVICE CONTACT + B1","gps.service_contact()","if not button.value(): stop_pressed_ms = None","elif stop_pressed_ms is None: save now")
d.n("s2","S2: YIELD","return to cotask")
d.n("s3","S3: STOP","raise KeyboardInterrupt")
d.e("start","s0","poll_wall()").e("s0","s1","always")
d.e("s1","s3","button.value() and prior hold ≥ 30 ms")
d.e("s1","s2","B1 released or pressed < 30 ms")
d.e("s2","s0","next 10 ms release dispatched",back=True)
d.row("s2","s3")
d.note += " contact = pressed or (event is not None and (event & 0x10) == 0). A clear interval of at least 30 ms rearms the latch."

d=make("gps-route-std","GPS pose update and route dispatch","DICTATOR",
       "GPS.py: update(), _motion_done(), _request_claimed(), _advance(), _begin_waypoint()",
       "For the running state, read the outgoing guards in firmware if/elif order: recovery, contact, active action, available row, otherwise segment done. _motion_done() waits for the correct task to claim its request, then checks completion or tape/settle guards. A request unclaimed after 1000 ms is an error. Completed stops the loaded segment only; main() handles phase loading separately.")
d.n("s0","S0: UPDATE","if not running: return","_update_position()","now = ticks_ms()")
d.n("s1","S1: RECOVER","_service_wall(now)","or _begin_wall_recovery(now)")
d.n("s2","S2: ACTIVE ACTION","if _motion_done(now): _advance()","_advance(): index += 1; action = None")
d.n("s3","S3: DISPATCH ROW","_begin_waypoint(now)","shared.request_task(name, args)")
d.n("s4","S4: SEGMENT DONE","completed = True","running = False")
d.n("s5","S5: ERROR","error = exc","stop('gps_error')")
d.e("start","s0","update_pose() → GPS.update()")
d.e("s0","s1","recovery is not None\nor contact latched / held")
d.e("s0","s2","elif action is not None")
d.e("s0","s3","elif index < len(waypoints)")
d.e("s0","s4","else")
d.e("s0","s5","except Exception")
# These branches all return to the same loop boundary; a shared guard avoids reverse edge crossings.
d.loop("s0","running: next pose release")
d.row("s1","s2","s3").row("s4","s5")
d.note += " S1–S3 each return after one call; the self-loop is the next scheduled invocation while running. Any exception from S0–S3 takes S5."

d=make("steering-dispatch-std","Steering generator dispatch","LINE",
       "main.py: steer(); share.py: SharedData; tasktape.py, taskstraight.py, taskturn.py",
       "One generator per service call. The owner takes precedence over a pending request. last_wheels is the diagnostic snapshot read before calling the generator; it is not a sampled time series. The dispatched behaviors are diagrammed on pages 8, 9, 12 and 13.")
d.n("s0","S0: SAMPLE + SELECT","if either velocity_setpoint != 0:","    copy last_wheels[0:7] fields","name = shared.active_task or shared.requested_task")
d.n("s1","S1: RUN ONE GENERATOR","next(steering_steps[name])")
d.n("s2","S2: TIMESTAMP + YIELD","last_steer_ms = ticks_ms()","return to scheduler")
d.e("start","s0","steer()").e("s0","s1","name is not None")
d.e("s0","s2","name is None").e("s1","s2","generator yields")
d.e("s2","s0","next 20 ms release dispatched",back=True)

d=make("motor-std","Wheel velocity service (left and right)","MOTOR",
       "taskmotor.py: velocity_control(), stop(); ClosedLoop.py: update(); observer.py",
       "States are code blocks in one motor callback, not a state attribute. The scheduler invokes left then right. The left wrapper rejects driving if pose or steering updates are stale for more than 150 ms. In S1 a zero effort holds an already enabled driver only when brake_at_zero is set. The observer is updated after either voltage path; an external stop() disables the driver and resets PI.")
d.n("s0","S0: SAMPLE + SELECT FEEDBACK","encoder.update()","measured = encoder.get_velocity() * RAD_PER_TICK","update filtered_speed_rad_s","if dt_us >= 2 * MOTOR_PERIOD_US: observer.reset()","requested = data.velocity_setpoint")
d.n("s1","S1: ZERO REQUEST","if enabled: motor.set_effort(0)","if not brake_at_zero: disable if enabled","controller.reset(); voltage = 0.0")
d.n("s2","S2: VELOCITY CONTROL","apply slew; select estimate; set PI limits","if not enabled: motor.enable()","voltage = motor.set_voltage(controller.update(estimate))")
d.n("s3","S3: OBSERVER + YIELD","data.limited_voltage_V = voltage","observer.update(voltage, position)")
d.e("start","s0","velocity_control()")
d.e("s0","s1","requested == 0.0").e("s0","s2","requested != 0.0")
d.e("s1","s3","always").e("s2","s3","always")
d.e("s3","s0","next 10 ms wheel-pair release",back=True).row("s1","s2")

d=make("start-stop-std","Startup, phase loading and shutdown","USER",
       "main.py: wait_for_b1(), scheduler.run(), _phase_end(), _attach_motion(); runmark.py; runresult.py",
       "This is the main program supervisor, outside the periodic task list. wait_for_b1() requires stable False, True, then False, 30 ms for each. When a segment finishes, the chassis is stopped before the next attachment. The practice report records a MemoryError importing TaskTurn at the row 16 handoff; no request for that pivot was issued.")
d.n("s0","S0: INIT","instantiate drivers, observers and jobs","attach launch controller; prepare log")
d.n("s1","S1: WAIT FOR B1","wait_for_b1(button)","stable False → True → False")
d.n("s2","S2: RUN LOADED SEGMENT","gps.start(behaviors) on first run","scheduler.run(gps)")
d.n("s3","S3: ATTACH NEXT PHASE","left_task.stop(); right_task.stop()","drop prior controllers; gc.collect()","runmark.checkpoint(..., gps.index + 1, ...)","_attach_line(...) or _attach_motion(...)")
d.n("s4","S4: SHUTDOWN / REPORT","left_task.stop(); right_task.stop()","runmark.short_result(...); gps.stop(); wall.stop()","runresult.save(...) if started")
d.e("start","s0").e("s0","s1","init succeeds").e("s1","s2","wait_for_b1() returns")
d.e("s2","s3","gps.completed and next phase required")
d.e("s3","s2","gps.continue_route(...) succeeds",back=True)
d.e("s2","s4","route finished or exception").e("s3","s4","attachment raises an exception")
d.note += " Continue uses gps.continue_route(...) and preserves pose; it does not call gps.start() again."

d=make("lane-std","TaskIMU: mapped lane change","LINE",
       "taskIMU.py: start(), _ready_to_depart(), update(), _lane_step(); GPS.py: _line_done()",
       "S0 and S5 are inherited TaskTape states. The plotted full-mode request uses lane_change=True, departure waypoint (400, 800) mm and reacquire Y=600 mm. The code's projected map gate, not its 800 ms fallback, activates DEPART. The capture counter requires in_capture_zone, separated, |relative_heading| <= 0.42 rad, and valid centroid. Exceptions from any running state go to DONE via stop('error').")
d.n("s0","S0: IDLE","wait in taskimu_gen_fcn()","start(**requested_args) on ownership")
d.n("s1","S1: FOLLOW_START","centroid = sensor.update()","if not ready: _launch_straight()")
d.n("s2","S2: DEPART","_lane_step(now, centroid)","update lateral_travel and white_count","_steer_forward(departure correction)")
d.n("s3","S3: TURN_BACK","update target_count in capture band","scan toward/through target band","_steer_forward(heading/yaw correction)")
d.n("s4","S4: FOLLOW_TARGET","_use_tape_tracking_feedback() at capture","_follow_sample(centroid, now)")
d.n("s5","S5: DONE","stop(reason, brake=...)","zero wheel requests; release 'imu'")
d.e("start","s0").e("s0","s1",'shared.is_task_requested("imu")\nand lane_change and claim succeeds')
d.e("s1","s2","_ready_to_depart(now) and centroid is not None")
d.e("s1","s5","ready and centroid is None")
d.loop("s1","not ready")
d.e("s2","s3","lateral_travel >= turn_back_at_m")
d.loop("s2","lateral_travel < turn_back_at_m")
d.e("s3","s4","target_count >= TARGET_CONFIRM_SAMPLES (= 3)")
d.loop("s3","target_count < 3 and no error")
d.e("s4","s5","GPS calls stop('gps_handoff', brake=True)\nor line tracking stops")
d.loop("s4","running and no stop")

d=make("slalom-gap-std","TaskTape: following and gap acquisition","LINE",
       "tasktape.py: start(), update(), _follow_sample(), stop(); course_return.py: poll_gap()",
       "FOLLOW_TARGET is also used for the CP4 lap. For the planned gap, use course_return's heading/corridor guards and require gap_saw_white before counting hits at x <= GAP_TAPE_START_WINDOW_M (1.200 m). In S4, loss recovery is an inner code branch (120 ms centered, 420 ms at edge); it is not another TaskTape.state. The archived run did not execute the CP5 gap.")
d.n("s0","S0: IDLE","start(**requested_args) after claim","state = CROSS_GAP if gap_from_cp4 else FOLLOW_TARGET")
d.n("s6","S6: CROSS_GAP","centroid = sensor.update()","return_course.poll_gap(self, centroid, now)","hold westbound bearing; count white and tape hits")
d.n("s4","S4: FOLLOW_TARGET","_follow_sample(centroid, now)","_smooth_requests(centroid) on valid tape")
d.n("s5","S5: DONE","stop(reason, brake=...)","shared.complete_task('imu')")
d.e("start","s0").e("s0","s6","request claimed and gap_from_cp4")
d.e("s0","s4","request claimed and not gap_from_cp4")
d.e("s6","s4","gap_saw_white and x <= 1.200\nand gap_hits >= 3")
d.e("s6","s5","gap guard raises")
d.loop("s6","within limits; not yet confirmed")
d.e("s4","s5","GPS handoff, fault, or loss timeout")
d.loop("s4","running and no stop")

d=make("circle-std","CP4 lap: gate counter and braking","LINE",
       "course_return.py: begin_lap(), poll_lap(); GPS.py: _line_done()",
       "Each gate increment requires task.state == FOLLOW_TARGET, task.on_line, radius <= 85 mm and |wrapped heading error| <= 50°. Gate references are north (B), east (C), south (D). These are control phases indexed by lap_gate_count, not separate TaskTape constants. Aborts include distance >= 1.48 m, lack of progress, tape loss, timeouts, and failed final position check.")
d.n("s0","S0: INIT LAP","begin_lap(gps, now)","lap_gate_count = 0; save lap_start_wheel_m")
d.n("s1","S1: EXPECT B","poll_lap(...): if B gate valid","lap_gate_count += 1")
d.n("s2","S2: EXPECT C","poll_lap(...): if C gate valid","lap_gate_count += 1")
d.n("s3","S3: EXPECT D","poll_lap(...): if D gate valid","lap_gate_count += 1")
d.n("s4","S4: RETURN TO A","if progress >= LAP_EXIT_MIN_M and _near(CP4A, 110):","task.limit_line_speed(2.0)")
d.n("s5","S5: BRAKE / SETTLE","task.stop('gps_handoff', brake=True)","line_brake_ms = now; _line_done() waits")
d.n("s6","S6: HANDOFF","lap_done = True; _advance()")
d.e("start","s0","near(CP4A, 85) and west error <= 32°")
d.e("s0","s1","always").e("s1","s2","lap_gate_count == 1")
d.e("s2","s3","lap_gate_count == 2").e("s3","s4","lap_gate_count == 3")
d.loop("s1","B not yet valid").loop("s2","C not yet valid").loop("s3","D not yet valid")
d.e("s4","s5","progress >= 1.08 m and _near(CP4A, 70)\nand west heading error <= 18°")
d.e("s5","s6","_wheels_settled() and no drift for >= 100 ms\nand _near(CP4A, line_radius_mm)")
d.loop("s5","not yet settled; before timeout")

d=make("garage-wall-std","GPS wall recovery substates","WALL",
       "GPS.py: service_contact(), _begin_wall_recovery(), _service_wall()",
       "The block is driven by GPS.recovery. The approach straight request has until_wall=True, a 400 mm distance bound, and 2.0 rad/s cap. Unexpected or repeated contact faults the full-run logic. A held bumper at motion completion, a bad backup endpoint, and a settle timeout also fault. The firmware calls GPS._service_wall() on this route; do not substitute the alternative helper.")
d.n("s0","S0: WALL APPROACH","_request('straight', request, now)","recovery = None")
d.n("s1","S1: recovery == 'brake'","tasks[action].stop('wall_contact')","brake_at_zero = True; shared.wall = False","action = None; phase_ms = now")
d.n("s2","S2: recovery == 'backup'","_request('straight', distance_mm=50,","    backwards=True, allowable_error_mm=5)¹")
d.n("s3","S3: recovery == 'turn'","_request('turn', desired_angle_deg=90)¹")
d.n("s4","S4: ADVANCE","recovery = None; _advance()")
d.e("start","s0",'waypoints[index][0] == "wall"').loop("s0","not shared.wall and not wall_pressed")
d.e("s0","s1","(shared.wall or shared.wall_pressed)\nand expected_wall")
d.e("s1","s2","elapsed >= WALL_STOP_MS (120)\nand _wheels_settled()")
d.loop("s1","waiting for settle; no fault")
d.e("s2","s3","_motion_done(now) and not shared.wall_pressed\nand _near(exit_mm, VIA_RADIUS_MM)")
d.loop("s2","not _motion_done(now)")
d.e("s3","s4","_motion_done(now) and not shared.wall_pressed")
d.loop("s3","not _motion_done(now)")
d.note += " ¹ Options are shown inline for space; _request() actually receives an argument dict and now."

d=make("pivot-std","TaskTurn: relative heading control","TURN",
       "taskturn.py: taskturn_gen_fcn(), start(), update(), _complete(), _fail()",
       "S0–S4 match TaskTurn.state constants. The trim/brake logic runs inside S1. prev_heading denotes heading_previous_rad. settle_ok means in_tolerance, abs(yaw_rate) <= 2°/s, and wheel_speed <= 0.45 rad/s. If any test fails the timer is reset. Another claimed request can start a new turn after release.")
d.n("s0","S0: S_WAIT","if shared.is_task_requested('turn'):","    start(**args)")
d.n("s1","S1: S_TURN","turn_progress_rad += _wrap_pi(heading - prev_heading)","heading_error = desired_angle_rad - turn_progress_rad","_trim_command(...) / brake / _write_turn_command(...)")
d.n("s2","S2: S_COMPLETE","_complete(): completed = True","_release()")
d.n("s3","S3: S_STOP","stop(reason); _release()")
d.n("s4","S4: S_ERROR","_fail(exc); _release()")
d.e("start","s0").loop("s0","no pending turn")
d.e("s0","s1","valid args and shared.begin_task('turn')")
d.e("s1","s2","settle_ok and ticks_diff(now,\nsettle_started_ms) >= 180")
d.loop("s1","running and settle window not met")
d.e("s1","s3","stop(reason) called")
d.e("s1","s4","except Exception as exc").e("s0","s4","start(**args) raises")
d.row("s3","s2","s4")

d=make("straight-std","TaskStraight: drive and verify endpoint","STRAIGHT",
       "taskstraight.py: start(), _begin_settle(), _complete(); straight_motion.py: update()",
       "S0–S5 match TaskStraight.state constants. Bumper recovery stops the approach externally; until_wall and remaining_m <= 0 without contact is an error. Other error causes include timeouts, direction/overspeed checks, failed endpoint verify, and the CP8 edge guard. Another request can start a new drive after release.")
d.n("s0","S0: S_WAIT","if shared.is_task_requested('straight'):","    start(**args)")
d.n("s1","S1: S_DRIVE","dx, dy = _gps_delta_m()","compute remaining_m, cross_track_m, in_radius","_drive_control(remaining_m, cross_track_m) if driving")
d.n("s2","S2: S_SETTLE","_zero_wheel_requests(brake=True) at entry","settle_count += 1 if peak_speed <= 0.35; else reset","when count reached: _verify_gps_endpoint()")
d.n("s3","S3: S_COMPLETE","_complete(); completed = True; _release()")
d.n("s4","S4: S_STOP","stop(reason); _release()")
d.n("s5","S5: S_ERROR","_fail(exc); _release()")
d.e("start","s0").loop("s0","no pending straight")
d.e("s0","s1","valid args and shared.begin_task('straight')")
d.e("s1","s2","not until_wall and in_radius\nand remaining_m <= _gps_stop_lead_m(tolerance_m)")
d.loop("s1","drive guard remains true; no fault")
d.e("s2","s3","settle_count >= GPS_SETTLE_SAMPLES (= 4)\nand gps_endpoint_error_mm <= allowable_error_mm")
d.loop("s2","settle_count < 4 and settle_elapsed <= 700 ms")
d.e("s1","s4","stop(reason) called").e("s1","s5","drive guard raises").e("s2","s5","verify raises or settle timeout")
d.row("s4","s2","s5")

d=make("feedback-block","Supplement: nested steering and wheel feedback",None,
       "line_sensor.py; tasktape.py: _smooth_requests(); taskmotor.py; ClosedLoop.py; observer.py",
       "This is a control block diagram rather than a scheduled task list. Tape uses filtered encoder feedback for PI while the observer still advances. Other modes can use the observer, with low-speed blending in directional drive. GPS uses wheel displacement independently of the feedback value selected by PI.",layout="LR",entry=False)
d.n("sense","LineSensor + IMU","centroid_mm, yaw_rate_rad_s()",kind="block")
d.n("steer","TaskTape._smooth_requests()","vL = -speed + correction","vR = -speed - correction",kind="block")
d.n("pi","ClosedLoop.update() × 2","error_now = vel_need - meas","clip PI voltage; anti-windup",kind="block")
d.n("drive","MotorDriver + Romi","set_voltage(voltage_sat)",kind="block")
d.n("encoder","EncoderDriver + Observer","measured/filter/estimate selection",kind="block")
d.e("sense","steer","mm, rad/s").e("steer","pi","request (rad/s)").e("pi","drive","volts")
d.e("drive","encoder","position, applied V").e("encoder","pi","wheel feedback (rad/s)",back=True).e("drive","sense","motion changes offset and yaw",back=True)

# Descriptive words use Title Case; callable identifiers retain source spelling.
TITLES = {
    "task-diagram": "Final Runtime Task Diagram",
    "wall-isr-std": "SwitchDriver._callback(): Bumper Interrupt and Debounce",
    "wall-poll-std": "poll_wall(): Bumper Poll and User Button Stop",
    "gps-route-std": "GPS.update(): Pose and Route Dispatch",
    "steering-dispatch-std": "steer(): Behavior Generator Dispatch",
    "motor-std": "TaskMotor.velocity_control(): Wheel Service",
    "start-stop-std": "main(): Startup, Phase Loading, and Shutdown",
    "lane-std": "TaskIMU.update(): Mapped Lane Change",
    "slalom-gap-std": "TaskTape.update(): Tape Following and Gap Capture",
    "circle-std": "course_return.poll_lap(): Circle Gates and Braking",
    "garage-wall-std": "GPS._service_wall(): Garage Wall Recovery",
    "pivot-std": "TaskTurn.update(): Relative Heading Control",
    "straight-std": "TaskStraight.update(): Straight Drive and Endpoint Verification",
    "feedback-block": "TaskTape._smooth_requests() to ClosedLoop.update(): Feedback Path",
}
for d in D:
    d.title=TITLES[d.slug]
td=D[0]
for key,title in {
    'irq':'SwitchDriver._callback()', 'poll':'poll_wall()', 'pose':'update_pose()',
    'steer':'steer()', 'wheel':'TaskMotor.velocity_control()',
}.items():
    _,actions,kind=td.nodes[key]
    third={
        'irq':'Bumper Input (PC12)', 'poll':'TaskWall.update() + User Button',
        'pose':'GPS.update()', 'steer':'next(steering_steps[name])',
        'wheel':'drive_left() + right_task.velocity_control()',
    }[key]
    td.nodes[key]=(title,(*actions[:2],third),kind)

td.note=td.note.replace('The PC12 ISR is hardware dispatched. B1 is polled.', 'PC12 is GPIO Port C, pin 12, the bumper input. B1 is the blue Nucleo user button. The hardware interrupt dispatches SwitchDriver._callback(); poll_wall() also reads B1.')
td.note=td.note.replace('See pages 2–7 for the corresponding state diagrams and startup.', 'The matching state diagrams appear in the evidence section.')
for d in D:
    d.note=d.note.replace('The dispatched behaviors are diagrammed on pages 8, 9, 12 and 13.', 'See TaskIMU, TaskTape, TaskTurn and straight_motion for the behavior-specific states.')
    if any(a==b for a,b,_,_ in d.edges):
        d.note += ' A return arrow with both ends on one oval retains that state until the next invocation; entry initialization does not repeat.'
