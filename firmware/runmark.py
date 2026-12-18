"""Small flash journal used only with both wheel drivers stopped."""
import os

REPORT = 'RUN_REPORT.TXT'


def sync_report():
    sync = getattr(os, 'sync', None)
    if sync is not None:
        sync()


def begin(mode, origin, motor_limit, battery_reference, launch_gain=None):
    with open(REPORT, 'w') as out:
        out.write('=== RUN START ===\n')
        out.write('Arina course | mode %s | start (%.0f, %.0f) mm facing +X\n' %
                  (mode, origin[0], origin[1]))
        out.write('Wheel voltage limit %.2f V; nominal reference %.2f V (not measured battery)\n' %
                  (motor_limit, battery_reference))
        if launch_gain is not None:
            out.write('Lane change armed | turn-back yaw gain %.2f\n' % launch_gain)
    sync_report()


def note_unfinished():
    """Mark a previous run with no saved stop before allowing another run."""
    note = b'New boot: previous run has no saved stop.'
    try:
        with open(REPORT, 'rb') as log:
            if log.read(17) != b'=== RUN START ===':
                return
            tail = b''
            while True:
                chunk = log.read(128)
                if not chunk:
                    break
                text = tail + chunk
                if b'=== STOP SAVED ===' in text or b'=== RUN END ===' in text or note in text:
                    return
                tail = text[-48:]
        with open(REPORT, 'ab') as log:
            log.write(b'\n' + note + b'\n')
        sync_report()
        print('Previous run has no saved stop; RUN_REPORT.TXT preserved until B1.')
    except OSError:
        pass


def checkpoint(label, row, x_m, y_m, elapsed_ms):
    with open(REPORT, 'a') as out:
        out.write('%s | next row %d | pose (%.1f, %.1f) mm | %.2f s\n' %
                  (label, row, 1000 * x_m, 1000 * y_m, elapsed_ms / 1000))
    sync_report()


def short_result(gps, interrupted, lane=None):
    """Commit the stop while the motors are off, before loading the full writer."""
    outcome = ('ERROR' if gps.error is not None else 'STOPPED BY OPERATOR' if interrupted
               else 'COMPLETE' if gps.completed else 'INCOMPLETE')
    with open(REPORT, 'a') as out:
        out.write('Short result %s | row %d\n' % (outcome, gps.index + 1))
        if gps.error is not None:
            out.write('Reason: %s\n' % gps.error)
        if lane is not None:
            out.write('Lane state %d (1=start, 2=depart, 3=turn back, 4=track, 5=done)\n'
                      % lane.state)
            if hasattr(lane, 'lane_lateral_m'):
                out.write('Lane lateral %.0f mm | heading %.1f deg | strongest tape %.2f\n' %
                          (1000 * lane.lane_lateral_m, 57.29578 * lane.lane_heading_rad,
                           lane.search_peak))
            if getattr(lane, 'error', None):
                out.write('Lane error: %s\n' % lane.error)
        out.write('=== STOP SAVED ===\n')
    sync_report()
