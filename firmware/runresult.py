"""Append the final run summary after disabling both motors."""
import gc
import sys
from time import ticks_diff, ticks_ms
from runmark import REPORT, sync_report


def save(gps, route, interrupted, start_ms, free_before_run, scheduler,
         line, line_state, after_circle, wheels):
    x, y = gps.get_coordinates()
    behavior = route[gps.index][0] if gps.index < len(route) else 'finish'
    if gps.error is not None:
        status = 'ERROR'
    elif interrupted:
        status = 'STOPPED BY OPERATOR'
    elif gps.completed:
        status = 'COMPLETE'
    else:
        status = 'INCOMPLETE'
    row = min(gps.index + 1, len(route))
    with open(REPORT, 'a') as out:
        out.write('Result %s | row %d (%s) | pose (%.1f, %.1f) mm | heading %.1f deg\n' %
                  (status, row, behavior, 1000 * x, 1000 * y,
                   gps.shared.heading_rad * 57.29578))
        if gps.error is not None:
            out.write('Reason: %s\n' % gps.error)
            if isinstance(gps.error, Exception):
                out.write('Error type: %s\n' % type(gps.error).__name__)
                trace = getattr(sys, 'print_exception', None)
                if trace is not None:
                    trace(gps.error, out)
        if hasattr(gps, 'lap_gate_count'):
            out.write('CP4 lap: %s; %d/3 intermediate gates; %.0f mm at last distance update\n' %
                      ('complete' if gps.lap_done else 'incomplete', gps.lap_gate_count,
                       1000 * gps.lap_progress_m))
            if gps.lap_done:
                out.write('CP4 lap exit heading %.1f deg\n' %
                          (gps.lap_exit_heading_rad * 57.29578))
        if hasattr(gps, 'gap_entry_heading_rad'):
            out.write('CP5 gap entry heading %.1f deg | blank gap seen: %s | tape peak %.2f\n' %
                      (gps.gap_entry_heading_rad * 57.29578, gps.gap_saw_white, gps.gap_peak_weight))
        if hasattr(gps, 'cp5_seen'):
            out.write('Return tape reacquired: %s; CP5 accepted: %s; CP6 accepted: %s\n' %
                      (gps.cp5_tape_reacquired, gps.cp5_seen, gps.cp6_seen))
        if wheels[0]:
            out.write('Last nonzero command (row %d): requested L/R %.2f / %.2f rad/s; '
                      'encoder L/R %.2f / %.2f rad/s; output L/R %.2f / %.2f V (estimated)\n' %
                      (wheels[0], wheels[1], wheels[2], wheels[3], wheels[4], wheels[5], wheels[6]))
        contact = getattr(gps, 'wall_contact_m', None)
        if contact is not None:
            x, y = contact
            out.write('PC12 contact at (%.1f, %.1f) mm | heading %.1f deg\n' %
                      (1000 * x, 1000 * y, gps.wall_contact_heading_rad * 57.29578))
            if gps.wall_backup_mm is not None:
                out.write('Wall backup %.1f mm\n' % gps.wall_backup_mm)
            if gps.wall_aim_heading_rad is not None:
                out.write('Wall exit target heading %.1f deg\n' %
                          (gps.wall_aim_heading_rad * 57.29578))
            if gps.wall_turn_deg is not None:
                out.write('Wall turn %+.2f deg (positive CCW)\n' % gps.wall_turn_deg)
        if line is not None and not after_circle:
            if line_state in (line.DEPART, line.TURN_BACK):
                phase = 'departure' if line_state == line.DEPART else (
                    'return scan' if line.return_scan else 'target approach')
                out.write('Lane %s | lateral %.0f mm | heading %.1f deg | cleared launch tape %s\n' %
                          (phase, 1000 * line.lane_lateral_m, line.lane_heading_rad * 57.29578,
                           line.cleared_start_line))
                out.write('Tape current / strongest peak %.2f / %.2f; confirmed samples %d\n' %
                          (line.sensor.peak_weight, line.search_peak, line.target_count))
            capture = getattr(line, 'lane_capture_m', None)
            if capture is not None:
                x, y = capture
                out.write('Lane tape acquired at (%.1f, %.1f) mm\n' % (1000 * x, 1000 * y))
        if start_ms is not None:
            out.write('Run %.1f s; heap before run / at report %d / %d bytes\n' %
                      (ticks_diff(ticks_ms(), start_ms) / 1000, free_before_run, gc.mem_free()))
        out.write('Motor max gap %.3f ms; max lateness %.3f ms; gaps over 11 ms %d\n' %
                  (scheduler.max_motor_gap_us / 1000, scheduler.max_motor_late_us / 1000,
                   scheduler.motor_gaps_over_11ms))
        out.write('Urgent collections %d; longest %.3f ms\n' %
                  (scheduler.urgent_collections, scheduler.max_urgent_gc_us / 1000))
        out.write('=== RUN END ===\n')
    sync_report()
    print('Run report saved:', status, '|', REPORT)
