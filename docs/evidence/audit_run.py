"""Read a firmware log and practice CSV; keep the two time bases separate."""
import csv
from decimal import Decimal
from pathlib import Path
import re
import sys


def read_log(path):
    text = path.read_text(encoding="utf-8")
    handoffs = re.findall(
        r"^(?:CP2 handoff|Route handoff) \| next row (\d+) \| "
        r"pose \(([-.\d]+), ([-.\d]+)\) mm \| ([.\d]+) s$",
        text, re.M,
    )
    if not handoffs:
        raise ValueError("No handoffs found")
    print("Firmware handoffs (scheduler clock)")
    rows = {}
    for next_row, x, y, seconds in handoffs:
        rows[int(next_row)] = Decimal(seconds)
        print(f"  next row {int(next_row):2d}: {seconds:>6} s   pose ({x}, {y}) mm")
    if 15 in rows and 16 in rows:
        print(f"  row 15 to row 16 markers: {rows[16]-rows[15]:.2f} s")
    for line in text.splitlines():
        if line.startswith(("Result ", "Error type:", "CP4 lap:", "CP4 lap exit heading")):
            print("  " + line)


def parse_time(t):
    m, s = map(int, t.split(":"))
    if m < 0 or not 0 <= s < 60:
        raise ValueError(f"Invalid checkpoint time: {t}")
    return 60*m+s


def read_trials(path):
    with path.open(newline="", encoding="utf-8-sig") as f:
        trials = list(csv.DictReader(f))
    print("Practice spreadsheet (first-motion clock)")
    for r in trials:
        a, b, c, d = [parse_time(r[f"CP4{x}"]) for x in "ABCD"]
        if not a <= b <= c <= d:
            raise ValueError(f"Out-of-order timestamps: {r['Practice run']}")
        tail = ", ".join(cp for cp in ("CP5","CP6","CP7","CP8") if not r[cp])
        print(f"  run {r['Practice run']}: first CP4A to CP4D = {d-a} s; blank: {tail}")


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    log = Path(sys.argv[1]) if len(sys.argv) > 1 else here/"run-report.txt"
    trials = Path(sys.argv[2]) if len(sys.argv) > 2 else here/"checkpoint-times.csv"
    read_log(log)
    read_trials(trials)
