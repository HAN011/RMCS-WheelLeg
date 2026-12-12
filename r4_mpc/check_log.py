"""Audit a completed ValueCollector CSV against its effective vehicle or HIL configuration."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import yaml

parser = argparse.ArgumentParser()
parser.add_argument("csv", type=Path)
args = parser.parse_args()
config_path = args.csv.with_name("effective.yaml")
config = yaml.safe_load(config_path.read_text())
flat = config["flat_chassis"]["ros__parameters"]
locked = not flat["calibration_confirmed"]
mpc = "/r4_classical/line_b/"
chassis = "/r4_classical/flat/"
axes = ("left_hip_joint", "left_knee_joint", "left_wheel",
        "right_hip_joint", "right_knee_joint", "right_wheel")
counts = dict(ticks=0, attempted=0, selected=0, fallback=0, spin=0, over_1ms=0)
peak = 0.
last = None


def check(condition, message):
    if not condition:
        raise ValueError(f"Row {counts['ticks']}: {message}")


with args.csv.open() as stream:
    for row in csv.DictReader(stream):
        tick = int(row["/predefined/update_count"])
        check(last is None or tick == last+1, "Missing executor update")
        last = tick
        state = int(row[chassis+"state"])
        active = int(row[chassis+"drive_active"])
        spin = int(row[chassis+"spin_active"])
        engage = float(row[chassis+"engage"])
        attempted = int(row[mpc+"attempted"])
        selected = int(row[mpc+"selected"])
        duration = float(row[mpc+"duration_us"])
        check(not locked or state == 0, "Calibration lock lost")
        check(not active or (state == 3 and int(row["/r4_classical/model_effort_valid"])
                             and int(row["/wheel_leg/control_ready"])
                             and int(row["/wheel_leg/remote_fresh"])), "Invalid drive state")
        check(attempted == (active and engage == 1. and not spin), "MPC eligibility")
        check(selected == int(row[mpc+"valid"]) <= attempted, "MPC selection")
        check(math.isfinite(duration) and duration >= 0, "Invalid timing")
        for i, axis in enumerate(axes):
            torque = float(row[f"/wheel_leg/{axis}/control_torque"])
            wheel = i in (2, 5)
            if not active and state not in (2, 5, 6):
                check(torque == 0 if wheel else math.isnan(torque), "Disabled output " + axis)
            elif not active and (state != 6 or wheel):
                check(torque == 0, "Arming or preparation output " + axis)
            elif active and engage == 1.:
                limit = 4.5 if wheel else 30.
                source = mpc+"effort" if selected else "/r4_classical/raw_effort"
                value = float(row[f"{source}[{i}]"])
                check(math.isfinite(value), "Invalid source " + axis)
                expected = (1 if wheel else -1) * max(-limit, min(limit, value))
                check(abs(torque-expected) < 1e-9, "Torque mismatch " + axis)
            else:
                check(abs(torque) <= (4.5 if wheel else 35.), "Transition torque " + axis)
        peak = max(peak, duration)
        counts["ticks"] += 1
        counts["attempted"] += attempted
        counts["selected"] += selected
        counts["fallback"] += attempted-selected
        counts["spin"] += spin
        counts["over_1ms"] += duration > 1000
check(counts["ticks"] > 0, "No samples")
print(json.dumps(dict(**counts, locked=locked, max_us=peak,
                      config_sha256=hashlib.sha256(config_path.read_bytes()).hexdigest()), indent=2))
