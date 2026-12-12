"""Run the deployment binaries against the existing 1 ms R4 sensor harness."""
import argparse
import gzip
import json
import math
from pathlib import Path
import subprocess
import sys

import mujoco
import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument("--project", type=Path, required=True)
parser.add_argument("--snapshot", type=Path, required=True)
parser.add_argument("--out", type=Path, required=True)
parser.add_argument("--sync", action="store_true")
parser.add_argument("--locked", action="store_true")
parser.add_argument("command", nargs=argparse.REMAINDER)
args = parser.parse_args()
sys.path.insert(0, str(args.project / "deployment"))
from evaluate_r4_classical_full_pipe import (
    ACTIVE, DOWN, FLAT, LEG, MIDDLE, MOTOR_SIGN, STATE, WHEEL, Plant, Trial, require,
)
from evaluate_r4_pipe import AXES, PipeClient, TORQUE_PATHS

MPC = "/r4_classical/line_b/"
LIMIT = np.array([30., 30., 4.5, 30., 30., 4.5])


class Vehicle(Plant):
    def reset(self):
        super().reset()
        self.previous = None
        self.inject = False

    def sensor_frame(self):
        frame = super().sensor_frame()
        key = "/wheel_leg/imu/quaternion"
        q = np.empty(4)
        angle = -.09564 / 2
        mujoco.mju_mulQuat(q, frame[key], [math.cos(angle), math.sin(angle), 0., 0.])
        frame[key] = q.tolist()
        if self.alternate_leg_can and self.previous:
            for axis in (LEG[:2] if self.tick % 2 else LEG[2:]):
                for signal in ("angle", "velocity"):
                    path = f"/wheel_leg/{AXES[axis]}/{signal}"
                    frame[path] = self.previous[path]
        self.previous = frame.copy()
        if self.inject:
            # Force a constrained solve failure on a held fixture, never integrate this sample.
            frame["/wheel_leg/left_wheel/velocity"] = 1.e4
            frame["/wheel_leg/right_wheel/velocity"] = -1.e4
        self.tick += 1
        return frame

    tick = 0


class CheckedTrial(Trial):
    def run_phase(self, name, *values, **options):
        self.peak_roll = 0.
        result = super().run_phase(name, *values, **options)
        result["max_roll_measured_deg"] = result.pop("max_roll_deg")
        result["max_roll_corrected_deg"] = self.peak_roll
        return result

    peak_roll = 0.

    def tick(self, phase, **kwargs):
        frame, measured = super().tick(phase, **kwargs)
        self.peak_roll = max(self.peak_roll, abs(math.degrees(frame[FLAT+"roll_corrected_rad"])))
        attempted = frame[MPC+"attempted"]
        selected = frame[MPC+"selected"]
        spin = frame[FLAT+"spin_active"]
        full = frame[ACTIVE] and frame[FLAT+"engage"] == 1.
        require(attempted == (full and not spin), f"Unexpected solver request in {phase}")
        require(selected == frame[MPC+"valid"] and (not selected or attempted), "Selection mismatch")
        if attempted:
            self.times.append(frame[MPC+"duration_us"])
            self.fallback += int(not selected)
        if full:
            source = MPC+"effort" if selected else "/r4_classical/raw_effort"
            expected = MOTOR_SIGN * np.clip(frame[source], -LIMIT, LIMIT)
            actual = [frame[path] for path in TORQUE_PATHS]
            require(np.max(np.abs(expected - actual)) < 1e-9, f"Axis mismatch in {phase}")
            self.spin_ticks += int(spin)
        self.last = frame
        return frame, measured


def run(trial, result):
    trial.times, trial.fallback, trial.spin_ticks = [], 0, 0
    if args.locked:
        for switches in [(DOWN, DOWN), (MIDDLE, DOWN), (MIDDLE, MIDDLE)] * 20:
            frame, _ = trial.tick("locked", switches=switches, integrate=False)
            trial.disabled(frame)
            require(frame[STATE] == 0, "Lock lost")
        result["locked_ticks"] = trial.tick_count
        return
    trial.arm()
    for name, seconds, speed in [("stand", 2., 0.), ("forward", 4., .3),
                                 ("reverse", 5., -.3), ("stop", 3., 0.)]:
        result[name] = trial.run_phase(name, seconds, speed, rs=(speed/.3, 0.))
        require(trial.last[MPC+"selected"], f"MPC unavailable during {name}")
    for name, duration, stick in [("lower", 1., 1.), ("raise", 1., -1.)]:
        result[name] = trial.run_phase(name, duration, rs=(0., stick))
    result["settle"] = trial.run_phase("settle", 1.)
    trial.tick("spin_on", keys=("c",))
    result["spin"] = trial.run_phase("spin", 3.)
    require(trial.last[FLAT+"spin_active"], "Spin did not engage")
    trial.tick("spin_off", keys=("c",))
    result["brake"] = trial.run_phase("brake", 4.)
    require(trial.last[MPC+"selected"], "MPC did not resume after spin")
    result["faults"] = trial.faults()
    trial.plant.reset()
    trial.disabled(trial.tick("standby", switches=(DOWN, DOWN), integrate=False)[0])
    for _ in range(50):
        frame, _ = trial.tick("preparation_fixture", switches=(MIDDLE, DOWN), integrate=False)
        require(frame[STATE] == 6 and not frame[ACTIVE], "Preparation state lost")
        require(all(frame[TORQUE_PATHS[i]] == 0 for i in WHEEL), "Wheel effort in preparation")
        require(all(abs(frame[TORQUE_PATHS[i]]) <= 35 for i in LEG), "Preparation limit exceeded")
    result["handoff"] = trial.run_phase("handoff", 1.)
    require(result["handoff"]["first_engage"] == 1., "Prepared handoff missing")
    trial.disabled(trial.tick("stop", switches=(DOWN, DOWN), integrate=False)[0])
    result.update(attempts=len(trial.times), fallbacks=trial.fallback, spin_ticks=trial.spin_ticks,
                  duration_us_p50_p99_max=np.percentile(trial.times, [50, 99, 100]).tolist(),
                  over_1ms=int(np.sum(np.asarray(trial.times) > 1000)))
    require(trial.fallback == 0, "Unexpected solver fallback")
    trial.arm()
    trial.run_phase("before_injection", .3)
    trial.plant.inject = True
    frame, _ = trial.tick("injected_failure", integrate=False)
    require(frame[MPC+"attempted"] and not frame[MPC+"selected"] and frame[ACTIVE],
            "Expected a same-cycle R10 fallback on the held fixture")
    trial.plant.inject = False
    trial.disabled(trial.tick("stop", switches=(DOWN, DOWN), integrate=False)[0])
    trial.arm()
    trial.run_phase("rearm", .3)
    require(trial.last[MPC+"selected"], "Warm start recovery failed")
    trial.disabled(trial.tick("stop", switches=(DOWN, DOWN), integrate=False)[0])
    result["injected_fallback_and_rearm"] = True


args.out.mkdir(parents=True, exist_ok=False)
report = dict(alternating=not args.sync, locked=args.locked)
command = args.command[1:] if args.command[:1] == ["--"] else args.command
with (args.out/"executor.log").open("w") as log, gzip.open(
        args.out/"trace.jsonl.gz", "wt", compresslevel=1) as trace, subprocess.Popen(
        command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, text=True) as process:
    try:
        vehicle = Vehicle(args.snapshot, alternate_leg_can=not args.sync)
        trial = CheckedTrial(PipeClient(process), vehicle, trace)
        run(trial, report)
        report.update(feedback_ticks=trial.tick_count, integration_ticks=vehicle.steps)
    finally:
        process.stdin.close()
        try:
            report["exit"] = process.wait(timeout=15)
        except subprocess.TimeoutExpired:
            process.kill()
            report["exit"] = process.wait()
        (args.out/"report.json").write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
require(report["exit"] == 0, "Executor failure")
