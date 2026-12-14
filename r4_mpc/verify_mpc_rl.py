"""Exercise the packaged MPC-RL graph using the existing 1 ms sensor harness."""
import argparse
import gzip
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import mujoco
import numpy as np
import yaml


MPC = "/r4_classical/line_b/"
RL = "/wheel_leg/rl/"
LIMIT = np.array([30., 30., 4.5, 30., 30., 4.5])


def make_profile(package):
    template = yaml.safe_load(Path(__file__).with_name("hil.yaml").read_text())
    vehicle = yaml.safe_load((package / "vehicle.yaml").read_text())
    executor = template["rmcs_executor"]["ros__parameters"]
    components = vehicle["rmcs_executor"]["ros__parameters"]["components"]
    executor["components"] += [component for component in components if " -> " in component and
                               component.rsplit(" -> ", 1)[1] in
                               ("wheel_leg_observation", "rl_bridge", "wheel_leg_controller")]

    # Simulator feedback supplies drive freshness and the gimbal transform.
    for node in ("flat_chassis", "wheel_leg_chassis_controller", "r4_classical_effort",
                 "wheel_leg_observation", "rl_bridge", "wheel_leg_controller"):
        template[node] = vehicle[node]
    template["flat_chassis"]["ros__parameters"]["calibration_confirmed"] = True
    for node, key in (("r4_classical_effort", "model_path"), ("rl_bridge", "rl_model_path")):
        settings = template[node]["ros__parameters"]
        settings[key] = settings[key].replace("@ROOT@", str(package))
    pipe = template["pipe_feedback"]["ros__parameters"]
    pipe["outputs"]["order"].append("imu_acceleration")
    pipe["outputs"]["imu_acceleration"] = {
        "path": "/wheel_leg/imu/acceleration", "type": "vector3", "initial": [0., 0., 9.81]}
    pipe["inputs"] += [
        "/r4_classical/flat/rl_requested", "/r4_classical/flat/rl_blend",
        "/r4_classical/flat/rl_output_fault", "/r4_classical/flat/rl_capture_prior_ticks",
        "/r4_classical/flat/rl_support_height", RL + "input/command",
    ]
    return template


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("project", "snapshot", "package", "out"):
        parser.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args()
    sys.path.insert(0, str(args.project / "deployment"))
    from evaluate_r4_classical_full_pipe import (
        ACTIVE, DOWN, FLAT, MIDDLE, MOTOR_SIGN, Plant, Trial, require,
    )
    from evaluate_r4_pipe import AXES, PipeClient, TORQUE_PATHS
    from evaluate_r4_remote_mujoco import UP

    args.out.mkdir(parents=True, exist_ok=False)
    package = args.package.resolve()
    profile = make_profile(package)
    receipt = args.out / "effective.yaml"
    signals = profile["pipe_feedback"]["ros__parameters"]["inputs"]
    signals.extend(RL + "effort/" + axis for axis in AXES)
    receipt.write_text(yaml.safe_dump(profile, sort_keys=False))

    class Vehicle(Plant):
        def sensor_frame(self):
            frame = super().sensor_frame()
            angle = profile["flat_chassis"]["ros__parameters"]["roll_zero_rad"] / 2.
            q = np.empty(4)
            key = "/wheel_leg/imu/quaternion"
            mujoco.mju_mulQuat(q, frame[key], [math.cos(angle), math.sin(angle), 0., 0.])
            frame[key] = q.tolist()
            return frame

    class CheckedTrial(Trial):
        def tick(self, phase, **kwargs):
            frame, truth = super().tick(phase, **kwargs)
            if frame[ACTIVE] and frame[FLAT + "engage"] == 1.:
                blend = frame[FLAT + "rl_blend"]
                selected = frame[MPC + "selected"]
                if blend < 1.:
                    source = MPC + "effort" if selected else "/r4_classical/raw_effort"
                    classical = MOTOR_SIGN * np.clip(frame[source], -LIMIT, LIMIT)
                else:
                    classical = np.zeros(6)
                    require(not selected, "MPC selected after complete RL takeover")
                rl = np.array([frame[RL + "effort/" + axis] for axis in AXES]) if blend else np.zeros(6)
                wanted = (1. - blend) * classical + blend * rl
                actual = np.array([frame[name] for name in TORQUE_PATHS])
                np.testing.assert_allclose(actual, wanted, rtol=0., atol=1.e-9)
            return frame, truth

    with (args.out / "executor.log").open("w") as log, gzip.open(
        args.out / "trace.jsonl.gz", "wt", compresslevel=1
    ) as trace, subprocess.Popen(
        [str(package / "install/lib/rmcs_executor/rmcs_executor"), "--ros-args",
         "--params-file", str(receipt.resolve())],
        stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=log, text=True
    ) as process:
        try:
            vehicle = Vehicle(args.snapshot)
            trial = CheckedTrial(PipeClient(process), vehicle, trace)
            trial.arm()
            velocity = {}
            for name, seconds, speed in (("stand", 1., 0.), ("forward", 2.5, .3),
                                         ("reverse", 3.5, -.3), ("stop", 2., 0.)):
                stick = speed / profile["wheel_leg_chassis_controller"]["ros__parameters"]["vx_max"]
                velocity[name] = trial.run_phase(name, seconds, speed, rs=(stick, 0.))
            for _ in range(200):
                frame, _ = trial.tick("settle")
                require(frame[ACTIVE] and frame[MPC + "selected"], "MPC did not hold after stopping")
            require(frame[FLAT + "rl_capture_prior_ticks"] == 150,
                    f"RL capture did not settle: {frame[FLAT + 'rl_support_height']}")
            # Hold the physical pose through the handoff to isolate source selection and mapping.
            blend_frames = 0
            saw_mpc_during_blend = False
            for _ in range(240):
                frame, _ = trial.tick("handoff_fixture", switches=(MIDDLE, UP), integrate=False)
                require(frame[FLAT + "rl_requested"] and frame[ACTIVE]
                        and not frame[FLAT + "rl_output_fault"], "Unexpected RL handoff failure")
                blend = frame[FLAT + "rl_blend"]
                if 0. < blend < 1.:
                    blend_frames += 1
                    saw_mpc_during_blend |= frame[MPC + "selected"]
                if blend == 1. and not frame[MPC + "attempted"]:
                    break
                time.sleep(.001)
            require(blend_frames == 99 and saw_mpc_during_blend and blend == 1.
                    and not frame[MPC + "attempted"], "Incomplete MPC to RL handoff")
            vehicle.data.qpos[vehicle.gimbal_q[0]] = vehicle.yaw_sign * .1
            mujoco.mj_forward(vehicle.model, vehicle.data)
            for _ in range(40):
                frame, _ = trial.tick("rl_follow_fixture", switches=(MIDDLE, UP), integrate=False)
                require(frame[FLAT + "rl_blend"] == 1. and not frame[MPC + "attempted"],
                        "MPC ran after full RL takeover")
                time.sleep(.001)
            require(math.isclose(frame[RL + "input/command"][2], 1.5, abs_tol=1.e-9),
                    "Yaw follow was not passed to the RL policy")
            trial.disabled(trial.tick("double_down", switches=(DOWN, DOWN), integrate=False)[0])
            (args.out / "report.json").write_text(json.dumps({
                "feedback_ticks": trial.tick_count, "motion": velocity,
                "handoff": {"blend_frames": blend_frames, "mpc_contributed": saw_mpc_during_blend,
                            "full_rl": True, "rl_yaw_rad_s_for_point_one_rad": 1.5,
                            "fixture_held_during_handoff": True, "double_down_passed": True},
            }, indent=2) + "\n")
        finally:
            process.stdin.close()
            require(process.wait(timeout=10) == 0, "Executor failure")


if __name__ == "__main__":
    main()
