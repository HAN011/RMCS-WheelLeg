"""Build the MPC-RL EtherCAT profile from the verified flat deployment baseline."""
from pathlib import Path
import sys

import yaml


def params(profile, component):
    return profile[component]["ros__parameters"]


def compose(profile, original_mpc):
    executor = params(profile, "rmcs_executor")
    hardware = params(profile, "wheel_leg")
    chassis = params(profile, "flat_chassis")
    if (executor["update_rate"] != 1000 or hardware["receive_only"]
            or not hardware["stagger_leg_batches"] or not chassis["rl_handoff"]
            or not params(profile, "wheel_leg_controller")["default_gimbal_follow"]):
        raise ValueError("Expected the frozen 500 us EtherCAT R10/u10000 deployment")

    gate = "rmcs_core::controller::chassis::R4ClassicalTorqueGate -> flat_torque_gate"
    mpc = "rmcs_core::controller::chassis::R4LineBMpc -> line_b_mpc"
    executor["components"].insert(executor["components"].index(gate), mpc)

    tuning = params(original_mpc, "flat_chassis")
    for name in ("max_forward_speed_mps", "max_forward_acceleration_mps2"):
        chassis[name] = tuning[name]
    chassis["calibration_confirmed"] = False

    params(profile, "r4_classical_effort").update(
        model_path="@ROOT@/install/share/rmcs_bringup/models/r4-r10/policy.onnx"
    )
    params(profile, "rl_bridge").update(
        rl_model_path="@ROOT@/install/share/rmcs_bringup/models/R4-u10000-flat.onnx"
    )
    telemetry = params(profile, "flat_mirror")["values"]["flat"]
    collector = params(profile, "value_collector")
    collector["csv_path"] = "@RUN@/vehicle.csv"
    prefix = "/r4_classical/line_b/"
    for field in ("attempted", "valid", "selected", "duration_us"):
        telemetry["mpc_" + field] = prefix + field
        collector["signals"].append(prefix + field)
    collector["signals"].append(prefix + "effort")
    return profile


if __name__ == "__main__":
    original = Path(__file__).with_name("vehicle.yaml")
    frozen = Path(sys.argv[1])
    yaml.safe_dump(compose(yaml.safe_load(frozen.read_text()), yaml.safe_load(original.read_text())),
                   sys.stdout, sort_keys=False)
