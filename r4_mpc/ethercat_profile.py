"""Compose a locked MPC telemetry profile without opening a device."""
from pathlib import Path
import sys

import yaml


def compose(vehicle, ethercat):
    def params(config, name):
        return config[name]["ros__parameters"]

    # Keep only components supported by the receive-only transport.
    base = params(ethercat, "rmcs_executor")
    source = params(vehicle, "rmcs_executor")
    if base["update_rate"] != 1000 or source["update_rate"] != 1000:
        raise ValueError("Both profiles must use the 1 kHz clock")
    if (params(ethercat, "wheel_leg")["receive_only"] is not True
            or params(ethercat, "flat_chassis")["calibration_confirmed"] is not False
            or params(vehicle, "flat_chassis")["calibration_confirmed"] is not False):
        raise ValueError("Expected locked, receive-only profiles")
    gate = "rmcs_core::controller::chassis::R4ClassicalTorqueGate -> flat_torque_gate"
    mpc = "rmcs_core::controller::chassis::R4LineBMpc -> line_b_mpc"
    components = base["components"]
    if (components[0] != "rmcs_core::hardware::R4Ethercat -> wheel_leg"
            or any(item not in source["components"] for item in components[1:])
            or mpc not in source["components"] or mpc in components):
        raise ValueError("Incompatible EtherCAT and MPC components")
    components.insert(components.index(gate), mpc)
    for name in ("flat_chassis", "wheel_leg_chassis_controller", "r4_classical_effort"):
        ethercat[name] = vehicle[name]
    mirror = params(ethercat, "flat_mirror")["values"]
    mirror["flat"] = params(vehicle, "flat_mirror")["values"]["flat"]
    collector = params(ethercat, "value_collector")
    collector["csv_path"] = params(vehicle, "value_collector")["csv_path"]
    for signal in params(vehicle, "value_collector")["signals"]:
        if signal.startswith("/r4_classical/") and signal not in collector["signals"]:
            collector["signals"].append(signal)
    return ethercat


if __name__ == "__main__":
    here = Path(__file__).resolve().parent
    ec = here.parent / "rmcs_ws/src/rmcs_bringup/config/r4-classical-ethercat.yaml"
    profile = compose(yaml.safe_load((here / "vehicle.yaml").read_text()),
                      yaml.safe_load(ec.read_text()))
    yaml.safe_dump(profile, sys.stdout, sort_keys=False)
