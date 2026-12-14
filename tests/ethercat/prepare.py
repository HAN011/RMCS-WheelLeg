"""Relink the production plugin with a synthetic EtherCAT device for offline tests."""

import json
import os
import runpy
import shlex
import shutil
import subprocess
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch_ros.parameter_descriptions import ParameterFile

root = Path(os.environ["RMCS_PATH"]).resolve()
build = root / "rmcs_ws/build/rmcs_core"
install = root / "rmcs_ws/install"
out = Path.cwd()
mock = out / "mock"
(mock / "lib").mkdir(exist_ok=True, parents=True)
# Only overlay the mocked package. Other packages still load from the real install.
for resource in (install / "share/ament_index/resource_index").glob("*/rmcs_core"):
    target = mock / resource.relative_to(install)
    target.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(resource, target)
shutil.copytree(install / "share/rmcs_core", mock / "share/rmcs_core", dirs_exist_ok=True)
info = next(x for x in json.loads((build / "compile_commands.json").read_text())
            if x["file"].endswith("/r4_ethercat.cpp"))
src = Path(info["file"])
assert src.resolve() == root / "rmcs_ws/src/rmcs_core/src/hardware/r4_ethercat.cpp"
source = src.read_text().replace("librmcs::board::RmcsBoardUltra", "librmcs::board::OfflineBoard")
assert "OfflineBoard::Callback" in source and "make_unique<librmcs::board::OfflineBoard>" in source
unit = out / "offline.cpp"
unit.write_text('#include "mock.hpp"\n' + source)
args = shlex.split(info["command"])
obj = args[args.index("-o") + 1]
args[args.index(obj)] = str(out / "mock.o")
args[args.index(str(src))] = str(unit)
args.append("-I" + str(Path(__file__).resolve().parent))
subprocess.run(args, cwd=build, check=True)
args = shlex.split((build / "CMakeFiles/rmcs_core.dir/link.txt").read_text())
args[args.index(obj)] = str(out / "mock.o")
args[args.index("-o") + 1] = str(mock / "lib/librmcs_core.so")
subprocess.run(args, cwd=build, check=True)

share = Path(get_package_share_directory("rmcs_bringup"))
assert share == install / "share/rmcs_bringup"
ctx = LaunchContext()
ctx.launch_configurations["robot"] = "r4-r10-u10000-handoff-ethercat"
launch = runpy.run_path(str(share / "launch/rmcs.launch.py"))
params = []
entity = launch["MyLaunchDescriptionEntity"]
entity.visit.__globals__["Node"] = lambda **kwargs: params.extend(kwargs["parameters"])
entity().visit(ctx)
assert len(params) == 1 and isinstance(params[0], ParameterFile)
cfg = Path(params[0].evaluate(ctx)).read_text()
params[0].cleanup()
(out / "effective.yaml").write_text(cfg)
for model in ("r4-r10/policy.onnx", "R4-u10000-flat.onnx"):
    path = share / "models" / model
    assert path.is_file() and str(path) in cfg
assert "receive_only: false" in cfg and "calibration_confirmed: false" in cfg
assert "alternate_leg_can" not in cfg
for mode in ["exchange", "sync500", "passive", "staggered"]:
    test = cfg.replace("en[op]*", "offline_only").replace(
        "/tmp/r4-r10-u10000-ethercat-<timestamp>.csv", str(out / (mode + ".csv")))
    assert "offline_only" in test and str(out / (mode + ".csv")) in test
    if mode == "sync500":
        test = test.replace("leg_command_divider: 1", "leg_command_divider: 2")
        assert "leg_command_divider: 2" in test
    if mode == "staggered":
        test = test.replace("leg_command_divider: 1", "leg_command_divider: 1\n    stagger_leg_batches: true")
        test = test.replace("calibration_confirmed: false", "calibration_confirmed: true")
        for side in ("left", "right"):
            test += f"\n      - /wheel_leg/ethercat/{side}_tx_ns"
    if mode == "passive":
        test = test.replace("receive_only: false", "receive_only: true")
    for joint in ["left_hip_joint", "left_knee_joint", "right_hip_joint", "right_knee_joint"]:
        test += f"\n      - /wheel_leg/{joint}/angle"
    (out / (mode + ".yaml")).write_text(test + "\n")

probe = (share / "config/r4-ethercat-alternating-probe.yaml").read_text()
assert "alternating_disabled_probe: true" in probe and "update_rate: 2000.0" in probe
probe = probe.replace("en[op]*", "offline_only").replace(
    "/tmp/r4-alternating-<timestamp>.csv", str(out / "alternate.csv"))
assert "offline_only" in probe and str(out / "alternate.csv") in probe
(out / "alternate.yaml").write_text(probe)
