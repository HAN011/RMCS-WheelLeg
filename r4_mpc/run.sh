#!/usr/bin/env bash
# Run in the foreground without stopping any existing executor.
set -eo pipefail
cd "$(dirname "$0")"
root=$PWD
case "${1:-}" in
    hil|hil-locked) template=hil; export ROS_LOCALHOST_ONLY=1 ;;
    vehicle-locked|vehicle-confirmed|ethercat-locked)
        template=${1%-*}
        if pgrep -x rmcs_executor >/dev/null; then
            echo "Another executor is running" >&2
            exit 1
        fi
        ;;
    *) echo "Usage: $0 hil|hil-locked|vehicle-locked|vehicle-confirmed|ethercat-locked" >&2; exit 2 ;;
esac
sha256sum --quiet -c SHA256SUMS >&2
source /opt/ros/jazzy/setup.bash
export LD_LIBRARY_PATH="$root/install/lib:${LD_LIBRARY_PATH:-}"
export AMENT_PREFIX_PATH="$root/install:${AMENT_PREFIX_PATH:-}"
mkdir -p records
run=$(mktemp -d "$root/records/$1.XXXXXXXX")
python3 - "$root" "$run" "$template" "$1" <<'PY'
import json
from pathlib import Path
import sys
import yaml

root, run = map(Path, sys.argv[1:3])
template, mode = sys.argv[3:]
cfg = yaml.safe_load((root / (template+".yaml")).read_text())
flat = cfg["flat_chassis"]["ros__parameters"]
if template == "ethercat" and cfg["wheel_leg"]["ros__parameters"]["receive_only"] is not True:
    raise ValueError("EtherCAT must remain receive-only")
flat["calibration_confirmed"] = mode in ("hil", "vehicle-confirmed")
cfg["r4_classical_effort"]["ros__parameters"]["model_path"] = str(root/"bundle/policy.onnx")
if template == "hil":
    vehicle = yaml.safe_load((root/"vehicle.yaml").read_text())
    for name in ("flat_mirror", "value_collector"):
        cfg[name] = vehicle[name]
        components = vehicle["rmcs_executor"]["ros__parameters"]["components"]
        cfg["rmcs_executor"]["ros__parameters"]["components"].append(
            next(item for item in components if item.endswith(" -> "+name)))
cfg["value_collector"]["ros__parameters"]["csv_path"] = str(run/"mpc-<timestamp>.csv")
(run/"effective.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False))
print(json.dumps(dict(mode=mode, directory=str(run), calibration=flat["calibration_confirmed"])), file=sys.stderr)
PY
sha256sum "$run/effective.yaml" bundle/policy.onnx install/lib/librmcs_{core,rl}.so >&2
exec install/lib/rmcs_executor/rmcs_executor --ros-args --params-file "$run/effective.yaml"
