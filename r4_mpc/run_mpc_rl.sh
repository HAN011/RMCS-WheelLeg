#!/usr/bin/env bash
# Launch one versioned MPC-RL runtime in a fresh recording directory.
set -eo pipefail
cd "$(dirname "$0")"
root=$PWD
case "${1:-}" in
    ethercat-locked|ethercat-confirmed) ;;
    *) printf 'Usage: %s ethercat-locked|ethercat-confirmed\n' "$0" >&2; exit 2 ;;
esac
sha256sum -c --quiet SHA256SUMS
test "$(hostname)" = alliance-sentry
test "$(cat /sys/class/net/enp2s0/carrier)" = 1
if pgrep -x rmcs_executor >/dev/null || grep -qi ' 88a4 ' /proc/net/packet; then
    printf 'An executor or EtherCAT master already owns the vehicle\n' >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
export LD_LIBRARY_PATH="$root/install/lib:${LD_LIBRARY_PATH:-}"
export AMENT_PREFIX_PATH="$root/install:${AMENT_PREFIX_PATH:-}"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=187
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
mkdir -p records
run=$(mktemp -d "$root/records/$1.XXXXXXXX")
export ROS_LOG_DIR="$run/roslog"

python3 - "$root" "$run" "$1" <<'PY'
from pathlib import Path
import sys

import yaml

root, run = map(Path, sys.argv[1:3])
profile = yaml.safe_load((root / "vehicle.yaml").read_text())
for node, field in (("r4_classical_effort", "model_path"), ("rl_bridge", "rl_model_path"),
                    ("value_collector", "csv_path")):
    params = profile[node]["ros__parameters"]
    params[field] = params[field].replace("@ROOT@", str(root)).replace("@RUN@", str(run))
profile["flat_chassis"]["ros__parameters"]["calibration_confirmed"] = sys.argv[3] == "ethercat-confirmed"
(run / "effective.yaml").write_text(yaml.safe_dump(profile, sort_keys=False))
PY
sha256sum "$run/effective.yaml" install/lib/librmcs_core.so >"$run/runtime.sha256"
exec install/lib/rmcs_executor/rmcs_executor --ros-args --params-file "$run/effective.yaml"
