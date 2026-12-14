#!/usr/bin/env bash
# Package the MPC candidate on the exact deployment runtime and 500 us transport.
set -euo pipefail
baseline=$(realpath "${1:?Provide the frozen flat deployment directory}")
output=${2:?Provide a new runtime directory}
(cd "$baseline" && sha256sum -c --quiet SHA256SUMS)
(cd "$baseline/runtime" && sha256sum -c --quiet stage.sha256)
source_dir=$(cd "$(dirname "$0")" && pwd -P)
mkdir "$output"
output=$(realpath "$output")
cd "$source_dir"
workspace=$(realpath ../rmcs_ws)
cp -a "$baseline/runtime" "$output/install"
# The baseline launcher and manifests apply to the original R10 runtime.
rm "$output/install/"{run.sh,run-env.sh,stage.sha256}
cp -L "$workspace/install/share/rmcs_core/plugins.xml" "$output/install/share/rmcs_core/plugins.xml"
cp run_mpc_rl.sh "$output/run.sh"
cp "$baseline/baseline.json" "$output/base-deployment.json"
cp "$workspace/src/rmcs_core/line_b/generated/LICENSE" "$output/LICENSE.OSQP"
python3 mpc_rl_profile.py "$baseline/vehicle.yaml" >"$output/vehicle.yaml"
if [[ -f ../source-revision.txt ]]; then
    cp ../source-revision.txt "$output/"
else
    git rev-parse HEAD >"$output/source-revision.txt"
fi

python3 - "$workspace" "$baseline/build/sdk2k.a" "$output/install/lib/librmcs_core.so" <<'PY'
from pathlib import Path
import shlex
import subprocess
import sys

workspace, sdk, output = map(Path, sys.argv[1:])
build = workspace / "build/rmcs_core"
args = shlex.split((build / "CMakeFiles/rmcs_core.dir/link.txt").read_text())
matches = [i for i, value in enumerate(args)
           if value.endswith("/07342559/lib/liblibrmcs-sdk.a")]
if len(matches) != 1:
    raise SystemExit("Build rmcs_core with the verified vehicle SDK before packaging")
args[matches[0]] = str(sdk)
args[args.index("-o") + 1] = str(output)
subprocess.run(args, cwd=build, check=True)
PY
cd "$output"
find . -type f ! -name SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum >SHA256SUMS
sha256sum -c --quiet SHA256SUMS
