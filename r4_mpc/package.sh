#!/usr/bin/env bash
# Materialize the symlink install into a new, relocatable runtime directory.
set -eo pipefail
out=${1:?Provide a new runtime directory}
mkdir "$out"
out=$(realpath "$out")
cd "$(dirname "$0")"
sha256sum --quiet -c inputs.sha256
python3 ethercat_profile.py > "$out/ethercat.yaml"
cp -R bundle hil.yaml vehicle.yaml rmcs_config.json inputs.sha256 run.sh check_log.py "$out/"
cp ../rmcs_ws/src/rmcs_core/line_b/generated/LICENSE "$out/LICENSE.OSQP"
if [[ -f source-revision.txt ]]; then
    cp source-revision.txt "$out/"
else
    git rev-parse HEAD > "$out/source-revision.txt"
fi
prefix=../rmcs_ws/install
mkdir -p "$out/install/lib/rmcs_executor" "$out/install/share"
cp -L "$prefix/lib/rmcs_executor/rmcs_executor" "$out/install/lib/rmcs_executor/"
cp -L "$prefix"/lib/librmcs*.so "$prefix"/lib/libonnxruntime.so.1 "$out/install/lib/"
cp -RL "$prefix/share/ament_index" "$out/install/share/"
for pkg in rmcs_core rmcs_rl rmcs_executor; do
    mkdir -p "$out/install/share/$pkg"
    cp -L "$prefix/share/$pkg/package.xml" "$out/install/share/$pkg/"
done
for pkg in rmcs_core rmcs_rl; do
    cp -L "$prefix/share/$pkg/plugins.xml" "$out/install/share/$pkg/"
done
cp -RL "$prefix/share/rmcs_core/data" "$out/install/share/rmcs_core/"
cd "$out"
find . -type f ! -name SHA256SUMS -print0 | LC_ALL=C sort -z | xargs -0 sha256sum > SHA256SUMS
sha256sum --quiet -c SHA256SUMS
