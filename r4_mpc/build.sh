#!/usr/bin/env bash
set -eo pipefail
export RMCS_PATH=$(cd "$(dirname "$0")/.." && pwd)
cd "$RMCS_PATH"
export CC=${CC:-gcc-14} CXX=${CXX:-g++-14}
export CMAKE_BUILD_PARALLEL_LEVEL=${CMAKE_BUILD_PARALLEL_LEVEL:-4}
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
(cd r4_mpc && sha256sum --quiet -c inputs.sha256)
bash .script/build-rmcs --executor sequential --packages-up-to rmcs_core rmcs_rl
