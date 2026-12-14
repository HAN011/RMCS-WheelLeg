#!/usr/bin/env bash
# Run from a separate results directory with the merged install sourced.
set -eo pipefail
: "${RMCS_PATH:?Set RMCS_PATH to the LQR-RL checkout}"
here="$(cd "$(dirname "$0")" && pwd)"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=187 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
export ROS_LOG_DIR="$PWD/roslog"
ulimit -c 0
executor="$(ros2 pkg prefix rmcs_executor)/lib/rmcs_executor/rmcs_executor"
python3 "$here/prepare.py"
export AMENT_PREFIX_PATH="$PWD/mock:$AMENT_PREFIX_PATH" LD_LIBRARY_PATH="$PWD/mock/lib:$LD_LIBRARY_PATH"
test "$(ros2 pkg prefix rmcs_core)" = "$PWD/mock"
for mode in staggered alternate exchange sync500 passive; do
    unset R4_TEST_PASSIVE R4_TEST_SYNC500 R4_TEST_ALTERNATE R4_TEST_STAGGERED
    if [[ $mode == staggered ]]; then export R4_TEST_STAGGERED=1; fi
    if [[ $mode == alternate ]]; then export R4_TEST_ALTERNATE=1; fi
    if [[ $mode == sync500 ]]; then export R4_TEST_SYNC500=1; fi
    if [[ $mode == passive ]]; then export R4_TEST_PASSIVE=1; fi
    timeout -s INT -k 3 4 "$executor" --ros-args --params-file "$PWD/$mode.yaml" >"$mode.log" 2>&1 || test $? = 124
done
python3 "$here/check.py" exchange sync500 passive staggered | tee result.log
gzip -c staggered.csv > staggered.csv.gz
gzip -c exchange.csv > exchange.csv.gz
gzip -c sync500.csv > sync500.csv.gz
gzip -c passive.csv > passive.csv.gz
python3 "$here/check_alternate.py" | tee -a result.log
gzip -c alternate.csv > alternate.csv.gz
