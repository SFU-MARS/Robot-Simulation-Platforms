#!/usr/bin/env bash
# From nav_core in the sourced personal environment. All output folders must be new.
set -euo pipefail
D=${1:?Supply the run folder containing novel.json and local.so}
export A14_LOCAL_LIB="$D/local.so" A14_LIB="$D/local.so" A14_BUDGET_LIB="$D/local.so"
export A13_BOUNDS_LIB="$PWD/outputs/a13-p25-hbHK8maK/bounds.so"
export M04_CUDA="$PWD/outputs/a12-m0m4-HdLoF4vc/gpu/full.so"
export PYTHONPATH="$PWD:$LEGOBRT_ROOT/fast-brt" OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=4 OMP_NUM_THREADS=4
export MPLCONFIGDIR="$D/mpl" NUMBA_CACHE_DIR="$D/jit" PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 MPLBACKEND=Agg
function wait_for_idle_gpu() {
    while true; do
        processes=$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)
        if [[ -z "$processes" ]]; then return; fi
        sleep 3
    done
}
function measure_online_group() {
    local group="$1"
    shift
    wait_for_idle_gpu
    for suffix in "" .gpu .log; do test ! -e "$D/$group$suffix"; done
    taskset -c 2-8 python -u -m benchmarks.a14_online --group "$group" --out "$D/$group" \
        --lib "$D/local.so" --scenes "$D/novel.json" --cases "$@" > "$D/$group.log" 2>&1 &
    local solver=$!
    printf "solver %s\n" "$solver" > "$D/$group.gpu"
    while kill -0 "$solver" 2>/dev/null; do
        printf "%s " "$(date -u +%s.%N)" >> "$D/$group.gpu"
        nvidia-smi --query-compute-apps=pid --format=csv,noheader | tr '\n' ' ' >> "$D/$group.gpu"
        echo >> "$D/$group.gpu"
        sleep 1
    done
    wait "$solver" || { tail -20 "$D/$group.log"; return 1; }
    tail -3 "$D/$group.log"
}
wait_for_idle_gpu
taskset -c 2-8 python -m pytest -q tests/test_a14_policy.py tests/test_a14_budget.py tests/test_a14_sweep.py \
    tests/test_a13_bounds.py tests/test_a12_methods.py tests/test_a13_query.py tests/test_a13_adaptive.py
measure_online_group phase qbot_forward_A15
measure_online_group rules qbot_forward_A15 qbot_forward_S2029_01 burger_S2029_01 qbot_forward_A04
measure_online_group work qbot_forward_A04 qbot_forward_S2029_01
