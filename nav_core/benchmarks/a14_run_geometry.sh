#!/usr/bin/env bash
# From nav_core. Supply a fresh run directory with compiled hybrid.so and prior scene inputs.
set -euo pipefail
D=${1:?new geometry run directory}
OLD=${2:?archive directory with novel.json and rules/}
export A14_HYBRID_LIB="$D/hybrid.so" A14_LOCAL_LIB="$D/hybrid.so"
export PYTHONPATH="$PWD:$LEGOBRT_ROOT/fast-brt" NUMBA_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=4
export PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 NUMBA_CACHE_DIR="$D/jit" MPLCONFIGDIR="$D/mpl"
function wait_for_idle_gpu() {
    while [[ -n "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]]; do sleep 3; done
}
wait_for_idle_gpu
taskset -c 2-8 python -m pytest -q tests/test_a14_geometry.py tests/test_a14_hybrid.py tests/test_a14_policy.py
wait_for_idle_gpu
test ! -e "$D/online" && test ! -e "$D/online.gpu" || exit 1
taskset -c 2-8 python -u -m benchmarks.a14_online --group geometry --out "$D/online" \
    --scenes "$OLD/novel.json" --lib "$D/hybrid.so" --cases qbot_forward_S2029_01 qbot_forward_A04 burger_S2029_01 &
solver=$!
echo "solver $solver" > "$D/online.gpu"
while kill -0 "$solver" 2>/dev/null; do
    printf '%s ' "$(date +%s.%N)" >> "$D/online.gpu"
    nvidia-smi --query-compute-apps=pid --format=csv,noheader | tr '\n' ' ' >> "$D/online.gpu"
    echo >> "$D/online.gpu"
    sleep 1
done
wait "$solver"
