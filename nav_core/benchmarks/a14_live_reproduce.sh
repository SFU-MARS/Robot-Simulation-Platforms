#!/usr/bin/env bash
# Run in nav_core with the personal overlay and the §4.12 artifacts.
set -euo pipefail
D=$(mktemp -d "$PWD/outputs/a14-live-XXXXXXXX")
printf 'Writing under %s\n' "$D"
export TMPDIR="$D" ROS_LOCALHOST_ONLY=1 CUDA_VISIBLE_DEVICES=""
export PYTHONPATH="$PWD:${PYTHONPATH:-}" NUMBA_CACHE_DIR="$D/jit" MPLCONFIGDIR="$D/mpl"
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=6
export NUMBA_THREADING_LAYER=workqueue OMP_PROC_BIND=false OMP_WAIT_POLICY=PASSIVE
cp benchmarks/results/experiment_a/a14_live/maps.json "$D/maps.json"
taskset -c 0-11 python -m benchmarks.a14_live --out "$D/held" --maps "$D/maps.json" --after 12 --phase 14 --span 112
domain=155
for a in arena_point arena_ell turn_ell turn_point; do
  flags=(--goal 1.2 -1.2)
  if [[ "$a" == turn* ]]; then flags=(--occluded --goal 1.6 -0.82); fi
  taskset -c 0-11 xvfb-run -a python -m benchmarks.a14_query_classic --parallel --fast --steps 256 --align --limit .45 --bounds "${a#*_}" --domain "$domain" --out "$D/$a" "${flags[@]}" > "$D/$a.log" 2>&1 || { tail -18 "$D/$a.log"; exit 1; }
  tail -1 "$D/$a.log"
  domain=$((domain+1))
done
taskset -c 0-11 python -m benchmarks.a14_live_audit --src "$D" --out "$D/audit"
ref=outputs/a14-any-MYxjJmfB/ref
if [[ ! -d "$ref" ]]; then
  ref="$D/ref"
  taskset -c 0-7 python -m benchmarks.a14_any_reference --out "$ref"
fi
taskset -c 0-11 python -m benchmarks.a14_live_diagnosis --ref "$ref" --out "$D/diag"
taskset -c 0-11 python -m benchmarks.a14_lazy_audit --src "$D" --out "$D/check"
domain=163
for a in arena_lazy turn_lazy; do
  flags=(--goal 1.2 -1.2)
  if [[ "$a" == turn* ]]; then flags=(--occluded --goal 1.6 -0.82); fi
  taskset -c 0-11 xvfb-run -a python -m benchmarks.a14_query_classic --parallel --fast --steps 256 --align --limit .45 --bounds "${a#*_}" --domain "$domain" --out "$D/$a" "${flags[@]}" > "$D/$a.log" 2>&1 || { tail -18 "$D/$a.log"; exit 1; }
  tail -1 "$D/$a.log"
  domain=$((domain+1))
done
taskset -c 0-11 python -m benchmarks.a14_live --out "$D/lazyheld" --maps "$D/maps.json" --after 12 --phase 14 --span 112 --modes lazy
python -m benchmarks.a14_live_report --src "$D" --out "$D/report"
