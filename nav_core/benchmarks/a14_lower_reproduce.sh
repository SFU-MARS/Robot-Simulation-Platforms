#!/usr/bin/env bash
# Personal ROS overlay, nav_core, with the archives of sections 4.12 and 4.14.
set -euo pipefail
D=$(mktemp -d "$PWD/outputs/a14-lower-XXXXXXXX")
printf 'Writing under %s\n' "$D"
R="$PWD/benchmarks/results/experiment_a"
export TMPDIR="$D" ROS_LOCALHOST_ONLY=1 CUDA_VISIBLE_DEVICES=""
export PYTHONPATH="$PWD:${PYTHONPATH:-}" NUMBA_CACHE_DIR="$D/jit" MPLCONFIGDIR="$D/mpl"
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=6
export NUMBA_THREADING_LAYER=workqueue OMP_PROC_BIND=false OMP_WAIT_POLICY=PASSIVE
cp "$R/a14_lower/maps.json" "$D/maps.json"
python - "$D" <<'PY'
import json,sys
from pathlib import Path
d=Path(sys.argv[1])
with (d/'new.json').open('x') as f:
    json.dump(json.loads((d/'maps.json').read_text())[8:],f)
PY
ref=outputs/a14-any-MYxjJmfB/ref
if [[ ! -d "$ref" ]]; then
  ref="$D/ref"
  taskset -c 0-7 python -m benchmarks.a14_any_reference --out "$ref"
fi
taskset -c 0-11 python -m benchmarks.a14_braking --ref "$ref" --out "$D/initial" --only160
taskset -c 0-11 python -m benchmarks.a14_braking --ref "$ref" --out "$D/select" --only160 --count 4 --arms halo_64_5_3_1 halo_80_5_3_1 halo_88_4_3_1 halo_80_7_4_2 halo_64_7_4_2 halo_96_6_3_2 halo_112_2_2_1 halo_128_3_3_1
taskset -c 0-11 python -m benchmarks.a14_braking --out "$D/paired" --arms base_112 base_64_7_4_2 halo_64_7_4_2 halo_80_7_4_2 --ref "$ref"
taskset -c 0-11 python -m benchmarks.a14_lower_live --out "$D/run" --maps "$R/a14_live/maps.json" "$D/new.json"
domain=168
for a in arena_bare arena_brake arena_arc turn_arc turn_brake turn_bare bend_brake bend_arc bend_bare; do
  flags=(--goal 1.2 -1.2)
  if [[ "$a" == turn* ]]; then flags=(--occluded --goal 1.6 -0.82); fi
  if [[ "$a" == bend* ]]; then flags=(--occluded --goal 1.9 -0.55); fi
  taskset -c 0-11 xvfb-run -a python -m benchmarks.a14_query_classic --parallel --fast --steps 256 --align --limit .45 --bounds "${a#*_}" --domain "$domain" --out "$D/$a" "${flags[@]}" > "$D/$a.log" 2>&1 || { tail -18 "$D/$a.log"; exit 1; }
  tail -1 "$D/$a.log"
  domain=$((domain+1))
done
taskset -c 0-11 python -m benchmarks.a14_lower_audit --src "$D" --out "$D/audit"
taskset -c 0-11 python -m benchmarks.a14_lower_timing --out "$D/timed" --ref "$ref"
taskset -c 0-11 python -m benchmarks.a14_lower_live --out "$D/batched" --maps "$D/new.json" --arms arc --batch
python -m benchmarks.a14_lower_report --src "$D" --out "$D/report"
