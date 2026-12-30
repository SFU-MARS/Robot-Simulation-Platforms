#!/usr/bin/env bash
# Run from nav_core in the personal overlay after A1.4 section 4.11.
# Requires the previous matched archive, CPU reference, offline GPU and Classic.
set -euo pipefail
matched=$(realpath "${1:?supply path to the matched archive}")
test -s "$matched/slide.npz" && test -s "$matched/bounds.csv" || exit 1
D=$(mktemp -d "$PWD/outputs/a14-next-XXXXXXXX")
printf 'Writing under %s\n' "$D"
export TMPDIR="$D" ROS_LOCALHOST_ONLY=1 CUDA_VISIBLE_DEVICES=""
export PYTHONPATH="$PWD:${PYTHONPATH:-}" NUMBA_CACHE_DIR="$D/jit" MPLCONFIGDIR="$D/mpl"
export OMP_NUM_THREADS=8 OPENBLAS_NUM_THREADS=1 NUMBA_NUM_THREADS=6
export NUMBA_THREADING_LAYER=workqueue OMP_PROC_BIND=false OMP_WAIT_POLICY=PASSIVE
S="$matched/slide.npz"
CUDA_VISIBLE_DEVICES=0 taskset -c 8-15 python -m benchmarks.a14_failure_attribution --slide "$S" --out "$D/fail.csv"
taskset -c 0-7 python -m benchmarks.a14_any_reference --out "$D/ref"
taskset -c 0-7 python -m benchmarks.a14_any --ref "$D/ref" --out "$D/any"
python -m benchmarks.a14_any_summary --src "$D/any" --ref "$D/ref" --out "$D/summary"
taskset -c 0-7 python -m benchmarks.a14_query_point --src "$matched" --out "$D/point"
taskset -c 0-7 python -m benchmarks.a14_any_point --ref "$D/ref" --out "$D/joint"
taskset -c 0-7 python -m benchmarks.a14_any_short --ref "$D/ref" --out "$D/short"
for i in 1 2 3; do taskset -c 0-7 python -m benchmarks.a14_any_short --ref "$D/ref" --out "$D/budget$i" --adaptive; done
taskset -c 0-7 python -m benchmarks.a14_query_clock --slide "$S" --phase 30 --arms ell128 seg128 mem128 --out "$D/hold"
taskset -c 0-7 python -m benchmarks.a14_query_clock --slide "$S" --phase 30 --arms ell128 seg128 mem128 --limit .45 --out "$D/slow"
taskset -c 0-7 python -m benchmarks.a14_query_clock --slide "$S" --phase 30 --arms mem128 --top 3 --out "$D/top"
domain=171
for name in fast1 stock1 align1 fast2 occl1 align2 stock2 occl2 fast3 stock3 align3 occl3 hard{1..3} turn{1..3}; do
    flags=(--fast --goal 1.2 -1.2)
    case "$name" in
        stock*) flags=(--goal 1.2 -1.2) ;;
        align*) flags+=(--align) ;;
        occl*) flags=(--fast --occluded --goal 1.6 -0.25) ;;
        hard*) flags=(--fast --occluded --align --goal 1.6 -0.82) ;;
        turn*) flags=(--fast --occluded --align --limit .45 --goal 1.6 -0.82) ;;
    esac
    taskset -c 8-15 xvfb-run -a python -m benchmarks.a14_query_classic --parallel "${flags[@]}" --domain "$domain" --out "$D/$name" > "$D/$name.log" 2>&1
    domain=$((domain+1))
done
python -m benchmarks.a14_next_report --src "$D" --out "$D/report"
