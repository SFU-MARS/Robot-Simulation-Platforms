#!/usr/bin/env bash
set -eu -o pipefail
T=${1:?new run path containing the banks and capsule_fixed.so}
test ! -e "$T/paired" && test ! -e "$T/sample.gpu" || exit 1
while [[ -n "$(nvidia-smi --query-compute-apps=pid --format=csv,noheader)" ]]; do sleep 3; done
taskset -c 2-8 python -u -m benchmarks.a14_length_interp --src "$T" --out "$T/paired" &
solver=$!
echo "solver $solver" > "$T/sample.gpu"
while kill -0 "$solver" 2>/dev/null; do
  printf '%s ' "$(date +%s.%N)" >> "$T/sample.gpu"
  nvidia-smi --query-compute-apps=pid --format=csv,noheader | tr '\n' ' ' >> "$T/sample.gpu"
  echo >> "$T/sample.gpu"
  sleep 1
done
wait "$solver"
