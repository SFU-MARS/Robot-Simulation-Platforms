#!/usr/bin/env bash
# Run in the extracted source bundle on mars-14, with the odp environment active.
set -euo pipefail
cd "$(dirname "$0")"
export HJ_LOCAL_UPDATE_PATH="$PWD/HJ_local_update"
config=v0_dubins_4d_forward.json
table=v0_dubins_4d_forward_linear_alpha20_low.npz
if [[ -e "$table" || -e "$table.sha256" ]]; then
  echo "Existing output. Use a fresh directory." >&2
  exit 1
fi
python - <<'PY'
from fast_brt.config import Config
from odp.solver import HJSolver
c = Config.from_json('v0_dubins_4d_forward.json')
d = c.dynamics_object()
if (d.vMin, d.vMax, d.aMax, d.wMax, d.uMode) != (.125, 1., 1.25, 1., 'max'):
    raise ValueError('wrong normalized dynamics')
print('Grid', c.grid_points, 'CFL limit', c.cfl_bound(), 'solver', HJSolver)
PY
python -m fast_brt export-v0 --config "$PWD/$config" --solver odp \
  --encoding linear --alpha 20 --accuracy low --out "$PWD/$table"
sha256sum "$table" > "$table.sha256"
cat "$table.sha256"
