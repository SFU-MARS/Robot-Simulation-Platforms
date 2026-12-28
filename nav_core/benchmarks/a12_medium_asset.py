"""Export a private ODP medium asset using the matched low table's exact config."""
import json
import sys
from pathlib import Path
import numpy as np
from fast_brt.config import Config
from fast_brt.v0 import export_v0


def export(low, out):
    if out.exists():
        raise FileExistsError(out)
    with np.load(low) as data:
        meta = json.loads(str(data['meta']))
    assert meta['accuracy'] == 'low' and meta['encoding'] == 'linear'
    cfg = Config(**meta['config'])
    cfg.validate()
    export_v0(cfg, meta['alpha'], meta['encoding'], 'medium', out.resolve(), solver='odp')
    with np.load(out) as data:
        assert np.isfinite(data['value']).all()


if __name__ == '__main__':
    export(*map(Path, sys.argv[1:]))
