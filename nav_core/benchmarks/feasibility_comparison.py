"""Generate M5 ablations or validate them against the original Burger study."""
import argparse
import json
from pathlib import Path

import yaml

from benchmarks.scenarios import ROOT
from benchmarks.window_comparison import compare_variants


WINDOW = {'window_extension': True}
VARIANTS = {
    'cone': {'primitive_extension': True},
    'reserve': {'margin': .010},
    'both': {'primitive_extension': True, 'margin': .010},
    'step': {'primitive_extension': True, 'margin': .005},
}


def prepare(out):
    out.mkdir(exist_ok=True, parents=True)
    for name, params in VARIANTS.items():
        cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
        cfg['methods']['M5'].update(WINDOW)
        cfg['cbf'].update(params)
        (out/f'{name}.yaml').write_text(yaml.safe_dump(cfg))
    cfg = yaml.safe_load((ROOT/'study.yaml').read_text())
    cfg['cbf']['primitive_extension'] = True
    (out/'m4_cone.yaml').write_text(yaml.safe_dump(cfg))


def compare(split, original, window, folder):
    runs = [('original', original, {}, {}), ('window', window, WINDOW, {})]
    runs.extend((name, folder/f'{split}_{name}', WINDOW, params)
                for name, params in VARIANTS.items() if name != 'step' or split == 'dev')
    if yaml.safe_load((original/'resolved_config.yaml').read_text())['split'] != split:
        raise ValueError('baseline split mismatch')
    return compare_variants(runs)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--prepare', action='store_true')
    mode.add_argument('--split', choices=('dev', 'test'))
    parser.add_argument('--original', type=Path)
    parser.add_argument('--window', type=Path)
    args = parser.parse_args()
    if args.prepare:
        prepare(args.folder)
    elif not args.original or not args.window:
        parser.error('provide --original and --window run directories')
    else:
        print(json.dumps(compare(args.split, args.original, args.window, args.folder), indent=2))
