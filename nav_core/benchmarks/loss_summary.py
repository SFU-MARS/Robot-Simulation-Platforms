"""Summarize selected window-extension collisions, including an offline path search."""
import argparse
import json
from pathlib import Path

from benchmarks.loss_probe import probe


def summarize(records):
    loss = next(r for r in records if r['h_mm'] >= 0 and r['dense_mm'] is not None and r['dense_mm'] < 0)
    before = [r for r in records if r['t'] <= loss['t']]
    turn = next((r for r in reversed(before) if r['turn_gap_mm'] > 2.5), None)
    feasible = next((r for r in reversed(before) if r['slack_mm'] >= 0), None)
    jump = min(before, key=lambda r: r['map_delta_mm'])
    # Ignore planned steps after physical contact, including the terminating arc.
    stop = next((i for i, r in enumerate(records) if r['world_min_mm'] <= 0), len(records))
    contacts = [r for r in records[:stop] if r['rect_min_mm'] <= 0]
    missed = [r for r in contacts if min(r['rect_ends_mm']) > 0]
    def event(r):
        return {k: r[k] for k in ('t', 'h_mm', 'selected_mm', 'rect_ends_mm', 'rect_min_mm', 'world_min_mm')}
    return dict(loss=loss, last_strict_s=feasible['t'] if feasible else None,
                first_command_contact=event(contacts[0]) if contacts else None,
                missed_contacts=[event(r) for r in missed],
                last_turn_s=turn['t'] if turn else None,
                worst_scene_change_mm=jump['map_delta_mm'],
                change_s=jump['t'] if jump['map_delta_mm'] < 0 else None)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('test_window', type=Path)
    parser.add_argument('dev_window', type=Path)
    parser.add_argument('--cone', type=Path, help='also inspect the two new zero-reserve collisions')
    args = parser.parse_args()
    results = {}
    for split, folder, indices in [('test', args.test_window, (2, 12, 21, 22, 108)),
                                   ('dev', args.dev_window, (20,))]:
        for i in indices:
            name = f'burger_{split}_{i:03d}'
            results[name] = summarize(probe(folder, name))
    if args.cone:
        for i in (100, 108):
            name = f'burger_test_{i}'
            results['cone_' + name] = summarize(probe(args.cone, name))
    print(json.dumps(results, indent=2, allow_nan=False))
