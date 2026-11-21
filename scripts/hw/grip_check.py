#!/usr/bin/env python3
"""Held-out check of a warm-up's grip fit (`fabric_run.sh grip-check <warmup_run>`), 2026-11-21.

static-fit fits the 12 grip offsets on the still hold, where some combinations barely change the sheet (e.g. one
diagonal up and the other down twists a hanging sheet very little; 2026-11-21 16:05: Silver 4 cm up with the right
hand 3.7 cm down gave 10.4 -> 8.7 mm). This scores the recording's own grips (offsets 0), the fitted grips, and the
fitted hands or robots alone, on the still hold (corner-weighted, as fitted) and on the hand-cue motion (whole sheet,
not used by the grip fit), at the twin's numerics and the cell's current sheet model. Writes <run>/fit_apply/grip_check.json.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
REPO = HERE.parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('run', type=Path)
    ap.add_argument('--result', type=Path, help='fit result (default <run>/fit_apply/result.json)')
    ap.add_argument('--config', type=Path, default=REPO / 'experiments/hardware/cell/twin.yaml')
    ap.add_argument('--windows', nargs='+', default=['still:3', 'hands:60'])
    a = ap.parse_args()
    import identify_replay as ir
    from fabric_twin.identify import Forward
    from fabric_twin.static_fit import corner_weights, rms_mm, robust
    from static_fit import _spec
    run = a.run.resolve()
    r = json.loads((a.result or run / 'fit_apply/result.json').read_text())
    names, fitted = r['grips']['names'], r['grips']['values']
    spec = _spec(a.config, {})
    hyp = {'recorded (0)': {n: 0. for n in names},
           'fitted': dict(fitted),
           'hands only': {n: (fitted[n] if n.endswith(('_left', '_right')) else 0.) for n in names},
           'robots only': {n: (fitted[n] if n.endswith(('_blue', '_silver')) else 0.) for n in names}}
    out = dict(run=str(run), config=str(a.config), mesh=[spec.cells_x, spec.cells_y], solver=[spec.substeps, spec.iterations],
               fitted_cm={n: round(v*100, 1) for n, v in fitted.items()}, windows={})
    for w in a.windows:
        window = ir.load(run, w, 1, 128, 1.)
        f = Forward(spec, window, names, point_grips=True)
        weights = corner_weights(window) if w.startswith('still') else None
        out['windows'][w] = {}
        for label, v in hyp.items():
            raw = f.raw(np.array([[v[n] for n in names]]))[0]
            out['windows'][w][label] = round(rms_mm(robust(raw, weights)), 2)
        row = '  '.join(f'{k} {v:.2f}' for k, v in out['windows'][w].items())
        print(f'{w:10s} ({"corner-weighted" if weights is not None else "whole sheet"}) RMS mm: {row}', flush=True)
    path = run / 'fit_apply/grip_check.json'
    path.write_text(json.dumps(out, indent=1))
    print(f'written {path}')


if __name__ == '__main__':
    main()
