#!/usr/bin/env python3
"""Refit a wrist F/T calibration from saved samples with a force correction, for `fabric_run.sh ft apply`.

    python3 scripts/hw/ft_refit.py <robot> <tool.samples.json> <gain.json> -o <out.yaml>

<tool.samples.json>: a `ft calibrate` run without extra load. <gain.json>: `ft_gain_solve.py --write` (K: true = K
measured, measurement frame). The forces are corrected with K before the fit (as the compensation will do with
force_gain_matrix); torques are not corrected (their gain is not measured). Writes mass, centre of mass, biases and
force_gain_matrix (row-major) in the node's format.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src' / 'force_torque_calibration'))
from force_torque_calibration.calibration_math import design_matrix, solve_calibration  # noqa: E402

MAP = np.array([-1., 1., -1., -1., 1., -1.])   # raw -> measurement axes, both robots (compensation.hpp)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('robot')
    ap.add_argument('samples')
    ap.add_argument('gain')
    ap.add_argument('-o', '--out', required=True)
    a = ap.parse_args()
    s = json.loads(Path(a.samples).read_text())
    K = np.array(json.loads(Path(a.gain).read_text())['K'])
    A = np.vstack([design_matrix(d['gravity']) for d in s])
    obs = []
    for d in s:
        v = np.array(d['raw_mean']) * MAP
        v[:3] = K @ v[:3]
        obs.append(v)
    params, rms = solve_calibration(A, np.concatenate(obs))
    params['force_gain_matrix'] = [round(float(x), 5) for x in K.reshape(-1)]
    out = Path(a.out)
    with out.open('x') as f:
        json.dump({'/**': {'ros__parameters': params}}, f, indent=2)
    print(f'{a.robot}: mass {params["end_effector_mass"]:.3f} kg, COM {np.round(params["center_of_mass_vector"], 3).tolist()} m, '
          f'fit rms {rms:.3f} (mixed units); wrote {out}')


if __name__ == '__main__':
    main()
