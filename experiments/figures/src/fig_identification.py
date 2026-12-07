"""Simulator parameter identification and grasp fit: cost surface with known truth, 24 wrong starts in simulation, pooled
hardware residuals across days, and the grasp-offset fits."""
import csv
import glob
import json
import re
import sys

import cv2
from scene3d import Scene, grid_faces
from scipy.ndimage import zoom
from style import *                                   # noqa: F401,F403

REPO = ROOT.parents[1]
R2D = REPO / 'experiments/sim_eval/results_rerun/r2d'
DRIVE = Path('/media/taha/ExtermeLinux/oarbot_simulation/logs/sim_eval/rerun_2026-11/r2')
BEFORE, BEFORE_D = OFF, OFF_D
out = {}
EDGES = np.arange(-.150, .1501, .001)
MID = 1e3 * (EDGES[:-1] + EDGES[1:]) / 2
S2D = json.loads((R2D / 'summary.json').read_text())
CASES = [(g, c) for g in ('matched_A', 'matched_S', 'fine_A', 'fine_S') for c in ('s', 'b', 'sb')]


# ------------------------------------------------------------------ landscape
def landscape():
    f = sorted(glob.glob(str(WORK / 'replays/landscape/r2_matched_S_r1_hands_*.npz')))
    Z = [np.load(x) for x in f]
    s = np.array([float(z['stretch']) for z in Z])
    J = np.array([z['J'] for z in Z])
    o = np.argsort(s)
    return s[o], Z[0]['bend'], J[o], json.loads(str(Z[0]['truth']))


CMJ = LinearSegmentedColormap.from_list('J', ['#0b2f63', '#1757ac', '#338ced', '#84b9f3', '#cce3fd', '#f7e7b5', '#f6a15c', '#d9541e'])


def render_landscape(path, camera=((-5.1, -1.75, 4.75), (-.05, .02, .40), 29.5)):
    s, b, J, truth = landscape()
    k = 8
    Jf = zoom(np.log10(J), ((len(s) - 1) * k + 1) / len(s), order=3, mode='nearest')
    n = Jf.shape[0]
    lo, hi = Jf.min(), Jf.max()
    X, Y = np.meshgrid(np.linspace(s[0], s[-1], n), np.linspace(b[0], b[-1], n), indexing='ij')
    zsc = lambda v: (v - lo) / (hi - lo) * 1.35                                   # noqa: E731
    P = np.stack([X, Y, zsc(Jf)], -1)
    sc = Scene((1100, 900), scale=2)
    sc.studio(key=(-2.5, -3, 5), strength=.95)
    col = CMJ(((Jf - lo) / (hi - lo)) ** .8)[..., :3]
    sc.mesh(P.reshape(-1, 3), grid_faces(n, n), scalars=col.reshape(-1, 3), specular=.18)
    for i in range(0, n, k):
        sc.tube(P[i] + [0, 0, .003], .0036, '#24313c', .55)
        sc.tube(P[:, i] + [0, 0, .003], .0036, '#24313c', .55)

    def at(x, y):
        i, j = (x - s[0]) / (s[-1] - s[0]) * (n - 1), (y - b[0]) / (b[-1] - b[0]) * (n - 1)
        i, j = np.clip(i, 0, n - 1), np.clip(j, 0, n - 1)
        a, c = int(min(i, n - 2)), int(min(j, n - 2))
        u, v = i - a, j - c
        z = (Jf[a, c] * (1 - u) * (1 - v) + Jf[a + 1, c] * u * (1 - v) + Jf[a, c + 1] * (1 - u) * v + Jf[a + 1, c + 1] * u * v)
        return np.array([x, y, zsc(z)])
    ts, tb = np.log10(truth['stretch']), np.log10(truth['bend'])
    star = at(ts, tb)
    sc.spheres([star + [0, 0, .05]], .075, '#f2c400')
    sc.tube([star, star + [0, 0, .0]], .01, '#f2c400')
    for case, start in (('s', (ts - 1, tb)), ('b', (ts, tb + 1)), ('sb', (ts - 1, tb + 1))):
        z = S2D[f'matched_S_{case}_sag']                       # fitted values of this recording (repeat 1), relative to the truth
        s1 = ts + np.log10(z['fitted_stretch_rel_true'][0])
        b1 = tb + np.log10(z['fitted_bend_rel_true'][0])
        legs = [np.linspace(0, 1, 40)]
        path3 = [at(start[0] + (s1 - start[0]) * t, start[1]) for t in legs[0]] + [at(s1, start[1] + (b1 - start[1]) * t) for t in legs[0]]
        path3 = np.array(path3) + [0, 0, .03]
        sc.tube(path3, .020, '#ffffff')
        sc.tube(path3 + [0, 0, .006], .0145, '#1b2127')
        sc.spheres([path3[0]], .062, OFF)
        sc.spheres([path3[-1]], .066, ON)
    sc.camera(*camera)
    a = sc.render(path)
    return a, sc.project([[ts, tb, star[2]], [0, b[0] - .12, 0], [s[-1] + .05, 0, 0], [s[0], b[0], zsc(lo)], [s[-1], b[0], 0], [s[-1], b[-1], 0]])


# ------------------------------------------------------------------ grasp fits
def fits():
    rows = list(csv.DictReader(open(REPO / 'experiments/hardware/results/paper/a5/fits.csv')))
    return rows


def render_grips(path):
    rows = fits()
    g = np.linspace(-.42, .42, 29)
    X, Y = np.meshgrid(g, g)                          # x: Blue -> Silver, y: robots -> hands
    P = np.stack([X, Y, -.20 * (1 - ((X / .42) ** 2 + (Y / .42) ** 2) / 2)], -1)
    s = Scene((1000, 760), scale=2)
    s.studio(key=(1.6, -2.2, 4), strength=.95)
    s.sheet(P, colour='#f8d3a6', backface='#f3bd80', subdivide=4, specular=.05)
    for i in range(0, 29, 4):
        s.tube(P[i] + [0, 0, .001], .0011, '#c2761f', .7)
        s.tube(P[:, i] + [0, 0, .001], .0011, '#c2761f', .7)
    C = {'blue': P[0, 0], 'silver': P[0, 28], 'right': P[28, 0], 'left': P[28, 28]}
    inward = np.array([0, -1., 0])                    # from the hands toward the robots
    scale = 5.
    allv = []
    for c, p in C.items():
        sign = 1. if c in ('right', 'left') else -1.   # robots move toward the hands, hands toward the robots
        V = np.array([[float(r[f'side_{c}_cm']) / 100, 0, 0] + np.array([0, 0, -float(r[f'down_{c}_cm']) / 100]) + sign * inward * float(r[f'in_{c}_cm']) / 100
                      for r in rows])
        allv.append(V)
        s.spheres([p], .016, '#2b2d31')
        for v in V:
            s.arrow(p, p + scale * v, .0062, '#2f9e44', head=2.3)
        s.ellipsoid(p + scale * V.mean(0), np.cov((scale * V).T), 1., '#2f9e44', .22)
    out['grasp_offsets_cm'] = dict(median_norm=float(100 * np.median(np.linalg.norm(np.concatenate(allv), axis=1))),
                                   p95_norm=float(100 * np.percentile(np.linalg.norm(np.concatenate(allv), axis=1), 95)), corners=int(sum(len(v) for v in allv)))
    s.floor_shadow(z=-.40, extent=(-.75, .75, -.75, .75), strength=.28, offset=(.05, .03))
    s.camera((1.15, -1.75, 1.05), (0, 0, -.08), 26)
    return s.render(path)


if __name__ == '__main__':
    R = WORK / 'renders'
    have = len(glob.glob(str(WORK / 'replays/landscape/r2_matched_S_r1_hands_*.npz'))) == 13
    if 'noren' not in sys.argv:
        if have:
            a, lab = render_landscape(R / 'landscape_full.png')
            np.save(R / 'landscape_lab.npy', lab)
        render_grips(R / 'grips.png')
    fig = plt.figure(figsize=(TEXT, 3.55))
    # ---------------- (a)
    if have:
        a = trim(cv2.imread(str(R / 'landscape_full.png'))[..., ::-1])
        image(fig, [.012, .52, .335, .385], a)
        fig.text(.112, .566, 'bending', fontsize=7, rotation=-14, ha='center', va='center', color=INK)
        fig.text(.300, .690, 'stretch', fontsize=7, rotation=68, ha='center', va='center', color=INK)
        for yy, (c_, t_) in enumerate(((OFF, 'wrong start'), (ON, 'identified'), ('#f2c400', 'truth'))):
            fig.text(.275, .970 - .033 * yy, '●', color=c_, fontsize=6.5, va='center')
            fig.text(.289, .970 - .033 * yy, t_, fontsize=6.5, va='center', color=INK2)
    fig.text(.004, .965, '(a)', fontsize=7.8, weight='bold', va='center')
    fig.text(.030, .965, 'Identification cost $J$', fontsize=7.4, va='center')
    # ---------------- (b) ECDF of the state error over every frame of the 24 wrong starts
    ax = fig.add_axes([.415, .60, .235, .315])
    P = {'dist': [], 'fit': [], 'true': []}
    for ds in sorted({re.match(r'.*/(r2_\w+_r\d)\.', f)[1] for f in glob.glob(str(R2D / 'replays/*.npz'))}):
        t = np.load(R2D.parent / f'r2/replays/{ds}.off_true.npz', allow_pickle=True)
        w = json.loads((DRIVE / ds / 'manifest.json').read_text())['validation_window_s']      # held-out motion only
        for c in ('s', 'b', 'sb'):
            for k, f in (('dist', f'{ds}.off_dist_{c}.npz'), ('fit', f'{ds}.off_fitd_{c}_sag.npz')):
                z = np.load(R2D / 'replays' / f, allow_pickle=True)
                P[k].append(1e3 * z['state_mean'][(z['t'] >= w[0]) & (z['t'] <= w[1])])
            P['true'].append(1e3 * t['state_mean'][(t['t'] >= w[0]) & (t['t'] <= w[1])])
    frames = sum(len(x) for x in P['dist'])
    for k, c, lab_, lw in (('dist', BEFORE, 'wrong start', 1.7), ('fit', ON, 'identified', 1.7), ('true', '#8a949d', 'true coefficients', 1.1)):
        x = np.sort(np.concatenate(P[k]))
        x = x[np.isfinite(x)]
        ax.plot(x, 100 * np.arange(1, len(x) + 1) / len(x), color=c, lw=lw, ls='-' if k != 'true' else (0, (3, 1.6)))
        out[f'sim_{k}'] = dict(frames=len(x), p50=float(np.percentile(x, 50)), p95=float(np.percentile(x, 95)))
    better = sum(np.nanmean(a) > np.nanmean(b) for a, b in zip(P['dist'], P['fit']))
    val_better = sum(q < p for g, c in CASES for p, q in zip(S2D[f'{g}_{c}_sag']['val_mean_mm_distorted'], S2D[f'{g}_{c}_sag']['val_mean_mm_fitted']))
    out['sim_cases'] = dict(n=len(P['dist']), whole_recording_better=int(better), heldout_better=int(val_better))
    ax.set(xlim=(0, 16), ylim=(0, 100))
    ax.set_xlabel('State error (mm)', labelpad=1.5)
    ax.set_ylabel('Frames (%)', labelpad=1)
    ax.grid(color=GRID, lw=.5)
    ax.set_axisbelow(True)
    ax.text(.97, .40, 'wrong start', transform=ax.transAxes, ha='right', color=BEFORE_D, fontsize=6.7)
    ax.text(.97, .28, 'identified', transform=ax.transAxes, ha='right', color=ON_D, fontsize=6.7, weight='bold')
    ax.text(.97, .16, 'true coefficients', transform=ax.transAxes, ha='right', color=INK2, fontsize=6.7)
    ax.text(.97, .04, f'{frames / 1e3:.0f} k frames, {len(P["dist"])} cases', transform=ax.transAxes, ha='right', color=INK2, fontsize=6.2)
    tag(ax, 'b', 'Simulated twin error', x=-.20)
    # ---------------- (c) coefficients
    ax = fig.add_axes([.745, .60, .245, .315])
    for g, c in CASES:
        z = S2D[f'{g}_{c}_sag']
        st = (.1 if 's' in c else 1., 10. if 'b' in c else 1.)
        for fs, fb in zip(z['fitted_stretch_rel_true'], z['fitted_bend_rel_true']):
            ax.annotate('', (fs, fb), xytext=st, arrowprops=dict(arrowstyle='-|>', color='#9aa6b1', lw=.6, mutation_scale=6, shrinkA=3.5, shrinkB=2.5), zorder=2)
            ax.plot(fs, fb, 'o', ms=4, color=ON, mec='white', mew=.5, zorder=4)
        ax.plot(*st, 'o', ms=5.6, color=BEFORE, mec='white', mew=.6, zorder=5)
    ax.plot(1, 1, '*', ms=11, color='#f2c400', mec=INK, mew=.5, zorder=6)
    ax.set_xscale('log')
    ax.set_yscale('log')
    ax.set(xlim=(.06, 4), ylim=(.25, 18))
    ax.set_xticks([.1, 1], ['0.1', '1'])
    ax.set_yticks([1, 10], ['1', '10'])
    ax.minorticks_off()
    ax.set_xlabel('Stretch / true', labelpad=1.5)
    ax.set_ylabel('Bending / true', labelpad=1)
    ax.grid(color=GRID, lw=.5)
    ax.set_axisbelow(True)
    d0 = [np.hypot(1. * ('s' in c), 1. * ('b' in c)) for g, c in CASES for _ in range(2)]
    d1 = [np.hypot(np.log10(a), np.log10(b)) for g, c in CASES for a, b in zip(S2D[f'{g}_{c}_sag']['fitted_stretch_rel_true'], S2D[f'{g}_{c}_sag']['fitted_bend_rel_true'])]
    out['coefficients'] = dict(n=len(d1), closer=int(np.sum(np.array(d1) < np.array(d0))), start_decades=[float(min(d0)), float(max(d0))], end_decades=[float(min(d1)), float(np.median(d1)), float(max(d1))])
    tag(ax, 'c', f'Coefficients, {out["coefficients"]["closer"]}/{len(d1)} closer', x=-.16)
    # ---------------- (d) hardware pooled residuals
    ax = fig.add_axes([.048, .105, .235, .315])
    C = [(f, dict(np.load(f))) for f in sorted(glob.glob(str(WORK / 'replays/calib/*.npz')))]
    days = [d for f, d in C if 'nominal_20nov_hist' in d]
    if days:
        pts = {}
        for k, c, lab_ in (('nominal_20nov', BEFORE, 'nominal'), ('fitted', ON, 'identified')):
            h = sum(d[k + '_hist'] for d in days)
            pts[k] = h
            y = h / h.sum() / 1. * 1e2
            ax.fill_between(MID, y, color=c, alpha=.25, lw=0)
            ax.plot(MID, y, color=c, lw=1.4)
            cum = np.cumsum(h) / h.sum()
            a_ = np.abs(MID)
            o = np.argsort(a_)
            ca = np.cumsum(h[o]) / h.sum()
            out[f'hw_{k}'] = dict(points=int(h.sum()), median=float(np.interp(.5, cum, MID)), abs_p50=float(np.interp(.5, ca, a_[o])), abs_p95=float(np.interp(.95, ca, a_[o])),
                                  within_gate=float(h.sum() / sum(d[k + '_total'] for d in days)), runs=len(days))
        ax.axvline(0, color=INK, lw=.7)
        ax.set(xlim=(-150, 150))
        ax.set_ylim(0, None)
        ax.set_yticks([])
        ax.spines['left'].set_visible(False)
        ax.set_xlabel('Depth residual $r$ (mm)', labelpad=1.5)
        v0, v1 = out['hw_nominal_20nov'], out['hw_fitted']
        ax.text(.02, .97, f"before\n{v0['abs_p50']:.0f} mm", transform=ax.transAxes, va='top', fontsize=6.8, color=BEFORE_D, linespacing=1.1)
        ax.text(.98, .97, f"calibrated\n{v1['abs_p50']:.0f} mm", transform=ax.transAxes, va='top', ha='right', fontsize=6.8, color=ON_D, weight='bold', linespacing=1.1)
        out['hw_text'] = f"{(v0['points'] + v1['points']) / 2e6:.2f} M"
        tag(ax, 'd', f"Hardware, {out['hw_text']} points", x=-.10)
    # pooled point-level E5 result per distortion (not drawn; in data/identification.json)
    sys.path.insert(0, str(REPO / 'experiments/hardware/analysis'))
    import catalog
    out['hw_distortions'] = {}
    for dist in ('D1', 'D5', 'D3', 'combined'):
        sel = [d for f, d in C if 'D_hist' in d and catalog.BY_NAME[Path(f).stem.split('_', 1)[1]].distortion == dist]
        out['hw_distortions'][dist] = dict(runs=len(sel), **{f'J_{k}_mm': float(np.sqrt((sum(d[k + '_hist'] for d in sel) * (50 * np.tanh(MID / 50)) ** 2).sum()
                                           / sum(d[k + '_hist'].sum() for d in sel))) for k in 'DFR'} if sel else {})
    # ---------------- (e) grasp offsets
    a = trim(cv2.imread(str(R / 'grips.png'))[..., ::-1])
    image(fig, [.335, .035, .31, .40], a)
    fig.text(.345, .452, '(e)', fontsize=7.8, weight='bold', va='center')
    fig.text(.371, .452, 'Fitted grasp offsets (×5)', fontsize=7.4, va='center')
    # ---------------- (f) grasp-fit error
    ax = fig.add_axes([.745, .105, .245, .315])
    rows = fits()
    for j, (k0, k1, lab_) in enumerate((('grip_cost_start_mm', 'grip_cost_mm', 'still hold\n(fitted)'), ('heldout_recorded_mm', 'heldout_fitted_mm', 'hand motion\n(held out)'))):
        A = np.array([[float(r[k0]), float(r[k1])] for r in rows if r[k0] and r[k1]])
        for a0, a1 in A:
            up = a1 > a0
            ax.plot([j - .2, j + .2], [a0, a1], color=ON if not up else BEFORE, lw=1., alpha=.9, zorder=2)
            ax.plot(j - .2, a0, 'o', ms=3.8, color=BEFORE, mec='white', mew=.4, zorder=3)
            ax.plot(j + .2, a1, 'o', ms=3.8, color=ON, mec='white', mew=.4, zorder=3)
        out[f'grasp_{"insample" if j == 0 else "heldout"}'] = dict(n=len(A), improved=int((A[:, 1] < A[:, 0]).sum()), median_before=float(np.median(A[:, 0])), median_after=float(np.median(A[:, 1])))
        ax.text(j, 38.2, f'{(A[:, 1] < A[:, 0]).sum()}/{len(A)} lower', ha='center', fontsize=6.9, weight='bold', color=ON_D)
    ax.set(xlim=(-.5, 1.5), ylim=(0, 42))
    ax.set_xticks([0, 1], ['still hold\n(fitted)', 'hand motion\n(held out)'])
    ax.tick_params(axis='x', length=0)
    ax.set_ylabel('$J$ (mm)', labelpad=1)
    ax.grid(axis='y', color=GRID, lw=.5)
    ax.set_axisbelow(True)
    tag(ax, 'f', 'Grasp fit', x=-.16)
    save(fig, 'fig6_identification')
    (ROOT / 'data/identification.json').write_text(json.dumps(out, indent=1, default=float))
    print(json.dumps(out, default=float))
