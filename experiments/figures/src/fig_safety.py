"""Force, strain and clearance limits in full-state simulation: randomised cases (mc_fullstate.py), every frame pooled."""
import glob
import json
import re
import sys

import cv2
from scene3d import Scene, grid_faces, polydata
from style import *                                   # noqa: F401,F403

VAR = {'nominal': ('Nominal following', OFF, OFF_D), 'no_force_strain': ('CBF, clearance only', ABL, ABL_D), 'filter': ('CBF, force + strain + clearance', ON, ON_D)}
FAM = {'approach': 'Obstacle approach', 'overpull': 'Over-pull', 'both': 'Approach + over-pull'}
files = [f for f in sorted(glob.glob(str(WORK / 'mc/*.npz'))) if 'tmp' not in f and 'check' not in f]
D = {}
for f in files:
    m = re.match(r'.*/(approach|overpull|both)_(\d+)_(\w+)\.npz', f)
    D[(m[1], int(m[2]), m[3])] = dict(np.load(f, allow_pickle=True))
cases = sorted({(a, b) for a, b, _ in D if all((a, b, v) in D for v in VAR)})
print(len(cases), 'complete cases', {k: sum(c[0] == k for c in cases) for k in FAM})


def series(v):
    cl = np.array([100 * D[(*c, v)]['min_distance'] for c in cases])
    fo = np.array([D[(*c, v)]['force'].max(1) for c in cases])
    ex = np.array([100 * D[(*c, v)]['extension'] for c in cases])
    return cl, fo, ex


S = {v: series(v) for v in VAR}
out = {}
for v, (cl, fo, ex) in S.items():
    out[v] = dict(cases=len(cases), frames=int(cl.size), min_clearance_cm=float(cl.min()), median_min_clearance_cm=float(np.median(cl.min(1))),
                  frames_below_desired=float((cl < 5).mean()), cases_below_desired=int((cl.min(1) < 5).sum()), cases_contact=int((cl.min(1) < 0).sum()),
                  max_force_n=float(fo.max()), median_peak_force_n=float(np.median(fo.max(1))), frames_over_force=float((fo > 20).mean()),
                  cases_over_force=int((fo.max(1) > 20).sum()), max_extension_pct=float(ex.max()), median_peak_extension_pct=float(np.median(ex.max(1))),
                  frames_over_extension=float((ex > 2).mean()), cases_over_extension=int((ex.max(1) > 2).sum()),
                  worst_clearance_shortfall_cm=float(max(0, 5 - cl.min())), worst_force_excess_n=float(max(0, fo.max() - 20)),
                  by_family={k: dict(cases=sum(c[0] == k for c in cases), **{n: float(g) for n, g in (
                      ('min_clearance_cm', cl[[c[0] == k for c in cases]].min()), ('max_force_n', fo[[c[0] == k for c in cases]].max()),
                      ('max_extension_pct', ex[[c[0] == k for c in cases]].max()))}) for k in FAM if any(c[0] == k for c in cases)})


# ------------------------------------------------------------------ 3D safe set
def safe_set(path):
    s = Scene((1250, 1000), scale=2, ssao=False)
    s.studio(strength=.9)
    tx = lambda c: (np.clip(c, -4, 34) + 4) / 38 * 1.5                       # noqa: E731  clearance, linear
    ty = lambda f: (np.log10(np.clip(f, 4, 600)) - np.log10(4)) / np.log10(150) * 1.15   # noqa: E731
    tz = lambda e: (np.log10(np.clip(e, .25, 36)) - np.log10(.25)) / np.log10(144) * 1.0  # noqa: E731
    lo, hi = np.array([tx(5), ty(4), tz(.25)]), np.array([tx(34), ty(20), tz(2)])
    c, sz = (lo + hi) / 2, hi - lo
    s.box(c, sz, '#257de0', opacity=.13)
    P = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    for i in range(8):
        for j in range(i + 1, 8):
            if np.isclose(P[i], P[j]).sum() == 2:
                s.tube([P[i], P[j]], .0032, '#1757ac', .9)
    for v in ('nominal', 'no_force_strain', 'filter'):
        cl, fo, ex = S[v]
        for k in range(len(cases)):
            X = np.c_[tx(cl[k]), ty(fo[k]), tz(ex[k])]
            X = np.stack([np.convolve(np.pad(X[:, a], 3, 'edge'), np.ones(7) / 7, 'valid') for a in range(3)], 1)[::2]
            s.tube(X, .0034 if v != 'filter' else .0046, VAR[v][1], .50 if v != 'filter' else .9, sides=8)
            s.spheres(X[-1:], .012, VAR[v][2])
    # floor and walls
    O, E = np.zeros(3), np.array([1.5, 1.15, 1.0])
    g = '#cfd6dc'
    for f in (0, .25, .5, .75, 1):
        s.tube([[f * 1.5, 0, 0], [f * 1.5, 1.15, 0]], .0012, g)
        s.tube([[0, f * 1.15, 0], [1.5, f * 1.15, 0]], .0012, g)
        s.tube([[0, f * 1.15, 0], [0, f * 1.15, 1]], .0012, g)
        s.tube([[0, 0, f], [0, 1.15, f]], .0012, g)
        s.tube([[0, 1.15, f], [1.5, 1.15, f]], .0012, g)
        s.tube([[f * 1.5, 1.15, 0], [f * 1.5, 1.15, 1]], .0012, g)
    s.camera((3.4, -2.35, 1.95), (.70, .52, .42), 25)
    a = s.render(path)
    lab = {}
    for val in (0, 5, 10, 20, 30):
        lab[f'x{val}'] = s.project([[tx(val), -.04, 0]])[0]
    for val in (5, 20, 100, 500):
        lab[f'y{val}'] = s.project([[1.54, ty(val), 0]])[0]
    for val in (.5, 2, 10, 30):
        lab[f'z{val}'] = s.project([[-.02, -.0, tz(val)]])[0]
    lab['safe'] = s.project([(lo + hi) / 2])[0]
    lab['xl'], lab['yl'], lab['zl'] = s.project([[.72, -.20, 0], [1.80, .50, 0], [-.25, 0, .5]])
    return a, lab


# ------------------------------------------------------------------ rendered sheets of one case, coloured by extension
EXT = LinearSegmentedColormap.from_list('ext', [(0, '#cfdbe6'), (.08, '#f4dfae'), (.25, '#f6a15c'), (.55, '#e0322d'), (1, '#5d0b0b')])


def sheet_render(case, v, path, frame=-1):
    z = D[(*case, v)]
    q, tris = z['q'][frame].astype(float), z['tris'].reshape(-1, 3)
    n = int(round(np.sqrt(len(q))))
    cell = .84 / (n - 1)
    G = q.reshape(n, n, 3)
    e = np.zeros((n, n))
    du = np.linalg.norm(np.diff(G, axis=1), axis=2) / cell - 1
    dv = np.linalg.norm(np.diff(G, axis=0), axis=2) / cell - 1
    e[:, :-1] = np.maximum(e[:, :-1], du); e[:, 1:] = np.maximum(e[:, 1:], du)                        # noqa: E702
    e[:-1] = np.maximum(e[:-1], dv); e[1:] = np.maximum(e[1:], dv)                                    # noqa: E702
    from scipy.ndimage import gaussian_filter
    col = EXT(np.clip(gaussian_filter(e, .7) * 100 / 25, 0, 1))[..., :3]
    s = Scene((900, 720), scale=2)
    s.studio(key=(2.4, -2.4, 4), strength=.95)
    s.light((2.4, -2.2, .9), focal=(0, 0, .6), intensity=.3)
    s.box((0, 0, .16), (.44, .44, .32), '#8d99a3')
    s.sheet(G, scalars=col, subdivide=2, specular=.1)
    for i in range(0, n, 4):
        s.tube(G[i], .0011, '#24313c', .6)
        s.tube(G[:, i], .0011, '#24313c', .6)
    s.spheres(z['corners'][10 * ((frame % len(z['q'])) + 1) - 1], .017, GRASP)
    s.floor_shadow(extent=(-1.1, 1.1, -1.1, 1.1), strength=.3)
    s.camera((1.75, -1.75, 1.45), (0, -.06, .42), 30)
    return s.render(path)


if __name__ == '__main__':
    R = WORK / 'renders'
    if 'noren' not in sys.argv:
        img, lab = safe_set(R / 'safeset.png')
        np.savez(R / 'safeset_labels.npz', **lab)
        both = [c for c in cases if c[0] == 'both']
        pick = min(both, key=lambda c: D[(*c, 'nominal')]['min_distance'].min())        # the case with the lowest nominal clearance
        (R / 'mc_pick.json').write_text(json.dumps(pick))
        for v in VAR:
            sheet_render(pick, v, R / f'mc_{v}.png')
            print(v, pick, 'final', 100 * D[(*pick, v)]['min_distance'].min(), D[(*pick, v)]['force'].max(), 100 * D[(*pick, v)]['extension'].max())
    out['rendered_case'] = json.loads((R / 'mc_pick.json').read_text())
    img = cv2.imread(str(R / 'safeset.png'))[..., ::-1]
    lab = dict(np.load(R / 'safeset_labels.npz'))
    fig = plt.figure(figsize=(TEXT, 3.5))
    # (a)
    box = [.012, .0, .468, .93]
    ax = fig.add_axes(box)
    ax.imshow(img, interpolation='lanczos', extent=(0, 1, 0, 1), aspect='auto')
    ax.axis('off')
    fig.text(.004, .965, '(a)', fontsize=7.8, weight='bold', va='center')
    fig.text(.03, .965, 'Safe set and trajectories', fontsize=7.4, va='center')
    for k, p in lab.items():
        if k[0] in 'xyz' and k[1:] and k[1:].replace('.', '').isdigit():
            lim = k in ('x5', 'y20', 'z2')
            ax.text(p[0], p[1], k[1:], fontsize=6.6, ha={'x': 'center', 'y': 'left', 'z': 'right'}[k[0]], va={'x': 'top', 'y': 'center', 'z': 'center'}[k[0]],
                    color='#1757ac' if lim else INK2, weight='bold' if lim else 'normal')
    ax.text(lab['xl'][0] - .03, lab['xl'][1], 'Clearance (cm)', fontsize=7, ha='center', va='top', rotation=-18)
    ax.text(lab['yl'][0] - .03, lab['yl'][1] - .005, 'Grasp force (N)', fontsize=7, ha='center', va='center', rotation=32)
    ax.text(*lab['zl'], 'Extension (%)', fontsize=7, ha='center', va='center', rotation=90)
    for i, v in enumerate(('nominal', 'no_force_strain', 'filter')):
        fig.text(.262, .962 - i * .040, '●', color=VAR[v][1], fontsize=7, va='center', ha='center')
        fig.text(.272, .962 - i * .040, VAR[v][0], fontsize=6.7, va='center')
    # (b) sheets
    for i, v in enumerate(('nominal', 'no_force_strain', 'filter')):
        a = trim(cv2.imread(str(R / f'mc_{v}.png'))[..., ::-1])
        a = cv2.imread(str(R / f'mc_{v}.png'))[95:640, 70:850, ::-1]
        image(fig, [.478 + i * .174, .565, .172, .35], a)
        z = D[(*out.get('rendered_case', cases[-1]), v)] 
        fig.text(.564 + i * .174, .915, VAR[v][0].replace('CBF, force + strain + clearance', 'Full CBF filter'), fontsize=6.9, color=VAR[v][2], weight='bold', ha='center')
        if z is not None:
            fig.text(.564 + i * .174, .548, f"{z['force'].max():.0f} N   {100 * z['extension'].max():.1f} %   {100 * z['min_distance'].min():.1f} cm", fontsize=6.6, ha='center',
                     color=INK)
    fig.text(.482, .965, '(b)', fontsize=7.8, weight='bold', va='center')
    fig.text(.508, .965, 'One case: peak force, peak extension, minimum clearance', fontsize=7.2, va='center')
    # (c, d, e) exceedance over all frames / cases
    specs = [(0, 'Min. clearance (cm)', 5, (-5, 33), 'linear', 'lower'), (1, 'Peak grasp force (N)', 20, (3, 800), 'log', 'upper'), (2, 'Peak extension (%)', 2, (.2, 45), 'log', 'upper')]
    for i, (k, xl, limit, xlim, sc, side) in enumerate(specs):
        ax = fig.add_axes([.522 + i * .165, .115, .140, .33])
        for v in ('nominal', 'no_force_strain', 'filter'):
            x = S[v][k].min(1) if side == 'lower' else S[v][k].max(1)
            x = np.sort(x)
            y = 100 * np.arange(1, len(x) + 1) / len(x)
            ax.step(x, y, where='post', color=VAR[v][1], lw=1.5, zorder=4 if v == 'filter' else 3)
        bad = (xlim[0], limit) if side == 'lower' else (limit, xlim[1])
        ax.axvspan(*bad, color='#fdece6', lw=0, zorder=0)
        ax.axvline(limit, color='#c0392b', lw=.9, zorder=2)
        ax.set_xscale(sc)
        ax.set(xlim=xlim, ylim=(0, 101))
        if sc == 'log':
            t = [10, 100] if k == 1 else [1, 10]
            ax.set_xticks([limit, *t], [str(limit), *map(str, t)])
            ax.minorticks_off()
        else:
            ax.set_xticks([0, 5, 15, 25])
        ax.set_xlabel(xl, labelpad=1.5)
        if i == 0:
            ax.set_ylabel('Cases (%)', labelpad=1)
        else:
            ax.set_yticklabels([])
        ax.grid(axis='y', color=GRID, lw=.5)
        tag(ax, 'cde'[i], '', x=-.02)
    save(fig, 'fig3_safety')
    (ROOT / 'data').mkdir(exist_ok=True)
    (ROOT / 'data/fullstate_montecarlo.json').write_text(json.dumps(out, indent=1, default=str))
    for v in VAR:
        print(v, {k: (round(x, 3) if isinstance(x, float) else x) for k, x in out[v].items() if k != 'by_family'})
