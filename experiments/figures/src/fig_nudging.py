"""Visual correction forces (nudging): point-level replays of the 48 hardware carries, the withheld wrist camera, and the
simulated carries with known truth."""
import glob
import json
import re
import sys

import cv2
from matplotlib.colors import LogNorm
from scene3d import Scene
from scipy.ndimage import gaussian_filter, map_coordinates
from style import *                                   # noqa: F401,F403

F = [dict(np.load(f)) for f in sorted(glob.glob(str(WORK / 'replays/nudging/*.npz')))]
EDGES = np.arange(-.150, .1501, .001)
MID = 1e3 * (EDGES[:-1] + EDGES[1:]) / 2
out = dict(carries=len(F))


def pooled(k, rows=F):
    h = sum(f[k + '_hist'] for f in rows)
    a = np.abs(MID)
    o = np.argsort(a)
    c = np.cumsum(h[o]) / h.sum()
    return dict(points=int(h.sum()), J_mm=float(np.sqrt((h * (50 * np.tanh(MID / 50)) ** 2).sum() / h.sum())), median_mm=float(np.interp(.5, np.cumsum(h) / h.sum(), MID)),
                abs_p50_mm=float(np.interp(.5, c, a[o])), abs_p95_mm=float(np.interp(.95, c, a[o])))


for k in ('free', 'corrected', 'free_silver', 'corrected_silver'):
    out[k] = pooled(k)
sil = [f for f in F if f['free_silver_hist'].sum() > 2000]
out['withheld_carries'] = len(sil)
n = {k: sum(f[k + '_node'] for f in F) for k in ('free', 'corrected')}
J = {k: 1e3 * np.sqrt(v[:, 3] / np.maximum(v[:, 0], 1)).reshape(29, 29) for k, v in n.items()}
gain = J['free'] - J['corrected']
fl = sum(f['field'] for f in F)
A = (fl[:, 1:] / fl[:, :1]).reshape(29, 29, 3)
forces = np.concatenate([f['forces'] for f in F])
out['corrections'] = int(len(forces))
out['share_of_sheet_nodes_improved'] = float((gain > 0).mean())
out['correction_force_total_n_p50'] = float(np.median(forces[:, 0]))
ser = np.concatenate([f['series'] for f in F])
ser = 1e3 * ser[np.isfinite(ser).all(1)][:, 1:]
out['frames'] = int(len(ser))
out['frames_improved_share'] = float((ser[:, 1] < ser[:, 0]).mean())
out['frames_paired_median_mm'] = float(np.median(ser[:, 1] - ser[:, 0]))

DIV = LinearSegmentedColormap.from_list('div', ['#b3430f', '#f9b591', '#f1f1ef', '#9dc8f7', '#1757ac'])


def render(path):
    g = np.linspace(-.42, .42, 29)
    X, Y = np.meshgrid(g, g)
    z = -.30 * (1 - ((X / .42) ** 2 + (Y / .42) ** 2) / 2) + .16 * (X * Y) / .42 ** 2 * 0
    P = np.stack([X, Y, z], -1)
    s = Scene((1100, 800), scale=2)
    s.studio(key=(1.6, -2.2, 4), strength=.95)
    gs = gaussian_filter(gain, .8)
    s.sheet(P, scalars=DIV(np.clip(gs / 8 + .5, 0, 1))[..., :3], subdivide=5, specular=.05)
    for i in range(0, 29, 2):
        s.tube(P[i] + [0, 0, .001], .0010, '#5a646d', .5)
        s.tube(P[:, i] + [0, 0, .001], .0010, '#5a646d', .5)
    # world axes of the cell: x from Blue to Silver, y from the robots to the hands (material v), z up
    for i in range(2, 28, 3):
        for j in range(2, 28, 3):
            s.arrow(P[i, j], P[i, j] + A[i, j] * .030, .0042, INK, head=2.4)
    for (i, j), c in {(0, 0): '#3b4650', (0, 28): '#3b4650', (28, 0): GRASP, (28, 28): GRASP}.items():
        s.spheres(P[i, j][None], .019, c)
    s.floor_shadow(z=-.46, extent=(-.75, .75, -.75, .75), strength=.28, offset=(.05, .03))
    s.camera((1.0, -1.75, 1.02), (0, -.0, -.13), 26)
    return s.render(path)


if __name__ == '__main__':
    if 'noren' not in sys.argv:
        render(WORK / 'renders/nudging_field.png')
    fig = plt.figure(figsize=(TEXT, 2.35))
    a = trim(cv2.imread(str(WORK / 'renders/nudging_field.png'))[..., ::-1])
    image(fig, [.0, .12, .30, .79], a)
    fig.text(.004, .945, '(a)', fontsize=7.8, weight='bold', va='center')
    fig.text(.032, .945, 'Mean correction over the sheet', fontsize=7.4, va='center')
    cax = fig.add_axes([.055, .105, .17, .022])
    cb = fig.colorbar(plt.cm.ScalarMappable(plt.Normalize(-4, 4), DIV), cax=cax, orientation='horizontal', ticks=[-4, 0, 4])
    cb.outline.set_visible(False)
    cax.tick_params(length=1.5, labelsize=6.2, pad=1)
    fig.text(.235, .115, 'mm lower', fontsize=6.4, color=INK2, va='center')
    # (b) every depth frame
    ax = fig.add_axes([.375, .17, .19, .70])
    ax.hexbin(ser[:, 0], ser[:, 1], gridsize=46, extent=(0, 50, 0, 50), cmap=BLUES, norm=LogNorm(1, None), mincnt=1, lw=0, rasterized=True)
    ax.plot([0, 50], [0, 50], color=INK, lw=.8, ls=(0, (3, 2)))
    ax.set(xlim=(0, 50), ylim=(0, 50))
    ax.set_xticks([0, 20, 40])
    ax.set_yticks([0, 20, 40])
    ax.set_xlabel('$J$ without (mm)', labelpad=1.5)
    ax.set_ylabel('$J$ with nudging (mm)', labelpad=1.5)
    tag(ax, 'b', 'Every depth frame', x=-.22)
    ax.text(.97, .05, f"{100 * out['frames_improved_share']:.0f} % improved", transform=ax.transAxes, ha='right', fontsize=7, weight='bold', color=ON_D)
    ax.text(.04, .95, f"{out['frames']:,} frames", transform=ax.transAxes, va='top', fontsize=6.5, color=INK2)
    # (c) pooled residual magnitude, input cameras and withheld camera
    ax = fig.add_axes([.625, .17, .155, .70])
    for j, (kf, kc, lab) in enumerate((('free', 'corrected', 'input\ncameras'), ('free_silver', 'corrected_silver', 'withheld\ncamera'))):
        for off, k, c, al in ((-.19, kf, '#c2c9cf', 1), (.19, kc, ON, 1)):
            v = out[k]
            ax.bar(j + off, v['abs_p50_mm'], .34, color=c, lw=0, zorder=3)
            ax.text(j + off, v['abs_p50_mm'] + .6, f"{v['abs_p50_mm']:.1f}", ha='center', fontsize=6.5, color=INK if k == kc else INK2)
    ax.set_xticks([0, 1], [f"input\ncameras", 'withheld\ncamera'])
    ax.tick_params(axis='x', length=0)
    ax.set_ylabel('Median $|r|$ (mm)', labelpad=1.5)
    ax.set_ylim(0, 42)
    ax.grid(axis='y', color=GRID, lw=.5)
    ax.set_axisbelow(True)
    tag(ax, 'c', f"{out['free']['points'] / 1e6:.1f} M points", x=-.27)
    # (d) simulation, known truth
    ax = fig.add_axes([.842, .17, .152, .70])
    base = ROOT.parents[0] / 'sim_eval/results_rerun/r3/replays'
    sim = {}
    for coef in ('nominal', 'identified', 'true'):
        for mode in ('off', 'est'):
            x = np.concatenate([1e3 * np.load(f, allow_pickle=True)['state_mean'] for f in sorted(glob.glob(str(base / f'*.{mode}_{coef}.npz')))])
            sim[(coef, mode)] = x[np.isfinite(x)]
    out['simulation'] = {}
    for j, coef in enumerate(('nominal', 'identified', 'true')):
        for off, mode, c in ((-.19, 'off', '#c2c9cf'), (.19, 'est', ON)):
            x = sim[(coef, mode)]
            q = np.percentile(x, [25, 50, 75, 95])
            ax.bar(j + off, q[1], .34, color=c, lw=0, zorder=3)
            ax.plot([j + off] * 2, [q[0], q[2]], color=INK2, lw=.8, zorder=4)
            ax.text(j + off + (.0), q[2] + .3, f'{q[1]:.1f}', ha='center', fontsize=6.3, color=INK if mode == 'est' else INK2)
            out['simulation'][f'{coef}_{mode}'] = dict(frames=int(len(x)), p50=q[1], p95=q[3], mean=float(x.mean()))
    ax.set_xticks([0, 1, 2], ['nominal', 'identified', 'true'], fontsize=6.4)
    ax.tick_params(axis='x', length=0)
    ax.set_ylabel('State error (mm)', labelpad=1.5)
    ax.grid(axis='y', color=GRID, lw=.5)
    ax.set_axisbelow(True)
    ax.set_ylim(0, 17)
    ax.set_xlabel('Twin coefficients', labelpad=1.5)
    tag(ax, 'd', 'Simulation', x=-.25)
    fig.legend([plt.Rectangle((0, 0), 1, 1, color='#c2c9cf'), plt.Rectangle((0, 0), 1, 1, color=ON)], ['without', 'with nudging'], loc='upper center',
               bbox_to_anchor=(.795, .885), ncol=1, fontsize=6.5, handlelength=.9, handletextpad=.4, labelspacing=.25) if False else None
    ax.text(.97, .97, 'without', transform=ax.transAxes, ha='right', va='top', fontsize=6.6, color=INK2)
    ax.text(.97, .88, 'with nudging', transform=ax.transAxes, ha='right', va='top', fontsize=6.6, color=ON_D, weight='bold')
    save(fig, 'fig7_nudging')
    (ROOT / 'data/nudging.json').write_text(json.dumps(out, indent=1, default=float))
    print(json.dumps({k: v for k, v in out.items() if k != 'simulation'}, default=float))
