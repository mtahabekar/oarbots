"""Obstacle avoidance on hardware, all recorded depth pooled (filter off vs on, interleaved carries over two obstacles)."""
import glob
import json

import cv2
from style import *                                   # noqa: F401,F403

R = [dict(np.load(f, allow_pickle=True)) for f in sorted(glob.glob(str(WORK / 'pooled/*.npz')))]
E3 = {c: [r for r in R if r['experiment'] == 'E3' and bool(r['cbf']) == c] for c in (False, True)}
ALL_ON = [r for r in R if bool(r['cbf'])]
EX = np.arange(-.40, .7001, .005)
fig = plt.figure(figsize=(TEXT, 3.35))
# ------------------------------------------------------------------ (a) 3D envelopes
W, H = .244, .455
for i, box in enumerate(('box_1', 'box_2')):
    for j, c in enumerate(('off', 'on')):
        a = cv2.imread(str(WORK / f'renders/env_{box}_{c}.png'))[..., ::-1]
        a = a[0:745, 120:880] if box == 'box_1' else a[10:735, 120:880]
        ax = image(fig, [.022 + j * .232, .512 - i * .432, .228, .425], a)
        ax.set_zorder(1)
        ax.patch.set_alpha(0)
for j, (t, c) in enumerate((('Filter off', OFF_D), ('Filter on', ON_D))):
    fig.text(.136 + j * .232, .968, t, ha='center', va='center', fontsize=7.8, weight='bold', color=c)
fig.text(.004, .968, '(a)', fontsize=7.8, weight='bold', va='center')
for i, t in enumerate(('Obstacle 1', 'Obstacle 2')):
    fig.text(.012, .72 - i * .432, t, rotation=90, ha='center', va='center', fontsize=7, color=INK2)
from render_envelope import CM                         # noqa: E402
cax = fig.add_axes([.10, .052, .235, .017], zorder=5)
cb = fig.colorbar(plt.cm.ScalarMappable(plt.Normalize(-10, 30), CM), cax=cax, orientation='horizontal', ticks=[-10, 0, 10, 20, 30])
cb.outline.set_visible(False)
cax.tick_params(length=1.5, labelsize=6.2, pad=1)
fig.text(.345, .056, 'clearance (cm)', fontsize=6.4, color=INK2, va='center')

# ------------------------------------------------------------------ (b, c) every depth point, obstacle frame
vmax = None
for j, (c, title, cm, col) in enumerate(((False, 'Filter off', DEEP, OFF_D), (True, 'Filter on', DEEP, ON_D))):
    ax = fig.add_axes([.535 + j * .232, .50, .213, .395])
    Hh = sum(r['cross'] for r in E3[c])
    n, ins = sum(int(r['n_points']) for r in E3[c]), sum(int(r['n_inside']) for r in E3[c])
    d = np.log10(np.maximum(Hh.T / n * 1e6, .3))
    vmax = vmax or d.max() + .55
    m = ax.imshow(d, origin='lower', extent=(-40, 70, -40, 70), cmap=cm, vmin=np.log10(.3), vmax=vmax, interpolation='bilinear')
    ax.add_patch(plt.Rectangle((-40, -40), 40, 40, fc='#8d99a3', ec='white', lw=.8, zorder=3, alpha=.28 if not c else .28))
    ax.plot([-40, 0, 0], [0, 0, -40], color='white', lw=1.0, zorder=4)
    ax.text(-12.5, -17, 'obstacle', color='white', fontsize=6.6, ha='center', va='center', zorder=5)
    ax.set(xlim=(-25, 60), ylim=(-30, 60))
    ax.set_xticks([-20, 0, 20, 40, 60])
    ax.set_yticks([-20, 0, 20, 40, 60] if j == 0 else [])
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_xlabel('Distance outside edge (cm)', labelpad=1.5)
    if j == 0:
        ax.set_ylabel('Height above top (cm)', labelpad=1)
    tag(ax, 'bc'[j], title, color=INK)
    ax.text(.97, .04, f'{n / 1e6:.2f} M points\n{1e2 * ins / n:.2f} % inside', transform=ax.transAxes, ha='right', va='bottom', color='white',
            fontsize=6.6, linespacing=1.25)

# ------------------------------------------------------------------ (d) distribution of clearance per depth frame
ax = fig.add_axes([.535, .115, .445, .245])
out = {}
for rs, col, dark, lab, ls in ((E3[False], OFF, OFF_D, 'filter off', '-'), (E3[True], ON, ON_D, 'filter on', '-'), (ALL_ON, ON, ON_D, 'filter on, all 39 carries', (0, (3, 1.6)))):
    f = np.concatenate([r['frames'] for r in rs])
    x = np.sort(100 * f[:, 0])
    y = 100 * np.arange(1, len(x) + 1) / len(x)
    ax.plot(x, y, color=col, lw=1.6 if ls == '-' else 1.0, ls=ls, zorder=4 if ls == '-' else 3)
    hit, ci = cluster_bootstrap([(r['frames'][:, 0] < 0).sum() for r in rs], [len(r['frames']) for r in rs])
    out[lab] = dict(runs=len(rs), frames=len(x), collision_share=hit, ci=ci.tolist(), p5_cm=float(np.percentile(x, 5)),
                    points=sum(int(r['n_points']) for r in rs), points_inside=sum(int(r['n_inside']) for r in rs),
                    frames_unmodified=int((f[:, 3] < .5).sum()), collision_share_unmodified=float((f[f[:, 3] < .5, 0] < 0).mean()))
ax.axvspan(-6, 0, color='#fdece6', lw=0, zorder=0)
ax.axvline(0, color='#c0392b', lw=.9, zorder=2)
ax.set(xlim=(-5, 20), ylim=(0, 46))
ax.set_xlabel('Observed clearance to the obstacle (cm)', labelpad=1.5)
ax.set_ylabel('Frames (%)', labelpad=2)
ax.grid(axis='y', color=GRID, lw=.5)
ax.set_axisbelow(True)
o, n_ = out['filter off'], out['filter on']
ax.annotate(f"{100 * o['collision_share']:.1f} %", (0, 100 * o['collision_share']), xytext=(1.0, 100 * o['collision_share'] + 8.5), fontsize=8, color=OFF_D,
            weight='bold', ha='left', arrowprops=dict(arrowstyle='-', color=OFF_D, lw=.7))
ax.annotate(f"{100 * n_['collision_share']:.1f} %", (0, 100 * n_['collision_share']), xytext=(1.6, 8.2), fontsize=8, color=ON_D, weight='bold', ha='left',
            arrowprops=dict(arrowstyle='-', color=ON_D, lw=.7))
ax.text(-2.5, 44.2, 'collision', color='#c0392b', fontsize=6.8, ha='center', va='top')
ax.text(12.4, 33.6, f"filter off, {o['frames']:,} frames", color=OFF_D, fontsize=6.7, ha='right', rotation=0)
ax.text(11.0, 13.2, f"filter on, {n_['frames']:,} frames", color=ON_D, fontsize=6.7, ha='left')
ax.text(12.9, 42.3, f"all {out['filter on, all 39 carries']['frames']:,} filter-on frames", color=ON_D, fontsize=6.2, ha='right', style='italic')
tag(ax, 'd', 'Every depth frame: share closer than a given clearance', x=-.085)
save(fig, 'fig5_avoidance')
(ROOT / 'data/avoidance.json').write_text(json.dumps(out, indent=1))
print(json.dumps(out, indent=0))
