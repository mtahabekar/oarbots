"""Runtime: a recorded 0.6 s of the running loop, and the pooled compute time of every component against its deadline."""
import glob
import json

from style import *                                   # noqa: F401,F403

R = [dict(np.load(f, allow_pickle=True)) for f in sorted(glob.glob(str(WORK / 'pooled/*.npz')))]
tl = dict(np.load(WORK / 'timeline.npz', allow_pickle=True))
pool = lambda k: np.concatenate([r[k] for r in R])     # noqa: E731
F = np.concatenate([r['filter_ms'] for r in R if len(r['filter_ms'])])
obs_file = WORK / 'observer_ms.npz'
obs = np.load(obs_file)['total'] if obs_file.exists() else None

fig = plt.figure(figsize=(TEXT, 2.95))
# ------------------------------------------------------------------ (a) recorded timeline
ax = fig.add_axes([.122, .155, .33, .745])
L = .6
lanes = [('Overhead RGB-D', 'overhead', DEPTH), ('Wrist RGB-D 1', 'wrist1', DEPTH), ('Wrist RGB-D 2', 'wrist2', DEPTH),
         ('Grasp tracking', 'hands', GRASP), ('EnKF observer', 'estimate', EST), ('Cloth twin', 'twin', TWIN),
         ('CBF filter', 'filter', ON_D), ('Arm command', 'command', INK)]
y = {k: len(lanes) - 1 - i for i, (_, k, _) in enumerate(lanes)}
for name, k, c in lanes:
    yy = y[k]
    ax.axhspan(yy - .43, yy + .43, color='#f6f7f9', lw=0, zorder=0)
    v = tl[k]
    if k in ('overhead', 'wrist1', 'wrist2', 'estimate'):         # capture -> available
        for s, r in v:
            if r < 0 or s > L:
                continue
            ax.barh(yy, r - s, left=s, height=.40, color=c, alpha=.20, lw=0, zorder=2)
            ax.plot([s, s], [yy - .2, yy + .2], color=c, lw=.9, zorder=3)
            ax.plot(r, yy, marker='o', ms=2.7, color=c, zorder=4)
    elif k == 'filter':
        for t, ms in tl['filter_ms']:
            ax.barh(yy, ms / 1e3, left=t, height=.52, color=c, lw=0, zorder=3)
    elif k == 'twin':                                             # every 60 Hz frame (grasp sets), states at 15 Hz
        for s, r in tl['corners']:
            ax.barh(yy, .0048, left=r, height=.52, color=c, lw=0, zorder=3)
    else:
        ax.plot(v[:, 1], np.full(len(v), yy), '|', ms=5.2, mew=.9, color=c, zorder=3)
ax.set_yticks([y[k] for _, k, _ in lanes], [n for n, _, _ in lanes])
ax.tick_params(axis='y', length=0, labelsize=6.8, colors=INK)
ax.set(xlim=(0, L), ylim=(-.55, len(lanes) - .42))
ax.set_xticks(np.arange(0, .61, .1), [f'{int(1e3 * v)}' for v in np.arange(0, .61, .1)])
ax.set_xlabel('Wall time (ms)')
ax.spines['left'].set_visible(False)
tag(ax, 'a', 'Recorded loop, 0.6 s of one carry', x=-.33)
# one capture followed through the loop
s0, r0 = next((s, r) for s, r in tl['overhead'] if s > -.02 and r < .30)
e = next(((s, r) for s, r in tl['estimate'] if abs(s - s0) < .02), None)
if e is not None:
    ax.annotate('', (s0, y['overhead'] - .27), (s0, y['overhead'] - .27))
    ax.plot([r0, r0], [y['overhead'], y['estimate'] + .2], color=EST, lw=.7, ls=(0, (2, 1.5)), zorder=1)

# ------------------------------------------------------------------ (b) pooled compute time against deadlines
bx = fig.add_axes([.655, .155, .338, .745])
from scipy.stats import gaussian_kde                  # noqa: E402
rows = []
twin_mid, twin_hi = pool('frame_p50'), pool('frame_p95')
stage = dict(zip(('controller', 'measure', 'linearize', 'predict', 'rows', 'qp'), F.T))
if obs is not None:
    rows.append(('EnKF update', obs, EST, 100., '10 Hz'))
rows += [('Twin step, median', twin_mid, TWIN, 1e3 / 60, '60 Hz'), ('Twin step, 95th pct.', twin_hi, TWIN, 1e3 / 60, ''),
         ('CBF filter, total', stage['controller'], ON_D, 1e3 / 15, '15 Hz'),
         ('    measure sheet', stage['measure'], ON, None, ''), ('    linearize', stage['linearize'], ON, None, ''),
         ('    predict, sensitivities', stage['predict'], ON, None, ''), ('    build CBF rows', stage['rows'], ON, None, ''),
         ('    solve QP', stage['qp'], ON, None, '')]
xs = np.logspace(np.log10(.025), np.log10(320), 900)
stats = {}
for i, (name, v, c, deadline, note) in enumerate(rows):
    yy = len(rows) - 1 - i
    v = v[np.isfinite(v) & (v > 0)]
    lv = np.log10(v if len(v) < 20000 else np.random.default_rng(0).choice(v, 20000, replace=False))
    d = gaussian_kde(lv, bw_method=max(.06 / lv.std(), .05) if lv.std() > 0 else .1)(np.log10(xs))
    d = d / d.max() * .82
    ax2 = bx
    ax2.fill_between(xs, yy, yy + d, color=c, alpha=.85 if not name.startswith(' ') else .55, lw=0, zorder=3 + i)
    ax2.plot(xs, yy + d, color='white', lw=.6, zorder=3 + i)
    p50, p95, p100 = np.percentile(v, [50, 95, 100])
    stats[name.strip()] = dict(n=int(len(v)), p50=p50, p95=p95, p99=float(np.percentile(v, 99)), max=p100,
                               deadline_ms=deadline, share_over=float((v > deadline).mean()) if deadline else None)
    ax2.plot([p95, p95], [yy, yy + .30], color=INK, lw=.9, zorder=20)
    if deadline:
        ax2.plot([deadline, deadline], [yy - .02, yy + .86], color='#c0392b', lw=1.3, zorder=20)
    ax2.text(-.012, yy + .30, f'{p50:.2f} / {p95:.2f}' if p95 < 1 else f'{p50:.1f} / {p95:.1f}', fontsize=6.4, va='center', ha='right', color=INK, zorder=30,
             transform=ax2.get_yaxis_transform())
bx.set_xscale('log')
bx.set(xlim=(.025, 330), ylim=(-.08, len(rows) + .02))
bx.set_yticks([])
for i, r in enumerate(rows[::-1]):
    sub = r[0].startswith(' ')
    bx.text(-.215, i + .30, r[0].strip(), transform=bx.get_yaxis_transform(), ha='right', va='center', fontsize=6.4 if sub else 6.9, color=INK2 if sub else INK)
bx.tick_params(axis='y', length=0)
bx.set_xticks([.1, 1, 10, 100], ['0.1', '1', '10', '100'])
bx.set_xlabel('Compute time (ms)')
bx.spines['left'].set_visible(False)
bx.grid(axis='x', color=GRID, lw=.5, zorder=0)
bx.set_axisbelow(True)
tag(bx, 'b', 'Compute time, p50 / p95 (ms)', x=-.51)
bx.plot([.80, .83], [1.045, 1.045], color='#c0392b', lw=1.4, transform=bx.transAxes, clip_on=False)
bx.text(.845, 1.02, 'deadline', transform=bx.transAxes, ha='left', va='bottom', fontsize=6.5, color='#c0392b')
save(fig, 'fig2_runtime')
(ROOT / 'data').mkdir(exist_ok=True)
(ROOT / 'data/runtime.json').write_text(json.dumps(stats, indent=1, default=float))
for k, v in stats.items():
    print(f"{k:24s} n={v['n']:6d} p50 {v['p50']:.2f} p95 {v['p95']:.2f} max {v['max']:.2f} deadline {v['deadline_ms']}")
