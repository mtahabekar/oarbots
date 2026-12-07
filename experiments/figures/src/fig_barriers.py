"""How the CBF filter and the grasp-separation safeguard act, every commanded update of 48 carries pooled."""
import glob
import json

from matplotlib.colors import LogNorm
from style import *                                   # noqa: F401,F403

R = [dict(np.load(f, allow_pickle=True)) for f in sorted(glob.glob(str(WORK / 'pooled/*.npz')))]
on = np.concatenate([r['clear_phase'] for r in R if bool(r['cbf'])])
off = np.concatenate([r['clear_phase'] for r in R if not bool(r['cbf'])])
g_on = np.concatenate([r['guard_phase'] for r in R if bool(r['guard'])])
g_off = np.concatenate([r['guard_phase'] for r in R if not bool(r['guard'])])
ch = np.concatenate([r['guard_change'] for r in R if bool(r['guard'])])
out = dict(clear_updates_on=len(on), clear_updates_off=len(off), pair_updates_guard_on=len(g_on), pair_updates_guard_off=len(g_off))

fig = plt.figure(figsize=(TEXT, 2.42))
AX = [[.058, .175, .20, .68], [.315, .175, .20, .68], [.575, .175, .192, .68], [.800, .175, .192, .68]]


def activation(ax, x, y, cm, dark, xlabel, letter, title, xlim, ylim, limit=None, edges=None, cap=None):
    """Density of correction size against the barrier value, with the binned median and the share of updates acting."""
    ok = np.isfinite(x) & np.isfinite(y)
    x, y = x[ok], y[ok]
    ax.hexbin(x, np.clip(y, 0, ylim[1] * .999), gridsize=(46, 26), extent=(*xlim, *ylim), cmap=cm, norm=LogNorm(1, None), mincnt=1, lw=0,
              edgecolors='none', rasterized=True)
    b = np.arange(xlim[0], xlim[1] + .1, 2.)
    i = np.digitize(x, b) - 1
    c = [np.median(y[i == k]) if (i == k).sum() > 25 else np.nan for k in range(len(b) - 1)]
    hi = [np.percentile(y[i == k], 90) if (i == k).sum() > 25 else np.nan for k in range(len(b) - 1)]
    m = (b[:-1] + b[1:]) / 2
    ax.plot(m, c, color='white', lw=2.6, zorder=4)
    ax.plot(m, c, color=dark, lw=1.5, zorder=5)
    ax.plot(m, hi, color=dark, lw=.8, ls=(0, (2, 1.5)), zorder=5)
    ax.axvline(0, color='#c0392b', lw=.9, zorder=3)
    ax.set(xlim=xlim, ylim=ylim)
    ax.set_xlabel(xlabel, labelpad=1.5)
    tag(ax, letter, title, x=-.20)
    share = [(np.mean(y[i == k] > 1.) if (i == k).sum() > 25 else np.nan) for k in range(len(b) - 1)]
    return m, np.array(c), np.array(share)


# ------------------------------------------------------------------ (a) CBF correction against clearance barrier
ax = fig.add_axes(AX[0])
m, c, sh = activation(ax, 100 * on[:, 0], 100 * on[:, 4], BLUES, ON_D, 'Barrier $h_d$ (cm)', 'a', 'CBF filter', (-10, 40), (0, 45))
ax.set_ylabel('Correction $\\Vert u-u_0\\Vert$ (cm/s)', labelpad=2)
out['cbf_median_correction_cms'] = dict(zip(m.tolist(), c.tolist()))
ax.text(.97, .96, f'{len(on):,} updates', transform=ax.transAxes, ha='right', va='top', fontsize=6.6, color=INK2)
ax.text(.97, .86, 'median', transform=ax.transAxes, ha='right', va='top', fontsize=6.4, color=ON_D)
ax.text(.97, .785, '90th percentile', transform=ax.transAxes, ha='right', va='top', fontsize=6.4, color=ON_D, style='italic')
# ------------------------------------------------------------------ (b) safeguard correction against smallest separation barrier
ax = fig.add_axes(AX[1])
x, y = 100 * ch[:, 1], 100 * ch[:, 0]
ok = np.isfinite(x)
x, y = x[ok], y[ok]
edges = np.array([-4, -2, 0, 2, 4, 6, 8, 12, 16, 20, 24])
for lo, hi_ in zip(edges[:-1], edges[1:]):
    m_ = (x >= lo) & (x < hi_)
    v = 100 * np.mean(y[m_] > 1.) if m_.sum() > 25 else np.nan
    ax.bar((lo + hi_) / 2, v, (hi_ - lo) - .18, color=ON, lw=0, zorder=3, alpha=.95)
ax.axvline(0, color='#c0392b', lw=.9, zorder=4)
ax.set(xlim=(-4, 24), ylim=(0, 60))
ax.set_xlabel('Barrier $\\min\\,h_{ij}$ (cm)', labelpad=1.5)
ax.set_ylabel('Updates corrected (%)', labelpad=2)
ax.grid(axis='y', color=GRID, lw=.5)
ax.set_axisbelow(True)
tag(ax, 'b', 'Separation safeguard', x=-.20)
ax.text(.97, .96, f'{len(x):,} updates', transform=ax.transAxes, ha='right', va='top', fontsize=6.6, color=INK2)
out['guard_acting_share_h<3cm'] = float(np.mean(ch[(ch[:, 1] < .03), 0] > .01))
out['guard_acting_share_h>8cm'] = float(np.mean(ch[(ch[:, 1] > .08), 0] > .01))
out['cbf_acting_share_h<3cm'] = float(np.mean(on[on[:, 0] < .03, 4] > .01))
out['cbf_acting_share_h>20cm'] = float(np.mean(on[on[:, 0] > .20, 4] > .01))

# ------------------------------------------------------------------ (c, d) separation phase portraits
for k, (d, cm, dark, title, letter) in enumerate(((g_off, ORANGES, OFF_D, 'Safeguard off', 'c'), (g_on, BLUES, ON_D, 'Safeguard on', 'd'))):
    ax = fig.add_axes(AX[2 + k])
    x, y = 100 * d[:, 0], 100 * d[:, 1]
    ok = np.isfinite(x) & np.isfinite(y) & (np.abs(y) < 60)
    x, y, pid = x[ok], y[ok], d[ok, 2]
    ax.axvspan(-14, -3.5, color='#fdece6', lw=0, zorder=0)
    ax.hexbin(x, y, gridsize=(52, 40), extent=(-14, 26, -32, 32), cmap=cm, norm=LogNorm(1, None), mincnt=1, lw=0, edgecolors='none', rasterized=True,
              zorder=2)
    ax.axvline(0, color='#c0392b', lw=.9, zorder=4)
    ax.axvline(-3.5, color='#7d1010', lw=.8, ls=(0, (2, 1.5)), zorder=4)
    xs = np.array([0, 9.5])
    ax.plot(xs, -2 * xs, color=INK, lw=1., ls=(0, (4, 2)), zorder=4)
    ax.text(8.6, -14.2, '$-\\alpha_s h_{ij}$', fontsize=7, rotation=0, ha='left', va='center', zorder=6,
            bbox=dict(fc='white', ec='none', alpha=.75, pad=.6))
    if k == 0:
        ax.text(-4.1, 31, 'rest length', rotation=90, fontsize=6.2, color='#7d1010', ha='right', va='top')
        ax.text(-.5, 31, 'reserve', rotation=90, fontsize=6.2, color='#c0392b', ha='right', va='top')
    ax.set(xlim=(-14, 26), ylim=(-32, 32))
    ax.set_xlabel('Barrier $h_{ij}$ (cm)', labelpad=1.5)
    if k == 0:
        ax.set_ylabel('Rate $\\dot h_{ij}$ (cm/s)', labelpad=0)
    else:
        ax.set_yticklabels([])
    tag(ax, letter, title, x=-.17 if k == 0 else -.06)
    over = (x < -3.5)
    rr = pid == 0
    ax.text(.965, .965, f'{len(x):,} samples', transform=ax.transAxes, ha='right', va='top', fontsize=6.5, color=INK2, zorder=6)
    ax.text(.965, .03, f'past rest length\n{100 * over.mean():.2f} %' if over.any() else 'past rest length\n0 %', transform=ax.transAxes, ha='right',
            va='bottom', fontsize=7., color=dark, weight='bold', linespacing=1.1, zorder=6)
    out[f'pairs_{title}'] = dict(samples=int(len(x)), past_rest_share=float(over.mean()), past_reserve_share=float((x < 0).mean()),
                                 robot_robot=dict(samples=int(rr.sum()), past_rest_share=float((x[rr] < -3.5).mean()), max_cm_past_rest=float((-3.5 - x[rr]).max())),
                                 max_cm_past_rest=float((-3.5 - x).max()))
save(fig, 'fig4_barriers')
(ROOT / 'data/barriers.json').write_text(json.dumps(out, indent=1, default=float))
print(json.dumps(out, default=float)[:2500])
