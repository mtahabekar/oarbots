"""Combined setup + closed-loop figure (paper Figs. 1 and 2 in one), variants:
  A  photo and RViz view large on top, the block chain of v4 below, every block showing a rendered panel
  B  v4's block layout (no photo), rendered panels, small transport cell with the operator's gloved hands only
  C  as A with the pictures at both ends of a clockwise loop
`python3 fig_system.py [A B C]` -> figures/system_<variant>.pdf / .png"""
import sys

import cv2
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
from style import *                                   # noqa: F401,F403

P = WORK / 'renders/panels'
USER = Path('/media/taha/ExtermeLinux/paper/paper_claude/v4/figures/user')
C_EST, C_TWIN, C_PRED, C_BAD = '#1f78d1', '#e07b1a', '#6a3fb5', '#d6303a'
C_SAFE, C_FORCE = '#7a4cc4', '#f2b705'
G_TXT = '#1f7a33'
SENSE, MODEL, CTRL = ('#eef1f4', '#8f9ba6'), ('#e6f0fb', '#1f78d1'), ('#f1ebfa', '#6a3fb5')
ID = ('#fff4e6', '#e07b1a')


def rgb_img(path):
    return cv2.imread(str(path))[..., ::-1]


def crop_to(a, aspect, cx=.5, cy=.5, zoom=1.):
    h, w = a.shape[:2]
    cw, ch = (w, w / aspect) if w / aspect <= h else (h * aspect, h)
    cw, ch = cw / zoom, ch / zoom
    x0, y0 = np.clip(cx * w - cw / 2, 0, w - cw), np.clip(cy * h - ch / 2, 0, h - ch)
    return a[int(y0):int(y0 + ch), int(x0):int(x0 + cw)]


def trim_white(a, pad=8):
    m = (a < 250).any(-1)
    r, c = np.flatnonzero(m.any(1)), np.flatnonzero(m.any(0))
    return a[max(r[0] - pad, 0):r[-1] + pad, max(c[0] - pad, 0):c[-1] + pad]


def pad_to(a, aspect):
    """Whole image on white, at the panel's aspect."""
    h, w = a.shape[:2]
    W_, H_ = (int(h * aspect), h) if h * aspect >= w else (w, int(w / aspect))
    out = np.full((H_, W_, 3), 255, np.uint8)
    y, x = (H_ - h) // 2, (W_ - w) // 2
    out[y:y + h, x:x + w] = a
    return out


class Canvas:
    def __init__(self, W, H):
        self.W, self.H = W, H
        self.fig = plt.figure(figsize=(W, H))
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set(xlim=(0, W), ylim=(0, H))
        self.ax.axis('off')
        self.boxes = []

    def box(self, x, y, w, h, fc, ec, lw=.9, z=2, r=.05):
        self.ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle=f'round,pad=0,rounding_size={r}', fc=fc, ec=ec, lw=lw, zorder=z))

    def text(self, x, y, t, size=7., **kw):
        return self.ax.text(x, y, t, fontsize=size, zorder=kw.pop('zorder', 12), **{**dict(ha='center', va='center', color=INK), **kw})

    def image(self, a, x, y, w, h, z=3):
        px = min(a.shape[1], int(w * 600))                # at most 600 dpi; embedded as is (no resampled edges)
        if px < a.shape[1]:
            a = cv2.resize(a, (px, int(round(a.shape[0] * px / a.shape[1]))), interpolation=cv2.INTER_AREA)
        self.ax.imshow(a, extent=(x, x + w, y, y + h), interpolation='none', zorder=z, aspect='auto')

    def panel(self, x, y, w, h, title, lines, kind, img, zoom=1., cx=.5, cy=.5, fit=False, head=.205, foot=None, tsize=7.2):
        fc, ec = kind
        foot = foot if foot is not None else .125 * len(lines) + .035
        self.box(x, y, w, h, 'white', 'none')
        self.box(x, y + h - head, w, head, fc, 'none', z=2.1)
        self.ax.add_patch(plt.Rectangle((x + .004, y + h - head), w - .008, .07, fc=fc, ec='none', zorder=2.1))
        iw, ih = w - .035, h - head - foot - .015
        self.image(pad_to(img, iw / ih) if fit else crop_to(img, iw / ih, cx, cy, zoom), x + .0175, y + foot + .005, iw, ih)
        self.box(x, y, w, h, 'none', ec, z=6, lw=1.)
        self.text(x + w / 2, y + h - head / 2 - .003, title, tsize, weight='bold')
        for k, t in enumerate(lines[::-1]):
            if isinstance(t, tuple):                         # coloured dot + text, left aligned
                self.ax.plot(x + .085, y + .080 + .125 * k, 'o', ms=4.6, color=t[0], mec='none', zorder=12)
                self.text(x + .145, y + .078 + .125 * k, t[1], 6.4, color=INK2, ha='left')
            else:
                self.text(x + w / 2, y + .078 + .125 * k, t, 6.4, color=INK2)
        self.boxes.append((x, y, x + w, y + h))

    def chip(self, x, y, w, h, title, sub, kind):
        self.box(x, y, w, h, *kind, lw=1.)
        self.text(x + w / 2, y + h / 2 + (.068 if sub else 0), title, 7.2, weight='bold')
        if sub:
            self.text(x + w / 2, y + h / 2 - .072, sub, 6.4, color=INK2)

    def picture(self, path, x, y, w, h, tag):
        self.image(rgb_img(path), x, y, w, h)
        self.ax.add_patch(plt.Rectangle((x, y), w, h, fc='none', ec='#5a646d', lw=.6, zorder=4))
        self.text(x + .075, y + .11, tag, 7.2, ha='left', color='white', weight='bold',
                  bbox=dict(boxstyle='round,pad=.25', fc='#1b2127', ec='none', alpha=.80))

    def arrow(self, pts, color=INK, lw=1.1, ls='-', head=8, z=8):
        pts = [np.array(p, float) for p in pts]
        if len(pts) > 2:
            self.ax.plot(*zip(*pts[:-1]), color=color, lw=lw, ls=ls, zorder=z, solid_capstyle='butt', solid_joinstyle='miter')
        self.ax.add_patch(FancyArrowPatch(pts[-2], pts[-1], arrowstyle='-|>', mutation_scale=head, lw=lw, color=color, shrinkA=0, shrinkB=0, ls=ls, zorder=z,
                                          joinstyle='miter'))

    def line(self, pts, color=INK, lw=1.1, ls='-', z=8):
        self.ax.plot(*zip(*pts), color=color, lw=lw, ls=ls, zorder=z, solid_capstyle='butt', solid_joinstyle='miter')

    def dot(self, x, y, color=INK):
        self.ax.plot(x, y, 'o', ms=3.1, color=color, zorder=9)


PANELS = dict(rgbd=('RGB-D cameras', ['overhead + two wrists', 'depth points, outline'], SENSE, 'rgbd'),
              obs=('EnKF observer', ['coarse mesh, LETKF', 'mean + uncertainty'], MODEL, 'observer'),
              twin=('Cloth twin', ['high-resolution mesh', 'correction forces $f_{\\rm corr}$'], ID, 'twin'),
              pred=('Reduced predictor', ['coarse motion on $q_T$', 'command sensitivities'], CTRL, 'predictor'),
              filt=('CBF safety filter', [(C_BAD, 'nominal command $u_0$'), (C_SAFE, 'obstacle avoidance $u$'), (C_FORCE, 'grasp force, local strain')], CTRL, 'filter_panel'))
ZOOM = dict(rgbd=(1.0, .528, .5), obs=(1.0, .528, .5), twin=(1.0, .528, .5), pred=(1.0, .528, .5), filt=(1.0, .5, .5))


def chain(c, X, y, w, h):
    for x, k in zip(X, ('rgbd', 'obs', 'twin', 'pred', 'filt')):
        t, l, kind, f = PANELS[k]
        z, cx, cy = ZOOM[k]
        a = rgb_img(P / f'{f}.png')
        whole = k == 'filt'                                  # three text lines: show the whole image
        c.panel(x, y, w, h, t, l, kind, trim_white(a) if whole else a, z, cx, cy, fit=whole)
    ym = y + h * .56
    for i, (lab, col, lw) in enumerate((('$y$', INK, 1.1), ('$\\hat q,\\hat v$', C_EST, 1.6), ('$q_T$', C_TWIN, 1.6), ('$\\hat h,G$', INK, 1.1))):
        a, b = X[i] + w, X[i + 1]
        c.arrow([(a, ym), (b - .008, ym)], color=col, lw=lw)
        c.text((a + b) / 2, ym + .105, lab, 7.4, color=col if col != INK else INK)


PH = 1.55                                       # height of the two pictures (in)


def top_row(c, X, w, top, photo_first=True):
    """Pictures, identification, follower and bridge above the chain; shared by versions A and C."""
    W, H = c.W, c.H
    ph = PH
    yp = H - .115 - ph
    pw, rw = ph * 597 / 501, ph * 612 / 736
    xs = [x + w / 2 for x in X]
    wf = 1.14
    xf = X[4] - .10
    yf, yb = yp + .22, yp + .99
    wi, hi = 1.15, 1.20
    c.picture(USER / 'setup_photo.jpg', .04, yp, pw, ph, '(a) Transport cell')
    if photo_first:                                     # A: the two pictures side by side
        xr = .04 + pw + .07
        xi = xr + rw + .34
    else:                                               # C: identification between them, fed by the warm-up
        xi = .04 + pw + .58
        xr = xi + wi + .40
    c.picture(USER / 'setup_rviz.jpg', xr, yp, rw, ph, '(b) Estimate and twin')
    yi = yp + (.26 if photo_first else .25)
    c.panel(xi, yi, wi, hi, 'Param. identification', ['stretch, bending', 'before transport'], ID, trim(rgb_img(WORK / 'renders/landscape.png')), fit=True, tsize=6.9)
    c.chip(xf, yf, wf, .34, 'Formation follower', 'nominal command', SENSE)
    c.chip(X[4] - .10, yb, w + .10, .34, 'Arm velocity bridge', 'damped least-squares IK', SENSE)
    yg = top + .125
    # cameras, grasps
    c.arrow([(X[0] + .42, yp), (X[0] + .42, top + .008)])
    xg = 1.42
    c.arrow([(xg, yp), (xg, yg), (xf + .22, yg), (xf + .22, yf - .008)], color=GRASP, lw=1.3)
    for x in xs[1:4]:
        c.arrow([(x, yg), (x, top + .008)], color=GRASP, lw=1.3)
        c.dot(x, yg, GRASP)
    c.text((xs[3] + xf + .22) / 2 if photo_first else 2.66, yg + .088, 'grasps $g_0$–$g_3$', 7., color=G_TXT)
    # coefficients
    if photo_first:
        xo = xt = xs[2] + .36
        c.arrow([(xo, yi), (xo, top + .235), (xt, top + .235), (xt, top + .008)], color=C_TWIN, ls=(0, (3, 2)))
        c.text(xo + .07, yi - .10, 'coefficients $\\theta$', 6.7, ha='left', color=INK2)
    else:
        xo = xs[2] - .34
        c.arrow([(xo, yi), (xo, top + .008)], color=C_TWIN, ls=(0, (3, 2)))
        c.text(xo + .06, yi - .10, '$\\theta$', 7.4, ha='left')
        c.arrow([(.04 + pw, yi + .62), (xi - .008, yi + .62)], color=INK2, ls=(0, (3, 2)))
        c.text(.04 + pw + .28, yi + .72, 'warm-up', 6.4, color=INK2, style='italic')
        xq = X[2] + w + .127
        if xr < xq < xr + rw:
            c.line([(xq, top - .55), (xq, yp)], color=C_TWIN, lw=.9, ls=(0, (1, 1.4))) if False else None
    # follower, command, bridge, cell
    c.arrow([(X[4] + .62, yf), (X[4] + .62, top + .008)], color=C_BAD, lw=1.3)
    c.text(X[4] + .56, (yf + top) / 2 + .06, '$u_0$', 7.4, ha='right', color=C_BAD)
    xu = X[4] + w - .085
    c.arrow([(xu, top), (xu, yb - .008)], color=C_SAFE, lw=1.3)
    c.text(xu - .06, (yf + .34 + yb) / 2, 'command $u$', 7., ha='right', color=C_SAFE)
    xb = X[4] + w / 2
    c.arrow([(xb, yb + .34), (xb, H - .015), (.04 + pw / 2, H - .015), (.04 + pw / 2, yp + ph + .004)])
    c.text(xb - .07, (yb + .34 + H - .015) / 2 - .02, 'joint velocities', 6.6, ha='right', color=INK2)


def version_a(name='system_A', photo_first=True):
    c = Canvas(TEXT, .015 + 1.30 + .205 + PH + .115)
    w, gap = 1.205, .2535
    X = [.04 + i * (w + gap) for i in range(5)]
    h, y = 1.30, .015
    chain(c, X, y, w, h)
    top_row(c, X, w, y + h, photo_first)
    save(c.fig, name)


def version_c():
    version_a('system_C', False)


def version_b():
    W, H = TEXT, 3.08
    c = Canvas(W, H)
    w, gap = 1.205, .2450
    X = [.10 + i * (w + gap) for i in range(5)]
    h, y = 1.38, 1.17
    chain(c, X, y, w, h)
    xs = [x + w / 2 for x in X]
    top = y + h
    yc = H - .36
    c.chip(X[0], yc, 1.42, .33, 'Measured grasps', 'arm kinematics, glove tags', SENSE)
    c.chip(X[4] - .04, yc, w + .04, .33, 'Formation follower', 'nominal command', SENSE)
    yg = yc + .165
    c.arrow([(X[0] + 1.42, yg), (X[4] - .05, yg)], color=GRASP, lw=1.3)
    for x in xs[1:4]:
        c.arrow([(x, yg), (x, top + .008)], color=GRASP, lw=1.3)
        c.dot(x, yg, GRASP)
    c.text((xs[1] + xs[2]) / 2, yg + .088, 'grasps $g_0$–$g_3$', 7., color=G_TXT)
    c.arrow([(xs[4], yc), (xs[4], top + .008)], color=C_BAD, lw=1.3)
    c.text(xs[4] + .07, (yc + top) / 2, '$u_0$', 7.2, ha='left', color=C_BAD)
    cw, ch = 1.62, 1.00
    c.panel(X[0], .03, cw, ch, 'Transport cell', [], SENSE, rgb_img(P / 'cell.png'), 1.0, .5, .45, foot=.02)
    wi, hi, yi = 1.50, .80, .23
    xi = xs[2] - wi / 2
    c.panel(xi, yi, wi, hi, 'Parameter identification', ['stretch, bending'], ID, trim(rgb_img(WORK / 'renders/landscape.png')), fit=True)
    c.chip(X[4] - .12, .03, w + .12, .34, 'Arm velocity bridge', 'damped least-squares IK', SENSE)
    c.arrow([(X[0] + .40, .03 + ch), (X[0] + .40, y - .008)])
    c.arrow([(X[0], .52), (.045, .52), (.045, yg), (X[0] - .008, yg)], color=GRASP, lw=1.3)
    c.arrow([(X[0] + w - .12, y), (X[0] + w - .12, y - .07), (X[1] + .52, y - .07), (X[1] + .52, yi + .40), (xi - .008, yi + .40)], ls=(0, (3, 2)), color=INK2, lw=1.)
    c.text(X[1] + .60, yi + .50, 'warm-up', 6.6, color=INK2, style='italic', ha='left')
    c.arrow([(xs[2], yi + hi), (xs[2], y - .008)], color=C_TWIN, ls=(0, (3, 2)))
    c.text(xs[2] + .07, (yi + hi + y) / 2, '$\\theta$', 7.4, ha='left')
    c.arrow([(xs[4], y), (xs[4], .37 + .008)], color=C_SAFE, lw=1.3)
    c.text(xs[4] - .07, .76, 'command $u$', 7., ha='right', color=C_SAFE)
    c.arrow([(X[4] - .12, .115), (X[0] + cw + .008, .115)])
    c.text((xi + wi + X[4] - .12) / 2, .20, 'joint velocities', 6.6, color=INK2)
    save(c.fig, 'system_B')


if __name__ == '__main__':
    for v in sys.argv[1:] or ['A', 'B', 'C']:
        globals()[f'version_{v.lower()}']()
