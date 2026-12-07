"""Lowest sheet surface reached over the floor plan around each obstacle (5th percentile of all depth points per 2 cm
column, all runs of a condition pooled), coloured by clearance to the obstacle."""
import glob

from scipy.ndimage import gaussian_filter, distance_transform_edt
from scene3d import Scene, grid_faces
from style import *                                   # noqa: F401,F403

OUT = WORK / 'renders'
R = [dict(np.load(f, allow_pickle=True)) for f in sorted(glob.glob(str(WORK / 'pooled/*.npz')))]
CM = LinearSegmentedColormap.from_list('cl', [(0, '#7d1010'), (.28, '#e0322d'), (.40, '#f6a15c'), (.52, '#f7e7b5'), (.68, '#9fd0f5'), (1, '#1d5fb5')])


def solid_distance(P, fp, top):
    from extract_pooled import footprint_distance
    sd, z = footprint_distance(P[:, :2], fp), P[:, 2] - top
    return np.where((sd > 0) | (z > 0), np.hypot(np.maximum(sd, 0), np.maximum(z, 0)), np.maximum(sd, z))


def envelope(box, on, q=.05):
    S = [r for r in R if r['experiment'] == 'E3' and r['obstacle'] == box and bool(r['cbf']) == on]
    vol = sum(r['vol'].astype(float) for r in S)
    n = vol.sum(2)
    cum = np.cumsum(vol, 2)
    z = (np.argmax(cum >= np.maximum(q * n, 3)[..., None], 2) + .5) * .01
    ok = n >= 60
    return z, ok, S[0], int(sum(int(r['n_points']) for r in S)), len(S)


def render(box, on, path, extent=.46):
    z, ok, r0, npts, nr = envelope(box, on)
    g = -.8 + (np.arange(80) + .5) * .02
    ok &= (np.hypot(g[:, None], g[None]) < extent)
    from scipy.ndimage import binary_opening, label
    ok = binary_opening(ok, np.ones((3, 3)))
    lab, n_lab = label(ok)
    ok = lab == 1 + np.argmax(np.bincount(lab.ravel())[1:])          # the connected sheet around the obstacle
    w = ok.astype(float)
    zs = gaussian_filter(np.where(ok, z, 0), .9) / np.maximum(gaussian_filter(w, .9), 1e-6)
    fp = r0['footprint'] - r0['centre']
    top = float(r0['top'])
    X, Y = np.meshgrid(g, g, indexing='ij')
    P = np.stack([X, Y, zs], -1)
    cl = solid_distance(P.reshape(-1, 3), fp, top).reshape(80, 80)
    col = CM(np.clip((cl + .10) / .40, 0, 1))[..., :3]
    F = grid_faces(80, 80)
    F = F[ok.ravel()[F].all(1)]
    s = Scene((1000, 820), scale=2)
    s.studio(key=(2.2, -2.4, 4), strength=.95)
    s.light((2.4, -2.2, .9), focal=(0, 0, .6), intensity=.3)
    s.prism(fp, top, colour='#8d99a3', edge_colour='#3b4650')
    s.mesh(P.reshape(-1, 3), F, scalars=col.reshape(-1, 3), specular=.10, opacity=1.)
    for i in range(0, 80, 4):
        for L in (P[i], P[:, i]):
            m = ok[i] if L is P[i] else ok[:, i]
            idx = np.flatnonzero(ok[i]) if L[0, 0] == P[i, 0, 0] and L[-1, 0] == P[i, -1, 0] else np.flatnonzero(ok[:, i])
            if len(idx) > 2:
                for seg in np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1):
                    if len(seg) > 2:
                        s.tube(L[seg] + [0, 0, .0015], .0011, '#24313c', .55)
    s.floor_shadow(extent=(-1, 1, -1, 1), strength=.30)
    h = top
    s.camera((1.45, -1.75, h + (1.0 if box == "box_1" else 1.35)), (0, 0., h * .72 + .05), 26.5)
    a = s.render(path)
    low = solid_distance(P[ok], fp, top)
    print(box, 'on' if on else 'off', f'{nr} runs {npts} points; envelope min clearance {100 * low.min():.1f} cm; share of envelope area below 0: {(low < 0).mean():.3f}')
    return a


if __name__ == '__main__':
    for box in ('box_1', 'box_2'):
        for on in (False, True):
            render(box, on, OUT / f'env_{box}_{"on" if on else "off"}.png')
    import cv2
    P = [cv2.imread(str(OUT / f'env_{b}_{c}.png')) for b in ('box_1', 'box_2') for c in ('off', 'on')]
    cv2.imwrite(str(WORK / 'look/env.jpg'), np.vstack([np.hstack(P[:2]), np.hstack(P[2:])]))
