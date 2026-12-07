"""Small 3D panels for the combined system figure (paper Fig. 1) and its variants, all from one recorded instant: scene
`sys`, 21 Nov live_162658, 20.68 s after the first deadman press: an obstacle-avoidance row has been active for six updates
(with slack: the acceleration limit caps the change per update), the safeguard does not act, three cameras observe.
Colours: estimate blue, twin orange, grasps green (as in the RViz view); prediction violet; unsafe red."""
import json
import sys

import cv2
from scene3d import Scene, grid_faces, material_order
from style import *                                   # noqa: F401,F403

NO_FORCE = bool(__import__('os').environ.get('NO_FORCE'))
OUT = WORK / ('renders/panels_p1' if NO_FORCE else 'renders/panels')
OUT.mkdir(parents=True, exist_ok=True)
d = dict(np.load(WORK / 'scenes/sys.npz', allow_pickle=True))
frames = {k[3:]: v for k, v in d.items() if k.startswith('tf:')}
obs = json.loads(str(d['obstacle']))
fp, top, cap, M = np.array(obs['prism']['footprint']), obs['prism']['top'], obs['capsule'], .095
order = material_order(d['uv'])
T = d['twin_q'].astype(float)[order]
E8 = d['est_q'].astype(float).reshape(8, 8, 3)
G = d['grips'].astype(float)
C_EST, C_TWIN, C_PRED, C_BAD, C_OBS = '#1f78d1', '#f08a24', '#6a3fb5', '#d6303a', '#a5432c'
C_SAFE, C_FORCE = '#7a4cc4', '#f2b705'                    # filtered command u and its sheet; grasp force and local strain
SIZE = (1080, 720)
VIEW = dict(position=(1.40, -1.22, 2.40), focal=(.035, -.105, .83), angle=19.2)      # from above, so the sheet does not hide itself


def scene(size=SIZE, view=VIEW, **kw):
    s = Scene(size, scale=2, **kw)
    s.studio(strength=.92)
    s.light((2.4, -2.2, .9), focal=(0, 0, .6), intensity=.40)
    return s


def obstacle(s, opacity=1., z0=.28):
    s.prism(fp, top, z0=z0, colour=C_OBS, opacity=opacity, edge_colour='#5c2415')


def shell(s, opacity=.18, colour='#4a9be8', z0=.28):
    r, h, c = cap['radius'], cap['cylinder_height'], np.array(cap['center'])
    th = np.linspace(0, 2 * np.pi, 97)
    prof = [(r + M, z) for z in np.linspace(z0, h, 10)] + [(r + M * np.cos(a), h + M * np.sin(a)) for a in np.linspace(0, np.pi / 2, 10)]
    prof += [(x, h + M) for x in np.linspace(r, 0, 6)]
    P = np.array([[c[0] + rr * np.cos(t), c[1] + rr * np.sin(t), z] for rr, z in prof for t in th])
    s.mesh(P, grid_faces(len(prof), len(th)), colour=colour, opacity=opacity, specular=.5)
    for rr, z in ((r + M, h), (r, h + M)):
        s.tube(np.c_[c[0] + rr * np.cos(th), c[1] + rr * np.sin(th), np.full(97, z)], .0022, colour, .8)


def grasps(s, r=.019):
    s.spheres(G, r, GRASP, res=22)


def camera_glyph(s, M4, w=.10, h=.07, depth=.15, colour='#5a646d'):
    """A wrist camera at its recorded pose: body and a short view pyramid toward the sheet."""
    c = M4[:3, 3]
    z = np.array([.03, -.12, .78]) - c
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1.])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    B = np.eye(4)
    B[:3, :3], B[:3, 3] = np.stack([x, y, z], 1), c
    s.box((0, 0, 0), (.085, .055, .045), '#eceef0', matrix=B)
    s.box((0, 0, .025), (.05, .034, .012), '#23262a', matrix=B)
    q = [c + depth * z + a * w * x + b * h * y for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    for k in range(4):
        s.tube([c, q[k]], .0016, colour, .9)
        s.tube([q[k], q[(k + 1) % 4]], .0016, colour, .9)


def near(p, tol=.08):
    from scipy.spatial import cKDTree
    return p[cKDTree(T.reshape(-1, 3)).query(p)[0] < tol]


def rgbd():
    s = scene()
    for k, c in (('depth_0', '#2b6cb0'), ('depth_1', '#2d3740'), ('depth_silver', '#8a949d')):
        s.spheres(near(d[k]), .0066, c, res=10)
    # sheet outline
    from scipy.ndimage import gaussian_filter1d
    e = np.r_[E8[0], E8[1:, -1], E8[-1][::-1][1:], E8[:, 0][::-1][1:]]
    t = np.linspace(0, len(e) - 1, 240)
    e = np.stack([np.interp(t, np.arange(len(e)), e[:, a]) for a in range(3)], 1)
    s.tube(gaussian_filter1d(e, 2, axis=0, mode='wrap'), .0042, '#e0487a')
    s.camera(**VIEW)
    return s


def observer():
    s = scene()
    s.sheet(E8, colour='#a9cdf5', opacity=.62, subdivide=1)
    s.wire(E8, 1, C_EST, .0034)
    col = {1: C_EST, 0: '#f2a600', 2: '#9aa4ad'}
    for i in range(64):
        s.ellipsoid(E8.reshape(-1, 3)[i], d['est_cov'][i][:3, :3], 2., col[int(d['est_vis'][i])], .55, floor=.009)
    grasps(s)
    s.camera(**VIEW)
    return s


def correction_field():
    from scipy.ndimage import map_coordinates
    u = np.linspace(0, 28, 8)
    ij = np.meshgrid(u, u, indexing='ij')
    V = d['twin_v'].astype(float)[order]
    S = np.stack([map_coordinates(T[..., a], ij, order=1) for a in range(3)], -1)
    SV = np.stack([map_coordinates(V[..., a], ij, order=1) for a in range(3)], -1)
    var = np.trace(d['est_cov'][:, :3, :3], axis1=1, axis2=2).reshape(8, 8) / 3
    w = .02 ** 2 / (.02 ** 2 + var) * np.array([.5, 1., .25])[d['est_vis'].astype(int)].reshape(8, 8)
    a8 = w[..., None] * (25 * (E8 - S) + 6 * (d['est_v'].reshape(8, 8, 3) - SV))     # P and D terms of Eq. 2
    g = np.linspace(0, 7, 29)
    return np.stack([map_coordinates(a8[..., k], np.meshgrid(g, g, indexing='ij'), order=1) for k in range(3)], -1)


def twin():
    A = correction_field()
    s = scene()
    s.sheet(T, colour='#f9c48a', backface='#f2a85a', subdivide=4, specular=.06)
    s.wire(T, 1, '#b8691a', .0010)
    s.overlay()
    m = np.linalg.norm(A, axis=2).max()
    N = np.cross(np.gradient(T, axis=1), np.gradient(T, axis=0))
    N /= np.linalg.norm(N, axis=2, keepdims=True)
    N = N if N[..., 2].mean() > 0 else -N
    to_eye = np.array(VIEW['position']) - T
    facing = (N * to_eye).sum(2) / np.linalg.norm(to_eye, axis=2)
    for i in range(2, 28, 4):
        for j in range(2, 28, 4):
            if facing[i, j] < .22:                            # on a part of the sheet that faces away
                continue
            n = np.linalg.norm(A[i, j])
            s.arrow(T[i, j], T[i, j] + A[i, j] / n * (.045 + .15 * (n / m) ** .7), .0058, C_EST, head=2.5)
    grasps(s)
    s.camera(**VIEW)
    return s


def predictor():
    s = scene()
    s.sheet(T, colour='#f9c48a', backface='#f2a85a', subdivide=4, specular=.06, opacity=.85)
    n = int(d['coarse_shape'][0]) + 1
    uvc = d['uv'][d['coarse_source']]
    o = np.lexsort((uvc[:, 0], uvc[:, 1])).reshape(n, n)
    P = d['pred_nominal'][:, order].astype(float)
    for k, op in ((1, .20), (2, .28), (4, .45)):
        s.sheet(P[k], colour=C_PRED, opacity=op, subdivide=3)
    s.wire(d['pred_coarse_nominal'][-1][o], 1, '#3f1f86', .0032)
    grasps(s)
    s.camera(**VIEW)
    return s


VIEW_F = dict(position=(1.98, -.22, 1.92), focal=(.03, -.165, .850), angle=26.0)     # from the side and above: commands and obstacle both visible


def filter_panel():
    s = scene()
    obstacle(s, z0=.30)
    shell(s, .24, z0=.30)
    s.sheet(d['pred_nominal'][-1][order].astype(float), colour=C_BAD, opacity=.62, subdivide=4, specular=.05)
    P = d['pred_filtered'][-1][order].astype(float)
    # yellow: grasp regions where force and strain are constrained
    from scipy.ndimage import zoom
    k = 6
    Pf = np.stack([zoom(P[..., a], (28 * k + 1) / 29, order=1) for a in range(3)], -1)
    U = np.linspace(0, .84, Pf.shape[0])
    X, Y = np.meshgrid(U, U, indexing='ij')
    dist = np.min([np.hypot(X - cx, Y - cy) for cx in (0, .84) for cy in (0, .84)], axis=0)
    w = np.clip((.115 - dist) / .006, 0, 1)[..., None]
    if NO_FORCE:                                              # Paper 1 (4 Dec 2026): clearance only, no force/strain regions
        w = 0 * w
    col = (1 - w) * np.array([.54, .37, .82]) + w * np.array([.98, .74, .05])
    s.sheet(Pf, scalars=col, subdivide=1, opacity=.90, specular=.05)
    s.wire(P, 4, '#4b2a94', .0013)
    s.overlay()
    for i in range(2):
        s.arrow(G[i], G[i] + d['nominal'][i] * 2.0, .0150, C_BAD)      # u0, colour of the sheet predicted under it
        s.arrow(G[i], G[i] + d['cbf_out'][i] * 2.0, .0165, C_SAFE)     # u, same scale, colour of the sheet predicted under it
    if not NO_FORCE:
        s.spheres(G, .040, C_FORCE, opacity=.55, res=24)        # the grasp regions, also where the sheet hides them
    grasps(s)
    s.camera(**VIEW_F)
    return s


# ------------------------------------------------------------------ gloved hands (variant B)
def capsules_mesh(parts, k=60., h=.0035):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk
    P = np.array([x for p in parts for x in p[:2]])
    lo, hi = P.min(0) - .06, P.max(0) + .06
    n = np.ceil((hi - lo) / h).astype(int)
    X = np.stack(np.meshgrid(*[lo[i] + h * np.arange(n[i]) for i in range(3)], indexing='ij'), -1).reshape(-1, 3).astype(np.float32)
    acc = np.zeros(len(X), np.float32)
    for a, b, ra, rb in parts:
        a, b = np.asarray(a, np.float32), np.asarray(b, np.float32)
        ab = b - a
        t = np.clip(((X - a) @ ab) / max(float(ab @ ab), 1e-9), 0, 1)
        acc += np.exp(-np.minimum(k * 2 * (np.linalg.norm(X - a - t[:, None] * ab, axis=1) - (ra + t * (rb - ra))), 70))
    sdf = -np.log(np.maximum(acc, 1e-34)) / (2 * k)
    im = vtk.vtkImageData()
    im.SetDimensions(*[int(v) for v in n])
    im.SetOrigin(*[float(v) for v in lo])
    im.SetSpacing(h, h, h)
    im.GetPointData().SetScalars(numpy_to_vtk(sdf.reshape(*n).transpose(2, 1, 0).ravel(), deep=1))
    c = vtk.vtkFlyingEdges3D()
    c.SetInputData(im)
    c.SetValue(0, 0.)
    c.ComputeNormalsOn()
    c.Update()
    return c.GetOutput()


def glove(s, grip, side, tag, scale=1.15):
    """A teal work glove pinching the sheet corner at `grip` (side +1: the thumb toward +x), tag on its back, sleeve behind."""
    import vtk
    L = lambda x, y, z: grip + scale * np.array([side * x, y, z])                      # noqa: E731
    parts, sleeve = [], []
    for i, (xm, xt, yt) in enumerate(((.034, .012, .004), (.012, .004, -.006), (-.011, -.006, -.004), (-.033, -.018, .008))):
        mcp, pip, tip = L(xm, .088, .030), L(.85 * xm, .046, .040), L(xt, yt, .010)
        parts += [(mcp, pip, .0118 * scale, .0108 * scale), (pip, tip, .0105 * scale, .0088 * scale), (L(.7 * xm, .165, .026), mcp, .0165 * scale, .0150 * scale)]
    parts += [(L(.030, .150, .014), L(.046, .085, -.004), .017 * scale, .0135 * scale), (L(.046, .085, -.004), L(.020, .030, -.016), .0125 * scale, .0112 * scale),
              (L(.020, .030, -.016), L(.006, .004, -.010), .011 * scale, .0090 * scale)]
    parts += [(L(0, .16, .024), L(0, .225, .024), .031 * scale, .032 * scale), (L(0, .225, .024), L(0, .27, .026), .035 * scale, .037 * scale)]
    s.actor(capsules_mesh(parts), colour='#159a8c', specular=.10)
    sleeve = [(L(0, .27, .026), L(-.01, .47, .060), .040 * scale, .052 * scale)]
    s.actor(capsules_mesh(sleeve, h=.006), colour='#3a4048', specular=.04)
    # tag plate with its printed ArUco marker
    half = .046 * scale
    c = L(0, .112, .058)
    ux, uy = np.array([1., 0, 0]), np.array([0, .985, -.10])
    uz = np.cross(ux, uy)
    uz /= np.linalg.norm(uz)
    B = np.eye(4)
    B[:3, :3], B[:3, 3] = np.stack([ux, uy, uz], 1), c - .0025 * uz
    s.box((0, 0, 0), (2 * half * 1.12, 2 * half * 1.12, .004), '#f7f7f5', matrix=B)
    rd = vtk.vtkPNGReader()
    rd.SetFileName(f'/media/taha/ExtermeLinux/oarbot_simulation/assets/gloves/aruco_{tag}.png')
    tx = vtk.vtkTexture()
    tx.SetInputConnection(rd.GetOutputPort())
    tx.InterpolateOff()
    pl = vtk.vtkPlaneSource()
    o = c + .0012 * uz
    pl.SetOrigin(*(o - half * ux - half * uy))
    pl.SetPoint1(*(o + half * ux - half * uy))
    pl.SetPoint2(*(o - half * ux + half * uy))
    mp = vtk.vtkPolyDataMapper()
    mp.SetInputConnection(pl.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(mp)
    a.SetTexture(tx)
    a.GetProperty().SetAmbient(.5)
    a.GetProperty().SetDiffuse(.6)
    s.r.AddActor(a)


def cell(size=(1300, 900), view=None, dark=True, name='cell'):
    s = scene(size)
    for n, t in (('blue', '#2f74b5'), ('silver', '#c9ced4')):
        s.robot(n, frames, tint=t, hide=('imu', 'uwb', 'aruco'))
    s.sheet(T, colour='#3b4148' if dark else '#f9c48a', backface='#4a525a' if dark else '#f2a85a', specular=.16, subdivide=4)
    s.wire(T, 4, '#1d2125', .0012)
    obstacle(s, z0=0.)
    glove(s, G[2], 1, 20)
    glove(s, G[3], -1, 21)
    s.floor_shadow(extent=(-1.5, 1.5, -1.9, 1.4))
    s.camera(**(view or dict(position=(3.1, -1.1, 1.95), focal=(.02, -.10, .80), angle=24.5)))
    return s


if __name__ == '__main__':
    todo = sys.argv[1:] or ['rgbd', 'observer', 'twin', 'predictor', 'filter_panel', 'cell']
    for n in todo:
        globals()[n]().render(OUT / f'{n}.png')
        print('rendered', n)
    P = [cv2.resize(cv2.imread(str(OUT / f'{n}.png')), (720, 480)) for n in ('rgbd', 'observer', 'twin', 'predictor', 'filter_panel', 'cell')]
    cv2.imwrite(str(WORK / 'look/panels2.jpg'), np.vstack([np.hstack(P[:3]), np.hstack(P[3:])]))
