"""Offscreen 3D rendering helpers on VTK (system package, 9.1): physically based materials, screen-space ambient occlusion,
soft floor shadow, supersampled output. Colours are sRGB hex."""
import re
import xml.etree.ElementTree as ET
from functools import lru_cache
from pathlib import Path

import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

URDF = '/media/taha/ExtermeLinux/oarbot_simulation/assets/oarbots_jazzy/oarbot_{}.urdf'


def rgb(c):
    if isinstance(c, str):
        c = c.lstrip('#')
        return tuple(int(c[i:i + 2], 16) / 255 for i in (0, 2, 4))
    return tuple(c)


def polydata(points, faces=None, lines=None):
    pd = vtk.vtkPolyData()
    p = vtk.vtkPoints()
    p.SetData(numpy_to_vtk(np.ascontiguousarray(points, np.float32), deep=1))
    pd.SetPoints(p)
    for cells, setter in ((faces, pd.SetPolys), (lines, pd.SetLines)):
        if cells is None:
            continue
        cells = np.asarray(cells)
        n, k = cells.shape
        arr = np.c_[np.full(n, k), cells].ravel().astype(np.int64)
        ca = vtk.vtkCellArray()
        ca.SetCells(n, numpy_to_vtkIdTypeArray(arr, deep=1))
        setter(ca)
    return pd


def grid_faces(nv, nu):
    i = np.arange(nv * nu).reshape(nv, nu)
    return np.c_[i[:-1, :-1].ravel(), i[:-1, 1:].ravel(), i[1:, 1:].ravel(), i[1:, :-1].ravel()]


def material_order(uv):
    n = int(round(np.sqrt(len(uv))))
    return np.lexsort((uv[:, 0], uv[:, 1])).reshape(n, n)


@lru_cache(maxsize=None)
def _stl(path):
    r = vtk.vtkSTLReader()
    r.SetFileName(path)
    r.Update()
    c = vtk.vtkCleanPolyData()
    c.SetInputConnection(r.GetOutputPort())
    n = vtk.vtkPolyDataNormals()
    n.SetInputConnection(c.GetOutputPort())
    n.SetFeatureAngle(40)
    n.Update()
    return n.GetOutput()


@lru_cache(maxsize=None)
def _dae(path):
    """[(polydata, rgb)] of a COLLADA file: triangles / polylist with node transforms and diffuse colours."""
    root = ET.parse(path).getroot()
    ns = {'c': re.match(r'\{(.*)\}', root.tag).group(1)}
    colour = {}
    for m in root.iterfind('.//c:material', ns):
        eff = m.find('c:instance_effect', ns).attrib['url'][1:]
        e = next((x for x in root.iterfind('.//c:effect', ns) if x.attrib['id'] == eff), None)
        d = e.find('.//c:diffuse/c:color', ns) if e is not None else None
        colour[m.attrib['id']] = tuple(float(x) for x in d.text.split()[:3]) if d is not None else (.4, .4, .4)
    unit = root.find('.//c:unit', ns)
    scale = float(unit.attrib.get('meter', 1)) if unit is not None else 1.
    up = root.find('.//c:up_axis', ns)
    base = np.diag([scale, scale, scale, 1.])
    if up is not None and up.text.strip() == 'Y_UP':
        base = base @ np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.]])
    geoms = {g.attrib['id']: g for g in root.iterfind('.//c:geometry', ns)}
    out = []

    def geometry(g, M, bind):
        src = {s.attrib['id']: np.array(s.find('c:float_array', ns).text.split(), float).reshape(
            -1, int(s.find('.//c:accessor', ns).attrib.get('stride', 3)))
            for s in g.iterfind('.//c:source', ns) if s.find('c:float_array', ns) is not None}
        verts = {v.attrib['id']: v.find("c:input[@semantic='POSITION']", ns).attrib['source'][1:]
                 for v in g.iterfind('.//c:vertices', ns)}
        for prim in list(g.iterfind('.//c:triangles', ns)) + list(g.iterfind('.//c:polylist', ns)):
            inputs = prim.findall('c:input', ns)
            stride = 1 + max(int(x.attrib['offset']) for x in inputs)
            vi = next(x for x in inputs if x.attrib['semantic'] == 'VERTEX')
            P = src[verts[vi.attrib['source'][1:]]]
            idx = np.array(prim.find('c:p', ns).text.split(), int).reshape(-1, stride)[:, int(vi.attrib['offset'])]
            vc = prim.find('c:vcount', ns)
            if vc is not None:
                counts, tri, k = np.array(vc.text.split(), int), [], 0
                for n in counts:
                    tri += [[idx[k], idx[k + a], idx[k + a + 1]] for a in range(1, n - 1)]
                    k += n
                tri = np.array(tri)
            else:
                tri = idx.reshape(-1, 3)
            Q = (np.c_[P, np.ones(len(P))] @ M.T)[:, :3]
            n = vtk.vtkPolyDataNormals()
            n.SetInputData(polydata(Q, tri))
            n.SetFeatureAngle(40)
            n.Update()
            mat = bind.get(prim.attrib.get('material'), prim.attrib.get('material'))
            out.append((n.GetOutput(), colour.get(mat, (.35, .35, .36))))

    def node(nd, M):
        T = M
        for ch in nd:
            tag = ch.tag.split('}')[1]
            if tag == 'matrix':
                T = T @ np.array(ch.text.split(), float).reshape(4, 4)
            elif tag == 'translate':
                t = np.eye(4)
                t[:3, 3] = [float(x) for x in ch.text.split()]
                T = T @ t
            elif tag == 'scale':
                T = T @ np.diag([float(x) for x in ch.text.split()] + [1.])
            elif tag == 'rotate':
                x, y, z, a = (float(v) for v in ch.text.split())
                a = np.deg2rad(a)
                K = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                r = np.eye(4)
                r[:3, :3] = np.eye(3) + np.sin(a) * K + (1 - np.cos(a)) * K @ K
                T = T @ r
        for ig in nd.findall('c:instance_geometry', ns):
            bind = {b.attrib['symbol']: b.attrib['target'][1:] for b in ig.iterfind('.//c:instance_material', ns)}
            geometry(geoms[ig.attrib['url'][1:]], T, bind)
        for ch in nd.findall('c:node', ns):
            node(ch, T)
    for nd in root.findall('.//c:visual_scene/c:node', ns):
        node(nd, base)
    return out


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]])


def origin(el):
    m = np.eye(4)
    if el is not None:
        m[:3, 3] = [float(x) for x in el.attrib.get('xyz', '0 0 0').split()]
        m[:3, :3] = rpy(*[float(x) for x in el.attrib.get('rpy', '0 0 0').split()])
    return m


class Scene:
    def __init__(self, size=(1600, 1000), background='#ffffff', scale=2, ssao=True):
        self.r = vtk.vtkRenderer()
        self.r.SetBackground(*rgb(background))
        self.w = vtk.vtkRenderWindow()
        self.w.SetOffScreenRendering(1)
        self.w.SetMultiSamples(0)
        self.w.SetSize(int(size[0] * scale), int(size[1] * scale))
        self.w.AddRenderer(self.r)
        self.r.SetUseDepthPeeling(1)
        self.r.SetMaximumNumberOfPeels(8)
        self.r.SetOcclusionRatio(0.)
        self.scale, self.size, self.ssao = scale, size, ssao
        self.r.AutomaticLightCreationOff()
        self.bounds = []
        self.target = self.r

    def overlay(self):
        """Draw everything added from here on in front of the scene (arrows, grasps): nothing can hide it."""
        self.w.SetNumberOfLayers(2)
        r = vtk.vtkRenderer()
        r.SetLayer(1)
        r.SetActiveCamera(self.r.GetActiveCamera())
        r.AutomaticLightCreationOff()
        it = self.r.GetLights()
        it.InitTraversal()
        while True:
            l = it.GetNextItem()
            if l is None:
                break
            r.AddLight(l)
        self.w.AddRenderer(r)
        self.target = r

    def light(self, position, focal=(0, 0, .5), intensity=1., colour='#ffffff'):
        l = vtk.vtkLight()
        l.SetLightTypeToSceneLight()
        l.SetPositional(0)
        l.SetPosition(*position)
        l.SetFocalPoint(*focal)
        l.SetIntensity(intensity)
        l.SetColor(*rgb(colour))
        self.r.AddLight(l)

    def studio(self, key=(2.5, -2, 4), strength=1.):
        self.light(key, intensity=.75 * strength)
        self.light((-3, -2.5, 2.5), intensity=.38 * strength, colour='#f2f6ff')
        self.light((1, 4, 3), intensity=.42 * strength, colour='#fff8ee')
        self.light((0, 0, 6), intensity=.25 * strength)

    def actor(self, pd, colour='#888888', opacity=1., roughness=.6, metallic=0., specular=.15, flat=False, edges=None,
              edge_width=1., matrix=None, scalars=None, pbr=False, backface=None, line_width=None, ambient=.18,
              lighting=True):
        m = vtk.vtkPolyDataMapper()
        m.SetInputData(pd)
        if scalars is not None:           # (N, 3) float rgb per point
            a = numpy_to_vtk((np.clip(scalars, 0, 1) * 255).astype(np.uint8), deep=1, array_type=vtk.VTK_UNSIGNED_CHAR)
            a.SetNumberOfComponents
            pd.GetPointData().SetScalars(a)
            m.SetScalarModeToUsePointData()
        else:
            m.ScalarVisibilityOff()
        ac = vtk.vtkActor()
        ac.SetMapper(m)
        p = ac.GetProperty()
        p.SetColor(*rgb(colour))
        p.SetOpacity(opacity)
        p.SetAmbient(ambient)
        p.SetDiffuse(.88)
        p.SetSpecular(specular)
        p.SetSpecularPower(25)
        if pbr:
            p.SetInterpolationToPBR()
            p.SetRoughness(roughness)
            p.SetMetallic(metallic)
        elif flat:
            p.SetInterpolationToFlat()
        else:
            p.SetInterpolationToPhong()
        if not lighting:
            p.LightingOff()
        if edges:
            p.EdgeVisibilityOn()
            p.SetEdgeColor(*rgb(edges))
            p.SetLineWidth(edge_width * self.scale)
        if line_width:
            p.SetLineWidth(line_width * self.scale)
        if backface:
            b = vtk.vtkProperty()
            b.DeepCopy(p)
            b.SetColor(*rgb(backface))
            ac.SetBackfaceProperty(b)
        if matrix is not None:
            v = vtk.vtkMatrix4x4()
            for i in range(4):
                for j in range(4):
                    v.SetElement(i, j, float(matrix[i, j]))
            ac.SetUserMatrix(v)
        self.target.AddActor(ac)
        return ac

    def mesh(self, points, faces, smooth=True, **kw):
        pd = polydata(points, faces)
        if smooth:
            n = vtk.vtkPolyDataNormals()
            n.SetInputData(pd)
            n.SplittingOff()
            n.ConsistencyOn()
            n.Update()
            pd = n.GetOutput()
        return self.actor(pd, **kw)

    def sheet(self, q, uv=None, subdivide=3, thickness_lines=False, scalars=None, **kw):
        """A (n, n, 3) grid (or flat particles + uv) as a smooth surface (bicubic resampling for display only)."""
        if uv is not None:
            q = q[material_order(uv)]
        if subdivide > 1:
            from scipy.ndimage import zoom
            f = ((q.shape[0] - 1) * subdivide + 1) / q.shape[0]
            q = np.stack([zoom(q[..., a], f, order=3, mode='nearest', grid_mode=False) for a in range(3)], -1)
            if scalars is not None:
                scalars = np.stack([zoom(scalars[..., a], f, order=1) for a in range(scalars.shape[-1])], -1)
        n, m = q.shape[:2]
        return self.mesh(q.reshape(-1, 3), grid_faces(n, m), scalars=None if scalars is None else scalars.reshape(-1, 3), **kw)

    def wire(self, q, every=1, colour='#222222', radius=.0015, opacity=1., subdivide=1):
        n, m = q.shape[:2]
        for i in range(0, n, every):
            self.tube(q[i], radius, colour, opacity)
        for j in range(0, m, every):
            self.tube(q[:, j], radius, colour, opacity)

    def tube(self, pts, radius=.003, colour='#333333', opacity=1., sides=10, scalars=None):
        pts = np.asarray(pts, float)
        pd = polydata(pts, lines=np.arange(len(pts))[None])
        if scalars is not None:
            a = numpy_to_vtk((np.clip(scalars, 0, 1) * 255).astype(np.uint8), deep=1, array_type=vtk.VTK_UNSIGNED_CHAR)
            pd.GetPointData().SetScalars(a)
        t = vtk.vtkTubeFilter()
        t.SetInputData(pd)
        t.SetRadius(radius)
        t.SetNumberOfSides(sides)
        t.CappingOn()
        t.Update()
        ac = self.actor(t.GetOutput(), colour=colour, opacity=opacity)
        if scalars is not None:
            ac.GetMapper().ScalarVisibilityOn()
        return ac

    def spheres(self, pts, radius=.006, colour='#333333', opacity=1., scalars=None, res=12, **kw):
        s = vtk.vtkSphereSource()
        s.SetRadius(1.)
        s.SetThetaResolution(res)
        s.SetPhiResolution(res)
        s.Update()
        base_p = vtk_to_numpy(s.GetOutput().GetPoints().GetData())
        base_f = vtk_to_numpy(s.GetOutput().GetPolys().GetData()).reshape(-1, 4)[:, 1:]
        pts = np.atleast_2d(pts)
        radius = np.broadcast_to(np.asarray(radius, float), (len(pts),))
        P = (base_p[None] * radius[:, None, None] + pts[:, None]).reshape(-1, 3)
        F = (base_f[None] + (np.arange(len(pts)) * len(base_p))[:, None, None]).reshape(-1, 3)
        S = None if scalars is None else np.repeat(np.asarray(scalars, float), len(base_p), axis=0)
        return self.mesh(P, F, colour=colour, opacity=opacity, scalars=S, **kw)

    def ellipsoid(self, centre, cov, k=2., colour='#4477aa', opacity=.3, floor=.004):
        w, V = np.linalg.eigh(cov)
        A = V * np.maximum(k * np.sqrt(np.maximum(w, 0)), floor)
        s = vtk.vtkSphereSource()
        s.SetThetaResolution(20)
        s.SetPhiResolution(14)
        s.SetRadius(1.)
        s.Update()
        P = vtk_to_numpy(s.GetOutput().GetPoints().GetData()) @ A.T + centre
        F = vtk_to_numpy(s.GetOutput().GetPolys().GetData()).reshape(-1, 4)[:, 1:]
        return self.mesh(P, F, colour=colour, opacity=opacity)

    def arrow(self, a, b, radius=.006, colour='#d1495b', head=2.6, opacity=1., head_length=None):
        a, b = np.asarray(a, float), np.asarray(b, float)
        d = b - a
        L = np.linalg.norm(d)
        if L < 1e-6:
            return
        d /= L
        hl = min(head_length or radius * head * 2.4, .6 * L)
        self.tube(np.array([a, b - d * hl * .98]), radius, colour, opacity, sides=16)
        c = vtk.vtkConeSource()
        c.SetHeight(hl)
        c.SetRadius(radius * head)
        c.SetResolution(28)
        c.SetCenter(*(b - d * hl / 2))
        c.SetDirection(*d)
        c.Update()
        self.actor(c.GetOutput(), colour=colour, opacity=opacity)

    def box(self, centre, size, colour='#999999', matrix=None, **kw):
        c = vtk.vtkCubeSource()
        c.SetXLength(size[0])
        c.SetYLength(size[1])
        c.SetZLength(size[2])
        c.SetCenter(*centre)
        c.Update()
        return self.actor(c.GetOutput(), colour=colour, matrix=matrix, **kw)

    def prism(self, footprint, top, z0=0., colour='#c0562f', opacity=1., edges=True, edge_colour='#6b2c14', **kw):
        fp = np.asarray(footprint, float)
        from scipy.spatial import ConvexHull
        fp = fp[ConvexHull(fp).vertices]
        n = len(fp)
        P = np.r_[np.c_[fp, np.full(n, z0)], np.c_[fp, np.full(n, top)]]
        sides = np.array([[i, (i + 1) % n, n + (i + 1) % n, n + i] for i in range(n)])
        self.actor(polydata(P, sides), colour=colour, opacity=opacity, flat=True, **kw)
        c = np.r_[np.c_[fp, np.full(n, top)], [[*fp.mean(0), top]]]
        self.actor(polydata(c, np.array([[i, (i + 1) % n, n] for i in range(n)])), colour=colour, opacity=opacity,
                   flat=True, **kw)
        if edges:
            ring = np.r_[np.c_[fp, np.full(n, top)], [[*fp[0], top]]]
            self.tube(ring, .0025, edge_colour, min(1., opacity * 1.5))

    def robot(self, name, frames, tint='#1f5f8b', opacity=1., hide=('imu', 'uwb'), base_opacity=None):
        """The recorded robot: URDF visuals at the recorded world poses. frames: {'oarbot_x/link': 4x4}."""
        root = ET.parse(URDF.format(name)).getroot()
        joints = {j.find('child').attrib['link']: (j.find('parent').attrib['link'], origin(j.find('origin')))
                  for j in root.findall('joint')}

        def pose(link):
            k = f'oarbot_{name}/{link}'
            if k in frames:
                return frames[k]
            if link in joints:
                par, o = joints[link]
                p = pose(par)
                return None if p is None else p @ o
            return None
        for link in root.findall('link'):
            ln = link.attrib['name']
            if any(h in ln for h in hide):
                continue
            T = pose(ln)
            if T is None:
                continue
            for v in link.findall('visual'):
                g = v.find('geometry')[0]
                M = T @ origin(v.find('origin'))
                base = any(k in ln for k in ('chassis', 'wheel', 'riser', 'hokuyo', 'mount'))
                op = base_opacity if (base and base_opacity is not None) else opacity
                if g.tag == 'mesh':
                    f = g.attrib['filename']
                    s = [float(x) for x in g.attrib.get('scale', '1 1 1').split()]
                    M = M @ np.diag([*s, 1.])
                    if not Path(f).exists():
                        continue
                    if f.lower().endswith('.dae'):
                        for pd, col in _dae(f):
                            self.actor(pd, colour=col, matrix=M, opacity=op)
                    else:
                        if 'ring' in f:
                            col, sp = tint, .4
                        elif 'kinova' in f:
                            col, sp = '#2b2d31', .45
                        elif 'bota' in f:
                            col, sp = '#b9bec4', .4
                        elif 'riser' in f:
                            col, sp = '#d3d7db', .1
                        else:
                            col, sp = '#5a6067', .2
                        self.actor(_stl(f), colour=col, specular=sp, matrix=M, opacity=op)
                elif g.tag == 'box':
                    col = '#f4f4f2' if 'camera_body' in ln else '#23262a'
                    self.box((0, 0, 0), [float(x) for x in g.attrib['size'].split()], col, matrix=M, opacity=op)

    def floor_shadow(self, z=0., extent=(-1.6, 1.6, -1.9, 1.5), strength=.34, blur=16, n=500, colour='#1d2730', offset=(.10, .06)):
        """A soft shadow: every opaque actor projected straight down, blurred, on a transparent quad."""
        from scipy.ndimage import gaussian_filter
        img = np.zeros((n, n))
        it = self.r.GetActors()
        it.InitTraversal()
        while True:
            a = it.GetNextActor()
            if a is None:
                break
            if a.GetProperty().GetOpacity() < .5:
                continue
            pd = a.GetMapper().GetInput()
            if pd is None or pd.GetPoints() is None:
                continue
            P = vtk_to_numpy(pd.GetPoints().GetData()).astype(float)
            m = a.GetUserMatrix()
            if m is not None:
                M = np.array([[m.GetElement(i, j) for j in range(4)] for i in range(4)])
                P = P @ M[:3, :3].T + M[:3, 3]
            polys = pd.GetPolys()
            if polys.GetNumberOfCells() == 0:
                continue
            tri = vtk.vtkTriangleFilter()
            tri.SetInputData(pd)
            tri.Update()
            F = vtk_to_numpy(tri.GetOutput().GetPolys().GetData()).reshape(-1, 4)[:, 1:]
            if len(F) > 60000:
                F = F[::len(F) // 60000 + 1]
            import cv2
            h = P[:, 2:3] - z
            xy = P[:, :2] + h * np.array(offset)
            uvp = np.c_[(xy[:, 0] - extent[0]) / (extent[1] - extent[0]) * n, (xy[:, 1] - extent[2]) / (extent[3] - extent[2]) * n]
            layer = np.zeros((n, n), np.uint8)
            cv2.fillPoly(layer, [np.round(uvp[f]).astype(np.int32) for f in F[:40000]], 255)
            img = np.maximum(img, layer / 255 * np.clip(1.15 - .45 * float(np.median(h)), .35, 1))
        img = np.clip(gaussian_filter(img, blur), 0, 1) * strength
        rgba = np.zeros((n, n, 4), np.uint8)
        rgba[..., :3] = (np.array(rgb(colour)) * 255).astype(np.uint8)
        rgba[..., 3] = (img * 255).astype(np.uint8)
        vi = vtk.vtkImageData()
        vi.SetDimensions(n, n, 1)
        vi.GetPointData().SetScalars(numpy_to_vtk(rgba.reshape(-1, 4), deep=1, array_type=vtk.VTK_UNSIGNED_CHAR))
        tex = vtk.vtkTexture()
        tex.SetInputData(vi)
        tex.InterpolateOn()
        pl = vtk.vtkPlaneSource()
        pl.SetOrigin(extent[0], extent[2], z)
        pl.SetPoint1(extent[1], extent[2], z)
        pl.SetPoint2(extent[0], extent[3], z)
        mp = vtk.vtkPolyDataMapper()
        mp.SetInputConnection(pl.GetOutputPort())
        ac = vtk.vtkActor()
        ac.SetMapper(mp)
        ac.SetTexture(tex)
        ac.GetProperty().LightingOff()
        ac.ForceTranslucentOn()
        self.r.AddActor(ac)

    def camera(self, position, focal, angle=28, parallel=None, up=(0, 0, 1)):
        c = self.r.GetActiveCamera()
        c.SetPosition(*position)
        c.SetFocalPoint(*focal)
        c.SetViewUp(*up)
        c.SetViewAngle(angle)
        if self.target is not self.r:
            self.target.ResetCameraClippingRange()
        if parallel:
            c.ParallelProjectionOn()
            c.SetParallelScale(parallel)
        self.r.ResetCameraClippingRange()

    def project(self, pts):
        """World points -> pixel fractions (x right, y up) of the output image."""
        out = []
        for p in np.atleast_2d(pts):
            self.r.SetWorldPoint(*p, 1.)
            self.r.WorldToDisplay()
            x, y, _ = self.r.GetDisplayPoint()
            out.append((x / self.w.GetSize()[0], y / self.w.GetSize()[1]))
        return np.array(out)

    def render(self, path=None, crop=False):
        if self.ssao:
            basic = vtk.vtkRenderStepsPass()
            ssao = vtk.vtkSSAOPass()
            ssao.SetRadius(.09)
            ssao.SetBias(.003)
            ssao.SetKernelSize(160)
            ssao.BlurOn()
            ssao.SetDelegatePass(basic)
            self.r.SetPass(ssao)
        self.r.ResetCameraClippingRange()
        self.w.Render()
        f = vtk.vtkWindowToImageFilter()
        f.SetInput(self.w)
        f.SetInputBufferTypeToRGB()
        f.ReadFrontBufferOff()
        f.Update()
        im = f.GetOutput()
        w, h, _ = im.GetDimensions()
        a = vtk_to_numpy(im.GetPointData().GetScalars()).reshape(h, w, -1)[::-1]
        import cv2
        if self.scale > 1:
            a = cv2.resize(a, (int(w / self.scale), int(h / self.scale)), interpolation=cv2.INTER_AREA)
        if path:
            cv2.imwrite(str(path), a[..., ::-1])
        return a
