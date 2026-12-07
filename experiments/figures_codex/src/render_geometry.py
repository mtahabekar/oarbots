"""Render saved simulation geometry with orthographic software rendering."""
from pathlib import Path
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/figures_codex_mpl')
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'assets' / 'conflict'
OUT.mkdir(exist_ok=True)
STOPS = [(0, '#dce9f2'), (.7, '#85b7d4'), (1.5, '#3285b4'),
         (2., '#f4c15b'), (2.2, '#e55a43'), (5., '#8e203b')]


def rgb(c):
    return np.array([int(c[i:i+2], 16) for i in [1, 3, 5]]) / 255


def extension(q):
    """Maximum positive extension of incident warp/weft grid edges, for display."""
    n = int(round(np.sqrt(len(q))))
    q = q.reshape(n, n, 3)
    e = np.zeros((n, n))
    for axis in [0, 1]:
        d = np.linalg.norm(np.diff(q, axis=axis), axis=2) / (.84/(n-1)) - 1
        if axis == 0:
            e[:-1] = np.maximum(e[:-1], d)
            e[1:] = np.maximum(e[1:], d)
        else:
            e[:, :-1] = np.maximum(e[:, :-1], d)
            e[:, 1:] = np.maximum(e[:, 1:], d)
    return 100 * e.ravel()


def render_software(q, corners, out):
    # Orthographic software rendering makes this reproducible without an X server.
    from matplotlib.figure import Figure
    from matplotlib.backends.backend_agg import FigureCanvasAgg
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = Figure(figsize=(4.0, 3.54), dpi=300, facecolor='white')
    FigureCanvasAgg(fig)
    ax = fig.add_axes([0, 0, 1, 1], projection='3d')
    ax.set_proj_type('ortho')
    n = int(round(np.sqrt(len(q))))
    ids = np.arange(n*n).reshape(n, n)
    f = np.c_[ids[:-1, :-1].ravel(), ids[:-1, 1:].ravel(),
              ids[1:, 1:].ravel(), ids[1:, :-1].ravel()]
    vertices = q[f]
    e = extension(q)[f].mean(1)
    color = np.stack([np.interp(np.clip(e, 0, 5), [v for v, c in STOPS],
                                [rgb(c)[i] for v, c in STOPS]) for i in range(3)], 1)
    normal = np.cross(vertices[:, 1]-vertices[:, 0], vertices[:, 3]-vertices[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
    light = np.array([-.4, -.5, .8]); light /= np.linalg.norm(light)
    shade = .62 + .38*np.abs(normal@light)
    color = np.clip(color*shade[:, None], 0, 1)
    # Subtle colored seams preserve folds without drawing all fine-grid edges.
    ax.add_collection3d(Poly3DCollection(vertices, facecolors=color, edgecolors='none',
                                        antialiased=False, zsort='average'))
    grid = q.reshape(n, n, 3)
    for pts in [grid[0], grid[-1], grid[:, 0], grid[:, -1]]:
        ax.plot(*pts.T, color='#344c5d', lw=.8)
    for k in range(7, n-1, 7):
        for pts in [grid[k], grid[:, k]]:
            ax.plot(*pts.T, color='#344c5d', lw=.22, alpha=.5)
    box = np.array([[-.22,-.22,0],[.22,-.22,0],[.22,.22,0],[-.22,.22,0],
                    [-.22,-.22,.32],[.22,-.22,.32],[.22,.22,.32],[-.22,.22,.32]])
    faces = [[0,1,5,4],[1,2,6,5],[2,3,7,6],[3,0,4,7],[4,5,6,7]]
    ax.add_collection3d(Poly3DCollection(box[faces], facecolors=['#b3c0cc','#97a9b9',
                      '#9eafbf','#9eafbf','#d6dfe6'], edgecolors='#8c9eac', linewidths=.4))
    for i, p in enumerate(corners):
        ax.scatter(*p, s=32, c=['#126bb4' if i<2 else '#009b80'],
                   edgecolors='white', linewidths=.5, depthshade=False, zorder=10)
    ax.set(xlim=(-.64,.64), ylim=(-.64,.64), zlim=(0,1.27))
    ax.set_box_aspect((1.28,1.28,1.27), zoom=1.22)
    ax.view_init(elev=23, azim=-57)
    ax.set_axis_off()
    fig.savefig(out, dpi=300, facecolor='white')
    fig.clear()


def render_vtk(q, corners, out):
    import vtk
    from vtk.util.numpy_support import numpy_to_vtk, numpy_to_vtkIdTypeArray, vtk_to_numpy

    def poly(points, faces):
        pd=vtk.vtkPolyData();p=vtk.vtkPoints()
        p.SetData(numpy_to_vtk(np.asarray(points,np.float32),deep=True));pd.SetPoints(p)
        a=np.c_[np.full(len(faces),faces.shape[1]),faces].astype(np.int64).ravel()
        cells=vtk.vtkCellArray();cells.SetCells(len(faces),numpy_to_vtkIdTypeArray(a,deep=True));pd.SetPolys(cells)
        return pd

    r=vtk.vtkRenderer();r.SetBackground(1,1,1)
    def actor(pd,color='#9badbc',scalar=False,ambient=.4):
        m=vtk.vtkPolyDataMapper();m.SetInputData(pd);m.SetScalarVisibility(scalar)
        if scalar:m.SetColorModeToDirectScalars()
        a=vtk.vtkActor();a.SetMapper(m);p=a.GetProperty()
        p.SetColor(*rgb(color));p.SetAmbient(ambient);p.SetDiffuse(.65)
        p.SetSpecular(.08);p.SetSpecularPower(25);p.SetInterpolationToPhong()
        r.AddActor(a);return a
    n=int(round(np.sqrt(len(q))));i=np.arange(n*n).reshape(n,n)
    faces=np.c_[i[:-1,:-1].ravel(),i[:-1,1:].ravel(),i[1:,1:].ravel(),i[1:,:-1].ravel()]
    pd=poly(q,faces);e=extension(q)
    c=np.stack([np.interp(e,[v for v,c in STOPS],[rgb(c)[i] for v,c in STOPS]) for i in range(3)],1)
    ar=numpy_to_vtk(np.asarray(c*255,np.uint8),deep=True);ar.SetName('extension');pd.GetPointData().SetScalars(ar)
    normals=vtk.vtkPolyDataNormals();normals.SetInputData(pd);normals.SplittingOff();normals.Update()
    actor(normals.GetOutput(),scalar=True,ambient=.55)
    def tube(pts,radius,color):
        pd=vtk.vtkPolyData();p=vtk.vtkPoints();p.SetData(numpy_to_vtk(np.asarray(pts,np.float32),deep=True));pd.SetPoints(p)
        ids=np.r_[len(pts),np.arange(len(pts))].astype(np.int64)
        lines=vtk.vtkCellArray();lines.SetCells(1,numpy_to_vtkIdTypeArray(ids,deep=True));pd.SetLines(lines)
        t=vtk.vtkTubeFilter();t.SetInputData(pd);t.SetRadius(radius);t.SetNumberOfSides(8);t.Update()
        actor(t.GetOutput(),color,ambient=.55)
    g=q.reshape(n,n,3)
    for i in range(0,n,7):
        tube(g[i],.00065,'#536976');tube(g[:,i],.00065,'#536976')
    for pts in [g[0],g[-1],g[:,0],g[:,-1]]:tube(pts,.00125,'#344c5d')
    cube=vtk.vtkCubeSource();cube.SetXLength(.44);cube.SetYLength(.44);cube.SetZLength(.32);cube.SetCenter(0,0,.16);cube.Update()
    actor(cube.GetOutput(),'#a7b4c0',ambient=.4)
    floor=vtk.vtkPlaneSource();floor.SetOrigin(-.85,-.85,-.005);floor.SetPoint1(.85,-.85,-.005);floor.SetPoint2(-.85,.85,-.005);floor.Update()
    actor(floor.GetOutput(),'#f6f8fa',ambient=.7)
    for i,p in enumerate(corners):
        s=vtk.vtkSphereSource();s.SetRadius(.013);s.SetThetaResolution(32);s.SetPhiResolution(24);s.SetCenter(*p);s.Update()
        actor(s.GetOutput(),'#176cba' if i<2 else '#008c78',ambient=.5)
    r.AutomaticLightCreationOff()
    for pos,intensity in [((2,-3,5),.75),((-3,1,4),.4)]:
        l=vtk.vtkLight();l.SetPosition(*pos);l.SetFocalPoint(0,0,.5);l.SetIntensity(intensity);r.AddLight(l)
    base=vtk.vtkRenderStepsPass();occlusion=vtk.vtkSSAOPass();occlusion.SetDelegatePass(base)
    occlusion.SetRadius(.15);occlusion.SetBias(.001);occlusion.SetKernelSize(128);occlusion.BlurOn();r.SetPass(occlusion)
    cam=r.GetActiveCamera();cam.SetPosition(2.4,-3,1.9);cam.SetFocalPoint(0,0,.55);cam.SetViewUp(0,0,1)
    cam.ParallelProjectionOn();cam.SetParallelScale(.67)
    w=vtk.vtkRenderWindow();w.SetOffScreenRendering(1);w.SetMultiSamples(0);w.SetSize(1200,1060);w.AddRenderer(r)
    r.ResetCameraClippingRange();w.Render()
    grab=vtk.vtkWindowToImageFilter();grab.SetInput(w);grab.ReadFrontBufferOff();grab.Update()
    im=grab.GetOutput();arr=vtk_to_numpy(im.GetPointData().GetScalars()).reshape(1060,1200,-1)[::-1]
    Image.fromarray(arr).save(out);w.Finalize()


if __name__ == '__main__':
    import argparse
    parser=argparse.ArgumentParser();parser.add_argument('--vtk',action='store_true');args=parser.parse_args()
    render=render_vtk if args.vtk else render_software
    with np.load(ROOT / 'data/conflict_geometry.npz') as z:
        for variant in ['no_force_strain', 'dist_qp_00', 'equal_priority', 'clearance_first', 'filter']:
            for frame in [0, 1, 2, 3, 4]:
                dest = OUT / f'{variant}_{frame}.png'
                render(z[f'{variant}__q'][frame], z[f'{variant}__corners'][frame], dest)
            print('Rendered', variant, flush=True)
