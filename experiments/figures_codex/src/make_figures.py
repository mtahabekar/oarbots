"""Publication figures from frozen v8c evidence; run from any working directory.

All calculations use local inputs. No simulator, ROS node, or robot is started.
The figures intentionally distinguish live hardware from simulated responses to
recorded hand motion. See captions.tex and README.md for definitions.
"""
from pathlib import Path
import argparse
import csv
import hashlib
import json
import os
import warnings
os.environ.setdefault('MPLCONFIGDIR', '/tmp/figures_codex_mpl')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib import colors, ticker
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.collections import LineCollection
from matplotlib.lines import Line2D
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Rectangle
import numpy as np
from PIL import Image, ImageOps, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
DATA, ASSETS = ROOT / 'data', ROOT / 'assets'
OUT, PREVIEW = ROOT / 'figures', ROOT / 'preview'
for d in [OUT, PREVIEW]:
    d.mkdir(exist_ok=True)

# Entity colors are invariant throughout: proposed/on/corrected blue;
# baseline/off orange; failures crimson; observer blue; twin amber.
BLUE, ORANGE, RED = '#176cba', '#df793b', '#b82e4d'
INK, MUTED, GRAY, GRID = '#172d41', '#5a6c7c', '#8d9caa', '#e4eaf0'
TEAL, PURPLE, AMBER = '#008c78', '#7550b4', '#e6aa25'
PALE_BLUE, PALE_RED, PALE_TEAL = '#edf5fc', '#fbecf0', '#eaf6f2'
DOUBLE, COLUMN = 7.16, 3.45
plt.rcParams.update({
    'font.family': 'sans-serif', 'font.sans-serif': ['Liberation Sans', 'DejaVu Sans'],
    'font.size': 7.8, 'axes.labelsize': 7.8, 'axes.titlesize': 8,
    'xtick.labelsize': 7.1, 'ytick.labelsize': 7.1, 'legend.fontsize': 7.1,
    'text.color': INK, 'axes.labelcolor': INK, 'xtick.color': MUTED,
    'ytick.color': MUTED, 'axes.edgecolor': '#9aabb9', 'axes.linewidth': .55,
    'axes.spines.top': False, 'axes.spines.right': False,
    'xtick.major.size': 2.5, 'ytick.major.size': 2.5,
    'xtick.major.width': .55, 'ytick.major.width': .55,
    'axes.labelpad': 3, 'axes.titlepad': 8, 'legend.frameon': False,
    'pdf.fonttype': 42, 'ps.fonttype': 42, 'svg.fonttype': 'none',
    'mathtext.fontset': 'dejavusans', 'savefig.facecolor': 'white',
    'hatch.linewidth': .4,
})

J = lambda n: json.loads((DATA / f'{n}.json').read_text())
CSV = lambda n: list(csv.DictReader((DATA / f'{n}.csv').open()))
MANIFEST = []


def tag(ax, letter, title, x=0, y=1.035, color=INK, size=8):
    ax.text(x, y, f'{letter}  {title}', transform=ax.transAxes, ha='left', va='bottom',
            fontsize=size, weight='bold', color=color, clip_on=False)


def grid(ax, which='y'):
    ax.grid(axis=which, color=GRID, lw=.5, zorder=0)
    ax.set_axisbelow(True)


def key(label, col, ls='-', marker=None):
    return Line2D([], [], color=col, lw=1.5, ls=ls, label=label,
                  marker=marker, markersize=4)


def note(fig, text, y=.025, size=7):
    fig.text(.5, y, text, ha='center', va='bottom', color=MUTED, fontsize=size)


def save(fig, name, title, caption, role='supplement', width='double'):
    fig.canvas.draw()
    # Check every visible text object against the actual figure canvas.
    from matplotlib.text import Text
    renderer = fig.canvas.get_renderer()
    bounds = fig.bbox
    spills = []
    for text in fig.findobj(Text):
        if not text.get_visible() or not text.get_text().strip():
            continue
        if text.get_clip_on():
            continue
        box = text.get_window_extent(renderer)
        if box.x0 < -2 or box.y0 < -2 or box.x1 > bounds.x1+2 or box.y1 > bounds.y1+2:
            spills.append(text.get_text())
    if spills:
        raise ValueError(f'{name}: text outside canvas: {spills}')
    metadata = {'Title': title, 'Author': 'Oarbots experiment figure collection',
                'Subject': 'Frozen v8c experiment evidence, 30 November 2026', 'CreationDate': None}
    fig.savefig(OUT / f'{name}.pdf', dpi=600, metadata=metadata)
    fig.savefig(OUT / f'{name}.svg', dpi=600, metadata={'Title': title, 'Date': None})
    fig.savefig(OUT / f'{name}.png', dpi=600)
    fig.savefig(PREVIEW / f'{name}.png', dpi=200)
    MANIFEST.append(dict(name=name, title=title, caption=caption, role=role, width=width,
                         inches=list(fig.get_size_inches())))
    plt.close(fig)
    print('Wrote', name, flush=True)


def image_ax(fig, box, filename):
    ax = fig.add_axes(box)
    ax.imshow(Image.open(ASSETS / filename))
    ax.set_axis_off()
    return ax


def system():
    fig = plt.figure(figsize=(DOUBLE, 3.65))
    canvas = fig.add_axes([0, 0, 1, 1]); canvas.set(xlim=(0,1), ylim=(0,1)); canvas.axis('off')
    # The author's actual photographs remain the largest elements.
    image_ax(fig, [.015,.525,.335,.425], 'setup_photo.jpg')
    image_ax(fig, [.395,.525,.335,.425], 'setup_rviz.jpg')
    canvas.text(.015,.972,'a  Human-robot transport',weight='bold',fontsize=8.5)
    canvas.text(.395,.972,'b  Observed shape and twin',weight='bold',fontsize=8.5)
    canvas.text(.78,.972,'Before transport',fontsize=8.1,weight='bold',color='#a96c12')
    image_ax(fig, [.775,.62,.21,.29], 'identification.png')
    canvas.text(.88,.60,'Parameter identification',ha='center',fontsize=7.8,weight='bold',color='#9c6411')
    canvas.text(.88,.55,'stretch + bending',ha='center',fontsize=7.2,color=MUTED)
    # A single bus supplies measured grasp motion to the models and follower.
    canvas.plot([.20,.78],[.472,.472],color=TEAL,lw=.85)
    canvas.text(.20,.485,'Measured grasps and hand motion',fontsize=7,color=TEAL)
    titles = ['RGB-D sensing','EnKF observer','Cloth twin','Reduced predictor','CBF safety filter']
    filenames = ['rgbd.png','observer.png','twin.png','predictor.png','filter_panel.png']
    col = [GRAY, BLUE, ORANGE, PURPLE, PURPLE]
    bodies = ['Depth points + outline','State + uncertainty','Visual correction forces','Shape + sensitivities','Closest admissible command']
    for i in range(5):
        x = .012+i*.199
        canvas.add_patch(FancyBboxPatch((x,.087),.18,.345,boxstyle='round,pad=0,rounding_size=.012',
                                       facecolor='white',edgecolor=col[i],linewidth=.8))
        canvas.add_patch(Rectangle((x+.001,.383),.178,.046,fc=colors.to_rgba(col[i],.09),ec='none'))
        canvas.text(x+.09,.398,titles[i],ha='center',va='center',fontsize=7.7,weight='bold')
        image_ax(fig,[x+.007,.158,.166,.213],filenames[i])
        canvas.text(x+.09,.12,bodies[i],ha='center',va='center',fontsize=6.8,color=MUTED)
        if i:
            canvas.add_patch(FancyArrowPatch((x-.018,.27),(x-.001,.27),arrowstyle='-|>',
                                             mutation_scale=7,color=INK,lw=.8))
        if i in [1,2,3]:
            canvas.add_patch(FancyArrowPatch((x+.09,.472),(x+.09,.434),arrowstyle='-|>',
                                             mutation_scale=7,color=TEAL,lw=.75))
    # Identification is a pre-transport stage, not an online adaptation loop.
    canvas.plot([.88,.88,.50],[.535,.514,.514],color=ORANGE,lw=.85,ls=(0,(3,2)))
    canvas.add_patch(FancyArrowPatch((.50,.514),(.50,.434),arrowstyle='-|>',mutation_scale=7,color=ORANGE,lw=.85))
    canvas.add_patch(FancyBboxPatch((.79,.45),.195,.045,boxstyle='round,pad=0,rounding_size=.006',
                                   fc='#f5f1fa',ec=PURPLE,lw=.65))
    canvas.text(.8875,.4725,'Formation follower: '+r'$u_0$',ha='center',va='center',fontsize=6.9,color=PURPLE)
    canvas.add_patch(FancyArrowPatch((.765,.472),(.79,.472),arrowstyle='-|>',mutation_scale=6,color=TEAL,lw=.75))
    canvas.add_patch(FancyArrowPatch((.90,.45),(.90,.433),arrowstyle='-|>',mutation_scale=6,color=PURPLE,lw=.75))
    canvas.plot([.90,.90,.102],[.087,.064,.064],color=GRAY,lw=.7)
    canvas.add_patch(FancyArrowPatch((.102,.064),(.102,.086),arrowstyle='-|>',mutation_scale=6,color=GRAY,lw=.7))
    canvas.text(.018,.025,'Filtered velocities  '+r'$u$'+'  '+r'$\longrightarrow$'+'  arm velocity bridge  '+r'$\longrightarrow$'+'  sheet transport',fontsize=7.4,weight='bold')
    canvas.text(.985,.025,'Force + local strain: simulation / recorded-motion reruns',ha='right',fontsize=6.6,color=MUTED)
    save(fig,'01_system','A visually corrected digital twin closes the control loop',
         'Human-robot sheet transport and the perception-to-control chain. The two large images are the author-supplied hardware photograph and RViz view. '
         'The observer supplies shape and uncertainty, visual correction forces nudge the high-resolution twin, and the reduced predictor supplies shape predictions and command sensitivities to the CBF filter. '
         'Stretch and bending are identified before transport. Rendered method panels show saved states, not synthetic measurements. Force and local-strain constraints were evaluated in simulation and simulated reruns of recorded motions; live hardware used clearance constraints.',
         role='main',width='double')


def hardware():
    d, effect = J('hands'), J('matched')['matched']
    fig = plt.figure(figsize=(COLUMN,2.48))
    fig.text(.12,.91,f"{100*effect['off']:.1f}%",fontsize=19,weight='bold',color=ORANGE)
    fig.text(.41,.915,r'$\longrightarrow$',fontsize=17,color=GRAY)
    fig.text(.60,.91,f"{100*effect['on']:.1f}%",fontsize=19,weight='bold',color=BLUE)
    fig.text(.12,.85,'filter off',fontsize=7.5,color=MUTED)
    fig.text(.60,.85,'filter on',fontsize=7.5,color=MUTED)
    fig.text(.97,.79,'Matched by hand height and box',ha='right',fontsize=6.7,color=MUTED)
    ax = fig.add_axes([.14,.29,.83,.46])
    xs = np.arange(10,56,.5)
    # Sliding 5 cm bins visualize the height dependence; the headline estimate
    # remains the manuscript's stratified Mantel-Haenszel estimate.
    def curve(rows, need=20):
        z = np.concatenate([r['z'] for r in rows]); y=np.concatenate([r['hit'] for r in rows])
        b = np.abs(z[:,None]-xs)<2.5
        n = b.sum(0)
        return np.divide(100*(b*y[:,None]).sum(0),n,out=np.full(len(xs),np.nan),where=n>=need)
    for on,col in [(False,ORANGE),(True,BLUE)]:
        rows=[r for r in d['carries'] if r['on']==on]
        for row in rows:
            ax.plot(xs,curve([row],8),color=col,lw=.45,alpha=.27)
        rng=np.random.default_rng(415+int(on))
        boot=np.array([curve([rows[i] for i in rng.integers(0,len(rows),len(rows))]) for _ in range(1500)])
        with warnings.catch_warnings():
            warnings.simplefilter('ignore',RuntimeWarning)
            lo,hi=np.nanpercentile(boot,[2.5,97.5],axis=0)
        ax.fill_between(xs,lo,hi,color=col,alpha=.14,lw=0)
        ax.plot(xs,curve(rows),color=col,lw=1.9)
    ax.set(xlim=(7,58),ylim=(-2,104),yticks=[0,25,50,75,100],xticks=[10,20,30,40,50],ylabel='Frames in collision (%)')
    ax.tick_params(axis='x',labelbottom=False); grid(ax)
    ax.text(38,73,'9 carries per condition',fontsize=6.8,color=MUTED,ha='center')
    ax.text(38,52,'95% interval over carries',fontsize=6.8,color=MUTED,ha='center')
    raster=fig.add_axes([.14,.135,.83,.12],sharex=ax)
    for k,on in enumerate([False,True]):
        rows=[r for r in d['carries'] if r['on']==on]
        for i,row in enumerate(rows):
            z,hit=np.asarray(row['z']),np.asarray(row['hit'],bool)
            y=np.full(len(z),18-k*10-i)
            raster.scatter(z[~hit],y[~hit],s=.3,color='#c5d1da',lw=0,rasterized=True)
            raster.scatter(z[hit],y[hit],s=.9,color=RED,lw=0,rasterized=True)
    raster.set(ylim=(-1,20),yticks=[14,4],yticklabels=['off','on'],xlabel='Hand height above obstacle (cm)')
    raster.tick_params(axis='y',length=0,pad=4)
    for s in ['top','left','right']:raster.spines[s].set_visible(False)
    save(fig,'02_hardware_avoidance','Obstacle avoidance on hardware',
         'Live hardware: collision frames versus hand height for nine filter-off and nine filter-on carries on two boxes. Thin curves show individual carries; thick curves pool frames in a sliding 5 cm height window, and bands are 95% pointwise intervals from 1,500 carry-level bootstrap resamples. '
         'The raster shows every observed frame, red for collision, with one row per carry. The headline rates are the final manuscript\'s Mantel-Haenszel estimates in 5 cm bins within each box, not averages of the plotted sliding windows. '
         'Their difference is 10.3 percentage points (95% carry-bootstrap interval 6.4 to 13.6). Collision requires at least three observed sheet points inside the obstacle and does not use the twin.',role='main',width='column')


VARIANTS = [('no_force_strain','Clearance only',GRAY),('dist_qp_00','Grasp distance',ORANGE),
            ('equal_priority','Unranked rows',GRAY),('clearance_first','Clearance first',GRAY),
            ('filter','Proposed: load first',BLUE)]


def overloaded(r, tolerance=1.1):
    return r['peak_force']>20*tolerance or r['peak_extension']>2*tolerance or r['peak_shear']>.2*tolerance


def range_text(rows, fn):
    values=[sum(fn(r) for r in rows if r['repeat']==i) for i in [0,1]]
    if not any(r['repeat']==1 for r in rows):return str(values[0])
    return str(values[0]) if values[0]==values[1] else f'{min(values)}-{max(values)}'


def conflict():
    data=J('conflict_trajectories')
    fig=plt.figure(figsize=(DOUBLE,3.70))
    fig.text(.015,.973,'a  One conflict motion, same instant',fontsize=8.3,weight='bold')
    fig.text(.985,.973,'Fine-mesh illustrative rerun',ha='right',fontsize=7,color=MUTED)
    g=fig.add_gridspec(1,5,left=.075,right=.985,bottom=.205,top=.525,wspace=.12)
    for j,(variant,title,col) in enumerate(VARIANTS):
        x=.018+j*.197
        image_ax(fig,[x,.57,.188,.36],f'conflict/{variant}_3.png')
        fig.text(x+.094,.925,title,ha='center',fontsize=7.6,weight='bold',color=BLUE if variant=='filter' else INK)
        ax=fig.add_subplot(g[j])
        ax.axhspan(-22,0,color=PALE_RED,zorder=0)
        ax.add_patch(Rectangle((.7,5),19.3,40,fc=PALE_TEAL,ec='none',zorder=0))
        rows=data[variant]
        for r in rows:
            f,c=np.maximum(r['force'],.7),np.asarray(r['clearance'])
            ax.plot(f[::3],c[::3],color=col,lw=.4,alpha=.30 if r['repeat']==0 else .14)
            fail=overloaded(r) or r['min_clearance']<0
            ax.scatter(f[-1],c[-1],s=3.4,c=RED if fail else INK,linewidths=0,zorder=4)
        ax.axvline(20,color=MUTED,lw=.65,ls=(0,(3,2)))
        ax.axhline(5,color=TEAL,lw=.65,ls=(0,(3,2)))
        ax.axhline(0,color=RED,lw=.6)
        ax.set(xscale='log',xlim=(1,4000),ylim=(-20,14),xticks=[10,100,1000],yticks=[-20,-10,0,10])
        ax.set_xticklabels(['10','100','1000']);ax.minorticks_off()
        if j:ax.set_yticklabels([])
        else:ax.set_ylabel('Minimum clearance (cm)')
        ax.set_xlabel('Grasp force (N)',fontsize=7)
        a=range_text(rows,overloaded);b=range_text(rows,lambda r:r['min_clearance']<0)
        ax.text(.96,.07,f'Overload {a}/25\nCollision {b}/25',transform=ax.transAxes,
                ha='right',va='bottom',fontsize=6.7,weight='bold',color=BLUE if variant=='filter' else INK,
                bbox=dict(fc='white',ec='none',alpha=.9,pad=1.5))
    fig.text(.015,.543,'b  Force-clearance trajectories of 25 motions, each run twice',fontsize=8.3,weight='bold')
    # A shared scalar legend makes strain in the render quantitatively readable.
    from render_geometry import STOPS
    cmap=colors.LinearSegmentedColormap.from_list('local_extension',[(x/5,c) for x,c in STOPS])
    cax=fig.add_axes([.745,.055,.24,.023])
    cb=fig.colorbar(matplotlib.cm.ScalarMappable(norm=colors.Normalize(0,5),cmap=cmap),cax=cax,orientation='horizontal',ticks=[0,2,5])
    cb.outline.set_visible(False); cb.ax.tick_params(labelsize=6.5,pad=1,length=2)
    fig.text(.865,.093,'Local extension (%)',ha='center',va='center',fontsize=7,color=MUTED)
    fig.text(.075,.047,'Dashed: 20 N / 5 cm.\nRed endpoint: a limit was violated during the motion.',fontsize=6.7,color=MUTED)
    save(fig,'03_conflict_priority','Ranking load and clearance under conflicting demands',
         'Full-state simulation. Top: the same saved instant of conflict motion 3 under five controllers, from a separate fine-mesh illustrative rerun. The sheet color is the maximum positive extension of incident warp/weft grid edges; the color scale is shared and red begins above the 2% extension limit. '
         'Bottom: full time histories for 25 common conflict motions, each executed twice; repeated executions are not independent motions. The green region satisfies both 20 N force and 5 cm desired clearance; pink is inside the reference surface. '
         'An endpoint is red if the motion ever collided or exceeded a force, extension, or shear limit by more than 10%. Counts are motions per execution and ranges span the two executions. The proposed controller has 7-8 overloads and no collisions; these overloads occur when load constraints are infeasible within the actuation bounds.',role='main')


def generality():
    d=J('recorded')
    fig=plt.figure(figsize=(COLUMN,2.25))
    g=fig.add_gridspec(1,3,left=.14,right=.985,bottom=.28,top=.82,wspace=.13)
    methods=[('clear','No load limit',GRAY,':'),('clear_span_in','Grasp distance',ORANGE,'--'),('force_c20_t10','Force limit',BLUE,'-')]
    for j,k in enumerate(['0.3','1','3']):
        ax=fig.add_subplot(g[j])
        for m,label,col,ls in methods:
            r=d[f'{m}|{k}'];p=np.asarray(r['p']);q=np.asarray(r['q']);s=100-p
            ax.plot(q[s>=.05],s[s>=.05],color=col,lw=1.55,ls=ls)
        ax.axvline(10,color=INK,lw=.65)
        ax.set(xscale='log',yscale='log',xlim=(.85,180),ylim=(.05,100),xticks=[1,10,100],yticks=[.1,1,10,100])
        ax.set_xticklabels(['1','10','100']);ax.set_yticklabels(['0.1','1','10','100'] if j==0 else [])
        ax.minorticks_off();grid(ax,'both')
        ax.set_title(r'Stiffness $\times$'+k,fontsize=7.8,weight='bold',pad=5)
        if j==0:ax.set_ylabel('Samples above force (%)')
        ax.text(.95,.05,f"{d[f'force_c20_t10|{k}']['over10']:.1f}%",transform=ax.transAxes,
                ha='right',va='bottom',weight='bold',fontsize=8,color=BLUE,
                bbox=dict(fc='white',ec='none',pad=1,alpha=.92))
    fig.legend(handles=[key(l,c,s) for m,l,c,s in methods],loc='upper center',bbox_to_anchor=(.56,.995),
               ncol=3,handlelength=1.4,columnspacing=.9,fontsize=6.7)
    fig.text(.56,.16,'Robot-grasp force (N)',ha='center',fontsize=7.8)
    note(fig,'One 10 N limit; 18 recorded hand motions, simulated sheet response.',.025,6.5)
    save(fig,'04_material_transfer','One force limit across different sheet stiffnesses',
         'Simulated sheet response to 18 held-out recorded hardware hand motions, with measured arm response and workspace limits. Survival curves show the percentage of robot-grasp samples above each force, on sheets with 0.3, 1, and 3 times the identified stretch stiffness. '
         'The vertical line is the common 10 N limit; blue numbers are samples above it (0.0%, 0.1%, 1.3%). The grasp-distance baseline is the corrected input-driven-predictor baseline used by v8c. Both compared methods use the input-driven clearance response; their mesh resolutions differ. No calibrated hardware force was measured.',role='main',width='column')


def twin():
    d=J('r2d_summary');pairs=[]
    for group in ['matched_A','matched_S','fine_A','fine_S']:
        for case in ['s','b','sb']:
            r=d[f'{group}_{case}_sag']
            pairs+=list(zip(r['val_mean_mm_distorted'],r['val_mean_mm_fitted']))
    h=CSV('correction')
    hardware=[(float(r['free_rms_tanh50_mm']),float(r['corrected_rms_tanh50_mm'])) for r in h]
    fig=plt.figure(figsize=(COLUMN,2.25))
    a=fig.add_axes([.075,.23,.405,.59]);b=fig.add_axes([.59,.23,.385,.59])
    for ax,p,lim,ticks in [(a,pairs,(0,9.5),[0,3,6,9]),(b,hardware,(21,42),[25,30,35,40])]:
        p=sorted(p);n=len(p)
        for i,(before,after) in enumerate(p):
            ax.plot([before,after],[i,i],lw=.65,color=RED if after>before else '#bac8d3',zorder=1)
            ax.scatter([before],[i],s=7,color=ORANGE,lw=0,zorder=2)
            ax.scatter([after],[i],s=7,color=BLUE,lw=0,zorder=3)
        ax.set(xlim=lim,ylim=(-1,n+.5),yticks=[],xticks=ticks)
        ax.spines['left'].set_visible(False);grid(ax,'x')
    tag(a,'a','Identify');tag(b,'b','Nudge')
    fig.text(.075,.94,'24/24 improve',fontsize=9.5,weight='bold',color=BLUE)
    fig.text(.59,.94,'46/48 improve',fontsize=9.5,weight='bold',color=BLUE)
    a.set_xlabel('Held-out particle error (mm)');b.set_xlabel('Hardware depth error (mm)')
    fig.legend(handles=[key('Before / free twin',ORANGE,marker='o'),key('After / corrected twin',BLUE,marker='o')],
               loc='lower center',bbox_to_anchor=(.53,-.005),ncol=2,fontsize=6.8,handlelength=.9,columnspacing=1)
    save(fig,'05_twin_accuracy','Identification and visual correction reduce twin error',
         '(a) Paired held-out mean particle errors for 24 deliberately distorted simulated twins: two recordings for each stretch, bending, and joint distortion in four material/discretization groups. Every pair improves; medians are 4.9 mm before and 1.7 mm after. '
         '(b) Paired robust depth errors for all 48 recorded hardware carries under free and visually corrected twin replay. Nudging improves 46 of 48; medians are 33.2 and 31.0 mm. Red connecting segments mark the two regressions. '
         'Each horizontal row is a separate recording/carry, sorted by baseline error within the panel; particles and depth points are not treated as independent replicates. These are different error measures in (a) and (b). The deliberately distorted-start result does not imply improvement from already accurate parameters.',role='main',width='column')


def material_model():
    d=J('soft')
    fig=plt.figure(figsize=(COLUMN,2.70))
    axes=[fig.add_axes([.17,.33,.34,.44]),fig.add_axes([.62,.33,.34,.44])]
    for ax,k in zip(axes,['x0.3','x0.1']):
        ax.axhspan(-20,5,color=PALE_RED)
        pairs=np.c_[np.asarray(d[k]['filter_model1'])[:,2],np.asarray(d[k]['filter'])[:,2]]
        order=np.argsort(pairs[:,0]);pairs=pairs[order]
        for i,(wrong,right) in enumerate(pairs):
            offset=(i-(len(pairs)-1)/2)/len(pairs)*.34
            ax.plot([offset,1+offset],[wrong,right],lw=.35,color='#b9c8d3',alpha=.6)
            ax.scatter(offset,wrong,s=6,color=ORANGE,lw=0,zorder=3)
            ax.scatter(1+offset,right,s=6,color=BLUE,lw=0,zorder=3)
        ax.axhline(5,color=TEAL,lw=.8,ls=(0,(3,2)))
        ax.set(xlim=(-.4,1.4),ylim=(-2,33),xticks=[0,1],xticklabels=['Reference\nstiffness','Correct\nstiffness'],yticks=[0,5,15,30])
        ax.set_title(r'Sheet stiffness $\times$'+k[1:],fontsize=8,weight='bold',pad=8)
        n=int(np.sum(pairs[:,0]<5));ax.text(.5,-.46,f'{n}/75'+r' $\rightarrow$ '+'0/75',transform=ax.transAxes,
                fontsize=9.4,ha='center',weight='bold',color=BLUE)
        if ax is axes[0]:ax.set_ylabel('Minimum clearance per motion (cm)')
        else:ax.set_yticklabels([])
    fig.text(.17,.94,'Identified material matters for avoidance',weight='bold',fontsize=8.3)
    note(fig,'Shaded: below the 5 cm desired clearance.  Each pair: one motion.',.02,6.6)
    save(fig,'06_material_model','Correct material parameters preserve desired clearance',
         'Full-state simulation on softer sheets: 75 common motions per stiffness. Paired minimum-clearance values compare a filter incorrectly told the reference stiffness with the filter given the actual stiffness. '
         'Motions below the 5 cm desired clearance fall from 21 to 0 on the 0.3-times sheet and from 49 to 0 on the 0.1-times sheet. Lines link the same motion; horizontal offsets separate overlapping points and do not encode a variable. The pink band means desired-clearance loss, not collision. The 5 cm simulation margin differs from the 9.5 cm live-hardware margin.',width='column')


def ablations():
    d=J('sim_v6');rep=J('conflict_repeat')
    names=[('no_force_strain','Clearance only'),('strain_only','Without force rows'),('force_only','Without strain rows'),
           ('equal_priority','Unranked rows'),('clearance_first','Clearance first'),
           ('dist_qp_00','Grasp distance, 0 cm'),('dist_qp_10','Grasp distance, 1 cm'),
           ('dist_qp_35','Grasp distance, 3.5 cm'),('filter','Proposed: load first')]
    fig=plt.figure(figsize=(DOUBLE,3.5))
    g=fig.add_gridspec(1,3,left=.265,right=.98,bottom=.20,top=.84,wspace=.28)
    columns=[('Any overload','over_load',75),('Overload >10%','over_load_10pct',75),('Conflict overload >10%','over_load_10pct',25)]
    for j,(title,metric,total) in enumerate(columns):
        ax=fig.add_subplot(g[j])
        for i,(v,label) in enumerate(names):
            y=len(names)-1-i
            col=BLUE if v=='filter' else ORANGE if v.startswith('dist_') else GRAY
            val=d['reference' if j<2 else 'conflict'][v][metric]
            vals=[val]
            if j==2 and v in rep:
                vals=[rep[v]['run1']['over10'],rep[v]['run2']['over10']]
            ax.hlines(y,0,total,color=GRID,lw=.6)
            if len(vals)==2:ax.hlines(y,min(vals),max(vals),color=col,lw=3)
            ax.scatter(np.mean(vals),y,s=35 if v=='filter' else 21,color=col,zorder=3,edgecolors='white',linewidths=.45)
            label_value=str(vals[0]) if min(vals)==max(vals) else f'{min(vals)}-{max(vals)}'
            ax.text(total*1.08,y,label_value,ha='left',va='center',fontsize=7.4,color=col,weight='bold')
        ax.set(xlim=(-1,total*1.26),ylim=(-.6,len(names)-.4),yticks=np.arange(len(names)),xticks=[0,total//2,total])
        ax.set_yticklabels([t for v,t in names][::-1] if j==0 else [])
        ax.tick_params(axis='y',length=0,pad=8)
        ax.spines['left'].set_visible(False)
        ax.set_xlabel(f'Motions / {total}')
        tag(ax,chr(97+j),title,size=7.8)
    fig.text(.265,.945,'Every constraint and its priority change the outcome',fontsize=10,weight='bold')
    note(fig,'Limits: 20 N force, 2% extension, 0.2 shear.  Conflict ranges span two executions of the same 25 motions.',.035,7)
    save(fig,'07_constraint_ablations','Constraint ablations and the limits of grasp-distance control',
         'Full-state simulation ablations. Left and middle: 75 common random motions at reference stiffness, reporting motions that exceed any force/extension/shear limit and that exceed one by more than 10%, respectively. '
         'Right: overloads above 10% in the 25 conflict motions; horizontal ranges span two numerical executions when available. Grasp-distance reserves of 1 and 3.5 cm have one saved execution and show no repeat range. '
         'A 0-1 cm grasp-distance reserve can cause fewer overloads than the proposed method in the reference-motion set; it gives up more clearance at 1 cm. It overloads more conflict motions. This figure does not claim universal superiority of the proposed controller.')


def hardware_validation():
    table=J('hardware_table');active=J('constraint_active')
    fig=plt.figure(figsize=(DOUBLE,3.8))
    # Every summary is from the frozen final table, with metric units explicit.
    a=fig.add_axes([.27,.58,.30,.26])
    rows=[r for r in CSV('grasp_fit_hardware') if r['kind']=='fit-apply']
    for i,(x,y) in enumerate([('grip_cost_start_mm','grip_cost_mm'),('heldout_recorded_mm','heldout_fitted_mm')]):
        p=[(float(r[x]),float(r[y])) for r in rows if r[x] and r[y]]
        for j,(before,after) in enumerate(p):
            off=(j-(len(p)-1)/2)*.065
            a.plot([before,after],[1-i+off]*2,color='#c0ccd5',lw=.8)
            a.scatter(before,1-i+off,s=14,color=ORANGE,lw=0)
            a.scatter(after,1-i+off,s=14,color=BLUE,lw=0)
    a.set(xlim=(6,40),ylim=(-.45,1.45),xticks=[10,20,30,40],yticks=[0,1],
          yticklabels=['Motion not fitted','Still hold'],xlabel='Depth error (mm)')
    a.tick_params(axis='y',length=0);a.spines['left'].set_visible(False);grid(a,'x')
    tag(a,'a','Grasp fit: six warm-ups')
    b=fig.add_axes([.72,.58,.26,.26])
    for i,(v,lab) in enumerate([('D5','Bending '+r'$\times30$'),('combined','All three'),('D3','Hands +3 cm')]):
        y=2-i
        p=table['identification_p95_mm'];before,after,ref=p[v+'|D'],p[v+'|F'],p[v+'|R']
        b.plot([before,after],[y,y],color=RED if after>before else '#b6c5d1',lw=1.2)
        b.scatter(before,y,s=25,color=ORANGE,zorder=3)
        b.scatter(after,y,s=25,color=BLUE,zorder=3)
        b.scatter(ref,y,s=35,marker='|',color=INK,zorder=4)
    b.set(xlim=(68,100),ylim=(-.4,2.4),xticks=[70,80,90,100],yticks=[0,1,2],
          yticklabels=['Hands +3 cm','All three',r'Bending $\times30$'],xlabel='95th-percentile depth error (mm)')
    b.tick_params(axis='y',length=0);b.spines['left'].set_visible(False);grid(b,'x')
    tag(b,'b','Hardware identification')
    # Paired replay validation using the withheld wrist camera.
    c=fig.add_axes([.10,.14,.35,.28])
    wh=CSV('withheld')
    u=np.array([float(r['free_silver_rms_tanh50_mm']) for r in wh]);v=np.array([float(r['corrected_silver_rms_tanh50_mm']) for r in wh])
    c.plot([20,42],[20,42],color=GRAY,lw=.7,ls=(0,(3,2)))
    c.scatter(u,v,s=22,c=np.where(v<u,BLUE,RED),edgecolors='white',lw=.4)
    c.set(xlim=(20,42),ylim=(20,42),xticks=[20,30,40],yticks=[20,30,40],
          xlabel='Free twin depth error (mm)',ylabel='Corrected twin (mm)')
    c.text(.96,.08,'20/21 improve',transform=c.transAxes,ha='right',weight='bold',color=BLUE,fontsize=8.5)
    tag(c,'c','Nudging: withheld wrist camera')
    # A compact table makes the small uncontrolled over-pull cohort explicit.
    d=fig.add_axes([.57,.13,.41,.28]);d.axis('off')
    tag(d,'d','Over-pull: grasp-distance limit')
    h=active['hardware']
    cells=[['Metric','Without','With'],
           ['Beyond rest span (cm)']+[f"{max(0,h['separation'][k]['tail']):.1f}" for k in ['without','with']],
           ['Twin grasp force (N)']+[f"{h['force'][k]['tail']:.1f}" for k in ['without','with']],
           ['Twin extension (%)']+[f"{h['extension'][k]['tail']:.1f}" for k in ['without','with']],
           ['Collision frames (%)']+[f"{100*table['overpull_'+k]['collision']:.1f}" for k in ['without','with']]]
    for i,row in enumerate(cells):
        y=.9-i*.19
        if i==0:d.axhline(y-.08,color=GRID,lw=.8)
        for j,(text,x) in enumerate(zip(row,[0,.77,.985])):
            d.text(x,y,text,ha='left' if j==0 else 'right',va='center',fontsize=7.3,
                   weight='bold' if i==0 else 'normal',color=MUTED if i==0 else ORANGE if j==1 else BLUE if j==2 else INK)
    fig.legend(handles=[key('Before / without',ORANGE,marker='o'),key('After / with',BLUE,marker='o'),
                        Line2D([],[],ls='none',marker='|',color=INK,label='Reference')],
               loc='upper center',bbox_to_anchor=(.58,.985),ncol=3,fontsize=7.2)
    note(fig,'Over-pull: 3 without / 2 with, uncontrolled.  Forces and extensions are twin predictions.',.015,7)
    save(fig,'08_hardware_model_validation','Hardware calibration, grasp fit, correction, and over-pull behavior',
         'Hardware and replay validation. (a) Each line is one of six warm-ups: grasp fit lowers all still-hold errors and five of six motion errors. (b) Medians over the paired hardware identification replays of 95th-percentile absolute depth error; black ticks are reference twins. '
         'Bending is multiplied by 30; all three combines stretch times 0.8, bending times 30, and hand height plus 3 cm. Fitting does not recover the hand-height nuisance. (c) Robust depth error against the wrist camera withheld from the observer, 21 carries; 20 improve. '
         '(d) Three uncontrolled over-pull carries without the grasp-distance limit versus two with it. Distance, force, and extension are 95th percentiles over the updates where the limit acts; collision uses all commanded depth frames. Force and extension come from twin replay, not a calibrated force sensor. The increased collision rate shows the tradeoff, not a controlled causal estimate.')


def prediction_runtime():
    pred=J('predictor')['clear']['coarse7'];sim=J('predictor_sim')['all']
    fig=plt.figure(figsize=(DOUBLE,3.25))
    a=fig.add_axes([.09,.25,.34,.55]);h=np.array([1,5,10])/30
    for name,label,col in [('full','Free reduced motion',ORANGE),('inp','Input-driven response',BLUE)]:
        v=np.asarray(pred[name]);a.fill_between(h,v[:,0],v[:,2],color=col,alpha=.12,lw=0)
        a.plot(h,v[:,1],color=col,marker='o',ms=4,lw=1.6,label=label)
    a.set(xlim=(0,.36),ylim=(0,8),xticks=[0,.17,.33],yticks=[0,2,4,6,8],xlabel='Prediction horizon (s)',ylabel='Absolute clearance error (cm)')
    grid(a);tag(a,'a','Prediction from hardware states')
    a.legend(loc='upper left',fontsize=7)
    a.annotate('0.75 cm',(.333,pred['inp'][-1][1]),(.27,1.8),fontsize=8,color=BLUE,weight='bold',
               arrowprops=dict(arrowstyle='-',color=BLUE,lw=.7))
    b=fig.add_axes([.63,.25,.34,.55]);runtime=J('runtime');obs=J('observer_timing_replay');tim=J('filter_timing')
    rows=[('EnKF update',obs['total_p50'],obs['total_p95'],BLUE),
          ('Twin step',J('hardware_latency')['frame_ms_p50']['median'],None,ORANGE),
          ('CBF filter',tim['controller_ms']['p50'],tim['controller_ms']['p95'],PURPLE),
          ('QP solve',tim['qp_ms']['p50'],tim['qp_ms']['p95'],GRAY)]
    for i,(label,med,p95,col) in enumerate(rows):
        y=3-i;b.hlines(y,.025,66.67,color=GRID,lw=.65)
        if p95 is not None:b.hlines(y,med,p95,color=col,lw=2)
        b.scatter(med,y,s=28,color=col,edgecolors='white',lw=.4,zorder=3)
        if p95 is not None:b.scatter(p95,y,s=16,facecolors='white',edgecolors=col,lw=.8,zorder=3)
        b.text(max(med,p95 or med)*1.12,y+.16,f'{med:.2g} ms',fontsize=7.3,color=col,weight='bold')
    b.axvline(1000/15,color=MUTED,ls=(0,(3,2)),lw=.8)
    b.set(xscale='log',xlim=(.025,100),ylim=(-.5,4),yticks=[0,1,2,3],
          yticklabels=['QP solve','CBF filter','Twin step','EnKF update'],xticks=[.1,1,10,100],xlabel='Wall-clock time (ms)')
    b.set_xticklabels(['0.1','1','10','100']);b.minorticks_off();b.tick_params(axis='y',length=0,pad=5);b.spines['left'].set_visible(False)
    tag(b,'b','Computation on one laptop')
    b.text(.96,.97,'15 Hz control period\n66.7 ms',transform=b.transAxes,ha='right',va='top',fontsize=6.8,color=MUTED)
    fig.text(.26,.11,'Median; shaded interquartile range',ha='center',color=MUTED,fontsize=7)
    fig.text(.80,.11,'Filled: median.  Open: 95th percentile.',ha='center',color=MUTED,fontsize=7)
    note(fig,'Input-driven clearance was evaluated afterwards.  Timing stages are asynchronous and must not be added.',.035,7)
    save(fig,'09_prediction_and_runtime','Prediction quality and computation time',
         '(a) Hardware-state prediction validation: median and interquartile absolute clearance errors at 1, 5, and 10 simulation steps (30 Hz). The 7-cell reduced mesh predicts either free motion or its input-driven response anchored to the twin. '
         'The latter reaches 0.75 cm median error at 0.33 s, versus 3.6 cm for free motion; it was evaluated afterwards and did not run on the robots. These are state-conditioned prediction tests, not a live closed-loop comparison. '
         '(b) Timing: filled dots are medians, open dots are 95th percentiles when available. Observer timing is a 227-frame hardware replay; filter/QP use 88,952 updates. Twin timing is the median of per-carry median step times and has no pooled 95th-percentile dot. The 66.7 ms line is the 15 Hz filter period, not the observer or twin deadline. Components run asynchronously and their medians must not be summed.')


def encounter():
    z=np.load(DATA/'encounter.npz')
    fig=plt.figure(figsize=(COLUMN,2.45));ax=fig.add_axes([.15,.36,.82,.53])
    t=z['update_t'];dt=z['depth_t']
    ax.axhspan(-5,0,color=PALE_RED);ax.axhline(9.5,color=TEAL,ls=(0,(3,2)),lw=.8)
    ax.plot(t,z['twin_cm'],color=ORANGE,lw=1.2,label='Twin')
    for camera,mark in [(0,'o'),(1,'s'),(2,'^')]:
        use=z['camera']==camera
        ax.scatter(dt[use],z['observed_cm'][use],s=11,marker=mark,color=BLUE,lw=.35,edgecolor='white',zorder=3)
    ax.set(xlim=(t.min(),t.max()),ylim=(0,36),yticks=[0,10,20,30],ylabel='Clearance (cm)');ax.tick_params(axis='x',labelbottom=False);grid(ax)
    ax.text(.98,.90,'No observed collision',transform=ax.transAxes,ha='right',fontsize=7.4,color=BLUE,weight='bold')
    ax.legend(handles=[key('Twin',ORANGE),Line2D([],[],ls='none',marker='o',color=BLUE,label='Observed depth',markersize=3)],loc='upper left',fontsize=6.8)
    for j,(k,label,col) in enumerate([('obstacle','Obstacle avoidance',PURPLE),('tension','Grasp distance',TEAL)]):
        a=fig.add_axes([.15,.23-j*.10,.82,.035],sharex=ax)
        a.set(ylim=(0,1),yticks=[],xlim=(t.min(),t.max()))
        a.fill_between(t,0,1,where=z[k],step='mid',color=col,alpha=.8,lw=0)
        a.text(0,1.4,label,transform=a.transAxes,ha='left',va='bottom',fontsize=6.5,color=col)
        for s in a.spines.values():s.set_visible(False)
        if j==0:a.tick_params(axis='x',bottom=False,labelbottom=False)
        else:a.set_xlabel('Time in encounter (s)');a.tick_params(axis='x',length=2)
    save(fig,'10_hardware_encounter','A collision-free hardware encounter with active constraints',
         'Recorded hardware carry live_164441 on the tall box, 101.7-108.7 s after the first filter update; the horizontal axis starts at the beginning of this encounter. The twin clearance and observed depth clearance use different measures; observed clearance is computed separately per camera. Marker shapes distinguish camera IDs. '
         'The dashed line is the live-hardware desired clearance of 9.5 cm. The two activation strips separately show obstacle-avoidance CBF rows changing the command by more than 1 cm/s and the grasp-distance limit changing it by more than 1 cm/s. '
         'The tension-related strip is a grasp-distance constraint, not a force constraint. This chosen interval has no observed collision; it is illustrative, not the aggregate hardware result.',width='column')


def filmstrip():
    geom=np.load(DATA/'conflict_geometry.npz')
    fig=plt.figure(figsize=(DOUBLE,5.25))
    rows=[VARIANTS[1],VARIANTS[2],VARIANTS[3],VARIANTS[4]]
    for i,(variant,title,col) in enumerate(rows):
        for j,frame in enumerate([0,1,2,4]):
            x=.12+j*.218;y=.77-i*.217
            image_ax(fig,[x,y,.21,.185],f'conflict/{variant}_{frame}.png')
            force=geom[f'{variant}__force'][frame].max();ext=100*geom[f'{variant}__ext'][frame];clear=100*geom[f'{variant}__clear'][frame]
            fig.text(x+.105,y-.018,f'{force:.1f} N  /  {ext:.1f}%  /  {clear:.1f} cm',ha='center',fontsize=6.6,
                     color=RED if force>20 or ext>2 or clear<0 else INK)
        fig.text(.025,.86-i*.217,title,rotation=90,ha='center',va='center',fontsize=7.8,weight='bold',color=col if variant=='filter' else INK)
    for j,title in enumerate(['Start','Approaching obstacle','Hands below obstacle top','End of motion']):
        fig.text(.225+j*.218,.977,title,ha='center',fontsize=7.9,weight='bold')
    note(fig,'One fine-mesh rerun of motion 3.  Under each frame: grasp force / local extension / minimum clearance.',.01,7)
    save(fig,'11_conflict_filmstrip','How the same motion evolves under four controllers',
         'A fine-mesh illustrative rerun of conflict motion 3, shown at four synchronized saved instants under the grasp-distance, unranked, clearance-first, and proposed load-first controllers. '
         'Every shape is saved simulation geometry, with a shared orthographic camera and shared extension color scale (see Figure 03). Labels under the frames are synchronized peak grasp force, local extension, and minimum clearance from this same rerun. '
         'Red labels indicate a force above 20 N, extension above 2%, or clearance below zero at that instant. This is one motion, not the repeated 25-motion aggregate used for the statistical result.')


def parameter_recovery():
    distorted,accurate=J('r2d_summary'),J('r2_summary')
    fig=plt.figure(figsize=(DOUBLE,3.35))
    a=fig.add_axes([.095,.23,.35,.58]);b=fig.add_axes([.61,.23,.35,.58])
    group_colors=[BLUE,TEAL,PURPLE,'#4586a0']
    pairs=[]
    for group,col in zip(['matched_A','matched_S','fine_A','fine_S'],group_colors):
        for case in ['s','b','sb']:
            r=distorted[f'{group}_{case}_sag'];start=(.1 if 's' in case else 1,10 if 'b' in case else 1)
            for stretch,bend in zip(r['fitted_stretch_rel_true'],r['fitted_bend_rel_true']):
                a.annotate('',(stretch,bend),start,arrowprops=dict(arrowstyle='-|>',color=col,lw=.7,alpha=.65,mutation_scale=6))
                a.scatter(stretch,bend,s=21,color=col,edgecolors='white',lw=.4,zorder=4)
            a.scatter(*start,s=34,color=ORANGE,edgecolors='white',lw=.5,zorder=5)
            pairs+=list(zip(r['val_mean_mm_distorted'],r['val_mean_mm_fitted']))
    a.axvline(1,color=GRAY,lw=.6,ls=(0,(3,2)));a.axhline(1,color=GRAY,lw=.6,ls=(0,(3,2)))
    a.scatter(1,1,marker='*',s=115,color=AMBER,edgecolors=INK,lw=.5,zorder=6)
    a.set(xscale='log',yscale='log',xlim=(.06,3),ylim=(.25,16),xticks=[.1,1],yticks=[1,10],
          xlabel='Stretch / true value',ylabel='Bending / true value')
    a.set_xticklabels(['0.1','1']);a.set_yticklabels(['1','10']);a.minorticks_off();grid(a,'both')
    tag(a,'a','Coefficients move toward truth')
    a.text(.97,.96,'24 distorted starts',transform=a.transAxes,ha='right',va='top',fontsize=7,color=MUTED)
    p=np.asarray(pairs)
    b.fill_between([0,10],[0,0],[0,10],color=PALE_BLUE,zorder=0)
    b.plot([0,10],[0,10],color=GRAY,lw=.7,ls=(0,(3,2)))
    b.scatter(p[:,0],p[:,1],s=30,color=BLUE,edgecolors='white',lw=.5,zorder=4)
    # Only matched_A starts from an accurate model at matched discretization.
    # Material S has a genuine coefficient mismatch and must not be called an
    # accurate-start control merely because its run name contains "nominal".
    r=accurate['matched_A_nogrips']
    controls=[(r['val_mean_mm_off_nominal'],r['val_mean_mm_off_fit_nogrips'])]
    q=np.asarray(controls);b.scatter(q[:,0],q[:,1],marker='s',s=30,color=RED,edgecolors='white',lw=.5,zorder=4)
    b.set(xlim=(0,10),ylim=(0,10),xticks=[0,2,4,6,8,10],yticks=[0,2,4,6,8,10],
          xlabel='Held-out error before fitting (mm)',ylabel='Held-out error after fitting (mm)')
    tag(b,'b','Benefit depends on the initial mismatch')
    b.text(.96,.92,'Below diagonal: improvement',transform=b.transAxes,ha='right',fontsize=7,color=BLUE)
    fig.legend(handles=[Line2D([],[],marker='o',ls='none',color=ORANGE,label='Distorted start'),
                        Line2D([],[],marker='o',ls='none',color=BLUE,label='Fitted'),
                        Line2D([],[],marker='*',ls='none',color=AMBER,label='True parameters'),
                        Line2D([],[],marker='s',ls='none',color=RED,label='Accurate-start control')],
               loc='upper center',bbox_to_anchor=(.53,.99),ncol=4,fontsize=7.2,handlelength=1,columnspacing=1.3)
    note(fig,'Arrows: before to after identification.  Accurate-start control: mean of two matched-discretization recordings.',.025,7)
    save(fig,'12_parameter_identification','Parameter recovery and the accurate-start control',
         'Simulator parameter identification. (a) Stretch and bending coefficients normalized by their true values, before and after identification for 24 deliberately distorted starts. Initial stretch is 0.1 times truth, bending is 10 times truth, or both are distorted. '
         'Arrow colors distinguish four material/discretization groups; the star is the true coefficient pair. All deliberately distorted coefficients move toward their true values, although an initially correct coefficient may compensate. '
         '(b) Held-out mean particle error before versus after fitting: blue dots are the same 24 distorted starts. The red square is the mean of two accurate-start matched-discretization material-1 recordings from the separate nominal-start control. It shows that fitting an already accurate twin can worsen held-out prediction (0.16 to 4.25 mm); these recordings are not included in the 24/24 improvement count.')


FUNCTIONS=[system,hardware,conflict,generality,twin,material_model,ablations,hardware_validation,prediction_runtime,encounter,filmstrip,parameter_recovery]


def package():
    import html
    entries=MANIFEST
    (ROOT/'manifest.json').write_text(json.dumps(entries,indent=2))
    tex=['% Generated figure captions. Data definitions and scope are intentional.','% Requires graphicx. Paths below assume this folder is on the graphics path.','']
    cards=[]
    for e in entries:
        title=html.escape(e['title']);name=e['name'];caption=e['caption']
        safe=caption.replace('%',r'\%').replace('&',r'\&').replace('>',r'$>$')
        tex += [f'% {name}',f'\\newcommand{{\\captioncodex{chr(97+entries.index(e))}}}{{{safe}}}','']
        cards.append(f'<article><div class="meta">{name[:2]} / {e["role"].upper()} / {e["width"].upper()} COLUMN</div><h2>{title}</h2><a href="figures/{name}.pdf"><img src="preview/{name}.png" alt="{title}" loading="lazy"></a><p>{html.escape(caption)}</p><div class="links"><a href="figures/{name}.pdf">Vector PDF</a><a href="figures/{name}.svg">Editable SVG</a><a href="figures/{name}.png">600 dpi PNG</a></div></article>')
    (ROOT/'captions.tex').write_text('\n'.join(tex))
    doc='''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Oarbots | Paper figure collection</title><style>
    *{box-sizing:border-box}body{margin:0;background:#eef2f5;color:#172d41;font:15px/1.6 system-ui,sans-serif}header{padding:54px max(5vw,24px) 36px;background:#172d41;color:#fff}header small{color:#9ac8e9;letter-spacing:.18em}h1{font-size:36px;line-height:1.2;margin:14px 0}header p{max-width:800px;color:#d1dde7}main{padding:32px max(4vw,20px);display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:25px}article{background:#fff;border-radius:12px;padding:25px;box-shadow:0 3px 14px #172d4108}h2{font-size:20px;line-height:1.3}.meta{color:#176cba;font-weight:650;font-size:11px;letter-spacing:.12em}img{width:100%;height:370px;object-fit:contain;background:white}p{font-size:13px;color:#5a6c7c}.links{display:flex;gap:20px}a{color:#176cba;text-decoration:none}a:hover{text-decoration:underline}@media(max-width:850px){main{grid-template-columns:1fr}img{height:auto}h1{font-size:28px}}</style><header><small>OARBOTS / FINAL V8C / 30 NOVEMBER 2026</small><h1>Shape, load, and safe transport.</h1><p>Twelve figures built from the frozen simulation and hardware evidence. The first five match the final paper's figure sequence; the rest provide supporting validation. Open a figure to inspect the vector PDF.</p><a style="color:#9ac8e9" href="figure_collection.pdf">Open the complete review PDF</a></header><main>'''+''.join(cards)+'</main></html>'
    (ROOT/'index.html').write_text(doc)
    # A portable visual review booklet, using Matplotlib's PDF backend.
    import textwrap
    with PdfPages(ROOT/'figure_collection.pdf',metadata={'Title':'Oarbots - final v8c figure collection','CreationDate':None}) as pdf:
        for e in entries:
            page=plt.figure(figsize=(11.7,8.3))
            page.text(.065,.95,f'{e["name"][:2]}   {e["title"]}',fontsize=17,weight='bold',va='top')
            page.text(.065,.905,f'{e["role"].upper()} FIGURE  /  {e["inches"][0]:.2f} in wide  /  PDF + SVG + 600 dpi PNG',fontsize=9,color=MUTED)
            a=page.add_axes([.065,.26,.87,.58]);a.imshow(Image.open(PREVIEW/f'{e["name"]}.png'));a.axis('off')
            page.text(.065,.205,textwrap.fill(e['caption'],150),fontsize=9,linespacing=1.5,va='top',color=MUTED)
            page.text(.935,.035,'Frozen experiment evidence | v8c | '+e['name'][:2],ha='right',fontsize=8,color=GRAY)
            pdf.savefig(page);plt.close(page)
    # Contact sheet for quick selection. This is a preview, not a paper export.
    canvas=Image.new('RGB',(1800, ((len(entries)+1)//2)*570),'#edf2f6')
    draw=ImageDraw.Draw(canvas)
    for i,e in enumerate(entries):
        x=(i%2)*900+20;y=(i//2)*570+20
        draw.rounded_rectangle((x,y,x+860,y+530),12,fill='white')
        im=Image.open(PREVIEW/f'{e["name"]}.png').convert('RGB');im.thumbnail((820,445))
        canvas.paste(im,(x+(860-im.width)//2,y+45+(445-im.height)//2))
        draw.text((x+20,y+16),e['name']+'  |  '+e['title'],fill=INK)
    canvas.save(ROOT/'contact_sheet.png')
    # Hash the finished scientific figures, independently of source hashes.
    outputs={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(OUT.iterdir()) if p.is_file()}
    (ROOT/'output_sha256.json').write_text(json.dumps(outputs,indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('figures',nargs='*',help='Optional function names to regenerate')
    args=parser.parse_args()
    for fn in FUNCTIONS:
        if not args.figures or fn.__name__ in args.figures:fn()
    if not args.figures:package()
