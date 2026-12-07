"""Shared look of the paper figures (IEEE two-column: 3.45 in column, 7.16 in text width). Text >= 6.3 pt at print size."""
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt                       # noqa: E402
import numpy as np                                    # noqa: E402
from matplotlib.colors import LinearSegmentedColormap  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
WORK = Path(os.environ.get('WORK', '/media/taha/ExtermeLinux/claude-1000/-home-taha-ros2-colcon-ws-src-oarbots/figures_work'))
COL, TEXT = 3.45, 7.16
INK, INK2, GRID, BASE = '#1b2127', '#5a646d', '#e4e7ea', '#b9c0c6'
ON, OFF, ABL = '#257de0', '#f47230', '#00b894'        # filter / nominal or off / ablation (validated all-pairs set)
ON_D, OFF_D, ABL_D = '#0f4a96', '#b3430f', '#007d65'  # darker steps for text and lines on their own fills
EST, TWIN, GRASP, OBST, DEPTH = '#257de0', '#f08a24', '#2f9e44', '#b5452c', '#3b4650'
SAFE = '#eaf3fd'
plt.rcParams.update({
    'font.family': 'sans-serif', 'font.sans-serif': ['Liberation Sans', 'Arial', 'DejaVu Sans'], 'font.size': 7.2,
    'mathtext.fontset': 'stixsans', 'axes.labelsize': 7.2, 'axes.titlesize': 7.6, 'xtick.labelsize': 6.6,
    'ytick.labelsize': 6.6, 'legend.fontsize': 6.6, 'axes.linewidth': .6, 'axes.edgecolor': BASE, 'axes.labelcolor': INK,
    'xtick.color': INK2, 'ytick.color': INK2, 'text.color': INK, 'xtick.major.width': .5, 'ytick.major.width': .5,
    'xtick.major.size': 2.2, 'ytick.major.size': 2.2, 'axes.spines.top': False, 'axes.spines.right': False,
    'pdf.fonttype': 42, 'ps.fonttype': 42, 'savefig.facecolor': 'white', 'legend.frameon': False,
    'axes.titlelocation': 'left', 'axes.titleweight': 'bold', 'axes.titlepad': 3.5, 'lines.solid_capstyle': 'round'})

BLUES = LinearSegmentedColormap.from_list('blues', ['#ffffff', '#cce3fd', '#84b9f3', '#338ced', '#1757ac', '#0b2f63'])
ORANGES = LinearSegmentedColormap.from_list('oranges', ['#ffffff', '#fde2d2', '#f9b591', '#f47230', '#b3430f', '#5e2004'])
# perceptually ordered dark-field map for the density figures (dark blue -> blue -> cyan -> cream)
DEEP = LinearSegmentedColormap.from_list('deep', ['#07121f', '#0c2b4d', '#12528c', '#257de0', '#6fc1ef', '#d9f2fb', '#ffffff'])
EMBER = LinearSegmentedColormap.from_list('ember', ['#1a0d07', '#4a1c08', '#8f360d', '#f47230', '#fbb07c', '#fde8d8', '#ffffff'])


def save(fig, name, dpi=600):
    out = ROOT / 'figures'
    out.mkdir(exist_ok=True)
    fig.savefig(out / f'{name}.pdf', dpi=dpi, metadata={'CreationDate': None})
    fig.savefig(out / f'{name}.png', dpi=400)
    plt.close(fig)
    print('wrote', out / f'{name}.pdf')


def tag(ax, letter, text='', x=0., y=1.02, **kw):
    ax.text(x, y, f'({letter})', transform=ax.transAxes, fontsize=7.8, weight='bold', va='bottom', ha='left', **kw)
    if text:
        ax.text(x, y, f'      {text}', transform=ax.transAxes, fontsize=7.4, va='bottom', ha='left', **kw)


def image(fig, rect, array, **kw):
    ax = fig.add_axes(rect)
    ax.imshow(array, interpolation='lanczos', **kw)
    ax.axis('off')
    return ax


def trim(a, pad=6, bg=255, tol=3):
    """Crop a white-background render to its content."""
    m = (np.abs(a.astype(int) - bg) > tol).any(-1)
    r, c = np.flatnonzero(m.any(1)), np.flatnonzero(m.any(0))
    return a[max(r[0] - pad, 0):r[-1] + pad, max(c[0] - pad, 0):c[-1] + pad]


def cluster_bootstrap(num, den, n=20000, seed=0):
    """Ratio of sums over runs (pooled rate) with a run-resampling 95 % interval."""
    num, den = np.asarray(num, float), np.asarray(den, float)
    rng = np.random.default_rng(seed)
    i = rng.integers(0, len(num), (n, len(num)))
    r = num[i].sum(1) / np.maximum(den[i].sum(1), 1e-12)
    return num.sum() / den.sum(), np.percentile(r, [2.5, 97.5])
