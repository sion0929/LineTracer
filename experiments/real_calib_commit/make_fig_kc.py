#!/usr/bin/env python3
"""fig_kc_runtime.png: runtime-path T2 seam grid and lateral seam spacing, 12-04 vs 12-05.

Values are the medians from experiments/real_calib_commit/runtime_measure.py (real bag replay,
runtime pitch and vision path).  The transverse T2 is the runtime BEV 20 cm seam grid; the
lateral spacing is the KS3 raw-image vertical-seam detector at the runtime camera pitch.
No camera frames, no local paths, no metadata in the PNG.
"""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

OUT = Path(__file__).resolve().parent / 'fig_kc_runtime.png'

TRANS_EDGES = [0.4, 0.6, 0.8, 1.0, 1.2]
TRANS_A = [19.0, 19.0, 19.5, 19.0]
TRANS_NEW = [20.5, 20.0, 20.5, 20.5]
LAT_EDGES = [0.4, 0.6, 0.8, 1.0, 1.1]
LAT_A = [18.99, 19.43, 18.89, 19.00]
LAT_NEW = [19.28, 20.40, 20.41, 20.27]


def panel(ax, edges, old, new, title, xlabel):
    x = np.arange(len(old))
    ax.axhspan(19.5, 20.5, color='0.85', zorder=0, label='20.0 +-0.5 cm')
    ax.axhline(20.0, color='0.35', lw=1.0, ls='--', zorder=1, label='20 cm')
    ax.plot(x, old, 'o-', color='#b05050', lw=1.6, ms=5, label='12-04 (A)')
    ax.plot(x, new, 's-', color='#3050a0', lw=1.8, ms=5, label='12-05 (new default)')
    for xi, v in zip(x, old):
        ax.annotate(f'{v:.2f}', (xi, v), textcoords='offset points', xytext=(0, -13),
                    ha='center', fontsize=7, color='#b05050')
    for xi, v in zip(x, new):
        ax.annotate(f'{v:.2f}', (xi, v), textcoords='offset points', xytext=(0, 7),
                    ha='center', fontsize=7, color='#3050a0')
    ax.set_xticks(x)
    ax.set_xticklabels([f'{a:.1f}-{b:.1f}' for a, b in zip(edges[:-1], edges[1:])], fontsize=8)
    ax.set_xlabel(xlabel, fontsize=9)
    ax.set_ylabel('spacing [cm]', fontsize=9)
    ax.set_title(title, fontsize=10)
    ax.set_ylim(18.0, 21.5)
    ax.grid(True, axis='y', color='0.9')
    ax.tick_params(labelsize=8)
    ax.legend(fontsize=7, loc='lower right')


def main():
    fig, axes = plt.subplots(1, 2, figsize=(9.0, 3.6))
    panel(axes[0], TRANS_EDGES, TRANS_A, TRANS_NEW,
          'Transverse 20 cm seam grid (runtime BEV)', 'forward distance [m]')
    panel(axes[1], LAT_EDGES, LAT_A, LAT_NEW,
          'Lateral seam spacing (raw image, runtime pitch)', 'forward distance [m]')
    fig.suptitle('Real-bag replay: 12-04 vs 12-05 camera calibration', fontsize=10)
    fig.tight_layout()
    fig.savefig(OUT, dpi=130)
    plt.close(fig)
    im = Image.open(OUT)
    im.save(OUT, format='PNG')       # re-save without PNG text chunks
    print(OUT, OUT.stat().st_size)


if __name__ == '__main__':
    main()
