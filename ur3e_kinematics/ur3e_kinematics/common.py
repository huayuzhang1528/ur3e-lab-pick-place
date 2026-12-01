"""Shared helpers for the Part A scripts: file locations and plot style."""

import argparse
from pathlib import Path

import matplotlib

matplotlib.use('Agg')                    # write PNG files, no window needed
import matplotlib.pyplot as plt          # noqa: E402

# Categorical colours (fixed order) and text inks for all report figures.
BLUE, ORANGE, AQUA, YELLOW, MAGENTA = '#2a78d6', '#eb6834', '#1baf7a', '#eda100', '#e87ba4'
SERIES = [BLUE, ORANGE, AQUA, YELLOW, MAGENTA]
INK, INK2, GRID = '#0b0b0b', '#52514e', '#e4e3df'


def urdf_path():
    """Reference URDF: installed share/ copy if available, else the source tree copy."""
    name = 'ur3e_enme480_gazebo.urdf'
    try:
        from ament_index_python.packages import get_package_share_directory
        p = Path(get_package_share_directory('ur3e_kinematics')) / 'data' / name
        if p.exists():
            return p
    except Exception:                    # not built / no ROS sourced
        pass
    return Path(__file__).resolve().parents[1] / 'data' / name


def parse_out_dir(description):
    """Common --out argument (default docs/part_a); creates figures/ and data/."""
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument('--out', default='docs/part_a',
                        help='output folder for figures/ and data/ (default: docs/part_a)')
    args, _ = parser.parse_known_args()
    out = Path(args.out)
    (out / 'figures').mkdir(parents=True, exist_ok=True)
    (out / 'data').mkdir(parents=True, exist_ok=True)
    return out


def style():
    """Recessive axes and grid, readable fonts, for print-quality report figures."""
    plt.rcParams.update({
        'figure.dpi': 110, 'savefig.dpi': 200, 'savefig.bbox': 'tight',
        'font.size': 10, 'axes.titlesize': 11, 'axes.labelsize': 10,
        'axes.edgecolor': INK2, 'axes.labelcolor': INK, 'axes.titlecolor': INK,
        'xtick.color': INK2, 'ytick.color': INK2,
        'axes.grid': True, 'grid.color': GRID, 'grid.linewidth': 0.8,
        'axes.spines.top': False, 'axes.spines.right': False,
        'legend.frameon': False, 'lines.linewidth': 2.0,
    })
