"""Grasp and waypoint poses for one pick-and-place cycle (no ROS, NumPy only).

Every pose is a 4x4 transform of the gripper TCP in the robot frame `base`, with the tool
z-axis pointing straight down. Only the yaw about the vertical changes.

Yaw convention: the Hand-E fingers move along the tool x-axis (robotiq_hande_left_finger_joint
axis), so `yaw` is the direction, in base, along which the fingers close. To close across an
instrument whose long axis points at angle a, use yaw = a + 90 (finger_yaw_offset).
"""

from collections import OrderedDict
from pathlib import Path

import numpy as np
import yaml

WAYPOINT_NAMES = ['pregrasp', 'grasp', 'lift', 'preplace', 'place', 'retreat']


def load_config(path=None):
    """Read the task YAML. Without a path, the package's config/pick_place.yaml."""
    if path is None:
        path = Path(__file__).resolve().parents[1] / 'config' / 'pick_place.yaml'
        if not path.exists():
            from ament_index_python.packages import get_package_share_directory
            path = Path(get_package_share_directory('ur3e_pick_place')) / 'config' / 'pick_place.yaml'
    with open(path) as f:
        return yaml.safe_load(f)


def normalize_yaw(yaw_deg):
    """A parallel gripper is symmetric under 180 deg: use the equivalent yaw in [-90, 90)."""
    return (yaw_deg + 90.0) % 180.0 - 90.0


def top_down(x, y, z, yaw_deg):
    """TCP pose at (x, y, z) in base: tool z down, tool x (finger motion) at yaw_deg."""
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    T = np.eye(4)
    T[:3, :3] = [[c, s, 0.0], [s, -c, 0.0], [0.0, 0.0, -1.0]]   # columns x, y = z * x, z
    T[:3, 3] = [x, y, z]
    return T


def waypoints(cfg, flip_pick=False, flip_place=False):
    """Ordered {name: 4x4 TCP pose} for pregrasp, grasp, lift, preplace, place, retreat.

    The parallel fingers grasp the same way at yaw and yaw + 180 deg; flip_pick / flip_place
    choose the second one (the planner picks whichever turns the wrist less).
    """
    z0 = cfg['table_z']
    off = cfg['finger_yaw_offset']
    obj, tray = cfg['instrument'], cfg['place']
    yaw_pick = normalize_yaw(obj['yaw'] + off) + (180.0 if flip_pick else 0.0)
    yaw_place = normalize_yaw(tray['yaw'] + off) + (180.0 if flip_place else 0.0)
    z_grasp = z0 + cfg['grasp_height']
    z_release = z0 + cfg['release_height']
    z_transit = z0 + cfg['transit_height']
    return OrderedDict([
        ('pregrasp', top_down(obj['x'], obj['y'], z_grasp + cfg['pregrasp_offset'], yaw_pick)),
        ('grasp', top_down(obj['x'], obj['y'], z_grasp, yaw_pick)),
        ('lift', top_down(obj['x'], obj['y'], z_transit, yaw_pick)),
        ('preplace', top_down(tray['x'], tray['y'], z_transit, yaw_place)),
        ('place', top_down(tray['x'], tray['y'], z_release, yaw_place)),
        ('retreat', top_down(tray['x'], tray['y'], z_transit, yaw_place)),
    ])
