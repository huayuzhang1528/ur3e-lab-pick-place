"""Independent forward kinematics computed directly from a URDF file.

This does NOT use the DH table. It walks the URDF joint tree exactly the way
robot_state_publisher / tf2 do: for every joint, T_child = T_parent * T_origin(xyz, rpy)
* Rot(axis, q). It is therefore an independent reference for validating the DH-based
fk() in kinematics.py.
"""

import xml.etree.ElementTree as ET

import numpy as np


def rpy_to_matrix(roll, pitch, yaw):
    """URDF fixed-axis roll-pitch-yaw: R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def axis_angle_matrix(axis, angle):
    """Rodrigues' formula: rotation of `angle` about unit `axis`."""
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * K @ K


def _floats(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, float)


class UrdfModel:
    """Minimal URDF kinematic tree (fixed, revolute and continuous joints)."""

    def __init__(self, path):
        root = ET.parse(path).getroot()
        self.joints = {}          # child link -> joint data
        for j in root.findall('joint'):
            origin = j.find('origin')
            axis = j.find('axis')
            self.joints[j.find('child').get('link')] = {
                'name': j.get('name'),
                'type': j.get('type'),
                'parent': j.find('parent').get('link'),
                'xyz': _floats(origin.get('xyz') if origin is not None else None, [0, 0, 0]),
                'rpy': _floats(origin.get('rpy') if origin is not None else None, [0, 0, 0]),
                'axis': _floats(axis.get('xyz') if axis is not None else None, [1, 0, 0]),
            }

    def _chain_to_root(self, link):
        """Joints from the root down to `link` (root first)."""
        chain = []
        while link in self.joints:
            chain.append(self.joints[link])
            link = self.joints[link]['parent']
        return chain[::-1]

    def link_pose(self, link, joint_values):
        """4x4 pose of `link` in the tree root, for {joint_name: angle}."""
        T = np.eye(4)
        for j in self._chain_to_root(link):
            Tj = np.eye(4)
            Tj[:3, :3] = rpy_to_matrix(*j['rpy'])
            Tj[:3, 3] = j['xyz']
            if j['type'] in ('revolute', 'continuous'):
                R = np.eye(4)
                R[:3, :3] = axis_angle_matrix(j['axis'], joint_values.get(j['name'], 0.0))
                Tj = Tj @ R
            T = T @ Tj
        return T

    def transform(self, frame_from, frame_to, joint_values):
        """Pose of `frame_to` expressed in `frame_from` (like tf2 lookup_transform)."""
        return np.linalg.inv(self.link_pose(frame_from, joint_values)) @ \
            self.link_pose(frame_to, joint_values)
