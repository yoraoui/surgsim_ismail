"""Modèle géométrique du bras esclave à RCM (sans dépendance ROS : testable seul).

Convention (cohérente avec psm.urdf.xacro) :
    q1 = outer_yaw   (rotation autour de X au RCM)
    q2 = outer_pitch (rotation autour de Y, dans le repère tourné)
    q3 = insertion   (translation le long de -Z de l'instrument)
    q4 = tool_roll   (rotation autour de l'axe de l'instrument)
    q5 = wrist_pitch (rotation du poignet autour de Y)

Direction de l'instrument : d = Rx(q1) Ry(q2) [0, 0, -1]
                              = [-sin q2, cos q2 sin q1, -cos q2 cos q1]
Centre du poignet         : p_w = p_rcm + q3 d
Extrémité des mâchoires   : p_t = p_w + Rx(q1) Ry(q2) Rz(q4) Ry(q5) [0, 0, -L_tip]
"""
from dataclasses import dataclass, field

import numpy as np

JOINT_NAMES = ['outer_yaw', 'outer_pitch', 'insertion', 'tool_roll', 'wrist_pitch',
               'jaw_left', 'jaw_right']


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


@dataclass
class RcmArm:
    rcm: np.ndarray = field(default_factory=lambda: np.array([0.0, 0.0, 0.95]))
    tip_length: float = 0.030          # poignet (10 mm) + mâchoires (20 mm)
    q_min: np.ndarray = field(default_factory=lambda: np.array([-0.8, -0.8, 0.02]))
    q_max: np.ndarray = field(default_factory=lambda: np.array([0.8, 0.8, 0.25]))

    # ---------------- modèle géométrique direct ----------------
    @staticmethod
    def shaft_direction(q1, q2):
        return np.array([-np.sin(q2), np.cos(q2) * np.sin(q1), -np.cos(q2) * np.cos(q1)])

    def wrist_position(self, q):
        return self.rcm + q[2] * self.shaft_direction(q[0], q[1])

    def tool_rotation(self, q):
        R = rot_x(q[0]) @ rot_y(q[1])
        if len(q) > 3:
            R = R @ rot_z(q[3])
        if len(q) > 4:
            R = R @ rot_y(q[4])
        return R

    def tip_position(self, q):
        return self.wrist_position(q) + self.tool_rotation(q) @ np.array([0.0, 0.0, -self.tip_length])

    # ---------------- modèle géométrique inverse ----------------
    def inverse(self, p_wrist):
        """Position désirée du poignet -> (q1, q2, q3) sans saturation."""
        r = np.asarray(p_wrist, dtype=float) - self.rcm
        q3 = float(np.linalg.norm(r))
        if q3 < 1e-9:
            return np.array([0.0, 0.0, 0.0])
        d = r / q3
        q2 = float(np.arcsin(np.clip(-d[0], -1.0, 1.0)))
        q1 = float(np.arctan2(d[1], -d[2]))
        return np.array([q1, q2, q3])

    def inverse_clamped(self, p_wrist):
        """MGI + respect des butées articulaires.

        Retourne (q, p_atteignable, saturé) : p_atteignable est la position
        réellement commandable, utile pour générer un "guide virtuel" haptique.
        """
        q = self.inverse(p_wrist)
        q_sat = np.clip(q, self.q_min, self.q_max)
        p_ok = self.wrist_position(q_sat)
        return q_sat, p_ok, bool(np.any(np.abs(q_sat - q) > 1e-9))

    def jacobian(self, q, eps=1e-6):
        """Jacobienne numérique 3x3 du poignet (pour étude de manipulabilité)."""
        J = np.zeros((3, 3))
        p0 = self.wrist_position(q)
        for k in range(3):
            dq = np.array(q[:3], dtype=float)
            dq[k] += eps
            J[:, k] = (self.wrist_position(dq) - p0) / eps
        return J
