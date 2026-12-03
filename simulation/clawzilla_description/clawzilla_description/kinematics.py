"""
Forward and inverse kinematics of the Clawzilla arm.

Everything is read from the URDF (joint positions, axes, limits), so this file works for any
arm exported from Acuila Designer.  Only numpy is needed.  Units: metres and radians.

    from clawzilla_description.kinematics import Arm
    arm = Arm("urdf/clawzilla.urdf")
    T = arm.fk(q)                              # 4x4 pose of the tool frame (tool0) in the base frame
    q, ok, info = arm.ik([0.20, 0.0, 0.25])    # position only
    q, ok, info = arm.ik(T_target[:3, 3], T_target[:3, :3])   # position and orientation

The tool frame tool0: z = approach direction (along the jaws), x = direction in which the jaws open.
"""
import json
import math
import pathlib
import xml.etree.ElementTree as ET

import numpy as np


def rpy_to_R(roll, pitch, yaw):
    """URDF convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)"""
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def axis_angle_R(axis, angle):
    """Rodrigues' formula: rotation by `angle` about the unit vector `axis`"""
    x, y, z = axis
    c, s = math.cos(angle), math.sin(angle)
    C = 1.0 - c
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def rotvec_from_R(R):
    """rotation vector (axis * angle) of a rotation matrix"""
    c = (np.trace(R) - 1.0) / 2.0
    c = max(-1.0, min(1.0, c))
    ang = math.acos(c)
    if ang < 1e-9:
        return np.zeros(3)
    if math.pi - ang < 1e-6:                       # half a turn: take the axis from the symmetric part
        A = (R + np.eye(3)) / 2.0
        k = int(np.argmax(np.diag(A)))
        v = A[:, k] / math.sqrt(max(A[k, k], 1e-12))
        return v / np.linalg.norm(v) * ang
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * math.sin(ang))
    return v * ang


def _vec(text, default):
    return np.array([float(v) for v in text.split()]) if text else np.array(default, float)


class Joint:
    def __init__(self, el):
        self.name = el.get("name")
        self.type = el.get("type")
        self.parent = el.find("parent").get("link")
        self.child = el.find("child").get("link")
        o = el.find("origin")
        self.xyz = _vec(o.get("xyz") if o is not None else None, [0, 0, 0])
        rpy = _vec(o.get("rpy") if o is not None else None, [0, 0, 0])
        self.T0 = np.eye(4)
        self.T0[:3, :3] = rpy_to_R(*rpy)
        self.T0[:3, 3] = self.xyz
        a = el.find("axis")
        ax = _vec(a.get("xyz") if a is not None else None, [1, 0, 0])
        self.axis = ax / (np.linalg.norm(ax) or 1.0)
        lim = el.find("limit")
        self.lower, self.upper = -math.pi, math.pi
        if self.type in ("revolute", "prismatic") and lim is not None:
            self.lower, self.upper = float(lim.get("lower", -math.pi)), float(lim.get("upper", math.pi))
        self.movable = self.type in ("revolute", "continuous", "prismatic")


class Arm:
    """kinematic chain from `base` to `tip` (default: base_link -> tool0)"""

    def __init__(self, urdf_path, base="base_link", tip="tool0"):
        root = ET.parse(str(urdf_path)).getroot()
        self.joints_all = [Joint(j) for j in root.findall("joint")]
        by_child = {j.child: j for j in self.joints_all}
        chain, link = [], tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"link '{link}' is not connected to '{base}'")
            chain.append(by_child[link])
            link = by_child[link].parent
        self.chain = chain[::-1]
        self.active = [j for j in self.chain if j.movable]                    # the arm joints
        self.names = [j.name for j in self.active]
        self.n = len(self.active)
        self.lower = np.array([j.lower for j in self.active])
        self.upper = np.array([j.upper for j in self.active])
        on_chain = {j.name for j in self.chain}
        self.gripper_joints = [j for j in self.joints_all if j.movable and j.name not in on_chain]

    # ------------------------------------------------------------------ forward kinematics
    def _walk(self, q):
        """yield (joint, frame before the joint motion, frame after) for every joint of the chain"""
        T, k = np.eye(4), 0
        for j in self.chain:
            T = T @ j.T0
            before = T
            if j.movable:
                M = np.eye(4)
                if j.type == "prismatic":
                    M[:3, 3] = j.axis * q[k]
                else:
                    M[:3, :3] = axis_angle_R(j.axis, q[k])
                T = T @ M
                k += 1
            yield j, before, T

    def fk(self, q):
        """4x4 pose of the tool frame in the base frame"""
        T = np.eye(4)
        for _, _, T in self._walk(np.asarray(q, float)):
            pass
        return T

    def link_frames(self, q):
        """{link name: 4x4 pose} for every link on the chain (what RViz / robot_state_publisher shows)"""
        out = {self.chain[0].parent: np.eye(4)}
        for j, _, after in self._walk(np.asarray(q, float)):
            out[j.child] = after
        return out

    def jacobian(self, q):
        """6 x n geometric Jacobian of the tool frame (rows 0-2 linear velocity, rows 3-5 angular velocity), base frame"""
        q = np.asarray(q, float)
        steps = list(self._walk(q))
        p_tip = steps[-1][2][:3, 3]
        J = np.zeros((6, self.n))
        k = 0
        for j, before, _ in steps:
            if not j.movable:
                continue
            z = before[:3, :3] @ j.axis
            if j.type == "prismatic":
                J[:3, k] = z
            else:
                J[:3, k] = np.cross(z, p_tip - before[:3, 3])
                J[3:, k] = z
            k += 1
        return J

    # ------------------------------------------------------------------ inverse kinematics
    def ik(self, position, rotation=None, q0=None, restarts=12, max_iter=400, tol_pos=1e-4, tol_rot=1e-3,
           damping=0.02, max_step=0.35, seed=0):
        """
        Numerical IK (damped least squares) with joint limits.
          position  : target of the tool frame origin, metres, base frame
          rotation  : 3x3 target orientation of the tool frame, or None for position only
          q0        : starting guess (the solution is the one nearest to it when several exist)
        Returns (q, success, info) with info = {'pos_err': m, 'rot_err': rad, 'iterations': n, 'restarts': k}.
        With fewer than 6 joints only the position (3 values) can be reached: orientation is ignored then.
        """
        position = np.asarray(position, float)
        use_rot = rotation is not None and self.n >= 6
        rng = np.random.default_rng(seed)
        starts = [np.clip(np.zeros(self.n) if q0 is None else np.asarray(q0, float), self.lower, self.upper)]
        starts += [rng.uniform(self.lower, self.upper) for _ in range(restarts)]
        best = None
        for r, q in enumerate(starts):
            q = q.copy()
            for it in range(max_iter):
                T = self.fk(q)
                e_p = position - T[:3, 3]
                e_r = rotvec_from_R(np.asarray(rotation, float) @ T[:3, :3].T) if use_rot else np.zeros(3)
                if np.linalg.norm(e_p) < tol_pos and np.linalg.norm(e_r) < tol_rot:
                    break
                J = self.jacobian(q)
                if use_rot:
                    e, Jt = np.concatenate([e_p, 0.5 * e_r]), np.vstack([J[:3], 0.5 * J[3:]])
                else:
                    e, Jt = e_p, J[:3]
                dq = Jt.T @ np.linalg.solve(Jt @ Jt.T + (damping ** 2) * np.eye(len(e)), e)
                m = np.max(np.abs(dq))
                if m > max_step:
                    dq *= max_step / m
                q = np.clip(q + dq, self.lower, self.upper)
            T = self.fk(q)
            e_p = float(np.linalg.norm(position - T[:3, 3]))
            e_r = float(np.linalg.norm(rotvec_from_R(np.asarray(rotation, float) @ T[:3, :3].T))) if use_rot else 0.0
            ok = e_p < tol_pos * 2 and e_r < tol_rot * 2
            cand = (e_p + 0.1 * e_r, q, ok, {"pos_err": e_p, "rot_err": e_r, "iterations": it + 1, "restarts": r})
            if best is None or cand[0] < best[0]:
                best = cand
            if ok:
                break
        return best[1], best[2], best[3]

    # ------------------------------------------------------------------ gripper
    def gripper(self, opening):
        """joint values of the gripper joints for an opening between 0 (closed) and 1 (open): {joint name: value}"""
        out = {}
        for j in self.gripper_joints:
            lo, hi = j.lower, j.upper
            out[j.name] = hi - opening * (hi - lo) if j.name == "gripper_joint" else lo + opening * (hi - lo)
        return out


def load_info(package_root):
    """robot_info.json written by Acuila Designer: number of joints, home pose, ..."""
    p = pathlib.Path(package_root) / "clawzilla_description" / "robot_info.json"
    return json.loads(p.read_text()) if p.exists() else {}


def circle_targets(center, radius=0.03, steps=120, plane=(1, 0, 0, 0, 1, 0)):
    """points on a circle around `center` (metres), in the plane spanned by the two given vectors"""
    u, v = np.array(plane[:3], float), np.array(plane[3:], float)
    center = np.asarray(center, float)
    return [center + radius * (math.cos(2 * math.pi * k / steps) * u + math.sin(2 * math.pi * k / steps) * v) for k in range(steps)]
