"""Kinematika rantai serial dari URDF: FK, Jacobian geometris, IK damped-least-squares."""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

import numpy as np


# ----------------------------------------------------------------- rotasi
def rot_x(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a: float) -> np.ndarray:
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def rpy_to_matrix(rpy) -> np.ndarray:
    """Konvensi URDF: fixed-axis XYZ  ->  R = Rz(yaw) Ry(pitch) Rx(roll)."""
    r, p, y = rpy
    return rot_z(y) @ rot_y(p) @ rot_x(r)


def axis_angle_to_matrix(axis, angle: float) -> np.ndarray:
    k = np.asarray(axis, dtype=float)
    k = k / np.linalg.norm(k)
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(angle) * K + (1 - math.cos(angle)) * (K @ K)


def matrix_to_rotvec(R: np.ndarray) -> np.ndarray:
    """Log map SO(3) -> vektor rotasi (axis * angle)."""
    cos_a = np.clip((np.trace(R) - 1.0) * 0.5, -1.0, 1.0)
    angle = math.acos(cos_a)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    if angle < 1e-7:
        return 0.5 * v
    if math.pi - angle < 1e-5:
        # dekat 180 deg: ambil sumbu dari diagonal (R + I)/2
        B = (R + np.eye(3)) * 0.5
        i = int(np.argmax(np.diag(B)))
        axis = B[:, i] / math.sqrt(max(B[i, i], 1e-12))
        return axis / np.linalg.norm(axis) * angle
    return v * (angle / (2.0 * math.sin(angle)))


def make_T(R=None, p=None) -> np.ndarray:
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if p is not None:
        T[:3, 3] = p
    return T


# ----------------------------------------------------------------- rantai
@dataclass
class JointSpec:
    name: str
    type: str
    parent: str
    child: str
    origin: np.ndarray  # 4x4
    axis: np.ndarray
    lower: float
    upper: float

    @property
    def actuated(self) -> bool:
        return self.type in ("revolute", "continuous")


class KinematicChain:
    def __init__(self, joints: list[JointSpec], tcp: np.ndarray | None = None):
        self.joints = joints
        self.tcp = np.eye(4) if tcp is None else tcp
        act = [j for j in joints if j.actuated]
        self.joint_names = [j.name for j in act]
        self.n = len(act)
        self.lower = np.array([j.lower for j in act])
        self.upper = np.array([j.upper for j in act])

    # ------------------------------------------------------------ loader
    @classmethod
    def from_urdf(cls, path: str | Path, base: str, tip: str,
                  tcp_xyz=(0, 0, 0), tcp_rpy=(0, 0, 0)) -> "KinematicChain":
        root = ET.parse(path).getroot()
        by_child: dict[str, JointSpec] = {}
        for j in root.findall("joint"):
            o = j.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            a = j.find("axis")
            axis = np.array([float(v) for v in (a.get("xyz", "1 0 0") if a is not None else "1 0 0").split()])
            lim = j.find("limit")
            lo = float(lim.get("lower", -math.pi)) if lim is not None else -math.pi
            hi = float(lim.get("upper", math.pi)) if lim is not None else math.pi
            if j.get("type") == "continuous":
                lo, hi = -math.inf, math.inf
            spec = JointSpec(j.get("name"), j.get("type"), j.find("parent").get("link"),
                             j.find("child").get("link"), make_T(rpy_to_matrix(rpy), xyz), axis, lo, hi)
            by_child[spec.child] = spec

        chain: list[JointSpec] = []
        link = tip
        while link != base:
            if link not in by_child:
                raise ValueError(f"Tidak ada rantai dari '{base}' ke '{tip}' (putus di '{link}')")
            chain.append(by_child[link])
            link = by_child[link].parent
        chain.reverse()
        tcp = make_T(rpy_to_matrix(tcp_rpy), tcp_xyz)
        return cls(chain, tcp)

    @classmethod
    def from_config(cls, cfg: dict) -> "KinematicChain":
        from .config import urdf_path
        r = cfg["robot"]
        chain = cls.from_urdf(urdf_path(cfg), r["base_link"], r["tip_link"],
                              r.get("tcp_offset_xyz", (0, 0, 0)), r.get("tcp_offset_rpy", (0, 0, 0)))
        if "joint_limits_deg" in r:
            lim = np.radians(np.array(r["joint_limits_deg"], dtype=float))
            chain.lower, chain.upper = lim[:, 0], lim[:, 1]
        return chain

    # ------------------------------------------------------------ FK
    def _walk(self, q):
        T = np.eye(4)
        origins, axes = [], []
        k = 0
        for j in self.joints:
            T = T @ j.origin
            if j.actuated:
                z = T[:3, :3] @ j.axis
                origins.append(T[:3, 3].copy())
                axes.append(z)
                T = T @ make_T(axis_angle_to_matrix(j.axis, q[k]))
                k += 1
        return T @ self.tcp, origins, axes

    def fk(self, q) -> np.ndarray:
        return self._walk(np.asarray(q, dtype=float))[0]

    def jacobian(self, q) -> np.ndarray:
        T, origins, axes = self._walk(np.asarray(q, dtype=float))
        p = T[:3, 3]
        J = np.zeros((6, self.n))
        for i, (o, z) in enumerate(zip(origins, axes)):
            J[:3, i] = np.cross(z, p - o)
            J[3:, i] = z
        return J

    # ------------------------------------------------------------ IK
    def ik(self, T_des: np.ndarray, q0, max_iters=40, damping=0.04,
           pos_tol=1e-4, rot_tol=2e-3, rot_weight=0.4, max_step=0.25):
        """Damped least squares. Return (q, ok, pos_err, rot_err)."""
        q = np.clip(np.asarray(q0, dtype=float).copy(), self.lower, self.upper)
        p_des, R_des = T_des[:3, 3], T_des[:3, :3]
        w = np.array([1, 1, 1, rot_weight, rot_weight, rot_weight])
        best = (q.copy(), math.inf, math.inf)
        lam2 = damping ** 2
        for _ in range(max_iters):
            T = self.fk(q)
            e_p = p_des - T[:3, 3]
            e_r = matrix_to_rotvec(R_des @ T[:3, :3].T)
            ep, er = float(np.linalg.norm(e_p)), float(np.linalg.norm(e_r))
            if ep + rot_weight * er < best[1] + rot_weight * best[2]:
                best = (q.copy(), ep, er)
            if ep < pos_tol and er < rot_tol:
                return q, True, ep, er
            J = self.jacobian(q) * w[:, None]
            e = np.concatenate([e_p, e_r]) * w
            dq = J.T @ np.linalg.solve(J @ J.T + lam2 * np.eye(6), e)
            nrm = np.linalg.norm(dq)
            if nrm > max_step:
                dq *= max_step / nrm
            q = np.clip(q + dq, self.lower, self.upper)
        q, ep, er = best
        return q, (ep < pos_tol * 10 and er < rot_tol * 10), ep, er
