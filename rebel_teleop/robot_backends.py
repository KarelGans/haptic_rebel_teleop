"""Backend robot: simulasi (kinematik / PyBullet) dan robot asli via CRI."""
from __future__ import annotations

import time

import numpy as np

from .config import resolved_urdf
from .cri_client import CriClient
from .kinematics import KinematicChain


class SimRobot:
    """Robot ideal: posisi terukur = posisi perintah. Visualisasi PyBullet opsional."""

    name = "sim"

    def __init__(self, cfg: dict, chain: KinematicChain, gui: bool = False):
        self.chain = chain
        self.q = np.radians(np.array(cfg["robot"]["home_deg"], dtype=float))
        self.p = None
        self._marker = None
        if gui:
            import pybullet as p
            self.p = p
            p.connect(p.GUI)
            p.configureDebugVisualizer(p.COV_ENABLE_GUI, 0)
            p.resetDebugVisualizerCamera(1.6, 45, -25, [0.2, 0, 0.4])
            self.body = p.loadURDF(str(resolved_urdf(cfg)), useFixedBase=True,
                                   flags=p.URDF_USE_MATERIAL_COLORS_FROM_MTL)
            name_to_idx = {p.getJointInfo(self.body, i)[1].decode(): i for i in range(p.getNumJoints(self.body))}
            self.idx = [name_to_idx[n] for n in chain.joint_names]
            self._draw_grid()
            self._apply()

    def start(self):
        return self

    def get_joints(self):
        return self.q.copy()

    def command(self, q_target):
        self.q = np.asarray(q_target, dtype=float).copy()
        self._apply()

    def hold(self):
        pass

    def show_target(self, pos, engaged: bool):
        if self.p is None:
            return
        p = self.p
        color = [0.1, 0.9, 0.2] if engaged else [0.9, 0.6, 0.1]
        if self._marker is None:
            vs = p.createVisualShape(p.GEOM_SPHERE, radius=0.015, rgbaColor=color + [0.8])
            self._marker = p.createMultiBody(0, baseVisualShapeIndex=vs, basePosition=list(pos))
        else:
            p.resetBasePositionAndOrientation(self._marker, list(pos), [0, 0, 0, 1])
            p.changeVisualShape(self._marker, -1, rgbaColor=color + [0.8])

    def close(self):
        if self.p is not None and self.p.isConnected():
            self.p.disconnect()

    def _apply(self):
        if self.p is None:
            return
        for k, i in enumerate(self.idx):
            self.p.resetJointState(self.body, i, float(self.q[k]))

    def _draw_grid(self):
        p = self.p
        for v in np.arange(-0.6, 0.61, 0.1):
            p.addUserDebugLine([v, -0.6, 0], [v, 0.6, 0], [0.7, 0.7, 0.7])
            p.addUserDebugLine([-0.6, v, 0], [0.6, v, 0], [0.7, 0.7, 0.7])
        for axis, c in ((0, [1, 0, 0]), (1, [0, 1, 0]), (2, [0, 0, 1])):
            e = [0, 0, 0]; e[axis] = 0.2
            p.addUserDebugLine([0, 0, 0], e, c, 3)


class CriRobot:
    """igus ReBeL asli. Perintah posisi sendi -> kontrol-P -> ALIVEJOG (% kecepatan) mode joint."""

    name = "real"

    def __init__(self, cfg: dict, chain: KinematicChain, enable_motion: bool = False, verbose: bool = False):
        c = cfg["cri"]
        self.c = c
        self.chain = chain
        self.enable_motion = enable_motion
        self.dry_run = not enable_motion
        self.client = CriClient(c["ip"], c["port"], c["alive_rate_hz"], verbose=verbose)
        self.sign = np.array(c["joint_sign"], dtype=float)
        self.offset = np.radians(np.array(c["joint_offset_deg"], dtype=float))
        self.last_jog = np.zeros(6)

    def start(self):
        print(f"[cri] Menghubungkan ke {self.c['ip']}:{self.c['port']} ...")
        self.client.connect()
        st = self.client.wait_status(3.0)
        if st is None or st.joints_current_deg is None:
            raise RuntimeError("Tidak menerima STATUS/POSJOINTCURRENT dari robot. "
                               "Cek IP, kabel, dan apakah iRC/CPRog lain sedang memegang koneksi.")
        if self.enable_motion:
            err = (st.field("ERROR") or ["?"])[0]
            if err != "NoError":
                print(f"[cri] ERROR={err} -> Reset + Enable motor")
                for cmd in ("Reset", "Enable"):
                    self.client.cmd(cmd)
                    time.sleep(0.5)
            else:
                print("[cri] Motor sudah aktif (NoError) - tanpa Reset")
            self.client.cmd("MotionTypeJoint")
            time.sleep(0.3)
            if self.c.get("set_override", False):
                self.client.cmd(f"Override {float(self.c['override_percent']):.1f}")
        else:
            print("[cri] DRY-RUN: gerak dimatikan (jog selalu 0). Tambah --enable-motion untuk menggerakkan robot.")
        return self

    def get_joints(self):
        st = self.client.status
        if st is None or time.time() - st.t > self.c["status_timeout_s"] or not self.client.connected:
            return None
        deg = st.joints_current_deg
        if deg is None:
            return None
        return self.sign * np.radians(deg) + self.offset

    def command(self, q_target):
        q = self.get_joints()
        if q is None:
            self.hold()
            return
        err_deg = np.degrees(np.asarray(q_target) - q)
        err_deg[np.abs(err_deg) < self.c["position_deadband_deg"]] = 0.0
        vel_deg_s = self.c["kp"] * err_deg                       # frame URDF
        vel_cri = vel_deg_s * self.sign                          # kembali ke frame CRI
        jog = 100.0 * vel_cri / self.c["jog_deg_s_at_100pct"]
        jog = np.clip(jog, -self.c["max_jog_percent"], self.c["max_jog_percent"])
        self.last_jog = jog
        self.client.set_jog(jog if self.enable_motion else np.zeros(6))

    def hold(self):
        self.last_jog = np.zeros(6)
        self.client.set_jog(np.zeros(6))

    def show_target(self, pos, engaged):
        pass

    def close(self):
        self.hold()
        self.client.close()
