"""Loop teleoperasi: stylus Touch -> target TCP -> IK -> perintah sendi, + umpan-balik gaya."""
from __future__ import annotations

import time

import numpy as np

from .kinematics import KinematicChain, make_T

try:  # input keyboard non-blocking (Windows) untuk ubah scale saat jalan
    import msvcrt as _msvcrt
except ImportError:
    _msvcrt = None


def _soft_deadband(v: np.ndarray, db: float) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return np.zeros(3) if n <= db else v * (1.0 - db / n)


class TeleopController:
    def __init__(self, cfg: dict, chain: KinematicChain, robot, haptic, log_hz: float = 5.0):
        self.cfg, self.chain, self.robot, self.haptic = cfg, chain, robot, haptic
        t, h, ik = cfg["teleop"], cfg["haptics"], cfg["ik"]
        self.t, self.h, self.ikc = t, h, ik
        self.M = np.array(t["device_to_robot"], dtype=float)
        if abs(np.linalg.det(self.M) - 1.0) > 1e-6 or not np.allclose(self.M @ self.M.T, np.eye(3), atol=1e-6):
            raise ValueError("teleop.device_to_robot harus matriks rotasi (ortonormal, det=+1)")
        self.dt = 1.0 / t["rate_hz"]
        self.scale_min = float(t.get("scale_min", 0.1))
        self.scale_max = float(t.get("scale_max", 4.0))
        self.scale_step = float(t.get("scale_step", 0.25))
        self.scale = float(np.clip(float(t["scale"]), self.scale_min, self.scale_max))
        self._pending_scale = None
        self.clutch_mask = 1 << (int(t["clutch_button"]) - 1)
        self.vmax = np.radians(t["max_joint_speed_deg_s"])
        self.ws_min, self.ws_max = np.array(t["workspace_min"]), np.array(t["workspace_max"])
        self.reach_c, self.reach_r = np.array(t["reach_center"]), float(t["reach_radius"])
        self.log_period = 1.0 / log_hz

        self.q_cmd = None
        self.engaged = False
        self.latched_stop = False    # butuh clutch dilepas dulu setelah stop pengaman
        self.anchor = None           # (P0_dev_mm, R0_dev, T0_robot)
        self.p_des = None
        self.last_msg = ""

    # ------------------------------------------------------------ util
    def clamp_workspace(self, p: np.ndarray) -> np.ndarray:
        p = np.clip(p, self.ws_min, self.ws_max)
        d = p - self.reach_c
        n = np.linalg.norm(d)
        if n > self.reach_r:
            p = self.reach_c + d * (self.reach_r / n)
            p = np.clip(p, self.ws_min, self.ws_max)
        return p

    def robot_err_to_device_force(self, err_robot_m: np.ndarray, k: float) -> np.ndarray:
        err_dev_mm = self.M.T @ err_robot_m * 1000.0 / self.scale
        return -k * _soft_deadband(err_dev_mm, self.h["deadband_mm"])

    def _sigma(self, q: np.ndarray) -> float:
        """Nilai singular terkecil Jacobian 6x6 (0 = singular)."""
        return float(np.linalg.svd(self.chain.jacobian(q), compute_uv=False).min())

    # ------------------------------------------------------------ scale
    def set_scale(self, value: float):
        """Minta perubahan scale; diterapkan di step() berikutnya tanpa lompatan target."""
        self._pending_scale = float(np.clip(value, self.scale_min, self.scale_max))

    def _apply_pending_scale(self, hs):
        new = self._pending_scale
        if new is None:
            return
        self._pending_scale = None
        if self.engaged and self.anchor is not None and hs is not None:
            # Re-anchor: target sekarang (dengan scale lama) jadi titik awal baru,
            # sehingga robot tidak melompat saat scale berubah di tengah gerakan.
            P0, R0, T0 = self.anchor
            p_now = T0[:3, 3] + self.scale * (self.M @ (hs.position - P0)) / 1000.0
            T0n = T0.copy()
            T0n[:3, 3] = p_now
            self.anchor = (hs.position.copy(), R0, T0n)
        self.scale = new
        self.last_msg = f"scale = {new:.2f}"

    def _poll_keys(self):
        """Keyboard live (Windows): + / - ubah scale, 1 = reset 1:1."""
        if _msvcrt is None:
            return
        while _msvcrt.kbhit():
            ch = _msvcrt.getwch()
            base = self._pending_scale if self._pending_scale is not None else self.scale
            if ch in "+=":
                self.set_scale(round(base + self.scale_step, 3))
            elif ch in "-_":
                self.set_scale(round(base - self.scale_step, 3))
            elif ch == "1":
                self.set_scale(1.0)

    def _disengage(self, reason: str = ""):
        self.engaged = False
        self.anchor = None
        self.haptic.set_force((0, 0, 0))
        self.robot.hold()
        if reason:
            self.last_msg = reason

    # ------------------------------------------------------------ loop
    def step(self):
        hs = self.haptic.read()
        now = time.perf_counter()
        q_meas = self.robot.get_joints()
        self._apply_pending_scale(hs)

        if hs is None or now - hs.t > self.t["haptic_timeout_s"]:
            self._disengage("data haptic basi/tidak ada")
            return
        if q_meas is None:
            self._disengage("status robot basi/tidak ada")
            self.latched_stop = True
            return
        if self.q_cmd is None:
            self.q_cmd = q_meas.copy()

        pressed = bool(hs.buttons & self.clutch_mask)
        if not pressed:
            self.latched_stop = False
            if self.engaged:
                self._disengage("clutch dilepas")
            if self.t["stop_on_release"] or self.robot.name == "real":
                self.q_cmd = q_meas.copy()
            self.robot.hold()
            self.haptic.set_force((0, 0, 0))
            return
        if self.latched_stop:
            self.haptic.set_force((0, 0, 0))
            return

        # --- mulai engage: jangkarkan pose stylus & pose robot sekarang
        if not self.engaged:
            if self.robot.name == "real":
                self.q_cmd = q_meas.copy()
            sig = self._sigma(self.q_cmd)
            if sig < self.t.get("engage_min_singular_value", 0.02):
                self.last_msg = (f"TOLAK: pose dekat singularitas (sigma={sig:.3f}). "
                                 "Pindahkan robot ke pose kerja dulu.")
                self.latched_stop = True
                self.robot.hold()
                return
            self.anchor = (hs.position.copy(), hs.rotation.copy(), self.chain.fk(self.q_cmd))
            self.engaged = True
            self.last_msg = "engaged"

        P0, R0, T0 = self.anchor
        self.p_des = T0[:3, 3] + self.scale * (self.M @ (hs.position - P0)) / 1000.0
        if self.t["map_orientation"]:
            dR = self.M @ (hs.rotation @ R0.T) @ self.M.T
            R_des = dR @ T0[:3, :3]
        else:
            R_des = T0[:3, :3]
        p_goal = self.clamp_workspace(self.p_des)

        ik = self.ikc
        q_sol, ok, ep, er = self.chain.ik(make_T(R_des, p_goal), self.q_cmd, ik["max_iters"], ik["damping"],
                                          ik["pos_tol"], ik["rot_tol"], ik["rot_weight"])
        if ok or er < np.radians(ik["max_rot_error_deg"]):
            dq = np.clip(q_sol - self.q_cmd, -self.vmax * self.dt, self.vmax * self.dt)
            q_new = np.clip(self.q_cmd + dq, self.chain.lower, self.chain.upper)
            # Pengaman singularitas: tahan langkah yang makin mendekati singularitas;
            # langkah yang menjauhinya tetap boleh (agar bisa keluar dari zona itu).
            sig_min = self.t.get("min_singular_value", 0.05)
            sig_new = self._sigma(q_new)
            if sig_new < sig_min and sig_new < self._sigma(self.q_cmd):
                self.last_msg = f"batas singularitas (sigma={sig_new:.3f}) - ditahan"
            else:
                self.q_cmd = q_new
                if not ok:
                    self.last_msg = f"batas jangkauan (sisa {ep * 1000:.0f} mm)"
                elif self.last_msg.startswith("batas"):
                    self.last_msg = "engaged"
        else:
            self.last_msg = f"IK: orientasi tak tercapai ({np.degrees(er):.1f} deg) - ditahan"

        # --- pengaman: perintah terlalu jauh dari posisi terukur
        track_err = np.degrees(np.abs(self.q_cmd - q_meas)).max()
        if track_err > self.t["max_tracking_error_deg"] and not getattr(self.robot, "dry_run", False):
            self._disengage(f"STOP: tracking error {track_err:.1f} deg > batas. Lepas & tekan clutch lagi.")
            self.latched_stop = True
            self.q_cmd = q_meas.copy()
            return

        self.robot.command(self.q_cmd)
        self.robot.show_target(p_goal, True)

        # --- umpan-balik gaya
        p_cmd = self.chain.fk(self.q_cmd)[:3, 3]
        f = self.robot_err_to_device_force(self.p_des - p_cmd, self.h["k_constraint"])
        if self.h["k_track"] > 0:
            p_meas = self.chain.fk(q_meas)[:3, 3]
            f += self.robot_err_to_device_force(p_cmd - p_meas, self.h["k_track"])
        self.haptic.set_force(f)
        n = float(np.linalg.norm(f))
        self._force = f if n <= self.h["max_force_n"] else f * (self.h["max_force_n"] / n)  # utk log

    def run(self, duration: float | None = None):
        t_start = time.perf_counter()
        nxt, last_log = t_start, 0.0
        self._force = np.zeros(3)
        print(f"[teleop] scale = {self.scale:.2f} (1.0 = 1:1)"
              + ("  | keyboard: [+]/[-] ubah scale, [1] reset 1:1" if _msvcrt else ""))
        try:
            while duration is None or time.perf_counter() - t_start < duration:
                self._poll_keys()
                self.step()
                now = time.perf_counter()
                if now - last_log > self.log_period:
                    last_log = now
                    self._log()
                nxt += self.dt
                time.sleep(max(0.0, nxt - time.perf_counter()))
                if time.perf_counter() - nxt > 0.5:   # tertinggal jauh -> reset jadwal
                    nxt = time.perf_counter()
        except KeyboardInterrupt:
            print("\n[teleop] Ctrl+C")
        finally:
            self._disengage()
            print()

    def _log(self):
        if self.q_cmd is None:
            print(f"\r[teleop] menunggu... {self.last_msg:60s}", end="", flush=True)
            return
        p = self.chain.fk(self.q_cmd)[:3, 3]
        jog = getattr(self.robot, "last_jog", None)
        jog_s = f" jog%={np.round(jog, 1).tolist()}" if jog is not None else ""
        print(f"\r[{'ENG' if self.engaged else '---'}] s={self.scale:.2f} TCP=({p[0]:+.3f},{p[1]:+.3f},{p[2]:+.3f}) m "
              f"q={np.round(np.degrees(self.q_cmd), 1).tolist()} F={np.linalg.norm(getattr(self, '_force', 0)):.2f}N"
              f"{jog_s} | {self.last_msg[:50]:50s}", end="", flush=True)
