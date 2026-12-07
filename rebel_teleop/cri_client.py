"""Klien protokol CRI (igus Robot Control / iRC) via TCP, port 3920.

Format pesan:  CRISTART <counter> <TYPE> <isi...> CRIEND
  - Klien -> robot : ALIVEJOG A1..A6 E1..E3  (jog % kecepatan, wajib kontinu ~20 Hz = watchdog)
                     CMD Reset | CMD Enable | CMD Disable | CMD MotionTypeJoint | CMD Override <n> ...
  - Robot -> klien : STATUS ... POSJOINTCURRENT j1..j6 e1..e3 ... POSCARTROBOT x y z a b c ...
                     CMDACK / CMDERROR / MESSAGE / RUNSTATE / ...

CATATAN: nama kata kunci mengikuti dokumentasi CRI igus. Verifikasi dulu dengan
`tools/test_robot_connection.py --raw` pada firmware Anda sebelum mengaktifkan gerak.
"""
from __future__ import annotations

import re
import socket
import threading
import time
from collections import deque
from dataclasses import dataclass, field

_MSG_RE = re.compile(rb"CRISTART\s+(\d+)\s+(\w+)\s*(.*?)\s*CRIEND", re.S)


@dataclass
class CriStatus:
    t: float
    raw: str
    tokens: list[str] = field(default_factory=list)

    def values(self, key: str, n: int) -> list[float] | None:
        try:
            i = self.tokens.index(key)
            return [float(v) for v in self.tokens[i + 1:i + 1 + n]]
        except (ValueError, IndexError):
            return None

    def field(self, key: str, n: int = 1) -> list[str] | None:
        try:
            i = self.tokens.index(key)
            return self.tokens[i + 1:i + 1 + n]
        except ValueError:
            return None

    @property
    def joints_current_deg(self):
        return self.values("POSJOINTCURRENT", 6)

    @property
    def joints_setpoint_deg(self):
        return self.values("POSJOINTSETPOINT", 6)

    @property
    def cart_robot(self):
        """x y z (mm), a b c (deg) menurut controller."""
        return self.values("POSCARTROBOT", 6)


class CriClient:
    def __init__(self, ip: str = "192.168.3.11", port: int = 3920, alive_rate_hz: float = 20.0,
                 verbose: bool = False):
        self.ip, self.port = ip, port
        self.period = 1.0 / alive_rate_hz
        self.verbose = verbose
        self.sock: socket.socket | None = None
        self._send_lock = threading.Lock()
        self._counter = 0
        self._jog = [0.0] * 9
        self._running = False
        self.status: CriStatus | None = None
        self.messages: deque[str] = deque(maxlen=200)
        self.raw_log: deque[str] = deque(maxlen=50)
        self._threads: list[threading.Thread] = []

    # -------------------------------------------------------------- koneksi
    def connect(self, timeout: float = 3.0, attempts: int = 3):
        for i in range(attempts):
            try:
                self.sock = socket.create_connection((self.ip, self.port), timeout=timeout)
                break
            except OSError as e:
                if i == attempts - 1:
                    raise ConnectionError(f"Gagal konek ke {self.ip}:{self.port} setelah {attempts}x: {e}") from e
                print(f"[cri] koneksi gagal ({e}), coba lagi...")
                time.sleep(1.0)
        self.sock.settimeout(0.5)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._running = True
        for fn in (self._recv_loop, self._alive_loop):
            th = threading.Thread(target=fn, daemon=True)
            th.start()
            self._threads.append(th)
        return self

    def close(self):
        if not self.sock:
            return
        self.set_jog([0.0] * 6)
        try:
            for _ in range(3):
                self._send_alive()
                time.sleep(self.period)
        except OSError:
            pass
        self._running = False
        for th in self._threads:
            th.join(timeout=1.0)
        try:
            self.sock.close()
        finally:
            self.sock = None

    def wait_status(self, timeout: float = 3.0) -> CriStatus | None:
        t0 = time.time()
        while time.time() - t0 < timeout:
            if self.status is not None:
                return self.status
            time.sleep(0.02)
        return None

    # -------------------------------------------------------------- kirim
    def send(self, payload: str):
        with self._send_lock:
            self._counter = self._counter % 9999 + 1
            msg = f"CRISTART {self._counter} {payload} CRIEND"
            if self.verbose and not payload.startswith("ALIVEJOG"):
                print("[cri >]", msg)
            self.sock.sendall(msg.encode("ascii"))

    def cmd(self, command: str):
        self.send(f"CMD {command}")

    def set_jog(self, percent6, ext3=(0.0, 0.0, 0.0)):
        self._jog = [float(v) for v in percent6] + [float(v) for v in ext3]

    def stop_jog(self):
        self.set_jog([0.0] * 6)
        self._send_alive()

    def _send_alive(self):
        self.send("ALIVEJOG " + " ".join(f"{v:.2f}" for v in self._jog))

    def _alive_loop(self):
        nxt = time.perf_counter()
        while self._running:
            try:
                self._send_alive()
            except OSError as e:
                self.messages.append(f"ALIVEJOG gagal: {e}")
                self._running = False
                break
            nxt += self.period
            time.sleep(max(0.0, nxt - time.perf_counter()))

    # -------------------------------------------------------------- terima
    def _recv_loop(self):
        buf = b""
        while self._running:
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout:
                continue
            except OSError as e:
                self.messages.append(f"recv gagal: {e}")
                break
            if not chunk:
                self.messages.append("Koneksi ditutup oleh robot")
                break
            buf += chunk
            last_end = 0
            for m in _MSG_RE.finditer(buf):
                last_end = m.end()
                self._dispatch(m.group(2).decode(errors="replace"), m.group(3).decode(errors="replace"))
            if last_end:
                buf = buf[last_end:]
            elif len(buf) > 1_000_000:
                buf = b""
        self._running = False

    def _dispatch(self, mtype: str, body: str):
        self.raw_log.append(f"{mtype} {body}")
        if mtype == "STATUS":
            self.status = CriStatus(time.time(), body, body.split())
        elif mtype in ("CMDACK", "CMDERROR", "MESSAGE", "INFO", "RUNSTATE", "CONFIG", "CMD"):
            if mtype != "CMDACK" or self.verbose:
                self.messages.append(f"{mtype} {body}")
            if self.verbose:
                print(f"[cri <] {mtype} {body}")

    @property
    def connected(self) -> bool:
        return self._running
