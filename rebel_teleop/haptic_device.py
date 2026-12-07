"""Wrapper ctypes untuk OpenHaptics HDAPI (3D Systems Touch / Touch X / Phantom).

Loop servo 1 kHz berjalan di thread scheduler HD. Callback hanya membaca pose,
tombol, kecepatan, lalu menerapkan gaya yang sudah dihitung thread utama
(dengan filter low-pass, redaman, dan batas besar gaya).
"""
from __future__ import annotations

import ctypes
import math
import os
import time
from ctypes import POINTER, Structure, byref, c_char_p, c_double, c_int, c_uint, c_ulong, c_ushort, c_void_p
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# ---- konstanta dari include/HD/hdDefines.h & hdScheduler.h (OpenHaptics 3.5)
HD_SUCCESS = 0x0000
HD_CURRENT_BUTTONS = 0x2000
HD_CURRENT_INKWELL_SWITCH = 0x2002
HD_CURRENT_POSITION = 0x2050
HD_CURRENT_VELOCITY = 0x2051
HD_CURRENT_TRANSFORM = 0x2052
HD_CURRENT_JOINT_ANGLES = 0x2100
HD_CURRENT_GIMBAL_ANGLES = 0x2150
HD_DEVICE_MODEL_TYPE = 0x2501
HD_DEVICE_SERIAL_NUMBER = 0x2504
HD_USABLE_WORKSPACE_DIMENSIONS = 0x2551
HD_CALIBRATION_STYLE = 0x2555
HD_NOMINAL_MAX_FORCE = 0x2603
HD_NOMINAL_MAX_CONTINUOUS_FORCE = 0x2604
HD_CURRENT_FORCE = 0x2700
HD_FORCE_OUTPUT = 0x4000
HD_CALIBRATION_OK = 0x5000
HD_CALIBRATION_NEEDS_UPDATE = 0x5001
HD_CALIBRATION_NEEDS_MANUAL_INPUT = 0x5002
HD_CALIBRATION_ENCODER_RESET = 1 << 0
HD_CALIBRATION_AUTO = 1 << 1
HD_CALIBRATION_INKWELL = 1 << 2
HD_DEVICE_BUTTON_1 = 1 << 0
HD_DEVICE_BUTTON_2 = 1 << 1
HD_INVALID_HANDLE = 0xFFFFFFFF
HD_MAX_SCHEDULER_PRIORITY = 0xFFFF
HD_CALLBACK_DONE = 0
HD_CALLBACK_CONTINUE = 1


class HDErrorInfo(Structure):
    _fields_ = [("errorCode", c_uint), ("internalErrorCode", c_int), ("hHD", c_uint)]


# HDCALLBACK = __stdcall (di x64 sama dengan konvensi default)
HDSchedulerCallback = ctypes.WINFUNCTYPE(c_uint, c_void_p)


class HapticError(RuntimeError):
    pass


def _candidate_dlls():
    yield "hd.dll"  # System32 (dipasang Touch Device Driver)
    base = os.environ.get("OH_SDK_BASE", r"C:\OpenHaptics\Developer\3.5.0")
    yield str(Path(base) / "lib" / "x64" / "Release" / "hd.dll")
    yield str(Path(base) / "examples" / "bin" / "x64" / "HD" / "HD.dll")


def load_hd_library():
    # Driver mencari "<GTDD_HOME>\Default Device.config"; isi default bila belum diset
    gtdd = r"C:\Users\Public\Documents\3DSystems"
    if not os.environ.get("GTDD_HOME") and os.path.isdir(gtdd):
        os.environ["GTDD_HOME"] = gtdd
    for d in (r"C:\Program Files\3D Systems\Touch Device Drivers",):
        if os.path.isdir(d):
            os.add_dll_directory(d)
    errors = []
    for cand in _candidate_dlls():
        try:
            lib = ctypes.WinDLL(cand)
            _declare(lib)
            return lib, cand
        except OSError as e:
            errors.append(f"{cand}: {e}")
    raise HapticError("hd.dll tidak bisa dimuat. Pasang Touch Device Driver / OpenHaptics.\n" + "\n".join(errors))


def _declare(lib):
    lib.hdInitDevice.argtypes = [c_char_p]; lib.hdInitDevice.restype = c_uint
    lib.hdDisableDevice.argtypes = [c_uint]; lib.hdDisableDevice.restype = None
    lib.hdMakeCurrentDevice.argtypes = [c_uint]; lib.hdMakeCurrentDevice.restype = None
    lib.hdBeginFrame.argtypes = [c_uint]; lib.hdBeginFrame.restype = None
    lib.hdEndFrame.argtypes = [c_uint]; lib.hdEndFrame.restype = None
    lib.hdGetError.argtypes = []; lib.hdGetError.restype = HDErrorInfo
    lib.hdGetErrorString.argtypes = [c_uint]; lib.hdGetErrorString.restype = c_char_p
    lib.hdEnable.argtypes = [c_uint]; lib.hdEnable.restype = None
    lib.hdDisable.argtypes = [c_uint]; lib.hdDisable.restype = None
    lib.hdGetDoublev.argtypes = [c_uint, POINTER(c_double)]; lib.hdGetDoublev.restype = None
    lib.hdGetIntegerv.argtypes = [c_uint, POINTER(c_int)]; lib.hdGetIntegerv.restype = None
    lib.hdSetDoublev.argtypes = [c_uint, POINTER(c_double)]; lib.hdSetDoublev.restype = None
    lib.hdGetString.argtypes = [c_uint]; lib.hdGetString.restype = c_char_p
    lib.hdCheckCalibration.argtypes = []; lib.hdCheckCalibration.restype = c_uint
    lib.hdUpdateCalibration.argtypes = [c_uint]; lib.hdUpdateCalibration.restype = None
    lib.hdStartScheduler.argtypes = []; lib.hdStartScheduler.restype = None
    lib.hdStopScheduler.argtypes = []; lib.hdStopScheduler.restype = None
    lib.hdScheduleAsynchronous.argtypes = [HDSchedulerCallback, c_void_p, c_ushort]
    lib.hdScheduleAsynchronous.restype = c_ulong
    lib.hdUnschedule.argtypes = [c_ulong]; lib.hdUnschedule.restype = None


@dataclass
class HapticState:
    t: float                 # time.perf_counter() saat sampel
    position: np.ndarray     # mm, frame device
    rotation: np.ndarray     # 3x3, frame device
    velocity: np.ndarray     # mm/s
    buttons: int


class TouchDevice:
    """3D Systems Touch via HDAPI."""

    def __init__(self, device_name: str = "", max_force: float = 1.5, damping: float = 0.0008,
                 filter_tau_s: float = 0.03):
        self.device_name = device_name
        self.max_force = max_force
        self.damping = damping
        self.alpha = 1.0 - math.exp(-0.001 / max(filter_tau_s, 1e-4))  # servo 1 kHz
        self.lib = None
        self.dll_path = None
        self.hHD = HD_INVALID_HANDLE
        self._handle = None
        self._cb = HDSchedulerCallback(self._servo)  # simpan referensi agar tidak di-GC
        self._pos = (c_double * 3)()
        self._vel = (c_double * 3)()
        self._T = (c_double * 16)()
        self._btn = c_int(0)
        self._force = (c_double * 3)()
        self._f_filt = [0.0, 0.0, 0.0]
        self._f_target = (0.0, 0.0, 0.0)
        self.forces_enabled = True
        self._snapshot = None
        self.error_count = 0
        self.last_error = ""
        self.info: dict = {}

    # --------------------------------------------------------------- API
    def start(self):
        self.lib, self.dll_path = load_hd_library()
        name = self.device_name.encode() if self.device_name else None
        self.hHD = self.lib.hdInitDevice(name)
        self._raise_if_error("hdInitDevice (cek kabel USB & 'Touch Setup')")
        self.lib.hdMakeCurrentDevice(self.hHD)
        self.info = self._query_info()
        self._calibrate()
        self.lib.hdEnable(HD_FORCE_OUTPUT)
        self._handle = self.lib.hdScheduleAsynchronous(self._cb, None, HD_MAX_SCHEDULER_PRIORITY)
        self.lib.hdStartScheduler()
        self._raise_if_error("hdStartScheduler")
        t0 = time.perf_counter()
        while self._snapshot is None:
            if time.perf_counter() - t0 > 2.0:
                raise HapticError("Loop servo tidak berjalan (tidak ada sampel dalam 2 s)")
            time.sleep(0.005)
        return self

    def stop(self):
        if self.lib is None:
            return
        self._f_target = (0.0, 0.0, 0.0)
        self.forces_enabled = False
        time.sleep(0.01)
        try:
            self.lib.hdStopScheduler()
            if self._handle is not None:
                self.lib.hdUnschedule(self._handle)
            if self.hHD != HD_INVALID_HANDLE:
                self.lib.hdDisableDevice(self.hHD)
        finally:
            self.hHD = HD_INVALID_HANDLE
            self.lib = None

    def read(self) -> HapticState | None:
        s = self._snapshot
        if s is None:
            return None
        t, pos, T, vel, btn = s
        R = np.array(T).reshape(4, 4).T[:3, :3]  # HD memakai matriks column-major
        return HapticState(t, np.array(pos), R, np.array(vel), btn)

    def set_force(self, f_device_N):
        """Gaya target di frame device (N). Difilter & dibatasi di loop servo."""
        self._f_target = (float(f_device_N[0]), float(f_device_N[1]), float(f_device_N[2]))

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()

    # ---------------------------------------------------------- internal
    def _servo(self, _user):
        lib = self.lib
        try:
            lib.hdBeginFrame(self.hHD)
            lib.hdGetDoublev(HD_CURRENT_POSITION, self._pos)
            lib.hdGetDoublev(HD_CURRENT_VELOCITY, self._vel)
            lib.hdGetDoublev(HD_CURRENT_TRANSFORM, self._T)
            lib.hdGetIntegerv(HD_CURRENT_BUTTONS, byref(self._btn))

            ff, ft, a = self._f_filt, self._f_target, self.alpha
            for i in range(3):
                ff[i] += a * (ft[i] - ff[i])
            if self.forces_enabled:
                f = [ff[i] - self.damping * self._vel[i] for i in range(3)]
                n = math.sqrt(f[0] * f[0] + f[1] * f[1] + f[2] * f[2])
                if n > self.max_force:
                    k = self.max_force / n
                    f = [f[0] * k, f[1] * k, f[2] * k]
            else:
                f = [0.0, 0.0, 0.0]
            self._force[0], self._force[1], self._force[2] = f
            lib.hdSetDoublev(HD_CURRENT_FORCE, self._force)
            lib.hdEndFrame(self.hHD)

            err = lib.hdGetError()
            if err.errorCode != HD_SUCCESS:
                self.error_count += 1
                self.last_error = self._err_str(err)
            self._snapshot = (time.perf_counter(), tuple(self._pos), tuple(self._T),
                              tuple(self._vel), self._btn.value)
            return HD_CALLBACK_CONTINUE
        except Exception as e:  # jangan biarkan exception lolos ke HD scheduler
            self.last_error = repr(e)
            return HD_CALLBACK_DONE

    def _query_info(self) -> dict:
        d = (c_double * 6)()
        info = {"dll": self.dll_path}
        try:
            info["model"] = (self.lib.hdGetString(HD_DEVICE_MODEL_TYPE) or b"").decode(errors="replace")
            info["serial"] = (self.lib.hdGetString(HD_DEVICE_SERIAL_NUMBER) or b"").decode(errors="replace")
            self.lib.hdGetDoublev(HD_USABLE_WORKSPACE_DIMENSIONS, d)
            info["usable_workspace_mm"] = list(d)
            self.lib.hdGetDoublev(HD_NOMINAL_MAX_CONTINUOUS_FORCE, d)
            info["max_continuous_force_N"] = d[0]
            self.lib.hdGetDoublev(HD_NOMINAL_MAX_FORCE, d)
            info["max_force_N"] = d[0]
        finally:
            self.lib.hdGetError()  # bersihkan stack error untuk query opsional
        return info

    def _calibrate(self):
        style = c_int(0)
        self.lib.hdGetIntegerv(HD_CALIBRATION_STYLE, byref(style))
        status = self.lib.hdCheckCalibration()
        if status == HD_CALIBRATION_NEEDS_UPDATE:
            self.lib.hdUpdateCalibration(style.value)
        elif status == HD_CALIBRATION_NEEDS_MANUAL_INPUT:
            print("[haptic] Kalibrasi perlu input manual: masukkan stylus ke inkwell (dudukan) lalu jalankan ulang.")
        self.info["calibration_status"] = hex(status)

    def _err_str(self, err: HDErrorInfo) -> str:
        s = self.lib.hdGetErrorString(err.errorCode)
        return f"0x{err.errorCode:04x} ({s.decode(errors='replace') if s else '?'}), internal={err.internalErrorCode}"

    def _raise_if_error(self, where: str):
        err = self.lib.hdGetError()
        if err.errorCode != HD_SUCCESS:
            raise HapticError(f"{where}: {self._err_str(err)}")


class MockHaptic:
    """Pengganti device untuk uji tanpa hardware: stylus bergerak melingkar, clutch ditekan."""

    def __init__(self, radius_mm=40.0, period_s=6.0, clutch_after_s=0.5, buttons_mask=HD_DEVICE_BUTTON_1):
        self.radius, self.period, self.clutch_after, self.mask = radius_mm, period_s, clutch_after_s, buttons_mask
        self.last_force = np.zeros(3)
        self.info = {"model": "MockHaptic"}

    def start(self):
        self.t0 = time.perf_counter()
        return self

    def stop(self):
        pass

    def read(self) -> HapticState:
        t = time.perf_counter()
        dt = t - self.t0
        w = 2 * math.pi / self.period
        engaged = dt > self.clutch_after
        ph = w * max(dt - self.clutch_after, 0.0)
        pos = np.array([self.radius * math.sin(ph), 0.5 * self.radius * math.sin(2 * ph),
                        -self.radius * (1 - math.cos(ph))])
        return HapticState(t, pos, np.eye(3), np.zeros(3), self.mask if engaged else 0)

    def set_force(self, f):
        self.last_force = np.asarray(f, dtype=float)

    def __enter__(self):
        return self.start()

    def __exit__(self, *exc):
        self.stop()
