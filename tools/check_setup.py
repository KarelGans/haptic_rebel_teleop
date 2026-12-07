"""Cek seluruh prasyarat (tanpa menggerakkan apa pun).

    python tools/check_setup.py
"""
import importlib
import os
import platform
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

OK, WARN, FAIL = "[ OK ]", "[WARN]", "[FAIL]"
results = []


def report(status, msg):
    results.append(status)
    print(f"{status} {msg}")


def main():
    bits = struct.calcsize("P") * 8
    report(OK if sys.version_info >= (3, 11) else FAIL, f"Python {platform.python_version()} ({bits}-bit) — butuh >= 3.11 (tomllib)")
    report(OK if bits == 64 else FAIL, "Python 64-bit (hd.dll yang terpasang 64-bit)")

    for mod, required in (("numpy", True), ("pybullet", False)):
        try:
            m = importlib.import_module(mod)
            report(OK, f"{mod} {getattr(m, '__version__', '')}")
        except ImportError:
            report(FAIL if required else WARN, f"{mod} belum terpasang -> pip install -r requirements.txt")

    oh = os.environ.get("OH_SDK_BASE")
    report(OK if oh and Path(oh).exists() else WARN, f"OH_SDK_BASE = {oh}")
    drv = Path(r"C:\Program Files\3D Systems\Touch Device Drivers")
    report(OK if drv.exists() else FAIL, f"Touch Device Driver: {drv}")
    sysdir = Path(os.environ.get("SystemRoot", r"C:\Windows")) / "System32"
    report(OK if (sysdir / "PhantomIoLib42.dll").exists() else WARN, "PhantomIoLib42.dll di System32")

    from rebel_teleop.haptic_device import HapticError, load_hd_library
    try:
        _, path = load_hd_library()
        report(OK, f"hd.dll dimuat: {path}")
    except HapticError as e:
        report(FAIL, str(e))

    from rebel_teleop.config import load_config, resolved_urdf, urdf_path
    cfg = load_config()
    try:
        report(OK, f"URDF: {urdf_path(cfg)}")
        out = resolved_urdf(cfg)
        report(OK, f"URDF untuk PyBullet (path mesh absolut): {out}")
    except FileNotFoundError as e:
        report(FAIL, str(e))

    from rebel_teleop.kinematics import KinematicChain
    import numpy as np
    chain = KinematicChain.from_config(cfg)
    z0 = chain.fk(np.zeros(chain.n))[2, 3]
    report(OK if chain.n == 6 else FAIL, f"Rantai kinematik {chain.n} DOF: {chain.joint_names}")
    report(OK, f"Tinggi TCP pose nol = {z0:.4f} m (flange polos = 0.912 m)")

    # Touch terhubung? (opsional, tidak fatal)
    try:
        from rebel_teleop.haptic_device import TouchDevice
        dev = TouchDevice(cfg["haptics"]["device_name"])
        dev.start()
        report(OK, f"Touch terdeteksi: {dev.info}")
        dev.stop()
    except Exception as e:
        report(WARN, f"Touch belum bisa diinisialisasi (colok USB & jalankan 'Touch Setup'): {e}")

    n_fail = results.count(FAIL)
    print(f"\nSelesai: {results.count(OK)} OK, {results.count(WARN)} WARN, {n_fail} FAIL")
    sys.exit(1 if n_fail else 0)


if __name__ == "__main__":
    main()
