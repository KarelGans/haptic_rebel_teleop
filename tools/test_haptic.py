"""Uji 3D Systems Touch: baca posisi/tombol, uji gaya pegas.

    python tools/test_haptic.py
  - Tampilkan posisi (mm), tombol, dan sumbu stylus.
  - Tahan tombol 2 (belakang): pegas lembut menarik stylus ke titik saat tombol ditekan.
  - Ctrl+C untuk keluar.
"""
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rebel_teleop.config import load_config  # noqa: E402
from rebel_teleop.haptic_device import HD_DEVICE_BUTTON_2, TouchDevice  # noqa: E402

K_SPRING = 0.08  # N/mm


def main():
    h = load_config()["haptics"]
    dev = TouchDevice(h["device_name"], max_force=min(h["max_force_n"], 1.0), damping=h["damping"])
    dev.start()
    print("Info device:", dev.info)
    anchor = None
    try:
        while True:
            s = dev.read()
            if s.buttons & HD_DEVICE_BUTTON_2:
                if anchor is None:
                    anchor = s.position.copy()
                dev.set_force(-K_SPRING * (s.position - anchor))
            else:
                anchor = None
                dev.set_force((0, 0, 0))
            print(f"\rpos=({s.position[0]:+7.1f},{s.position[1]:+7.1f},{s.position[2]:+7.1f}) mm  "
                  f"btn={s.buttons:02b}  stylus_z={np.round(s.rotation[:, 2], 2)}  "
                  f"err={dev.error_count} {dev.last_error[:40]}", end="", flush=True)
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        dev.stop()
        print()


if __name__ == "__main__":
    main()
