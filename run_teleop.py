"""Entry point teleoperasi igus ReBeL 2 dengan 3D Systems Touch.

Contoh:
  python run_teleop.py --backend sim --gui                 # Touch + simulasi PyBullet
  python run_teleop.py --backend sim --gui --mock-haptic   # tanpa Touch (gerak skrip)
  python run_teleop.py --backend real                      # robot asli, DRY-RUN (tidak bergerak)
  python run_teleop.py --backend real --enable-motion      # robot asli BERGERAK
  python run_teleop.py --backend sim --gui --scale 1.0     # gerak tangan : robot = 1:1

Kontrol: tahan tombol stylus (default tombol 1/depan) = clutch/deadman.
         Lepas tombol = robot berhenti. Ctrl+C = keluar.
         Keyboard: [+]/[-] ubah scale saat jalan, [1] reset ke 1:1.
"""
import argparse

from rebel_teleop.config import load_config
from rebel_teleop.haptic_device import MockHaptic, TouchDevice
from rebel_teleop.kinematics import KinematicChain
from rebel_teleop.robot_backends import CriRobot, SimRobot
from rebel_teleop.teleop import TeleopController


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=None)
    ap.add_argument("--backend", choices=["sim", "real"], default="sim")
    ap.add_argument("--gui", action="store_true", help="tampilkan PyBullet (backend sim)")
    ap.add_argument("--mock-haptic", action="store_true", help="tanpa device Touch")
    ap.add_argument("--enable-motion", action="store_true", help="IZINKAN robot asli bergerak")
    ap.add_argument("--scale", type=float, default=None,
                    help="skala gerak stylus->robot (1.0 = 1:1). Default dari config.toml")
    ap.add_argument("--duration", type=float, default=None, help="detik (default: sampai Ctrl+C)")
    ap.add_argument("--verbose", action="store_true")
    args = ap.parse_args()

    cfg = load_config(args.config)
    if args.scale is not None:
        if args.scale <= 0:
            ap.error("--scale harus > 0")
        cfg["teleop"]["scale"] = args.scale
    chain = KinematicChain.from_config(cfg)

    if args.mock_haptic:
        haptic = MockHaptic()
    else:
        h = cfg["haptics"]
        haptic = TouchDevice(h["device_name"], h["max_force_n"], h["damping"], h["filter_tau_s"])

    if args.backend == "sim":
        robot = SimRobot(cfg, chain, gui=args.gui)
    else:
        if args.enable_motion:
            print("!!! MODE GERAK AKTIF: pastikan E-stop terjangkau dan area kerja kosong !!!")
        robot = CriRobot(cfg, chain, enable_motion=args.enable_motion, verbose=args.verbose)

    try:
        haptic.start()
        print("[haptic]", getattr(haptic, "info", {}))
        robot.start()
        TeleopController(cfg, chain, robot, haptic).run(args.duration)
    finally:
        robot.close()
        haptic.stop()


if __name__ == "__main__":
    main()
