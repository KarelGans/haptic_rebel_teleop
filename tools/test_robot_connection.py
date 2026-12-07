"""Uji koneksi CRI ke controller igus ReBeL.

  python tools/test_robot_connection.py              # baca status 5 s, bandingkan FK vs POSCARTROBOT
  python tools/test_robot_connection.py --raw        # tampilkan pesan mentah (cek format firmware)
  python tools/test_robot_connection.py --jog-test 6 10 1.0 --i-am-sure
        # jog sendi 6 dengan 10 % selama 1 s, ukur deg/s -> untuk kalibrasi jog_deg_s_at_100pct
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rebel_teleop.config import load_config  # noqa: E402
from rebel_teleop.cri_client import CriClient  # noqa: E402
from rebel_teleop.kinematics import KinematicChain  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ip", default=None)
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--raw", action="store_true")
    ap.add_argument("--jog-test", nargs=3, metavar=("JOINT", "PERCENT", "SECONDS"))
    ap.add_argument("--i-am-sure", action="store_true")
    args = ap.parse_args()

    cfg = load_config()
    c = cfg["cri"]
    chain = KinematicChain.from_config(cfg)
    sign = np.array(c["joint_sign"], float)
    off = np.array(c["joint_offset_deg"], float)

    cli = CriClient(args.ip or c["ip"], c["port"], c["alive_rate_hz"], verbose=args.raw)
    print(f"Menghubungkan ke {cli.ip}:{cli.port} ...")
    cli.connect()
    try:
        st = cli.wait_status(3.0)
        if st is None:
            print("Tidak ada STATUS. Pesan terakhir:", list(cli.raw_log)[-5:])
            return
        if args.raw:
            print("\nSTATUS mentah:\n", st.raw, "\n")

        t0 = time.time()
        while time.time() - t0 < args.seconds:
            st = cli.status
            qd = st.joints_current_deg
            cart = st.cart_robot
            if qd is not None:
                q_urdf = np.radians(sign * np.array(qd) + off)
                p = chain.fk(q_urdf)[:3, 3] * 1000
                cart_s = f" | iRC POSCARTROBOT xyz={np.round(cart[:3], 1).tolist()} mm" if cart else ""
                print(f"\rq={np.round(qd, 2).tolist()} deg | FK(URDF) TCP={np.round(p, 1).tolist()} mm{cart_s}   ",
                      end="", flush=True)
            time.sleep(0.2)
        print()
        print("Field STATUS: MODE", st.field("MODE"), "ESTOP", st.field("ESTOP"), "KINSTATE", st.field("KINSTATE"),
              "ERROR", st.field("ERROR", 6))
        print("Pesan:", list(cli.messages)[-10:])
        print("\nCatatan: jika FK(URDF) dan POSCARTROBOT berbeda hanya karena rotasi base/offset tool,\n"
              "itu wajar; yang penting perubahan sudut tiap sendi searah. Jika sebuah sendi terbalik,\n"
              "ubah cri.joint_sign / joint_offset_deg di config.toml.")

        if args.jog_test:
            j, pct, dur = int(args.jog_test[0]), float(args.jog_test[1]), float(args.jog_test[2])
            if not args.i_am_sure:
                print("\nJog test butuh --i-am-sure. Robot akan BERGERAK.")
                return
            if abs(pct) > 30 or dur > 3:
                print("Batas jog test: |percent| <= 30, durasi <= 3 s")
                return
            for cmd in ("Reset", "Enable", "MotionTypeJoint"):
                cli.cmd(cmd)
                time.sleep(0.4)
            q_a = np.array(cli.status.joints_current_deg)
            jog = [0.0] * 6
            jog[j - 1] = pct
            cli.set_jog(jog)
            time.sleep(dur)
            cli.stop_jog()
            time.sleep(0.5)
            q_b = np.array(cli.status.joints_current_deg)
            d = q_b[j - 1] - q_a[j - 1]
            speed = d / dur
            print(f"\nSendi {j}: berubah {d:+.2f} deg dalam {dur} s -> {speed:+.2f} deg/s pada {pct}%")
            if abs(pct) > 0 and abs(d) > 0.1:
                print(f"=> jog_deg_s_at_100pct ≈ {abs(speed) * 100 / abs(pct):.1f} (perkiraan; akselerasi diabaikan)")
            print("Pesan:", list(cli.messages)[-10:])
    finally:
        cli.close()


if __name__ == "__main__":
    main()
