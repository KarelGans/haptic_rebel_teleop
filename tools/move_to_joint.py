"""Gerakkan robot asli PELAN ke pose sendi tertentu (lintasan linear di ruang sendi).

    python tools/move_to_joint.py 0 -20 110 0 90 0 --speed 6 --i-am-sure

Pengaman: jog maks 10 %, berhenti bila error lintasan > 4 deg, status basi, atau error robot.
"""
import argparse
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rebel_teleop.config import load_config  # noqa: E402
from rebel_teleop.cri_client import CriClient  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("q", nargs=6, type=float, help="target sudut sendi (deg, frame CRI)")
    ap.add_argument("--speed", type=float, default=5.0, help="kecepatan sendi PUNCAK (deg/s)")
    ap.add_argument("--max-jog", type=float, default=12.0)
    ap.add_argument("--i-am-sure", action="store_true")
    args = ap.parse_args()
    if not args.i_am_sure:
        print("Butuh --i-am-sure: robot akan BERGERAK.")
        return
    cfg = load_config()
    c = cfg["cri"]
    deg100 = c["jog_deg_s_at_100pct"]
    q_goal = np.array(args.q)

    cli = CriClient(c["ip"], c["port"], c["alive_rate_hz"]).connect()
    try:
        time.sleep(1.0)
        st = cli.status
        if st is None or st.field("ERROR")[0] != "NoError":
            print("ABORT: robot tidak NoError:", st.field("ERROR", 7) if st else None)
            return
        cli.cmd("MotionTypeJoint")
        time.sleep(0.4)
        q_start = np.array(cli.status.joints_current_deg)
        delta = q_goal - q_start
        # smoothstep: kecepatan puncak = 1.5 x rata-rata -> durasi dari kecepatan PUNCAK
        T = max(1.5 * np.abs(delta).max() / args.speed, 0.5)
        if args.speed / deg100 * 100 > 0.8 * args.max_jog:
            print(f"ABORT: --speed {args.speed} butuh jog > 80% dari --max-jog {args.max_jog}")
            return
        print(f"Dari {q_start.round(1).tolist()} ke {q_goal.tolist()} dalam {T:.1f} s")
        t0 = time.time()
        last_print = 0
        kp = 2.0
        while True:
            t = time.time() - t0
            s = min(t / T, 1.0)
            # profil halus (smoothstep) agar mulai/berhenti lembut
            sm = s * s * (3 - 2 * s)
            dsm = (6 * s * (1 - s)) / T if s < 1 else 0.0
            q_ref = q_start + delta * sm
            v_ff = delta * dsm
            st = cli.status
            if time.time() - st.t > 0.5:
                print("\nABORT: status basi"); break
            if st.field("ERROR")[0] != "NoError":
                print("\nABORT: error robot", st.field("ERROR", 7)); break
            q = np.array(st.joints_current_deg)
            err = q_ref - q
            if np.abs(err).max() > 4.0:
                print(f"\nABORT: error lintasan {np.abs(err).max():.1f} deg"); break
            jog = np.clip((v_ff + kp * err) / deg100 * 100, -args.max_jog, args.max_jog)
            cli.set_jog(jog)
            if time.time() - last_print > 1.0:
                last_print = time.time()
                print(f"t={t:5.1f}s q={q.round(1).tolist()} err_max={np.abs(err).max():.2f}")
            if s >= 1.0 and np.abs(q_goal - q).max() < 0.3:
                print("\nSampai.")
                break
            if t > T + 5:
                print("\nTimeout mendekati target."); break
            time.sleep(0.02)
    finally:
        cli.stop_jog()
        time.sleep(0.5)
        if cli.status:
            print("Akhir: q =", np.round(cli.status.joints_current_deg, 2).tolist(),
                  "ERROR", cli.status.field("ERROR", 7))
        cli.close()


if __name__ == "__main__":
    main()
