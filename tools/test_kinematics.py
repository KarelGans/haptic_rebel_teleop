"""Validasi kinematika ReBeL 2 dari URDF (tanpa hardware).

    python tools/test_kinematics.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rebel_teleop.config import load_config  # noqa: E402
from rebel_teleop.kinematics import KinematicChain, matrix_to_rotvec  # noqa: E402


def main():
    cfg = load_config()
    chain = KinematicChain.from_config(cfg)
    print(f"Sendi aktif ({chain.n}): {chain.joint_names}")
    print("Batas (deg):", np.round(np.degrees(np.c_[chain.lower, chain.upper]), 1).tolist())

    T0 = chain.fk(np.zeros(chain.n))
    print(f"\nFK pose nol, TCP = {np.round(T0[:3, 3], 4)} m")
    print("  (factsheet: tinggi flange pada pose nol = 0.912 m bila tcp_offset = 0.042)")

    home = np.radians(cfg["robot"]["home_deg"])
    Th = chain.fk(home)
    print(f"FK home {cfg['robot']['home_deg']}: p = {np.round(Th[:3, 3], 4)}, "
          f"sumbu-z tool = {np.round(Th[:3, 2], 3)}")

    rng = np.random.default_rng(0)
    ok_count, n = 0, 200
    errs = []
    for _ in range(n):
        q_true = rng.uniform(chain.lower * 0.8, chain.upper * 0.8)
        T = chain.fk(q_true)
        q0 = np.clip(q_true + rng.normal(0, 0.15, chain.n), chain.lower, chain.upper)
        q, ok, ep, er = chain.ik(T, q0)
        ok_count += ok
        errs.append(ep)
    print(f"\nIK round-trip (seed ±0.15 rad): {ok_count}/{n} konvergen, "
          f"median err posisi = {np.median(errs) * 1000:.4f} mm")

    # Jacobian numerik vs analitik
    q = rng.uniform(chain.lower * 0.5, chain.upper * 0.5)
    J = chain.jacobian(q)
    Jn = np.zeros_like(J)
    eps = 1e-6
    for i in range(chain.n):
        dq = np.zeros(chain.n); dq[i] = eps
        Tp, Tm = chain.fk(q + dq), chain.fk(q - dq)
        Jn[:3, i] = (Tp[:3, 3] - Tm[:3, 3]) / (2 * eps)
        Jn[3:, i] = matrix_to_rotvec(Tp[:3, :3] @ Tm[:3, :3].T) / (2 * eps)
    print(f"Selisih maks Jacobian analitik vs numerik: {np.abs(J - Jn).max():.2e}")


if __name__ == "__main__":
    main()
