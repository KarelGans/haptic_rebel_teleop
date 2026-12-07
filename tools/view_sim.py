"""Tampilkan model ReBeL 2 di PyBullet dengan slider sendi + posisi TCP.

    python tools/view_sim.py
"""
import sys
import time
from pathlib import Path

import numpy as np
import pybullet as p

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from rebel_teleop.config import load_config, resolved_urdf  # noqa: E402
from rebel_teleop.kinematics import KinematicChain  # noqa: E402


def main():
    cfg = load_config()
    chain = KinematicChain.from_config(cfg)
    p.connect(p.GUI)
    p.resetDebugVisualizerCamera(1.6, 45, -25, [0.2, 0, 0.4])
    body = p.loadURDF(str(resolved_urdf(cfg)), useFixedBase=True)
    idx = {p.getJointInfo(body, i)[1].decode(): i for i in range(p.getNumJoints(body))}
    home = cfg["robot"]["home_deg"]
    sliders = [p.addUserDebugParameter(n, float(np.degrees(lo)), float(np.degrees(hi)), home[k])
               for k, (n, lo, hi) in enumerate(zip(chain.joint_names, chain.lower, chain.upper))]
    txt = None
    while p.isConnected():
        q = np.radians([p.readUserDebugParameter(s) for s in sliders])
        for k, n in enumerate(chain.joint_names):
            p.resetJointState(body, idx[n], q[k])
        tcp = chain.fk(q)[:3, 3]
        label = f"TCP {np.round(tcp, 3).tolist()} m"
        txt = p.addUserDebugText(label, [0, 0, 1.1], [0, 0, 0], 1.3,
                                 replaceItemUniqueId=txt) if txt is not None else \
            p.addUserDebugText(label, [0, 0, 1.1], [0, 0, 0], 1.3)
        time.sleep(1 / 30)


if __name__ == "__main__":
    main()
