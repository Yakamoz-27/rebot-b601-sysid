"""Turn a logged run into a joint trajectory that examples/run_arm.py can execute (--traj), to repeat the
same trajectory on another arm or with other parameters.

  python examples/trajectory_from_log.py data/real_logs/test902_v34.npz data/trajectories/test902.npz

The planned reference of the run is used (q = q_cmd - v_ref * 5.5 ms, v = v_ref), not what the arm did.
"""
import os
import sys

import numpy as np


def main():
    if len(sys.argv) != 3:
        sys.exit(__doc__)
    d = np.load(sys.argv[1])
    t = d["t"].astype(float)
    v = d["v_ref"].astype(float)
    q = d["q_cmd"].astype(float) - v * 0.0055
    os.makedirs(os.path.dirname(os.path.abspath(sys.argv[2])), exist_ok=True)
    np.savez_compressed(sys.argv[2], t=t - t[0], q=q, v=v)
    print(f"wrote {sys.argv[2]}: {len(t)} samples, {t[-1] - t[0]:.1f} s, "
          f"joint ranges (deg) {[f'{np.degrees(q[:, j].min()):+.0f}..{np.degrees(q[:, j].max()):+.0f}' for j in range(6)]}")


if __name__ == "__main__":
    main()
