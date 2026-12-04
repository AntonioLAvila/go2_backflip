"""torque_speed_halfplanes() must sit inside torque_speed_bound(), and differ only where intended.

    uv run tools/check_envelope.py
"""

from __future__ import annotations

import sys

import numpy as np

from go2_backflip import constants as K


def main() -> int:
    u_max, k, stall = K.torque_speed_halfplanes()
    rng = np.random.default_rng(0)
    qd = rng.uniform(-1, 1, (10000, 12)) * K.speed_limits()

    # The half-planes as a bound on |tau| at a given speed: the same for both signs of tau.
    hp = np.clip(np.minimum(u_max, stall - k * np.abs(qd)), 0.0, None)

    drive = K.torque_speed_bound(qd, np.sign(qd))
    err = np.abs(hp - drive).max()
    ok = err < 1e-9
    print(f"[{'PASS' if ok else 'FAIL'}] driving: half-planes equal torque_speed_bound -- max err {err:.2e} N.m")

    brake = K.torque_speed_bound(qd, -np.sign(qd), derate_braking=True)
    inside = bool((hp <= brake + 1e-9).all())
    ok &= inside
    gap = (brake - hp).max()
    print(f"[{'PASS' if inside else 'FAIL'}] braking: half-planes inside Unitree's derated clip -- "
          f"up to {gap:.1f} N.m unused (driving peak used as the braking cap)")

    i, j = K.THIGH_IDX[0], K.CALF_IDX[0]
    for name, n in (("hip/thigh", i), ("calf", j)):
        print(f"{name:9s} peak {u_max[n]:5.1f} N.m to {(stall[n] - u_max[n]) / k[n]:5.2f} rad/s, "
              f"zero at {stall[n] / k[n]:5.2f} rad/s  (stall intercept {stall[n]:.1f} N.m)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
