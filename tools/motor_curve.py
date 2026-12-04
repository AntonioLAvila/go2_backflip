"""The GO-M8010-6 bench T-N curve, its bus-voltage scaling, and how it compares with the Go2 envelope.

    uv run tools/motor_curve.py [npz] [--bus-voltage 33.6]

constants.py takes the Go2's torque-speed envelope from Unitree's own Go2 actuator model
(`UnitreeActuatorCfg_Go2HV`). This script keeps the other published curve next to it: the
"Motor TN Curve" on https://support.unitree.com/home/en/Motor_SDK_Dev_Guide, measured on the
rotor side of a GO-M8010-6 at 24 V. RPM and AMPS below are that figure's RSpeed and InputDCCurrent
curves read off its pixels at every 0.1 N.m of rotor torque (calibrated on the axis ticks).

What the curve says, and what this prints:

  * rotor speed falls linearly with torque. The winding resistance implied by that slope
    agrees with the one implied by the losses (24 V x amps - torque x speed), so the line is the
    bus-voltage limit: back-EMF plus resistive drop. Its zero-torque speed scales with bus
    voltage and its slope does not.
  * at the joint that is full torque to 16 rad/s at 24 V and to 27 rad/s on a full 33.6 V pack --
    well outside the Go2 envelope, whose knee is 13.5 rad/s. The two do not describe the same
    motor at different voltages, which is why constants.py does not scale this curve.
  * for a tape: how much margin it has against each envelope, the bus voltage a GO-M8010-6
    would need to follow it, and the electrical power it draws (bench loss model), which sets
    how far the pack sags.
"""

from __future__ import annotations

import argparse

import numpy as np

from go2_backflip import constants as K

GEAR = 6.33                    # GO-M8010-6 reduction
KT_OUTPUT = 0.63895            # N.m per phase amp at the output (datasheet); rotor side = / GEAR
BENCH_VOLTAGE = 24.0
BENCH_PEAK = 23.7              # N.m at the output: the datasheet maximum

TAU = np.arange(2, 40) / 10.0  # rotor N.m
RPM = np.array([1701, 1678, 1659, 1640, 1621, 1604, 1585, 1567, 1549, 1529, 1509, 1489, 1469,
                1449, 1429, 1408, 1388, 1367, 1347, 1326, 1305, 1284, 1264, 1243, 1223, 1201,
                1181, 1160, 1140, 1118, 1097, 1076, 1056, 1037, 1017, 998, 978, 959])
AMPS = np.array([2.4, 3.2, 4.0, 4.8, 5.5, 6.3, 7.1, 7.9, 8.7, 9.4, 10.3, 11.0, 11.8, 12.6, 13.4,
                 14.2, 14.9, 15.7, 16.5, 17.2, 18.1, 18.8, 19.6, 20.4, 21.1, 21.9, 22.8, 23.4,
                 24.2, 25.0, 25.8, 26.5, 27.3, 28.0, 28.8, 29.6, 30.3, 31.0])


def fit():
    """(no-load rad/s, rad/s lost per N.m, idle loss W, copper loss W per N.m^2), all rotor side."""
    w = RPM * 2 * np.pi / 60
    slope, w0 = np.polyfit(TAU, w, 1)
    loss = BENCH_VOLTAGE * AMPS - TAU * w
    (p0, c), *_ = np.linalg.lstsq(np.c_[np.ones_like(TAU), TAU**2], loss, rcond=None)
    return w0, -slope, p0, c


def bench_bound(qd: np.ndarray, bus_voltage: float) -> np.ndarray:
    """Driving torque a GO-M8010-6 behind each joint would deliver at joint speed qd."""
    w0, slope, _, _ = fit()
    n = GEAR * K._per_joint(K.LINKAGE)
    free = w0 * bus_voltage / BENCH_VOLTAGE / n
    return np.clip(np.minimum(BENCH_PEAK * n / GEAR, (free - np.abs(qd)) * n**2 / slope), 0.0, None)


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("npz", nargs="?", default=str(K.REFERENCE_DIR / "backflip.npz"))
    ap.add_argument("--bus-voltage", type=float, default=33.6, help="pack voltage to scale the bench curve to")
    args = ap.parse_args()
    V = args.bus_voltage

    w0, slope, p0, c = fit()
    kt = KT_OUTPUT / GEAR
    rms = np.std(RPM - (w0 - slope * TAU) * 60 / (2 * np.pi))
    print(f"bench fit, rotor side, {BENCH_VOLTAGE:g} V: rpm = {w0 * 60 / (2 * np.pi):.1f} - "
          f"{slope * 60 / (2 * np.pi):.1f} * tau   (rms {rms:.1f} rpm)")
    print(f"  winding resistance from the slope {slope * kt * kt / 1.5:.3f} ohm, from the losses "
          f"{c * kt * kt / 1.5:.3f} ohm  -> the line is the bus-voltage limit")
    print(f"  losses: {p0:.0f} W idle + {c:.1f} W per (rotor N.m)^2")

    print(f"\ndriving torque available at the hip/thigh joint, N.m (calf: speed / {K.LINKAGE['calf']:.3f}, "
          f"torque x {K.LINKAGE['calf']:.3f})")
    print(f"  {'rad/s':>6s} {'Go2 envelope':>13s} {'bench 24 V':>11s} {f'bench {V:g} V':>13s}")
    i = K.THIGH_IDX[0]
    for w in (0, 5, 10, 13.5, 16, 20, 25, 28, 30):
        qd = np.full(12, float(w))
        print(f"  {w:6g} {K.torque_speed_bound(qd)[i]:13.1f} {bench_bound(qd, BENCH_VOLTAGE)[i]:11.1f} "
              f"{bench_bound(qd, V)[i]:13.1f}")

    d = np.load(args.npz)
    t, u, qd = d["t"], d["ctrl"], d["qvel"][:, 6:]
    print(f"\n{args.npz}")
    driving = u * qd > 0
    for name, lim in (("Go2 envelope", K.torque_speed_bound(qd, u)),
                      ("Go2 envelope, braking derated", K.torque_speed_bound(qd, u, True)),
                      (f"bench {BENCH_VOLTAGE:g} V", np.where(driving, bench_bound(qd, BENCH_VOLTAGE), np.inf)),
                      (f"bench {V:g} V", np.where(driving, bench_bound(qd, V), np.inf))):
        m = lim - np.abs(u)
        a, b = np.unravel_index(m.argmin(), m.shape)
        print(f"  margin to {name:30s} {m.min():+6.2f} N.m  (t = {t[a]:.3f} s, {K.JOINT_NAMES[b]}, "
              f"{u[a, b]:+.1f} N.m at {qd[a, b]:+.1f} rad/s)")

    n = GEAR * K._per_joint(K.LINKAGE)
    need = BENCH_VOLTAGE * (np.abs(qd) + slope / n**2 * np.abs(u)) / (w0 / n) * driving
    power = (u * qd + p0 + c * (u / n) ** 2).sum(1)
    a = power.argmax()
    print(f"  a GO-M8010-6 would need up to {need.max():.1f} V at the bus to follow it")
    print(f"  electrical draw peaks at {power[a]:.0f} W (t = {t[a]:.3f} s; {(u * qd).sum(1)[a]:.0f} W of it "
          f"mechanical), gearbox losses not included")
    for r_pack in (0.05, 0.10, 0.15):
        bus = (V + np.sqrt(V * V - 4 * r_pack * power[a])) / 2
        print(f"    {V:g} V pack with {r_pack:.2f} ohm in series (assumed, not measured): "
              f"{power[a] / bus:.0f} A, bus sags to {bus:.1f} V")


if __name__ == "__main__":
    main()
