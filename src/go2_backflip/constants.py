"""Shared Go2 constants and the Drake <-> MuJoCo state mapping.

Single source of truth for both the Drake TO and the mjlab RL config, so the two
stages cannot drift apart. Poses here mirror the <keyframe> block in go2.xml.

The actuator envelope lives ONLY here -- the MJCF deliberately carries just the flat box.
torque_speed_bound() is the checker; torque_speed_halfplanes() is the same envelope in the
form an NLP can hold. Both read the same constants, so they cannot drift.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
MODEL_PATH = str(REPO_ROOT / "go2_mjcf" / "go2.xml")
# Shipped references (tracked) and solver scratch (gitignored).
REFERENCE_DIR = REPO_ROOT / "reference"
OUT_DIR = REPO_ROOT / "out"

# The foot is a SPHERE, not a point: radius 22 mm centred at P_ANKLE in the calf frame.
# Drake drops the <site> tags, so the geom is the only handle on the foot.
#
# P_FOOT (the sphere's bottom, body-fixed) is the contact point ONLY while the calf is
# vertical, and the calf is never vertical here -- it is already tilted 51.6 deg at HOME and
# past 90 deg at the launch pose. Treating P_FOOT as the contact point buries the sphere
# R*(1 - cos tilt) below the floor: 8.3 mm just standing, 28 mm at launch. The point actually
# touching a flat floor is the one directly under the centre, R below it in WORLD z, so
# contact geometry must be written about P_ANKLE (see program.py's _Kin).
R_FOOT = 0.022
P_ANKLE = np.array([-0.002, 0.0, -0.213])
P_FOOT = P_ANKLE - np.array([0.0, 0.0, R_FOOT])
FEET = ["FL", "FR", "RL", "RR"]

# Drake sees mu=0.8 on the foot sphere; the TO runs leaner on purpose, as sim-to-real margin.
MU_TO = 0.6

# Joint order as authored in go2.xml. Both engines report this same order.
JOINT_NAMES = [
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
]
ACTUATOR_NAMES = [n.replace("_joint", "") for n in JOINT_NAMES]

# --- Actuator data ----------------------------------------------------------
# HARDWARE peaks, in N.m. These are the datasheet/MJCF numbers and must keep matching
# go2.xml's actuator forcerange -- verify_parity Check A compares Drake's effort_limit against
# MuJoCo's forcerange, and mj_divergence.py clips against these because that is what the real
# actuator will do. Do NOT derate these; the optimizer derates NOMINAL_TORQUE below.
PEAK_TORQUE = {"hip": 23.7, "thigh": 23.7, "calf": 45.43}      # N.m
MAX_SPEED = {"hip": 30.1, "thigh": 30.1, "calf": 15.7}         # rad/s

# Unitree's advertised calf figure is 45 N.m; the MJCF carries 45.43. The optimizer derates
# from the number the vendor stands behind (flip.Config.torque_sf * NOMINAL_TORQUE).
NOMINAL_TORQUE = {"hip": 23.7, "thigh": 23.7, "calf": 45.0}

# --- Joint dynamics: PLACEHOLDERS PENDING SYSTEM IDENTIFICATION -------------------------
# None of these three is measured. They are Unitree's own simulation values, adopted so the
# model at least agrees with the vendor; replace them with sys-id results from the real robot
# (go2.xml first, then here -- verify_parity Check A fails if the two drift).
#
# Reflected rotor inertia (MJCF `armature`; Drake's rotor_inertia with gear_ratio=1).
# Source: unitree_rl_mjlab, src/assets/robots/unitree_go2/go2_constants.py (0.01 / 0.01 / 0.02;
# unitree_mujoco uses 0.01 on every joint). For scale, the rotor alone from the Go2 URDF
# (I = 1.118e-4 kg m^2 on the spin axis) reflects to 0.0045 through 6.33:1 and 0.0165 through
# the calf's 12.13:1 -- the hip/thigh figure is ~2x that, more than gearbox inertia explains.
ARMATURE = {"hip": 0.01, "thigh": 0.01, "calf": 0.02}            # kg m^2
# Viscous damping and Coulomb friction, joint side. Source: unitree_mujoco go2.xml defaults
# (damping 0.1, frictionloss 0.2 on every joint). Menagerie's damping=2 is not physical (40 N.m
# of drag at 20 rad/s). The trajectory optimizer models DAMPING (sagittal.py reads dof_damping)
# but not FRICTIONLOSS -- dry friction is non-smooth -- so validate.py disables it for the
# inverse-dynamics residual and the tracking controllers absorb it as a disturbance.
DAMPING = {"hip": 0.1, "thigh": 0.1, "calf": 0.1}                # N m s / rad
FRICTIONLOSS = {"hip": 0.2, "thigh": 0.2, "calf": 0.2}           # N m


def joint_kind(name: str) -> str:
    """'FL_calf_joint' -> 'calf'."""
    return name.split("_")[1]


def hardware_torque_limits() -> np.ndarray:
    """Datasheet peak torque per actuator -- what the real actuator and the MJCF allow, with no
    factor of safety. The optimizer derates NOMINAL_TORQUE instead (flip.Config.torque_sf)."""
    return np.array([PEAK_TORQUE[joint_kind(n)] for n in JOINT_NAMES])


def speed_limits() -> np.ndarray:
    return np.array([MAX_SPEED[joint_kind(n)] for n in JOINT_NAMES])


# Corner of the two-segment envelope, as a fraction of no-load speed.
# Digitized from the GO-M8010-6 "FOC Controlled Characteristic Graph" (24 V, p.6 of the
# motor manual): rotor speed vs rotor torque is a straight line,
#     rpm = 1746.5 - 200.2 * tau_rotor      (0.2 .. 4.0 N.m, fit rms 4 rpm)
# At the joint (6.33:1) that is no-load 28.9 rad/s -- the 30.1 rad/s spec -- stalling at
# 55.2 N.m, i.e. 2.33x the 23.7 N.m current limit. Flat until the two meet:
CORNER_SPEED_FRAC = 1.0 - 23.7 / 55.2  # 0.571


def torque_speed_bound(qd: np.ndarray, peak: np.ndarray | None = None) -> np.ndarray:
    """|tau| <= peak, flat to CORNER_SPEED_FRAC*w_max, then linear to 0 at w_max."""
    peak = hardware_torque_limits() if peak is None else peak
    w_max = speed_limits()
    derate = (w_max - np.abs(qd)) / (w_max * (1.0 - CORNER_SPEED_FRAC))
    return peak * np.clip(derate, 0.0, 1.0)


def torque_speed_halfplanes(peak: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """(k, tau_stall) putting torque_speed_bound into a form an NLP can hold.

    abs() and clip() are non-smooth, so the bound above cannot be a constraint. The same
    envelope is the intersection of four half-planes per joint, linear in (tau, qd):

        -tau_peak <= tau <= tau_peak
         tau + k*qd <= tau_stall
        -tau - k*qd <= tau_stall

    These leave regeneration -- tau opposing qd -- underated, which is the physical behaviour
    and the one place they intentionally differ from torque_speed_bound.
    """
    peak = hardware_torque_limits() if peak is None else peak
    tau_stall = peak / (1.0 - CORNER_SPEED_FRAC)
    return tau_stall / speed_limits(), tau_stall


# --- Poses (mirror go2.xml <keyframe>) --------------------------------------
# Leg block ordering matches JOINT_NAMES.
HOME_LEGS = np.array([0.0, 0.9, -1.8] * 4)
TUCK_LEGS = np.array([0.0, 2.2, -2.7] * 4)

# go2.xml's keyframe height (0.27) rests HOME_LEGS INTO the floor. This is the height that puts
# the foot SPHERE on it -- measured to the sphere, not to P_FOOT, because the calf is tilted
# 51.6 deg at HOME (see R_FOOT above). The trajectory starts and ends here.
STAND_BASE_HEIGHT = 0.2883725003026


def mj_qpos(legs: np.ndarray, height: float, quat_wxyz=(1.0, 0.0, 0.0, 0.0)) -> np.ndarray:
    """Full MuJoCo qpos: [x y z, qw qx qy qz, 12 joints]."""
    return np.concatenate([[0.0, 0.0, height], quat_wxyz, legs])


# --- Drake index layout ------------------------------------------------------
# Confirmed against the finalized plant: the 12 joints occupy q[7:19] / v[6:18] in exactly
# JOINT_NAMES order, so the leg blocks below index both.
Q_QUAT, Q_POS, Q_JOINTS = slice(0, 4), slice(4, 7), slice(7, 19)
V_W, V_V, V_QD = slice(0, 3), slice(3, 6), slice(6, 18)

HIP_IDX = [0, 3, 6, 9]
THIGH_IDX = [1, 4, 7, 10]
CALF_IDX = [2, 5, 8, 11]
LEG_SLICE = {"FL": slice(0, 3), "FR": slice(3, 6), "RL": slice(6, 9), "RR": slice(9, 12)}
# Sagittal mirror: left leg <-> right leg. Hip flips sign, thigh and calf do not.
MIRROR_LEGS = [("FL", "FR"), ("RL", "RR")]


# --- Drake <-> MuJoCo state mapping -----------------------------------------
# Both use wxyz quaternions, so no component reordering -- but the blocks are swapped:
#
#            MuJoCo                        Drake
#   q    [x y z, qw qx qy qz]        [qw qx qy qz, x y z]
#   v    [v_world, w_BODY]           [w_world, v_world]
#
# The angular-velocity FRAME difference is the easy one to miss: it only shows up once
# the base is tilted, i.e. exactly during a flip.

def quat_wxyz_to_R(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def mj_to_drake_q(q_mj: np.ndarray) -> np.ndarray:
    """[x y z, quat, joints] -> [quat, x y z, joints]."""
    return np.concatenate([q_mj[3:7], q_mj[0:3], q_mj[7:]])


def drake_to_mj_q(q_dr: np.ndarray) -> np.ndarray:
    """[quat, x y z, joints] -> [x y z, quat, joints]."""
    return np.concatenate([q_dr[4:7], q_dr[0:4], q_dr[7:]])


def mj_to_drake_v(v_mj: np.ndarray, quat_wxyz: np.ndarray) -> np.ndarray:
    """[v_world, w_body, qd] -> [w_world, v_world, qd]. Needs the base orientation."""
    R = quat_wxyz_to_R(quat_wxyz)
    return np.concatenate([R @ v_mj[3:6], v_mj[0:3], v_mj[6:]])


def drake_to_mj_v(v_dr: np.ndarray, quat_wxyz: np.ndarray) -> np.ndarray:
    """[w_world, v_world, qd] -> [v_world, w_body, qd]."""
    R = quat_wxyz_to_R(quat_wxyz)
    return np.concatenate([v_dr[3:6], R.T @ v_dr[0:3], v_dr[6:]])


def mj_to_drake_v_permutation() -> np.ndarray:
    """P with v_drake = P @ v_mujoco, valid only at identity base orientation.

    Useful for mass-matrix comparison: M_drake = P @ M_mujoco @ P.T
    """
    P = np.zeros((18, 18))
    P[0:3, 3:6] = np.eye(3)   # drake w  <- mujoco w
    P[3:6, 0:3] = np.eye(3)   # drake v  <- mujoco v
    P[6:, 6:] = np.eye(12)
    return P


# Self-collision pairs reachable inside the joint-limit box, measured over 40k random
# poses in MuJoCo, deepest first. Constrain these in the TO; the other ~184 candidate
# pairs are unreachable and cost nothing but solve time.
#
# Two things fall out of the sweep:
#   - SAME-LEG pairs never appear at all. The knee range already stops a calf from
#     reaching its own hip, so no constraint is needed there.
#   - Leg-to-torso only just grazes (FL_calf/base at -0.3 mm), so it is effectively
#     limit-protected too.
# Everything that genuinely collides is CROSS-LEG and driven by hip abduction rather
# than the sagittal tuck. Constraining abduction near 0 makes most of this inactive.
TUCK_COLLISION_PAIRS = [
    ("FL_thigh", "RL_thigh"), ("FL_thigh", "FR_thigh"), ("RL_thigh", "RR_thigh"),
    ("FR_thigh", "RR_thigh"),
    ("RL_calf", "RR_calf"), ("FL_calf", "RL_calf"), ("FR_calf", "RR_calf"),
    ("FL_calf", "FR_calf"), ("FR_calf", "RL_calf"), ("FL_calf", "RR_calf"),
    ("FL_calf", "RL_thigh"), ("FR_thigh", "RR_calf"), ("FR_calf", "RR_thigh"),
    ("RL_thigh", "RR_calf"), ("FL_thigh", "RL_calf"), ("FL_thigh", "FR_calf"),
    ("FL_calf", "FR_thigh"), ("RL_calf", "RR_thigh"), ("FL_calf", "RR_thigh"),
    ("FR_calf", "RL_thigh"), ("FR_thigh", "RL_calf"), ("FL_thigh", "RR_calf"),
    ("FL_calf", "RL_hip"), ("FR_calf", "RR_hip"),
]


# Self-collision-free box in the sagittal tuck variables (thigh/calf, front/rear), with hips at
# zero and the legs mirrored. Grown by tools/tuck_box.py from the region spanned by HOME_LEGS
# and TUCK_LEGS, with 5 mm of clearance. Contains both poses, so it bounds the whole flip. The
# optimizer holds the flight-phase joints inside it (flip.py).
TUCK_BOX = {
    "thigh_front": (-1.5708, 3.4907),
    "calf_front": (-2.7227, -1.685983),
    "thigh_rear": (0.741775, 3.5256),
    "calf_rear": (-2.7227, -0.83776),
}


# Floor-clearance witness spheres, per body KIND, generated and verified by
# tools/clearance_points.py -- each row is (x, y, z, radius) in that body's own frame, and the
# union of the spheres contains the body's collision geoms. The trajectory optimization knows
# no geometry beyond the four feet, so without these nothing stops the rest of the robot from
# sweeping through the floor, and it did: a solved trajectory drove the rear thigh 69 mm and
# the head 72 mm below z = 0. A flat floor only needs each geom's lowest point, and every
# collision geom in go2.xml is sphere-swept, which is what makes this cheap enough to impose
# at every knot: `p_z(q) >= r`.
#
# All four legs share one entry per kind (asserted by the generator). The y column is carried
# for completeness and is unused by the z constraint -- the optimizer's model is sagittal, so the
# base has pitch only and a body point's world z does not depend on its y. That same fact is why +-y
# mirror pairs collapse to a single witness point here.
COLLISION_SPHERES = {
    "base": np.array([
        (-0.18810, -0.04675, +0.05700, 0.00000),
        (+0.18810, -0.04675, +0.05700, 0.00000),
        (+0.28500, +0.00000, +0.05500, 0.05000),
        (+0.28500, +0.00000, -0.03500, 0.05000),
        (-0.18810, -0.04675, -0.05700, 0.00000),
        (+0.18810, -0.04675, -0.05700, 0.00000),
        (+0.29300, +0.00000, -0.06000, 0.04700),
    ]),
    "hip": np.array([
        (+0.00000, +0.06000, +0.00000, 0.04600),
    ]),
    "thigh": np.array([
        (-0.01700, -0.01225, -0.00000, 0.00000),
        (+0.01700, -0.01225, -0.00000, 0.00000),
        (-0.01700, -0.01225, -0.21300, 0.00000),
        (+0.01700, -0.01225, -0.21300, 0.00000),
    ]),
    "calf": np.array([
        (+0.00066, +0.00000, -0.01394, 0.01300),
        (+0.01934, +0.00000, -0.10606, 0.01300),
        (+0.02107, +0.00000, -0.12653, 0.01100),
        (+0.01893, +0.00000, -0.16947, 0.01100),
        (-0.00200, +0.00000, -0.21300, 0.02200),
    ]),
}
