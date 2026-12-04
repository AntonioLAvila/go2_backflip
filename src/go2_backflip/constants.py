"""Shared Go2 constants and the Drake <-> MuJoCo state mapping.

Single source of truth for both the Drake TO and the mjlab RL config, so the two
stages cannot drift apart. Poses here mirror the <keyframe> block in go2.xml.

The actuator envelope lives ONLY here -- the MJCF deliberately carries just the flat box.
torque_speed_bound() is the checker; torque_speed_halfplanes() is the convex set inside it that
an NLP can hold. Both read the same constants, so they cannot drift.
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
# Ratings from Unitree's Go2 URDF, carried verbatim by go2.xml (`forcerange`): verify_parity
# Check A compares Drake's effort_limit against MuJoCo's forcerange, and mj_divergence.py clips
# against these. They are the outer box, not what a joint can deliver while moving -- that is
# the torque-speed envelope below.
PEAK_TORQUE = {"hip": 23.7, "thigh": 23.7, "calf": 45.43}      # N.m
MAX_SPEED = {"hip": 30.1, "thigh": 30.1, "calf": 15.7}         # rad/s

# The calf motor drives the knee through a linkage; hip and thigh are direct. The URDF gives
# the ratio twice over (45.43 / 23.7 = 30.1 / 15.7 = 1.917): torque up, speed down.
LINKAGE = {"hip": 1.0, "thigh": 1.0, "calf": 45.43 / 23.7}

# Torque-speed envelope of the Go2's motor, at the motor output (before the calf linkage).
# Source: Unitree's own actuator model for this robot, `UnitreeActuatorCfg_Go2HV` in
# unitree_rl_lab (source/unitree_rl_lab/unitree_rl_lab/assets/robots/unitree_actuators.py):
# X1 "maximum speed at full torque (T-N curve knee point)", X2 "no-load speed test", Y1 / Y2
# "peak torque test" with torque and speed in the same / opposite direction. Flat at the peak
# up to the knee, then linear to zero at the no-load speed. The bus voltage of those tests is
# not stated, and Unitree applies the four numbers to all twelve joints; here the calf gets them
# through LINKAGE, which lands on the URDF's 15.7 rad/s and 45 N.m.
#
# This is NOT the GO-M8010-6 bench curve (support.unitree.com Motor SDK guide, 24 V) scaled to
# the Go2's 28.8-33.6 V pack. That curve says full torque to 16.4 rad/s at 24 V and, since its
# no-load speed scales with bus voltage, to 27 rad/s at 33 V -- far outside what Unitree
# models for the Go2. tools/motor_curve.py holds the digitized curve and the comparison.
# Until someone measures a Go2 joint, the vendor's Go2 numbers are the design basis.
MOTOR_KNEE_SPEED = 13.5        # rad/s
MOTOR_NO_LOAD_SPEED = 30.0     # rad/s
MOTOR_PEAK_DRIVING = 20.2      # N.m, torque and speed in the same direction
MOTOR_PEAK_BRAKING = 23.4      # N.m, torque opposing speed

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


def _per_joint(table: dict[str, float]) -> np.ndarray:
    return np.array([table[joint_kind(n)] for n in JOINT_NAMES])


def hardware_torque_limits() -> np.ndarray:
    """URDF / MJCF peak torque per actuator: the outer box (go2.xml's forcerange)."""
    return _per_joint(PEAK_TORQUE)


def speed_limits() -> np.ndarray:
    """URDF speed rating per joint; within 0.3 % of the envelope's no-load speed."""
    return _per_joint(MAX_SPEED)


def drive_torque_limits() -> np.ndarray:
    """Peak torque a joint can deliver in the direction it is moving, below the knee speed."""
    return MOTOR_PEAK_DRIVING * _per_joint(LINKAGE)


def torque_speed_bound(qd: np.ndarray, tau: np.ndarray | None = None,
                       derate_braking: bool = False) -> np.ndarray:
    """Largest |tau| each joint delivers at joint speed qd.

    Driving (tau and qd share a sign, or tau not given): MOTOR_PEAK_DRIVING up to the knee
    speed, then linear to zero at the no-load speed -- the bus voltage runs out against back-EMF.
    Braking: MOTOR_PEAK_BRAKING at any speed. A back-driven motor is helped by its back-EMF, not
    limited by it, so only the current limit applies.

    Unitree's simulation clip (unitree_rl_lab `UnitreeActuator._clip_effort`) fades braking
    above the knee as well. derate_braking=True reproduces it verbatim; mj_track carries it as a
    perturbation because it decides whether the landing is clean.
    """
    r = _per_joint(LINKAGE)
    braking = np.zeros(np.shape(qd), bool) if tau is None else np.asarray(tau) * qd < 0
    w = np.abs(qd) * r                                         # motor-side speed
    fade = np.clip((MOTOR_NO_LOAD_SPEED - w) / (MOTOR_NO_LOAD_SPEED - MOTOR_KNEE_SPEED), 0.0, 1.0)
    return np.where(braking, MOTOR_PEAK_BRAKING * r * (fade if derate_braking else 1.0),
                    MOTOR_PEAK_DRIVING * r * fade)


def torque_speed_halfplanes(sf: float = 1.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(u_max, k, tau_stall): the envelope in a form an NLP can hold, scaled by sf.

    abs(), clip() and the driving/braking switch are non-smooth, so torque_speed_bound cannot be
    a constraint. This is the largest convex set inside it, six half-planes per joint, linear in
    (tau, qd):

        -u_max <= tau <= u_max
        |tau + k*qd| <= tau_stall          (derates driving above the knee)
        |tau - k*qd| <= tau_stall          (derates braking above the knee)

    It equals torque_speed_bound wherever the joint drives. Braking is capped at the driving
    peak rather than the higher braking one, which is the only place the two differ
    (tools/check_envelope.py). sf scales torque, not speed: every line still reaches zero at the
    no-load speed.
    """
    r = _per_joint(LINKAGE)
    u_max = sf * MOTOR_PEAK_DRIVING * r
    k = u_max * r / (MOTOR_NO_LOAD_SPEED - MOTOR_KNEE_SPEED)
    return u_max, k, k * MOTOR_NO_LOAD_SPEED / r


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
