"""Go2 backflip tracking environment: mjlab's tracking task (BeyondMimic) on the Go2, driven the
way a Unitree low-level command is driven (PD position target + dq + feedforward) at 50 Hz.

The actor observation is laid out like a proprioceptive walking policy (joint pos/vel, gyro,
projected gravity, last action, each with a 5-frame history and a 0-1 step sensor delay) plus the
tracking task's reference terms (next reference frame, base-orientation error). No base linear
velocity or base position error by default: the Go2 has no reliable estimate of either.
"""

from __future__ import annotations

from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs.mdp import dr
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationGroupCfg, ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.managers.termination_manager import TerminationTermCfg
from mjlab.sensor import ContactMatch, ContactSensorCfg
from mjlab.sim import MujocoCfg, SimulationCfg
from mjlab.tasks.tracking import mdp
from mjlab.tasks.tracking.mdp import MotionCommandCfg
from mjlab.tasks.tracking.tracking_env_cfg import make_tracking_env_cfg
from mjlab.utils.noise import UniformNoiseCfg as Unoise

from go2_backflip import constants as K
from go2_backflip.rl import mdp as go2_mdp
from go2_backflip.rl.actions import JointPositionFeedforwardActionCfg
from go2_backflip.rl.go2_robot import (
    GO2_ACTION_SCALE,
    GO2_BODY_NAMES,
    GO2_COLLISION_GEOMS,
    GO2_FEET,
    get_go2_robot_cfg,
)

MOTION_FILE = str(K.REFERENCE_DIR / "backflip_mjlab.npz")

# 50 Hz control (the DDS rate) from a 500 Hz physics step: the explicit PD in DcMotorActuator is
# integrated by the physics step, and kp = 60 on a 0.01 kg m^2 armature is marginal at 5 ms.
PHYSICS_DT = 0.002
DECIMATION = 10
HISTORY_LENGTH = 5  # 100 ms of proprioception, term-major (oldest -> newest), as the walking policy
OBS_DELAY_STEPS = (0, 1)  # 0-20 ms sensor latency
CMD_DELAY_STEPS = 3  # 0-6 ms command latency, in physics steps (the mj_track Monte-Carlo range)
# Floor clearance every non-foot geom should keep; the reference holds it (Config.body_clearance).
CLEARANCE_MARGIN = 0.03
# The head gets more, from the frame the reference leaves the ground. At touchdown it is the one
# part that still strikes the floor (~1 episode in 2000, ~2.5 kN), and at that rate the strike
# itself teaches nothing; ~1 % of landings bring it inside 30 mm, so a wider margin puts the
# slope where there are episodes to learn from. Not during the launch: the reference's own
# crouch brings the head to ~48 mm there, never strikes, and at 60 mm that phase alone cost
# -1.2 per step, ten times the landing's share.
HEAD_CLEARANCE_MARGIN = 0.06
# Scale on mjlab's six motion_* tracking rewards (stock weights sum to 5.5 with root_ori at 1).
TRACKING_WEIGHT = 0.5
# Weight on mdp.torque_headroom_cost (1 per joint at its torque clip).
TORQUE_HEADROOM_WEIGHT = -0.2
# What a failure termination costs, in units of return (rewards are scaled by the 20 ms step):
# a clean episode returns ~8, and a failure at touchdown already forfeits ~2.6 of it.
FAILURE_COST = 4.0

# A flip in flight cannot absorb the stock 0.5 m/s kicks; these are the reset-state (RSI) noise
# and the in-episode push, both.
VELOCITY_RANGE = {
    "x": (-0.3, 0.3), "y": (-0.3, 0.3), "z": (-0.1, 0.1),
    "roll": (-0.3, 0.3), "pitch": (-0.3, 0.3), "yaw": (-0.4, 0.4),
}
POSE_RANGE = {
    "x": (-0.05, 0.05), "y": (-0.05, 0.05), "z": (-0.01, 0.01),
    "roll": (-0.1, 0.1), "pitch": (-0.1, 0.1), "yaw": (-0.2, 0.2),
}


def _proprio(func, noise: float, params: dict | None = None, delay: bool = True) -> ObservationTermCfg:
    """A proprioceptive actor term: noisy, delayed, with history."""
    return ObservationTermCfg(
        func=func,
        params=params or {},
        noise=Unoise(n_min=-noise, n_max=noise),
        history_length=HISTORY_LENGTH,
        delay_min_lag=OBS_DELAY_STEPS[0] if delay else 0,
        delay_max_lag=OBS_DELAY_STEPS[1] if delay else 0,
    )


def _actor_terms(has_state_estimation: bool, delay: bool) -> dict[str, ObservationTermCfg]:
    terms = {
        # Reference: next frame's joint pos + vel (24) and the base-orientation error to it (6).
        "command": ObservationTermCfg(func=mdp.generated_commands, params={"command_name": "motion"}),
        "motion_anchor_ori_b": ObservationTermCfg(
            func=mdp.motion_anchor_ori_b, params={"command_name": "motion"},
            noise=Unoise(n_min=-0.05, n_max=0.05),
        ),
        # Proprioception, 5 frames each.
        "base_ang_vel": _proprio(mdp.builtin_sensor, 0.2, {"sensor_name": "robot/imu_ang_vel"}, delay),
        "projected_gravity": _proprio(mdp.projected_gravity, 0.05, delay=delay),
        "joint_pos": _proprio(mdp.joint_pos_rel, 0.03, {"biased": True}, delay),
        "joint_vel": _proprio(mdp.joint_vel_rel, 1.5, delay=delay),
        "actions": ObservationTermCfg(func=mdp.last_action, history_length=HISTORY_LENGTH),
    }
    if has_state_estimation:
        terms["motion_anchor_pos_b"] = ObservationTermCfg(
            func=mdp.motion_anchor_pos_b, params={"command_name": "motion"},
            noise=Unoise(n_min=-0.25, n_max=0.25),
        )
        terms["base_lin_vel"] = _proprio(mdp.builtin_sensor, 0.5, {"sensor_name": "robot/imu_lin_vel"}, delay)
    return terms


def _critic_terms() -> dict[str, ObservationTermCfg]:
    c = {"command_name": "motion"}
    return {
        "command": ObservationTermCfg(func=mdp.generated_commands, params=c),
        "motion_anchor_pos_b": ObservationTermCfg(func=mdp.motion_anchor_pos_b, params=c),
        "motion_anchor_ori_b": ObservationTermCfg(func=mdp.motion_anchor_ori_b, params=c),
        "body_pos": ObservationTermCfg(func=mdp.robot_body_pos_b, params=c),
        "body_ori": ObservationTermCfg(func=mdp.robot_body_ori_b, params=c),
        "base_lin_vel": ObservationTermCfg(func=mdp.builtin_sensor, params={"sensor_name": "robot/imu_lin_vel"}),
        "base_ang_vel": ObservationTermCfg(func=mdp.builtin_sensor, params={"sensor_name": "robot/imu_ang_vel"}),
        "projected_gravity": ObservationTermCfg(func=mdp.projected_gravity),
        "joint_pos": ObservationTermCfg(func=mdp.joint_pos_rel),
        "joint_vel": ObservationTermCfg(func=mdp.joint_vel_rel),
        "actions": ObservationTermCfg(func=mdp.last_action),
        "reference_contact": ObservationTermCfg(func=go2_mdp.reference_contact, params=c),
    }


def _events() -> dict[str, EventTermCfg]:
    robot = SceneEntityCfg("robot")
    feet = SceneEntityCfg("robot", geom_names=GO2_FEET)
    startup = lambda func, **params: EventTermCfg(func=func, mode="startup", params=params)
    return {
        # Payload / battery / inertia: mass and inertia scaled together, CoM shifted.
        "base_inertia": startup(dr.pseudo_inertia, asset_cfg=SceneEntityCfg("robot", body_names=("base",)),
                                alpha_range=(-0.1, 0.1), t_range=(-0.02, 0.02)),
        # Foot friction, per foot; torsional / rolling around the XML's 0.02 / 0.01.
        "foot_friction": startup(dr.geom_friction, asset_cfg=feet, operation="abs", axes=[0], ranges=(0.4, 1.2)),
        "foot_friction_spin": startup(dr.geom_friction, asset_cfg=feet, operation="abs", axes=[1],
                                      distribution="log_uniform", ranges=(5e-3, 5e-2)),
        "foot_friction_roll": startup(dr.geom_friction, asset_cfg=feet, operation="abs", axes=[2],
                                      distribution="log_uniform", ranges=(1e-3, 2e-2)),
        # Joint dynamics the TO model does not carry (STATUS.md: dry friction unmodelled).
        "joint_friction": startup(dr.joint_friction, asset_cfg=robot, operation="abs", ranges=(0.0, 0.3)),
        "joint_damping": startup(dr.joint_damping, asset_cfg=robot, operation="scale", ranges=(0.4, 2.0)),
        "joint_armature": startup(dr.joint_armature, asset_cfg=robot, operation="scale", ranges=(0.5, 2.0)),
        "encoder_bias": startup(dr.encoder_bias, asset_cfg=robot, bias_range=(-0.02, 0.02)),
        # Motor: gains and strength.
        "pd_gains": startup(dr.pd_gains, asset_cfg=robot, kp_range=(0.8, 1.25), kd_range=(0.75, 1.3), operation="scale"),
        "effort_limits": startup(dr.effort_limits, asset_cfg=robot, effort_limit_range=(0.85, 1.0), operation="scale"),
        # Gravity, per episode (emulated: constant m*dg on every body).
        "gravity_offset": EventTermCfg(func=go2_mdp.gravity_offset, mode="reset",
                                       params={"g_range": (-0.5, 0.5), "tilt_range": (-0.3, 0.3)}),
        # Pushes: velocity kicks (must not be a wrench, that would overwrite gravity_offset).
        "push_robot": EventTermCfg(func=mdp.push_by_setting_velocity, mode="interval",
                                   interval_range_s=(1.0, 3.0), params={"velocity_range": VELOCITY_RANGE}),
    }


def go2_backflip_tracking_env_cfg(
    has_state_estimation: bool = False,
    play: bool = False,
) -> ManagerBasedRlEnvCfg:
    cfg = make_tracking_env_cfg()
    delay = not play

    # -- scene -------------------------------------------------------------------------------
    cfg.scene.entities = {"robot": get_go2_robot_cfg(command_delay_max_lag=0 if play else CMD_DELAY_STEPS)}
    cfg.scene.num_envs = 4096
    cfg.scene.sensors = (
        ContactSensorCfg(
            name="self_collision",
            primary=ContactMatch(mode="subtree", pattern="base", entity="robot"),
            secondary=ContactMatch(mode="subtree", pattern="base", entity="robot"),
            fields=("found", "force"), reduce="none", num_slots=1, history_length=4,
        ),
        ContactSensorCfg(  # anything but a foot on the floor
            name="stray_ground",
            primary=ContactMatch(mode="geom", pattern=GO2_COLLISION_GEOMS, entity="robot"),
            secondary=ContactMatch(mode="body", pattern="terrain"),
            fields=("found", "force"), reduce="none", num_slots=1, history_length=DECIMATION,
        ),
    )

    # -- action ------------------------------------------------------------------------------
    cfg.actions = {
        "joint_pos": JointPositionFeedforwardActionCfg(  # key must stay "joint_pos" (ONNX export)
            entity_name="robot",
            actuator_names=(".*",),
            scale=GO2_ACTION_SCALE,
            use_default_offset=True,
            offset_mode="reference",
            ff_scale_range=None if play else (0.8, 1.2),
        )
    }

    # -- command -----------------------------------------------------------------------------
    motion = cfg.commands["motion"]
    assert isinstance(motion, MotionCommandCfg)
    motion.motion_file = MOTION_FILE
    motion.anchor_body_name = "base"
    motion.body_names = GO2_BODY_NAMES
    motion.pose_range = POSE_RANGE
    motion.velocity_range = VELOCITY_RANGE
    motion.joint_position_range = (-0.05, 0.05)
    motion.sampling_mode = "adaptive"

    # -- observations ------------------------------------------------------------------------
    cfg.observations = {
        "actor": ObservationGroupCfg(
            terms=_actor_terms(has_state_estimation, delay), concatenate_terms=True, enable_corruption=not play
        ),
        "critic": ObservationGroupCfg(terms=_critic_terms(), concatenate_terms=True, enable_corruption=False),
    }

    # -- events ------------------------------------------------------------------------------
    cfg.events = _events()

    # -- rewards -----------------------------------------------------------------------------
    cfg.rewards["motion_global_root_ori"].weight = 1.0  # the relative terms re-anchor by yaw, ill-posed mid-flip
    # The reference is an example of a feasible flip, not a schedule to keep. With the stock
    # weights tracking was 5.1 of the 5.0 net reward per step and every penalty together -0.11
    # (torque -0.007), so nothing but tracking steered the policy. Tracking is scaled down as a
    # block, which keeps its shape; the safety terms below are raised.
    for name in cfg.rewards:
        if name.startswith("motion_"):
            cfg.rewards[name].weight *= TRACKING_WEIGHT
    cfg.rewards["self_collisions"].weight = -20.0
    # Only feet may touch the floor. The termination below is the bar itself; this is the slope
    # that leads away from it: zero while every non-foot geom keeps CLEARANCE_MARGIN (which the
    # reference does, Config.body_clearance), 1 at touching. A contact-force penalty cannot do
    # this job: the rear shanks lie down onto the floor at touchdown while the feet carry the
    # load, so the contact is real but nearly force-free.
    cfg.rewards["ground_clearance"] = RewardTermCfg(
        func=go2_mdp.ground_clearance_cost, weight=-40.0,
        params={"margin": CLEARANCE_MARGIN,
                "margins_once_airborne": {"head_sphere": HEAD_CLEARANCE_MARGIN, "head_cyl": HEAD_CLEARANCE_MARGIN}},
    )
    # Sum of squared joint torques: ~215 N^2 m^2 standing, ~600 through launch and landing.
    cfg.rewards["joint_torques"] = RewardTermCfg(func=mdp.joint_torques_l2, weight=-2e-4)
    # The L2 term above is paid mostly for torque the flip needs and did not move the peaks (the
    # calves ride their clip through the launch). This one is zero below 90 % of what each motor
    # can deliver at its present speed and 1 per joint at the clip.
    cfg.rewards["torque_headroom"] = RewardTermCfg(
        func=go2_mdp.torque_headroom_cost, weight=TORQUE_HEADROOM_WEIGHT, params={"fraction": 0.9}
    )
    # A non-foot geom on the floor ends the episode (`stray_contact` below) and costs
    # FAILURE_COST on top of the reward it forfeits. Every failure termination carries it, not
    # only that one: tumbling out through `anchor_ori` must not be the cheaper way to end a bad
    # flip.
    cfg.rewards["failure"] = RewardTermCfg(func=mdp.is_terminated, weight=-FAILURE_COST / (PHYSICS_DT * DECIMATION))

    # -- terminations ------------------------------------------------------------------------
    cfg.terminations["motion_finished"] = TerminationTermCfg(
        func=go2_mdp.motion_finished, params={"command_name": "motion"}, time_out=True
    )
    # No termination on body tracking error: the reference is an example of a feasible flip, not
    # a schedule. Under randomisation ~0.4 % of episodes arrive ~70 mm high and a frame late,
    # put a rear calf 0.25 m off the reference in z one step before touchdown, and then land
    # clean. The anchor terms stay: they catch a base that has left the motion altogether.
    cfg.terminations.pop("ee_body_pos")
    cfg.terminations["stray_contact"] = TerminationTermCfg(
        func=go2_mdp.stray_contact, params={"sensor_name": "stray_ground"}
    )
    cfg.terminations["nan"] = TerminationTermCfg(func=mdp.nan_detection)

    # -- sim ---------------------------------------------------------------------------------
    cfg.sim = SimulationCfg(
        nconmax=48, njmax=300,
        mujoco=MujocoCfg(timestep=PHYSICS_DT, cone="elliptic", impratio=100.0, iterations=10, ls_iterations=20),
    )
    cfg.decimation = DECIMATION
    cfg.episode_length_s = 4.0  # > the 3.4 s clip: motion_finished, not time_out, ends an episode
    cfg.viewer.body_name = "base"
    cfg.viewer.distance = 2.0

    if play:
        cfg.episode_length_s = int(1e9)
        for key in ("push_robot", "gravity_offset", "base_inertia", "foot_friction", "foot_friction_spin",
                    "foot_friction_roll", "joint_friction", "joint_damping", "joint_armature", "encoder_bias",
                    "pd_gains", "effort_limits"):
            cfg.events.pop(key, None)
        motion.pose_range = {}
        motion.velocity_range = {}
        motion.joint_position_range = (0.0, 0.0)
        motion.sampling_mode = "start"

    return cfg
