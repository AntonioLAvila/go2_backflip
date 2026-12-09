"""MDP terms the stock tracking task lacks: a clip-end truncation, gravity randomisation, a
privileged contact-schedule observation, the floor clearance of everything that is not a foot,
and how far each motor is driven into the top of its torque-speed envelope."""

from __future__ import annotations

from typing import TYPE_CHECKING, cast

import mujoco
import numpy as np
import torch
from mjlab.actuator.dc_actuator import DcMotorActuator, dc_motor_clip
from mjlab.entity import Entity
from mjlab.envs.mdp.events import resolve_env_ids
from mjlab.managers.event_manager import requires_model_fields
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.tasks.tracking.mdp import MotionCommand
from mjlab.utils.lab_api.math import quat_apply_inverse, sample_uniform

from go2_backflip.rl.go2_robot import GO2_COLLISION_GEOMS

if TYPE_CHECKING:
    from mjlab.envs import ManagerBasedRlEnv

_ROBOT = SceneEntityCfg("robot")


def motion_finished(env: ManagerBasedRlEnv, command_name: str = "motion") -> torch.Tensor:
    """True on the clip's last frame. Register with ``time_out=True``.

    A backflip is not cyclic: without this, ``MotionCommand`` wraps around at the end of the clip
    and teleports the robot to a random frame mid-episode. Terminations are evaluated before the
    command update in ``ManagerBasedRlEnv.step``, so this fires first. As a time-out it is a
    truncation: no failure penalty, and the adaptive frame sampler does not count it as a fall.
    """
    cmd = cast(MotionCommand, env.command_manager.get_term(command_name))
    return cmd.time_steps >= cmd.motion.time_step_total - 1


@requires_model_fields("body_mass")
def gravity_offset(
    env: ManagerBasedRlEnv,
    env_ids: torch.Tensor | None,
    g_range: tuple[float, float] = (-0.5, 0.5),
    tilt_range: tuple[float, float] = (-0.3, 0.3),
    asset_cfg: SceneEntityCfg = _ROBOT,
) -> None:
    """Gravity randomisation, emulated. Use with ``mode="reset"``.

    mjlab cannot batch ``opt.gravity`` per world, but a gravity perturbation dg is physically the
    constant world-frame force ``m_b * dg`` on every body, which ``xfrc_applied`` provides and
    which persists for the episode (``Entity.reset`` does not clear it; the next reset overwrites
    it). ``g_range`` is the vertical component, ``tilt_range`` the x/y components, in m/s^2.
    Reads the (possibly randomised) per-world masses, so it composes with ``pseudo_inertia``.
    Do not combine with another wrench-writing event on the same bodies.
    """
    env_ids = resolve_env_ids(env, env_ids)
    asset: Entity = env.scene[asset_cfg.name]
    body_ids = asset.indexing.body_ids
    mass = env.sim.model.body_mass
    if mass.ndim == 1:
        m = mass[body_ids].unsqueeze(0).expand(len(env_ids), -1)
    else:
        m = mass[env_ids.long()[:, None], body_ids[None, :]]
    n = len(env_ids)
    dg = torch.stack(
        [
            sample_uniform(*tilt_range, (n,), env.device),
            sample_uniform(*tilt_range, (n,), env.device),
            sample_uniform(*g_range, (n,), env.device),
        ],
        dim=-1,
    )
    forces = m.to(torch.float32)[..., None] * dg[:, None, :]
    asset.write_external_wrench_to_sim(forces, torch.zeros_like(forces), env_ids=env_ids)


class reference_contact:
    """The clip's planned foot-contact flags at the current frame (privileged, critic-only).

    Class-based so the npz is read once; mjlab instantiates class terms with ``(cfg, env)``.
    """

    def __init__(self, cfg: ObservationTermCfg, env: ManagerBasedRlEnv):
        cmd = cast(MotionCommand, env.command_manager.get_term(cfg.params.get("command_name", "motion")))
        data = np.load(cmd.cfg.motion_file)
        contact = np.asarray(data["contact"], dtype=np.float32)
        if contact.shape[0] != cmd.motion.time_step_total:
            raise ValueError("contact frame count differs from the motion's")
        self._contact = torch.tensor(contact, device=env.device)
        self._cmd = cmd

    def __call__(self, env: ManagerBasedRlEnv, command_name: str = "motion") -> torch.Tensor:
        del env, command_name
        return self._contact[self._cmd.time_steps]


def _stray_geoms(env: ManagerBasedRlEnv, asset: Entity):
    """The non-foot collision geoms as support functions, read once from the compiled model.

    Returns (body index [M], centre in the body frame [M, 3], geom axes in the body frame
    [M, 3, 3] (columns), box/axial half-extents [M, 3], rim radius [M], sphere radius [M],
    names). With ``w`` the world-z components of a geom's three axes, its lowest point is

        centre_z - half . |w| - rim * sqrt(wx^2 + wy^2) - sphere

    which is exact for a sphere (sphere = r), a capsule (half = (0, 0, h), sphere = r), a
    cylinder (half = (0, 0, h), rim = r) and a box (half = size) -- every primitive go2.xml uses.
    """
    cached = getattr(env, "_go2_stray_geoms", None)
    if cached is not None:
        return cached
    m = env.sim.mj_model
    body_index = {name: i for i, name in enumerate(asset.body_names)}
    T = mujoco.mjtGeom
    body, centre, axes, half, rim, sphere, names = [], [], [], [], [], [], []
    for g in range(m.ngeom):
        name = (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, g) or "").split("/")[-1]
        if name not in GO2_COLLISION_GEOMS:
            continue
        size, kind = m.geom_size[g], m.geom_type[g]
        if kind == T.mjGEOM_SPHERE:
            h, r, c = (0, 0, 0), 0.0, size[0]
        elif kind == T.mjGEOM_CAPSULE:
            h, r, c = (0, 0, size[1]), 0.0, size[0]
        elif kind == T.mjGEOM_CYLINDER:
            h, r, c = (0, 0, size[1]), size[0], 0.0
        elif kind == T.mjGEOM_BOX:
            h, r, c = tuple(size), 0.0, 0.0
        else:
            raise ValueError(f"{name}: no support function for geom type {kind}; add it here")
        rot = np.zeros(9)
        mujoco.mju_quat2Mat(rot, m.geom_quat[g])
        body.append(body_index[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.geom_bodyid[g]).split("/")[-1]])
        centre.append(m.geom_pos[g].copy()); axes.append(rot.reshape(3, 3)); half.append(h)
        rim.append(r); sphere.append(c); names.append(name)
    missing = set(GO2_COLLISION_GEOMS) - set(names)
    if missing:
        raise ValueError(f"collision geoms not in the model: {sorted(missing)}")
    f = lambda x: torch.tensor(np.array(x), dtype=torch.float32, device=env.device)  # noqa: E731
    out = (torch.tensor(body, device=env.device), f(centre), f(axes), f(half), f(rim), f(sphere), tuple(names))
    env._go2_stray_geoms = out  # pyright: ignore[reportAttributeAccessIssue]
    return out


def stray_geom_names(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg = _ROBOT) -> tuple[str, ...]:
    """Column labels of `ground_clearance`."""
    return _stray_geoms(env, env.scene[asset_cfg.name])[-1]


def ground_clearance(env: ManagerBasedRlEnv, asset_cfg: SceneEntityCfg = _ROBOT) -> torch.Tensor:
    """[B, M] height of the lowest point of each non-foot collision geom above the floor.

    Zero is touching, negative is penetrating; the floor is the flat terrain at the env origin.
    The quantity the trajectory optimizer constrains (`Config.body_clearance`) and the audit
    measures with `mj_geomDistance`, computed in closed form so it is cheap enough for a reward.
    """
    asset: Entity = env.scene[asset_cfg.name]
    body, centre, axes, half, rim, sphere, _ = _stray_geoms(env, asset)
    pos = asset.data.body_link_pos_w[:, body]                              # [B, M, 3]
    quat = asset.data.body_link_quat_w[:, body]                            # [B, M, 4]
    n = pos.shape[0]
    up = torch.zeros_like(pos)
    up[..., 2] = 1.0
    up_b = quat_apply_inverse(quat, up)                                    # world z in the body frame
    z = pos[..., 2] + (up_b * centre.expand(n, -1, -1)).sum(-1)
    w = torch.einsum("bmi,mij->bmj", up_b, axes)                           # world z along each geom axis
    drop = (half * w.abs()).sum(-1) + rim * torch.linalg.vector_norm(w[..., :2], dim=-1) + sphere
    return z - drop - env.scene.env_origins[:, 2:3]


class ground_clearance_cost:
    """How far a non-foot geom has come inside its margin of the floor, as a fraction of it.

    0 while everything keeps its margin clear, 1 at touching, above 1 when pressed in; the worst
    geom counts. A contact penalty alone only speaks once the robot has already touched; this
    slopes up beforehand, so the policy learns to hold a margin instead of living on the edge of
    one.

    ``margin`` is every geom's. ``margins_once_airborne`` (keys are ``GO2_COLLISION_GEOMS``
    entries) replaces it for the named geoms from the clip's first frame with no foot planned on
    the ground until its end, i.e. through flight and landing and not through the launch crouch,
    where the reference itself may come closer than a margin meant for touchdown.

    Class-based so the contact schedule is read once; mjlab instantiates class terms with
    ``(cfg, env)``.
    """

    def __init__(self, cfg: RewardTermCfg, env: ManagerBasedRlEnv):
        p = cfg.params
        margin, late = p.get("margin", 0.02), p.get("margins_once_airborne") or {}
        names = stray_geom_names(env, p.get("asset_cfg", _ROBOT))
        unknown = set(late) - set(names)
        if unknown:
            raise ValueError(f"margins for geoms that are not non-foot collision geoms: {sorted(unknown)}")
        per_geom = [[margin] * len(names), [late.get(n, margin) for n in names]]
        self._margins = torch.tensor(per_geom, dtype=torch.float32, device=env.device)   # [2, M]
        cmd = cast(MotionCommand, env.command_manager.get_term(p.get("command_name", "motion")))
        airborne = np.asarray(np.load(cmd.cfg.motion_file)["contact"]).sum(-1) == 0
        if airborne.shape[0] != cmd.motion.time_step_total:
            raise ValueError("contact frame count differs from the motion's")
        if late and not airborne.any():
            raise ValueError("margins_once_airborne given, but the clip is never airborne")
        first = int(airborne.argmax()) if airborne.any() else airborne.shape[0]
        self._late = torch.arange(airborne.shape[0], device=env.device) >= first         # [T]
        self._cmd = cmd

    def __call__(self, env: ManagerBasedRlEnv, margin: float = 0.02,
                 margins_once_airborne: dict[str, float] | None = None, command_name: str = "motion",
                 asset_cfg: SceneEntityCfg = _ROBOT) -> torch.Tensor:
        del margin, margins_once_airborne, command_name
        frame = self._cmd.time_steps.clamp(max=self._late.shape[0] - 1)
        m = self._margins[self._late[frame].long()]                                       # [B, M]
        return ((m - ground_clearance(env, asset_cfg)).clamp(min=0.0) / m).amax(dim=-1)


def stray_contact(env: ManagerBasedRlEnv, sensor_name: str = "stray_ground") -> torch.Tensor:
    """[B] bool: a non-foot geom touched the floor during the last control step, at any force.

    Reads every physics substep the sensor kept (`history_length` = decimation), not only the
    last: a strike can begin and end inside one 20 ms control step.
    """
    data = env.scene[sensor_name].data
    hit = (data.found > 0).any(dim=-1)
    if data.force_history is not None:
        hit |= (data.force_history.norm(dim=-1) > 0.0).flatten(1).any(dim=-1)
    return hit


def torque_headroom_cost(env: ManagerBasedRlEnv, fraction: float = 0.9,
                         asset_cfg: SceneEntityCfg = _ROBOT) -> torch.Tensor:
    """How far the applied torques reach into the top ``1 - fraction`` of the motors' envelope.

    Per joint: 0 while ``|tau| <= fraction * bound``, rising linearly to 1 at ``|tau| = bound``
    on the flat part of the curve, where ``bound`` is what *this episode's* motor delivers at the
    joint's present speed -- the actuator's own clip, with its randomised ``force_limit``, so a
    weak motor that is saturating is seen as saturating. Above the knee speed the driving bound
    fades and the cost at the clip fades with it (the band is measured in N.m, as a fraction of
    ``force_limit``, not as a ratio to a bound that goes to zero). Summed over joints.

    The reference is planned inside ``Config.torque_sf`` = 0.90 of the envelope precisely so a
    tracking controller has the rest to correct with; this charges for spending it. Sampled once
    per control step, like every reward: the torque is the last physics substep's, clipped at the
    speed that substep began with, while the speed read here is the one it ended with. Across an
    impact those differ, hence the cap of 1 per joint.
    """
    asset: Entity = env.scene[asset_cfg.name]
    cost = torch.zeros(env.num_envs, device=env.device)
    for act in asset.actuators:
        assert isinstance(act, DcMotorActuator)
        tau = asset.data.actuator_force[:, act.ctrl_ids]
        vel = asset.data.joint_vel[:, act.target_ids]
        big = torch.full_like(tau, torch.inf)
        args = (act.saturation_effort, act.velocity_limit_motor, act.force_limit, vel)
        bound = torch.where(tau >= 0, dc_motor_clip(big, *args), -dc_motor_clip(-big, *args)).clamp(min=0.0)
        band = (1.0 - fraction) * act.force_limit
        cost += ((tau.abs() - fraction * bound) / band).clamp(0.0, 1.0).sum(dim=-1)
    return cost
