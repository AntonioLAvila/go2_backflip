"""Score a trained backflip policy from the start of the clip.

    uv run tools/rl_eval.py [checkpoint.pt] [--num-envs 1024] [--nominal]

The RL-side counterpart of `tools/mj_track.py --monte-carlo`. Training metrics average over
episodes that start anywhere in the clip (adaptive sampling); this rolls every environment from
frame 0 to the end once and counts what a deployment would see: did it rotate, land and stand,
and did anything but a foot touch the floor.

By default the environment is the training one (domain randomisation, observation noise,
pushes) except that episodes start at frame 0; --nominal switches all of that off.

"Landed": the episode ends by `motion_finished` alone, rotated ~360 deg, tilt < 15 deg, base
above 0.20 m. Unlike mj_track's, it does not ask for the reference's final leg pose: the
reference is an example, and the stands that miss it by more than 0.35 rad (rear legs straighter,
base ~35 mm higher) hold for 5 s more under pushes without exception; the error is still
printed. "Clean" is the bar: landed, and no geom but a foot touched the floor in any physics substep, at any force. Exit
status 0 iff every env lands clean. Next to the contacts it prints how close each non-foot geom
came to the floor (`mdp.ground_clearance`, sampled every control step), which is the margin a
clean landing has left.
The checkpoint defaults to the newest one under logs/rsl_rl/go2_backflip/.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
from pathlib import Path

import mjlab  # noqa: F401  (loads the mjlab.tasks entry points, including go2_backflip.rl)
import torch
from mjlab.envs import ManagerBasedRlEnv
from mjlab.rl import MjlabOnPolicyRunner, RslRlVecEnvWrapper
from mjlab.tasks.registry import load_env_cfg, load_rl_cfg, load_runner_cls
from mjlab.tasks.tracking.mdp import MotionCommand

import go2_backflip.rl  # noqa: F401
from go2_backflip import constants as K
from go2_backflip.rl import TASK_ID, mdp


def newest_checkpoint() -> Path:
    runs = sorted((K.REPO_ROOT / "logs" / "rsl_rl" / "go2_backflip").glob("*/model_*.pt"),
                  key=lambda p: (p.parent.name, int(p.stem.split("_")[1])))
    if not runs:
        raise SystemExit("no checkpoint under logs/rsl_rl/go2_backflip/ -- pass one explicitly")
    return runs[-1]


def pitch(quat: torch.Tensor) -> torch.Tensor:
    w, x, y, z = quat.unbind(-1)
    return torch.atan2(-2 * (x * z - w * y), 1 - 2 * (y * y + z * z))


def rollout(env: RslRlVecEnvWrapper, policy) -> dict[str, torch.Tensor]:
    """One episode per env from frame 0. Returns per-env outcomes."""
    raw = env.unwrapped
    robot, stray = raw.scene["robot"], raw.scene["stray_ground"]
    cmd = raw.command_manager.get_term("motion")
    assert isinstance(cmd, MotionCommand)
    q_end = cmd.motion.joint_pos[-1]
    terms = raw.termination_manager.active_terms
    n, dev = raw.num_envs, raw.device

    obs, _ = env.reset()
    alive = torch.ones(n, dtype=torch.bool, device=dev)
    rot = torch.zeros(n, device=dev)
    prev = pitch(robot.data.root_link_quat_w)
    out = dict(stray=torch.zeros(n, dtype=torch.bool, device=dev), steps=torch.zeros(n, device=dev),
               torque=torch.zeros(n, device=dev), ended_by=torch.full((n,), -1, device=dev),
               tilt=torch.zeros(n, device=dev), height=torch.zeros(n, device=dev),
               legs_err=torch.zeros(n, device=dev), rot=torch.zeros(n, device=dev))
    n_geom = len(stray.primary_names)
    touched = torch.zeros(n, n_geom, dtype=torch.bool, device=dev)
    first = torch.full((n, n_geom), -1, device=dev)          # step of the first touch
    force = torch.zeros(n, n_geom, device=dev)                # peak contact force
    count = torch.zeros(n, n_geom, device=dev)                # steps in contact
    geoms = mdp.stray_geom_names(raw)
    gap = torch.full((n, len(geoms)), torch.inf, device=dev)  # least floor clearance
    gap_step = torch.zeros(n, len(geoms), dtype=torch.long, device=dev)
    for step in range(cmd.motion.time_step_total + 10):
        # The state an env is scored on is the one before its last step: step() resets a
        # finished env before returning, so what comes back is already the next episode.
        quat = robot.data.root_link_quat_w
        now = pitch(quat)
        rot = torch.where(alive, rot + torch.atan2(torch.sin(now - prev), torch.cos(now - prev)), rot)
        prev = now
        up = 1 - 2 * (quat[:, 1] ** 2 + quat[:, 2] ** 2)
        snap = dict(tilt=torch.rad2deg(torch.acos(up.clamp(-1, 1))), height=robot.data.root_link_pos_w[:, 2],
                    legs_err=(robot.data.joint_pos - q_end).abs().amax(-1), rot=torch.rad2deg(rot))
        for k, v in snap.items():
            out[k] = torch.where(alive, v, out[k])

        now_gap = mdp.ground_clearance(raw)
        lower = alive[:, None] & (now_gap < gap)
        gap, gap_step = torch.where(lower, now_gap, gap), torch.where(lower, step, gap_step)

        with torch.no_grad():
            obs, _, dones, _ = env.step(policy(obs))
        # Every physics substep of the control step, not only the last one.
        f = stray.data.force_history.norm(dim=-1).amax(dim=-1)
        hit = alive[:, None] & ((stray.data.found > 0) | (f > 0))
        first = torch.where(hit & ~touched, step, first)
        touched |= hit
        count += hit
        force = torch.maximum(force, torch.where(hit, f, 0))
        out["steps"] += alive
        out["torque"] = torch.maximum(out["torque"], torch.where(alive, robot.data.actuator_force.abs().amax(-1), 0))
        ending = alive & dones.bool()
        for i, name in enumerate(terms):
            hit = ending & raw.termination_manager.get_term(name) & (out["ended_by"] < 0)
            out["ended_by"][hit] = i
        alive &= ~ending
        if not alive.any():
            break
    out["finished"] = out["ended_by"] == terms.index("motion_finished")
    out["landed"] = (out["finished"] & ((out["rot"].abs() - 360).abs() < 25) & (out["tilt"] < 15)
                     & (out["height"] > 0.20))
    out["stray"] = touched.any(-1)
    out["touched"] = {}
    for i, name in enumerate(stray.primary_names):
        m = touched[:, i] & out["landed"]
        if m.any():
            out["touched"][name] = dict(
                envs=int(m.sum()), first=first[m, i].float().quantile(torch.tensor([0.05, 0.5, 0.95], device=dev)),
                steps=count[m, i].median().item(), force=force[m, i].median().item(), force_max=force[m, i].max().item(),
                over5=int((force[m, i] > 5.0).sum()))
    out["gap"], out["gap_step"], out["geoms"] = gap, gap_step, geoms
    out["terms"] = terms
    return out


def report(name: str, r: dict) -> None:
    n = r["landed"].numel()
    pct = lambda m: f"{100 * m.float().mean().item():5.1f} %"  # noqa: E731
    print(f"\n{name}")
    print(f"  landed                 {pct(r['landed'])}   ({int(r['landed'].sum())} of {n})")
    print(f"  clean (only feet touch) {pct(r['landed'] & ~r['stray'])}")
    ends = ", ".join(f"{t} {int((r['ended_by'] == i).sum())}" for i, t in enumerate(r["terms"])
                     if (r["ended_by"] == i).any())
    print(f"  episodes ended by      {ends}" + (f", still running {int((r['ended_by'] < 0).sum())}"
                                                if (r["ended_by"] < 0).any() else ""))
    f = r["finished"]
    if f.any():
        print(f"  of those that finished: rotation {r['rot'][f].mean():.1f} +- {r['rot'][f].std():.1f} deg, "
              f"final tilt median {r['tilt'][f].median():.1f} / worst {r['tilt'][f].max():.1f} deg, "
              f"legs err median {r['legs_err'][f].median():.3f} / worst {r['legs_err'][f].max():.3f} rad")
    for g, h in sorted(r["touched"].items(), key=lambda kv: -kv[1]["envs"]):
        a, b, c = (int(x) for x in h["first"])
        print(f"    {g:14s} {h['envs']:4d} envs, first touch at step {b} (5-95 %: {a}-{c}), {h['steps']:.0f} steps, "
              f"peak force median {h['force']:.0f} N / max {h['force_max']:.0f} N, {h['over5']} above 5 N")
    ok = r["landed"]
    if ok.any():
        gap, worst = r["gap"][ok] * 1e3, (r["gap"][ok] * 1e3).amin(-1)
        print(f"  least floor clearance of anything but a foot, landed envs: median {worst.median():.1f} mm, "
              f"worst {worst.min():.1f} mm; below 20 / 10 / 5 / 0 mm in "
              + " / ".join(str(int((worst < x).sum())) for x in (20, 10, 5, 0)) + " envs")
        for i in gap.amin(0).argsort()[:6].tolist():
            q = gap[:, i].quantile(torch.tensor([0.01, 0.5], device=gap.device))
            print(f"    {r['geoms'][i]:14s} min {gap[:, i].min():6.1f} mm, 1 % {q[0]:6.1f} mm, median {q[1]:6.1f} mm, "
                  f"at step {int(r['gap_step'][ok][:, i].median())}")
    print(f"  peak joint torque      median {r['torque'].median():.1f} / max {r['torque'].max():.1f} N.m")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("checkpoint", nargs="?", type=Path, default=None)
    ap.add_argument("--task", default=TASK_ID)
    ap.add_argument("--num-envs", type=int, default=1024)
    ap.add_argument("--nominal", action="store_true", help="no domain randomisation, noise, delay or pushes")
    ap.add_argument("--device", default="cuda:0" if torch.cuda.is_available() else "cpu")
    args = ap.parse_args()
    ckpt = args.checkpoint or newest_checkpoint()

    cfg = load_env_cfg(args.task, play=args.nominal)
    cfg.scene.num_envs = args.num_envs
    cfg.commands["motion"].sampling_mode = "start"
    # Training ends an episode at the first stray contact. Here it runs on, so that a graze and
    # a crash stay distinguishable: "landed" and "clean" are scored separately below.
    cfg.terminations.pop("stray_contact", None)
    agent_cfg = load_rl_cfg(args.task)
    env = RslRlVecEnvWrapper(ManagerBasedRlEnv(cfg, device=args.device), clip_actions=agent_cfg.clip_actions)

    runner = (load_runner_cls(args.task) or MjlabOnPolicyRunner)(env, asdict(agent_cfg), device=args.device)
    runner.load(str(ckpt), load_cfg={"actor": True}, strict=True, map_location=args.device)
    trained = runner.get_inference_policy(device=args.device)

    print(f"checkpoint {ckpt}")
    print(f"{args.num_envs} envs, {'nominal' if args.nominal else 'training randomisation'}, every episode from frame 0")
    r = rollout(env, trained)
    report("trained policy", r)
    return 0 if bool((r["landed"] & ~r["stray"]).all()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
