# Backflip trajectory optimization — status

Living log for the current (sagittal / CasADi) formulation. The Drake formulation it replaced,
and its three weeks of logs, were deleted on 2026-09-19; see git history before `30f0d0a`.

## Where it stands (2026-12-03)

Re-shipped a second time on 2026-12-03 with a new torque-speed envelope: Unitree's own Go2
actuator model (`UnitreeActuatorCfg_Go2HV`, `unitree_rl_lab`) instead of the GO-M8010-6 bench
curve. At the hip/thigh that is 20.2 N·m driving (was 23.7), full torque to 13.5 rad/s (was
17.2), zero at 30 rad/s; the calf gets the same through its 1.917 linkage. The optimizer plans
inside 90 % of it and now enforces it at every eighth of an interval. Effect: sweep 18/19 (the
new 19th case, Unitree's braking derate, lands with the rear knees grazing), Monte Carlo still
100 % landed, clean 49 % → 34 %. The cost is not comparable with earlier entries: torque is
normalised by the new, lower `u_max`.

Re-shipped on 2026-12-03 after `go2.xml`'s joint dynamics were corrected to Unitree's own
simulation values: damping 0.05 → 0.1 N·m·s/rad, and frictionloss 0.2 N·m added. Neither value
is measured; both are placeholders until a sys-id (`constants.py`). The optimizer sees the new
damping; dry friction is outside its model and acts on the tracking controller as a
disturbance. Effect: sweep unchanged (17/18), Monte Carlo still 100 % landed, clean
54 % → 49 %, peak torques up ~0.3 N·m.

`reference/backflip.npz` — 928 samples, 1.854 s: load 0.518, launch 0.295, flight
0.408, absorb 0.634. Apex base height 0.60 m. Cold start, IPOPT `Solve_Succeeded` in 63
iterations (~6 s in IPOPT, ~40 s wall including CasADi graph construction), constraint violation
1e-8, dual infeasibility ~1e-10.

| | old Drake reference (2026-09-06) | current |
|---|---|---|
| IPOPT `is_success()` | never (dual inf. floor ~3, viol 0.58) | yes, from a cold start |
| time to a solution | hours of chained restart bursts | ~40 s |
| audit | 11/11 at knots; tape over hardware envelope by 0.51 N·m | 17/17 on the 500 Hz tape, 0.8 N·m *inside* the hardware envelope (rear calf at lift-off) |
| peak torque hip / thigh / calf (N·m) | 21.6 / 23.2 / 44.1 (all at the limit) | 7.9 / 15.2 / 28.2 |
| closed-loop MuJoCo, PD+FF, nominal | lands, rear knees scrape the floor | lands clean |
| `mj_track --sweep` | 13/18 land | 18/19 land (fails only kp=20) |
| `mj_track --monte-carlo` | 78.5 % land, 6 % clean | 100 % land (500 trials), 34 % clean (49 % before the Go2HV envelope, 54 % before frictionloss) |
| lands with **no feedforward** at all | no (does not rotate) | yes |

"Clean" = no geom other than a foot ever touches the floor. The remaining stray contacts under
perturbation are rear knees (`thigh_col` + `calf_upper`) grazing during the landing crouch, and
they scale with latency (25 % of trials at 0 ms, 71 % at 6 ms, measured on the pre-ship solve
that differs only by the static-start condition). That is tracking error in the
absorb phase, i.e. the feedback controller's job, not the reference's.

## What changed, and why it worked

1. **Symmetry by parametrisation** (`sagittal.py`): 7 coordinates instead of 18 DOF + pins. No
   quaternion, no mirror rows, no TIGHT boxes. Model verified against `mj_inverse`/`mj_jac` to
   1e-12 (`tools/verify_sagittal.py`). Symmetry leak of the real `go2.xml` (its base inertia is
   not exactly mirror-symmetric): ≤ 0.055 N / N·m over the whole flip envelope — negligible, and
   closed-loop lateral drift is 1.6 mm.
2. **Stance as an ODE**: contact at acceleration level + Baumgarte (α = 20 /s), no position or
   velocity pins. Foot drift on the tape: 44 µm vertical, 32 µm rolling-slip.
3. **Exact Hessians** (CasADi) instead of L-BFGS through Drake's autodiff.
4. **Separated Hermite–Simpson**: dynamics enforced at midpoints with their own `λ`, not a
   first-order hold of the generalized force.

## Tried and rejected (do not retry without a new idea)

* **Torque continuity across lift-off + hard slew limit** (motivated by mesh-dependence of the
  post-lift-off retraction spike). Continuity alone doubles the cost (0.72 → 1.48) because the
  front legs push until the last instant and an unloaded calf under +17 N·m accelerates at
  ~500 rad/s². Adding a slew limit of 20 u_max/s went locally infeasible (all phase durations
  pinned at their upper bounds); 40 and 80 /s converge but to cost 1.4–1.8 with 3–4 audit
  failures. The soft `w_du` rate cost is what stays.
* **`w_du` above 2e-3**: 5e-3 and 1e-2 both lose the friction-0.4 sweep case (measured at
  `body_clearance` 0.05).
* **`body_clearance` 0.05 instead of 0.03**: Monte Carlo clean-landing rate *drops*
  (60 % → 38 %). More floor margin at the knots buys a more aggressive motion elsewhere.
* **Lower `torque_sf`**: 0.8 and 0.7 both still solve, pass 17/17 and land 100 %, but clean rate
  falls to 43 % and 28 %. The flip is feasible at 70 % torque; it is not *better* there.
* **Cold start on a finer mesh**: different, worse local optimum (cost 1.40 vs 0.65). Use
  `--refine`.

## Open

* The torque-speed envelope is the vendor's simulation model, not a measurement, and two things
  about it are unknown. (1) The bus voltage behind it, so what a full 33.6 V pack adds: the bench
  curve says no-load speed scales with voltage, but the plan draws ~1.3 kW at launch, which sags
  a full pack to roughly 29-31 V for an assumed 0.05-0.10 Ω (`tools/motor_curve.py`). (2) Whether
  braking torque really fades with speed as Unitree's clip has it. Physics says no; if it does,
  the rear knees graze the floor on landing (`mj_track --derate-braking`). A joint on a dyno,
  or logged torque/speed/bus voltage from a hard landing, would settle both.
* Mesh dependence: warm-started 2× refinement raises cost ~19 % (0.72 → 0.85), almost all of it
  in the `w_du`/`w_a` terms around the contact switches. Trajectories are visually the same and
  both audit 17/17. Not a blocker; a cleaner fix would be a short explicit "unload" sub-phase.
* The landing is scheduled as a simultaneous four-foot touchdown. A rear-first or front-first
  landing may absorb more gently; with 40 s solves this is now cheap to explore — add a phase to
  `Config.phases`.
* Joint dynamics (armature, damping 0.1, frictionloss 0.2) are Unitree's simulation values, not
  measurements; a sys-id on the real robot should replace them. Dry friction is in `go2.xml`, so
  `mj_track` and the RL env see it, but it is not in the TO model. The RL stage randomises around
  it (`joint_friction` 0-0.3 N·m, damping ×0.4-2, armature ×0.5-2).
* Out-of-plane stability is untested beyond the 1.6 mm drift and a 100 N shove: the reference is
  exactly sagittal, so roll/yaw are regulated only by the hip PD. RL should randomise there.

## Hand-off

* RL (mjlab tracking task): `reference/backflip_mjlab.npz`, 50 fps, 0.5 s standing hold
  before and 1.0 s after; extras `ctrl_ff`, `contact`, `grf`, `phase`. The mjlab environment now
  exists: `src/go2_backflip/rl/`, tasks `Mjlab-Tracking-Flat-Unitree-Go2-Backflip[-State-Estimation]`
  (see CLAUDE.md, "Stage 2"). Trained since; see the RL sections below.
* Deterministic: `tools/mj_track.py` *is* a working baseline controller (kp 60, kd 2 + `ctrl`).
  The natural upgrade is TVLQR about the tape using `sagittal.py`'s exact derivatives.

## RL stage (2026-09-19)

Environment built and checked, no training run yet. `tools/rl_env_check.py --replay` drives the
env with a zero policy (the action is a residual on the reference, so zero = the mj_track
controller, but held at 50 Hz through mjlab's DcMotor actuators, delay buffers and mujoco_warp):

| | mj_track, 500 Hz | mjlab env, 50 Hz hold |
|---|---|---|
| rotation / final tilt / height | −361.4° / 1.4° / 0.275 m | −360.8° / 0.9° / 0.276 m |
| lands | yes | yes (all 8 envs, also under 0.2 white action noise; 0.3 breaks the landing) |
| clean | yes | no: `head_sphere` hits the floor for 2 steps at touchdown (~3 kN peak in the contact sensor) |

The head strike is marginal, not an env bug: the same trajectory in plain MuJoCo grazes or not
depending on 2 ms of latency (STATUS "54 % clean" above), and solver iterations / a 1 ms physics
step do not change it. A pyramidal friction cone does break the launch, so `cone="elliptic",
impratio=100` (go2.xml's option block) is load-bearing in the env config. Global position error
after landing is ~0.23 m (the robot lands short of the reference's `x_land`); the flip itself
tracks to 1-7 cm mean body error.

Open for training: the stock tracking terminations (`anchor_ori` 0.8, `ee_body_pos` 0.25 m) are
what end noisy replays at touchdown -- expect them to dominate early `Episode_Termination` and
loosen if they do (`ee_body_pos` was removed on 2026-12-04, see below); the adaptive frame sampler
has only 4 bins on a 3.4 s clip. Deployment note:
mjlab's ONNX metadata does not carry kp/kd (the DcMotor `<motor>` has gain 1), `ctrl_ff`, or the
reference offset -- the hardware stage reads those from `go2_robot.py` and the npz.

## RL stage: feet-only finetune and what it changed (2026-12-04)

`tools/rl_eval.py`, training randomisation, every episode from frame 0:

| | `go2hv-envelope/model_9999` | `feet-only-finetune/model_12998` |
|---|---|---|
| landed / clean, 1024 envs | 100 % / 55.2 % | 100 % / 99.9 % |
| least non-foot floor clearance, median / worst | 0.4 / -9.3 mm | 22.6 / -0.2 mm (one thigh graze, 30 N) |
| nominal: least clearance (rear shank) | 3.2 mm | 30.3 mm |

Pooled over 21504 randomised episodes (three unseeded runs) the finetune lands 21502 and is clean
in 21498: two crashes (`anchor_ori`), one head strike (~3.7 kN) and three hip/thigh grazes (up
to 1.2 kN) that still land. About 0.6 % of episodes come within 10 mm of the floor.

`ee_body_pos` is gone from the env. It was ending ~0.4 % of the finetune's episodes one frame
before touchdown: those arrive ~70 mm high and late (base CoM randomised low and forward is the
strongest predictor; pushes are not), a rear calf is 0.25 m off the reference in z, and with the
termination removed nearly all of them land clean. `anchor_pos` / `anchor_ori` stay.

Rewards reweighted (trained from scratch the same day, results below). The reference is an example of a feasible flip, not a
schedule to keep; under the old weights tracking was 5.1 of the 5.0 net reward per step and all
penalties together -0.11 (torque -0.007). Now: the six `motion_*` terms x0.5
(`TRACKING_WEIGHT`), `ground_clearance` -20 -> -40, `self_collisions` -10 -> -20, `joint_torques`
-2e-5 -> -2e-4. On the finetuned policy that reads 2.55 tracking, -0.09 clearance (-0.50 through
the landing), -0.07 torque, -0.06 action rate. The policy still runs the calves at the envelope
(peak 38.7 N.m); if L2 torque does not move that, the next term to try is one on utilisation of
`torque_speed_bound` above `Config.torque_sf`.

`safety-reweight/model_9999` (from scratch, 10k iterations, the weights above), against the
finetune on the same env, 16384 randomised episodes each:

| | `feet-only-finetune` | `safety-reweight` |
|---|---|---|
| `rl_eval.py`, 1024 envs | 1023 clean, exit 1 | 1024 clean, exit 0 |
| landed / clean of 16384 | 16379 / 16370 | 16375 / 16365 |
| least clearance, median; episodes under 20 / 10 mm | 22.3 mm; 4999 / 94 | 29.2 mm; 616 / 44 |
| nominal least clearance | 30.3 mm | 32.0 mm |
| sum tau^2 per step, episode mean; calf peak | 392; 37.8 N.m | 402; 37.8 N.m |

Clearance improved in the bulk (the rear shanks now clear the landing; their minimum moved to
lift-off), the ~0.1 % tail did not: 9 not landed and 10 head strikes at touchdown (~2.5 kN) versus
5 not landed and 9 grazes (6 of them the head). Torque use did not move at all, as feared: the L2 term at -2e-4 is paid mostly for
torque the flip needs. Tracking rewards are within 1-2 % of the finetune's, so halving their
weight did not loosen the motion either. Open: a utilisation penalty on `torque_speed_bound`,
and the head at touchdown.

Added after that run (2026-12-04), training from scratch as `headroom-failure-cost`:

* `torque_headroom` (weight -0.2): 0 below 90 % of the motor's clip at the joint's present
  speed, 1 per joint at the clip. On `safety-reweight` it reads 0.17 per step unweighted
  (0.27 launch, 0.43 flight, 0.21 landing; 13 steps per episode above 90 %), so -0.023 weighted,
  a third of the L2 torque term, but with ~3.4x its slope at the clip. First number to raise if
  the calf peaks still do not move.
* A floor collision ends the episode at a cost: `failure` charges `FAILURE_COST` = 4 return
  units (weight -200 x 20 ms) on every failure termination (`stray_contact`, the anchor terms).
  A clean episode returns ~8. Self-collision stays the stock per-substep penalty (-20); a
  self-contact termination was tried in the config and taken out again before training.

`headroom-failure-cost/model_9999` (from scratch, 10k iterations) against `safety-reweight`, both
on the current env:

| | `safety-reweight` | `headroom-failure-cost` |
|---|---|---|
| `torque_headroom` cost per step, unweighted: launch / flight / landing | 0.275 / 0.43 / 0.21 | 0.126 / 0.44 / 0.112 |
| control steps per episode with a calf above 90 % / 98 % of the envelope | 4.9 / 3.4 | 3.6 / 2.3 |
| calf peak torque, median | 37.8 N.m | 37.8 N.m |
| not clean, pooled over ~40-50k randomised episodes | ~0.09 % | ~0.07 % |
| of which head strikes at touchdown | ~0.05 % | ~0.05 % |
| least clearance, median; nominal | 29.2 mm; 32.0 mm | 28.8 mm; 32.7 mm |

The headroom term halved the time spent in the top 10 % through launch and landing; flight (leg
retraction at speed, where the driving bound fades) and the peak itself did not move. The
failure cost did not touch the head-strike rate: at ~1 in 2000 episodes it is too rare an event
to learn from. Not-landed episodes look about halved (8 in 42k against 20 in 50k), which is
suggestive, not established. A single 1024-episode `rl_eval.py` passes or fails on one head
strike at these rates, so compare policies on 16k+.

Next run, `head-margin` (from scratch, started 2026-12-04): the head geoms get a 60 mm clearance
margin from the reference's first airborne frame (66) to the end of the clip. Applied over the
whole clip it cost -1.17 per step through the load phase, because the reference's crouch brings
the head to ~48 mm there, against -0.11 through flight and landing where the strikes are; gated,
the load phase is back to -0.002 and flight / landing read -0.12 / -0.11 on
`headroom-failure-cost`.

`head-margin/model_9999` against `headroom-failure-cost`, 16384 randomised episodes per run
(scored 2026-12-08):

| | `headroom-failure-cost` | `head-margin` |
|---|---|---|
| head strikes at touchdown per run | 8, 5, 3, 5 | 2, 1, 1 |
| head least clearance at touchdown: median; episodes under 60 / 30 mm | 92 mm; 1848 / 146 | 113 mm; 190 / 4 |
| not clean per run | 12, 8, 3, 7 | 16, 21, 16 |
| finished the clip but not "landed" per run | 1, 0, 0, 2 | 9, 10, 8, 4 |
| `rl_eval.py` 1024 / nominal | 1 head strike / clean | clean / clean |

The gated head margin did its job: ~4x fewer head strikes and the whole touchdown distribution
moved up 20 mm. The total did not improve because two other things appeared. Most of the
"finished but not landed" episodes are standing, still and upright (tilt under 6 deg, base at
0.27-0.31 m) with the rear calves or a front thigh ~0.4 rad off the final reference pose, which
fails the 0.35 rad pose criterion in `rl_eval.py`; and the rear right hip now grazes the floor
after touchdown in ~4 per 16384 (~0.7 kN). Torque headroom is unchanged (0.086 against 0.088
per step). Open: whether an off-pose stand is a failure at all, given that the reference is an
example; the rear-hip graze.

Off-pose stands are not failures (decided 2026-12-08). Holding the clip's last frame for 5 s
more with the policy running and pushes on, all 10 of 10 off-pose stands in 16384 episodes stay
up with no non-foot contact, as do all 16371 in-pose ones; half drift back toward the reference
pose. They are one shape: rear calves ~0.4 rad straighter, base at 0.31 m instead of 0.277,
~5 deg nose-down. `rl_eval.py`'s "landed" no longer asks for the final leg pose (rotation, tilt
and height only). Rescored on that basis, two runs of 16384 each: `head-margin` 6 and 9 not
clean (1 head strike, 6 hip grazes, 8 not landed), `headroom-failure-cost` 8 and 10 (13 head
strikes, 5 not landed). Video: `out/off_pose_stand.mp4`.
