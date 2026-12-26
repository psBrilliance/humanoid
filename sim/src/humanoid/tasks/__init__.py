"""Task registration. Loaded by mjlab through the `mjlab.tasks` entry point."""

from dataclasses import replace

from mjlab.tasks.registry import register_mjlab_task
from mjlab.tasks.velocity.rl import VelocityOnPolicyRunner

from humanoid.tasks.symmetry import SymmetricVelocityRunner
from humanoid.tasks.v1_velocity import v1_flat_env_cfg, v1_ppo_runner_cfg
from humanoid.v1.spec import (
  QDD_5010_10TO1,
  ROBSTRIDE_01,
  STS3215_7V4,
  STS3215_12V,
  V1Spec,
  v2_qdd_spec,
)

# Same body, two servo variants: gate G1 decides which one to buy.
_VARIANTS = {
  "Humanoid-V1-Walk-12V": replace(V1Spec(), servo=STS3215_12V),
  "Humanoid-V1-Walk-7V4": replace(V1Spec(), servo=STS3215_7V4),
}

for _task_id, _spec in _VARIANTS.items():
  register_mjlab_task(
    task_id=_task_id,
    env_cfg=v1_flat_env_cfg(_spec),
    play_env_cfg=v1_flat_env_cfg(_spec, play=True),
    rl_cfg=v1_ppo_runner_cfg(f"v1_walk_{_spec.servo.name}"),
    runner_cls=VelocityOnPolicyRunner,
  )

# V2: ~0.6 m QDD humanoid on the CANING 5010 + 7:1 cycloidal actuator model.
# Walks, but saturates the knees/ankles at 100% torque -> 7:1 is too weak.
_V2 = v2_qdd_spec()
register_mjlab_task(
  task_id="Humanoid-V2-QDD-Walk",
  env_cfg=v1_flat_env_cfg(_V2),
  play_env_cfg=v1_flat_env_cfg(_V2, play=True),
  rl_cfg=v1_ppo_runner_cfg("v2_qdd_walk"),
  runner_cls=VelocityOnPolicyRunner,
)

# V2 at 10:1: same motor, more reduction (~8 N*m), pushed to 0.7 m/s (~1.6 mph) --
# the Froude walking ceiling for a 0.6 m robot (human absolute 3-5 mph needs a
# full-size robot or a running gait). Tests torque headroom AND faster walking.
_V2_10 = v2_qdd_spec(QDD_5010_10TO1)
register_mjlab_task(
  task_id="Humanoid-V2-QDD-Walk-10to1",
  env_cfg=v1_flat_env_cfg(_V2_10, top_speed=0.7),
  play_env_cfg=v1_flat_env_cfg(_V2_10, play=True, top_speed=0.7),
  rl_cfg=v1_ppo_runner_cfg("v2_qdd_10to1"),
  runner_cls=VelocityOnPolicyRunner,
)

# V2 on an off-the-shelf ROBSTRIDE 01 integrated QDD (17 N*m peak). The buy-vs-
# build pivot: validates the real part's torque headroom before purchase.
# curriculum_step compressed so a short run reaches target speed.
_V2_RS = v2_qdd_spec(ROBSTRIDE_01)
register_mjlab_task(
  task_id="Humanoid-V2-ROBSTRIDE01-Walk",
  env_cfg=v1_flat_env_cfg(_V2_RS, top_speed=0.7, curriculum_step=200),
  play_env_cfg=v1_flat_env_cfg(_V2_RS, play=True, top_speed=0.7),
  rl_cfg=v1_ppo_runner_cfg("v2_robstride01"),
  runner_cls=VelocityOnPolicyRunner,
)

# Same robot, gait clock on: the policy gets a metronome and is rewarded for
# alternating left/right steps with a 4 cm swing (see gait.py). Separate task ID
# so the baseline shuffle above stays reproducible and its checkpoints load.
register_mjlab_task(
  task_id="Humanoid-V2-ROBSTRIDE01-Gait",
  env_cfg=v1_flat_env_cfg(_V2_RS, top_speed=0.7, curriculum_step=200, gait_clock=True),
  play_env_cfg=v1_flat_env_cfg(_V2_RS, play=True, top_speed=0.7, gait_clock=True),
  rl_cfg=v1_ppo_runner_cfg("v2_robstride01_gait"),
  runner_cls=VelocityOnPolicyRunner,
)

# Fine-tune of the Gait walk: speed-scaled cadence, touchdown-bounce, lean,
# smoothness and torque-efficiency terms. Shares the Gait experiment folder so
# it can resume from a Gait checkpoint (--agent.resume True --agent.load-run ...).
_GAIT2 = dict(top_speed=0.7, gait_clock=True, gait_refined=True)
register_mjlab_task(
  task_id="Humanoid-V2-ROBSTRIDE01-Gait2",
  env_cfg=v1_flat_env_cfg(_V2_RS, curriculum_step=200, **_GAIT2),
  play_env_cfg=v1_flat_env_cfg(_V2_RS, play=True, **_GAIT2),
  rl_cfg=v1_ppo_runner_cfg("v2_robstride01_gait"),
  runner_cls=VelocityOnPolicyRunner,
)

# Gait2 + left/right mirror symmetry (see symmetry.py): same environment, the
# runner augments every batch with its mirror image to even out the right-
# leading limp. Shares the Gait experiment folder so it resumes from Gait2.
register_mjlab_task(
  task_id="Humanoid-V2-ROBSTRIDE01-Gait3",
  env_cfg=v1_flat_env_cfg(_V2_RS, curriculum_step=200, **_GAIT2),
  play_env_cfg=v1_flat_env_cfg(_V2_RS, play=True, **_GAIT2),
  rl_cfg=v1_ppo_runner_cfg("v2_robstride01_gait"),
  runner_cls=SymmetricVelocityRunner,
)

# V3: real-size legs from the CAD layout study (humanoid.v1.layout): every
# ROBSTRIDE 01 at its true place and size as a collision cylinder, plate thighs
# and shins, a 160 x 80 foot on a 65 mm ankle, hips 130 apart. Three leg-length
# candidates (A 120/120, B 140/140, C 160/155 mm thigh/shin), each trained from
# scratch with the gait clock, then compared before picking one to fine-tune.
from humanoid.v1.layout import VARIANTS as _LEG_LAYOUTS  # noqa: E402
from humanoid.v1.spec import v3_spec  # noqa: E402

for _k in ("A", "B", "C"):
  _V3 = v3_spec(_LEG_LAYOUTS[_k])
  register_mjlab_task(
    task_id=f"Humanoid-V3-RS01-Gait-{_k}",
    env_cfg=v1_flat_env_cfg(_V3, top_speed=0.7, curriculum_step=200, gait_clock=True),
    play_env_cfg=v1_flat_env_cfg(_V3, play=True, top_speed=0.7, gait_clock=True),
    rl_cfg=v1_ppo_runner_cfg(f"v3_rs01_gait_{_k}"),
    runner_cls=VelocityOnPolicyRunner,
  )
  for _suffix, _runner in (("Gait2", VelocityOnPolicyRunner), ("Gait3", SymmetricVelocityRunner)):
    register_mjlab_task(
      task_id=f"Humanoid-V3-RS01-{_suffix}-{_k}",
      env_cfg=v1_flat_env_cfg(_V3, curriculum_step=200, **_GAIT2),
      play_env_cfg=v1_flat_env_cfg(_V3, play=True, **_GAIT2),
      rl_cfg=v1_ppo_runner_cfg(f"v3_rs01_gait_{_k}"),
      runner_cls=_runner,
    )

# Bench-measured actuator (2026-11-23): fine-tune the chosen leg (C) with the measured
# RS01 inertia (0.010) and per-motor friction/inertia randomisation. Resume only, from
# the Gait2-C walk. Same experiment folder so iteration numbers carry on.
from humanoid.v1.spec import ROBSTRIDE_01_MEASURED  # noqa: E402

_V3_C_MEASURED = v3_spec(_LEG_LAYOUTS["C"], servo=ROBSTRIDE_01_MEASURED)
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait4-C",
  env_cfg=v1_flat_env_cfg(_V3_C_MEASURED, curriculum_step=200, actuator_dr=True, **_GAIT2),
  play_env_cfg=v1_flat_env_cfg(_V3_C_MEASURED, play=True, actuator_dr=True, **_GAIT2),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_C"),
  runner_cls=VelocityOnPolicyRunner,
)

# V3-D (2026-11-30): the push-rod ankle (docs/LEG_DESIGN.md). Both ankle motors in the calf drive
# the foot through rods; each ankle joint sees the two motors through their levers (spec.pushrod_servo:
# pitch x1.25, roll x0.86, each motor still capped at 17 N*m), the motor masses sit up the shin, and the
# legs are longer (thigh 210, shin 205). Trained from scratch on the measured motor with per-motor
# randomisation (Gait-D), then the Gait2 fine-tune (Gait2-D, resume from Gait-D).
_V3_D = v3_spec(_LEG_LAYOUTS["D"], servo=ROBSTRIDE_01_MEASURED)
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait-D",
  env_cfg=v1_flat_env_cfg(_V3_D, top_speed=0.7, curriculum_step=200, gait_clock=True, actuator_dr=True),
  play_env_cfg=v1_flat_env_cfg(_V3_D, play=True, top_speed=0.7, gait_clock=True, actuator_dr=True),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=VelocityOnPolicyRunner,
)
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait2-D",
  env_cfg=v1_flat_env_cfg(_V3_D, curriculum_step=200, actuator_dr=True, **_GAIT2),
  play_env_cfg=v1_flat_env_cfg(_V3_D, play=True, actuator_dr=True, **_GAIT2),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=VelocityOnPolicyRunner,
)

# Gait3-D (2026-11-30): the Gait2-D walk was lopsided (right hip pitch / knee peaks 91% / 85% of 17 N*m,
# left like leg C), so the mirror-loss fine-tune that fixed leg C's limp, now with the ankle limited to
# what the rods reach. Resume from Gait2-D.
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait3-D",
  env_cfg=v1_flat_env_cfg(_V3_D, curriculum_step=200, actuator_dr=True, **_GAIT2),
  play_env_cfg=v1_flat_env_cfg(_V3_D, play=True, actuator_dr=True, **_GAIT2),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=SymmetricVelocityRunner,
)

# Gait4-D (2026-11-30): longer, more human strides (the builder): the step clock slowed to ~2.3 steps/s at
# 0.4 m/s (~17 cm steps, from ~12.7) and 4.5 cm foot lift; still the mirror loss. Resume from Gait3-D.
from humanoid.tasks.v1_velocity import GAIT_PERIOD_HUMAN, GAIT_SWING_HEIGHT_D  # noqa: E402

_HUMAN = dict(top_speed=0.7, gait_clock=True, gait_refined=True, gait_period=GAIT_PERIOD_HUMAN, gait_swing_height=GAIT_SWING_HEIGHT_D)
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait4-D",
  env_cfg=v1_flat_env_cfg(_V3_D, curriculum_step=200, actuator_dr=True, **_HUMAN),
  play_env_cfg=v1_flat_env_cfg(_V3_D, play=True, actuator_dr=True, **_HUMAN),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=SymmetricVelocityRunner,
)

# GaitS-D (2026-11-30): leg D from scratch with symmetry from the first step (mirrored mini-batches + mirror
# loss) and the longer human stride clock, so neither the lopsided load nor the short quick step forms.
# Then the refining pass is Gait4-D (resume from GaitS-D).
from humanoid.tasks.symmetry import SymmetricAugmentRunner  # noqa: E402

register_mjlab_task(
  task_id="Humanoid-V3-RS01-GaitS-D",
  env_cfg=v1_flat_env_cfg(_V3_D, top_speed=0.7, curriculum_step=200, gait_clock=True, actuator_dr=True,
                          gait_period=GAIT_PERIOD_HUMAN, gait_swing_height=GAIT_SWING_HEIGHT_D),
  play_env_cfg=v1_flat_env_cfg(_V3_D, play=True, top_speed=0.7, gait_clock=True, actuator_dr=True,
                               gait_period=GAIT_PERIOD_HUMAN, gait_swing_height=GAIT_SWING_HEIGHT_D),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=SymmetricAugmentRunner,
)

# Gait4-Dp (2026-12-03): leg D with the option-2 foot (TPU heel + ball pads, sole 3 mm higher: layout "Dp").
# Same refining recipe as Gait4-D; resume from the gaitS2_Dank walk (same experiment folder, same joints).
_V3_Dp = v3_spec(_LEG_LAYOUTS["Dp"], servo=ROBSTRIDE_01_MEASURED)
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait4-Dp",
  env_cfg=v1_flat_env_cfg(_V3_Dp, curriculum_step=200, actuator_dr=True, **_HUMAN),
  play_env_cfg=v1_flat_env_cfg(_V3_Dp, play=True, actuator_dr=True, **_HUMAN),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=SymmetricVelocityRunner,
)

# Gait4-Dh (2026-12-06): leg D with the hip as designed in CAD (cad leg/hip.py, layout "Dh"): the roll axis
# 40 mm above the pitch axis instead of through it, the leg 46.5 mm lower under the torso, the real hip link masses.
# The check-retrain (the builder OK'd one run): fine-tune the Gait4-Dp walk on it and compare walking and motor loads.
_V3_Dh = v3_spec(_LEG_LAYOUTS["Dh"], servo=ROBSTRIDE_01_MEASURED)
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait4-Dh",
  env_cfg=v1_flat_env_cfg(_V3_Dh, curriculum_step=200, actuator_dr=True, **_HUMAN),
  play_env_cfg=v1_flat_env_cfg(_V3_Dh, play=True, actuator_dr=True, **_HUMAN),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=SymmetricVelocityRunner,
)

# Gait4-Dw (2026-12-15): Gait4-Dh with leg D as weighed (spec.v3_spec(weighed=True), v1/leg_mass.py): the leg's
# structure added up from the CAD (~0.5 kg more per leg than the old estimates, the shin's load 13% heavier) and
# checked against the bench (scripts/leg_weight_check.py), with each leg body's mass +-10% per robot. Fine-tune from
# the Gait4-Dh walk (same joints). Not trained yet: training needs the builder's OK.
_V3_Dw = v3_spec(_LEG_LAYOUTS["Dh"], servo=ROBSTRIDE_01_MEASURED, weighed=True)
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Gait4-Dw",
  env_cfg=v1_flat_env_cfg(_V3_Dw, curriculum_step=200, actuator_dr=True, mass_dr=0.10, **_HUMAN),
  play_env_cfg=v1_flat_env_cfg(_V3_Dw, play=True, actuator_dr=True, **_HUMAN),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_gait_D"),
  runner_cls=SymmetricVelocityRunner,
)

# Leash-Dw (2026-12-24): the builder OK'd training the walk to brace against a leash ("You're good on the goals we've
# set here"). Gait4-Dw (the weighed robot, 8.6 kg) plus a dog on a leash in one hand (tasks/leash.py): steady pulls
# with lunges, mostly from ahead, growing from 8 N to 60 N over 1000 iterations; the policy feels them, only the critic
# sees them. Fine-tune from the Gait4-Dh walk: its .onnx rebuilt into a checkpoint with a fresh critic
# (scripts/onnx_to_checkpoint.py), the actor frozen while the critic warms up (WarmStartRunner).
from humanoid.tasks.leash import add_leash  # noqa: E402
from humanoid.tasks.symmetry import WarmStartRunner  # noqa: E402


def _leash_cfg(play: bool = False):
  cfg = v1_flat_env_cfg(_V3_Dw, play=play, curriculum_step=200, actuator_dr=True,
                        mass_dr=0.0 if play else 0.10, **_HUMAN)
  add_leash(cfg, play=play)
  return cfg


register_mjlab_task(
  task_id="Humanoid-V3-RS01-Leash-Dw",
  env_cfg=_leash_cfg(),
  play_env_cfg=_leash_cfg(play=True),
  rl_cfg=v1_ppo_runner_cfg("v3_rs01_leash"),
  runner_cls=WarmStartRunner,
)

# Leash2-Dw (2026-12-24, round 2): round 1 (Leash-Dw, run leash1) took 3.5x the pull but gave up walking: after
# iteration ~500 (pulls past ~35 N) it stamped on the spot (0.02 m/s when asked for 0.4, 7 steps/s), and its action
# noise grew 0.05 -> 0.17 (the entropy bonus). Resume from leash1's iteration 500 (walks, takes ~36 N; std reset to
# 0.05), with no entropy bonus, walking speed worth double (track_linear_velocity 4.0, turning 3.0; defaults 2.0), and
# the pulls growing slower: 34 -> 55 N over 1500 iterations as written, but the resume kept round 1's step counter
# (mjlab restores it), so in fact 41 -> 55 N over the first 1000 iterations, then 800 at 55 N.
from humanoid.tasks.symmetry import SymmetricVelocityRunner as _Sym  # noqa: E402


def _leash2_cfg(play: bool = False):
  cfg = v1_flat_env_cfg(_V3_Dw, play=play, curriculum_step=0, actuator_dr=True,
                        mass_dr=0.0 if play else 0.10, **_HUMAN)
  add_leash(cfg, force_start=34.0, force_end=55.0, ramp_iters=1500.0, play=play)
  cfg.rewards["track_linear_velocity"].weight = 4.0
  cfg.rewards["track_angular_velocity"].weight = 3.0
  return cfg


_leash2_rl = v1_ppo_runner_cfg("v3_rs01_leash")
_leash2_rl.algorithm.entropy_coef = 0.0
register_mjlab_task(
  task_id="Humanoid-V3-RS01-Leash2-Dw",
  env_cfg=_leash2_cfg(),
  play_env_cfg=_leash2_cfg(play=True),
  rl_cfg=_leash2_rl,
  runner_cls=_Sym,
)

# Leash3 (2026-12-25): the leash sensor (the builder: "give the leash a sensor ... sim and CAD any new parts"). Until
# the robot has arms the leash clips to a swivel on the pelvis's side (cad leg/leash_sensor.py), ~0.16 m higher than
# the hand point the walks above were pulled at; the walk reads the sensor (tasks/leash.py). Three runs, each from
# round 2's final walk (scripts/widen_actor.py: the sensor's inputs start with zero weight, the pull curriculum starts
# again), the same training otherwise, pulls 25 -> 55 N over 800 iterations then 55 N:
#   Leash3N-Dw  no sensor (the control: what more training at the new point does by itself)
#   Leash3F-Dw  the pull's size and direction (load cell + the swivel's yaw encoder)
#   Leash3T-Dw  its size alone (load cell only: the cheaper sensor)
from humanoid.tasks.leash import LEASH_MOUNT  # noqa: E402


def _leash3_cfg(sensor: str | None, play: bool = False):
  cfg = v1_flat_env_cfg(_V3_Dw, play=play, curriculum_step=0, actuator_dr=True,
                        mass_dr=0.0 if play else 0.10, **_HUMAN)
  add_leash(cfg, force_start=25.0, force_end=55.0, ramp_iters=800.0, play=play, point=LEASH_MOUNT, sensor=sensor)
  cfg.rewards["track_linear_velocity"].weight = 4.0
  cfg.rewards["track_angular_velocity"].weight = 3.0
  return cfg


for _tag, _sensor in (("N", None), ("F", "force"), ("T", "tension")):
  _rl = v1_ppo_runner_cfg("v3_rs01_leash")
  _rl.algorithm.entropy_coef = 0.0
  register_mjlab_task(
    task_id=f"Humanoid-V3-RS01-Leash3{_tag}-Dw",
    env_cfg=_leash3_cfg(_sensor),
    play_env_cfg=_leash3_cfg(_sensor, play=True),
    rl_cfg=_rl,
    runner_cls=_Sym,
  )
