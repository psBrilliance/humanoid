"""Walking task for V1: follow a commanded forward / sideways / turn velocity.

Built on mjlab's velocity task, rescaled from a 1.3 m, 35 kg robot to a 0.5 m,
1.5 kg one, and restricted to what V1 can really sense: the policy sees gyro,
gravity direction and joint encoders, but no body velocity (there is no sensor
for it on the real robot). The critic still sees it during training.
"""

import math

from mjlab.envs import ManagerBasedRlEnvCfg
from mjlab.envs import mdp as envs_mdp
from mjlab.envs.mdp import dr
from mjlab.envs.mdp.actions import JointPositionActionCfg
from mjlab.managers.event_manager import EventTermCfg
from mjlab.managers.observation_manager import ObservationTermCfg
from mjlab.managers.reward_manager import RewardTermCfg
from mjlab.managers.scene_entity_config import SceneEntityCfg
from mjlab.rl import RslRlModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from mjlab.sensor import (
  ContactMatch,
  ContactSensorCfg,
  ObjRef,
  RingPatternCfg,
  TerrainHeightSensorCfg,
)
from mjlab.tasks.velocity import mdp
from mjlab.tasks.velocity.mdp import UniformVelocityCommandCfg
from mjlab.tasks.velocity.velocity_env_cfg import make_velocity_env_cfg

from humanoid.tasks import gait
from humanoid.v1.robot import ACTION_SCALE, get_v1_robot_cfg
from humanoid.v1.spec import V1Spec

FOOT_SITES = ("left_foot", "right_foot")
FOOT_GEOMS = tuple(
  f"{side}_foot{i}_collision" for side in ("left", "right") for i in range(1, 5)
)
STEPS_PER_ITER = 24
# The 12 actuated leg joints (not the floating base), for per-motor randomisation.
LEG_JOINTS = (r".*_(hip_yaw|hip_roll|hip_pitch|knee|ankle_pitch|ankle_roll)_joint",)


def v1_flat_env_cfg(
  spec: V1Spec | None = None,
  play: bool = False,
  top_speed: float = 0.35,
  curriculum_step: int = 1500,
  gait_clock: bool = False,
  gait_refined: bool = False,
  actuator_dr: bool = False,
  gait_period=None,  # override the refined clock: (v_slow, v_fast, T_slow, T_fast)
  gait_swing_height: float | None = None,
  mass_dr: float = 0.0,  # each leg body's mass (and inertia with it) +- this share per robot, e.g. 0.10
) -> ManagerBasedRlEnvCfg:
  spec = spec or V1Spec()
  cfg = make_velocity_env_cfg()

  cfg.scene.entities = {"robot": get_v1_robot_cfg(spec)}
  # Train on 4096 parallel robots by default. The library default is 1, which
  # silently starves PPO: two runs launched with a bare `./sim/run train` never
  # learned to stand. Play/measure scripts set their own smaller counts.
  if not play:
    cfg.scene.num_envs = 4096

  # Flat ground only.
  assert cfg.scene.terrain is not None
  cfg.scene.terrain.terrain_type = "plane"
  cfg.scene.terrain.terrain_generator = None
  cfg.scene.sensors = tuple(
    s for s in (cfg.scene.sensors or ()) if s.name != "terrain_scan"
  )
  cfg.terminations.pop("out_of_terrain_bounds", None)
  cfg.curriculum.pop("terrain_levels", None)
  for group in ("actor", "critic"):
    del cfg.observations[group].terms["height_scan"]
  # No body-velocity sensor on the real robot.
  del cfg.observations["actor"].terms["base_lin_vel"]

  cfg.sim.njmax = 300
  cfg.sim.nconmax = None
  cfg.sim.contact_sensor_maxmatch = 64
  cfg.sim.mujoco.ccd_iterations = 50

  # Sensors.
  for sensor in cfg.scene.sensors or ():
    if sensor.name == "foot_height_scan":
      assert isinstance(sensor, TerrainHeightSensorCfg)
      sensor.frame = tuple(
        ObjRef(type="site", name=s, entity="robot") for s in FOOT_SITES
      )
      sensor.pattern = RingPatternCfg.single_ring(radius=0.01, num_samples=4)
  feet_ground = ContactSensorCfg(
    name="feet_ground_contact",
    primary=ContactMatch(
      mode="subtree", pattern=r"^(left_foot|right_foot)$", entity="robot"
    ),
    secondary=ContactMatch(mode="body", pattern="terrain"),
    fields=("found", "force"),
    reduce="netforce",
    num_slots=1,
    track_air_time=True,
  )
  self_collision = ContactSensorCfg(
    name="self_collision",
    primary=ContactMatch(mode="subtree", pattern="torso", entity="robot"),
    secondary=ContactMatch(mode="subtree", pattern="torso", entity="robot"),
    fields=("found", "force"),
    reduce="none",
    num_slots=1,
    history_length=4,
  )
  cfg.scene.sensors = (cfg.scene.sensors or ()) + (feet_ground, self_collision)

  # Actions.
  joint_pos_action = cfg.actions["joint_pos"]
  assert isinstance(joint_pos_action, JointPositionActionCfg)
  joint_pos_action.scale = ACTION_SCALE

  # Commands: slow enough for 45 rpm servos on 9 cm limbs.
  twist = cfg.commands["twist"]
  assert isinstance(twist, UniformVelocityCommandCfg)
  twist.ranges.lin_vel_x = (-0.10, 0.20)
  twist.ranges.lin_vel_y = (-0.08, 0.08)
  twist.ranges.ang_vel_z = (-0.5, 0.5)
  twist.viz.z_offset = 0.55
  cfg.curriculum["command_vel"].params["velocity_stages"] = [
    {"step": 0, "lin_vel_x": (-0.10, 0.20), "ang_vel_z": (-0.5, 0.5)},
    {
      "step": curriculum_step * STEPS_PER_ITER,
      "lin_vel_x": (-0.20, top_speed),
      "lin_vel_y": (-0.15, 0.15),
      "ang_vel_z": (-1.0, 1.0),
    },
  ]

  # Events, scaled to the robot's size. Pushes stay in: leash tugs are the goal.
  cfg.events["reset_base"].params["pose_range"]["z"] = (0.0, 0.01)
  cfg.events["push_robot"].params["velocity_range"] = {
    "x": (-0.25, 0.25),
    "y": (-0.25, 0.25),
    "z": (-0.1, 0.1),
    "roll": (-0.3, 0.3),
    "pitch": (-0.3, 0.3),
    "yaw": (-0.4, 0.4),
  }
  cfg.events["foot_friction"].params["asset_cfg"].geom_names = FOOT_GEOMS
  cfg.events["base_com"].params["asset_cfg"].body_names = ("torso",)
  cfg.events["base_com"].params["ranges"] = {
    0: (-0.01, 0.01),
    1: (-0.01, 0.01),
    2: (-0.015, 0.015),
  }

  # Rewards.
  cfg.rewards["track_linear_velocity"].params["std"] = 0.12
  cfg.rewards["track_angular_velocity"].params["std"] = 0.5
  cfg.rewards["upright"].params["asset_cfg"].body_names = ("torso",)
  cfg.rewards["body_ang_vel"].params["asset_cfg"].body_names = ("torso",)
  cfg.rewards["body_ang_vel"].weight = -0.05
  cfg.rewards["angular_momentum"].weight = -0.02
  cfg.rewards["air_time"].weight = 0.0
  pose = cfg.rewards["pose"].params
  pose["std_standing"] = {".*": 0.05}
  pose["std_walking"] = {
    r".*hip_pitch.*": 0.3,
    r".*hip_roll.*": 0.15,
    r".*hip_yaw.*": 0.15,
    r".*knee.*": 0.35,
    r".*ankle_pitch.*": 0.25,
    r".*ankle_roll.*": 0.1,
  }
  pose["std_running"] = pose["std_walking"]
  pose["running_threshold"] = 10.0  # V1 never runs.
  for name in ("foot_clearance", "foot_slip"):
    cfg.rewards[name].params["asset_cfg"].site_names = FOOT_SITES
  cfg.rewards["foot_clearance"].params["target_height"] = 0.03
  cfg.rewards["foot_swing_height"].params["target_height"] = 0.03
  cfg.rewards["self_collisions"] = RewardTermCfg(
    func=mdp.self_collision_cost,
    weight=-1.0,
    params={"sensor_name": self_collision.name, "force_threshold": 1.0},
  )

  if gait_clock:
    _add_gait_clock(cfg, feet_ground.name, refined=gait_refined, period=gait_period, swing_height=gait_swing_height)

  if actuator_dr:
    # Bench-measured RS01 (pi/README.md, 2026-11-23): friction 0.09-0.2 N*m,
    # reflected inertia ~0.010 kg*m^2 on one motor. Each simulated motor gets its own
    # value per robot, so the walk can't rely on one exact motor.
    # Joints driven through levers (the push-rod ankle: spec.joint_servos) get the same per-motor
    # ranges scaled the way pushrod_servo scales the nominal values (friction x f/f0, inertia x a/a0).
    js = spec.joint_servos if spec is not None else {}
    plain = [j for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll") if j not in js]
    groups = [(rf".*_({'|'.join(plain)})_joint", 1.0, 1.0)]
    groups += [(rf".*_{j}_joint", sv.frictionloss / spec.servo.frictionloss, sv.armature / spec.servo.armature) for j, sv in js.items()]
    for i, (expr, kf, ka) in enumerate(groups):
      joints = SceneEntityCfg("robot", joint_names=(expr,))
      tag = "" if i == 0 else f"_{i}"
      cfg.events[f"motor_friction{tag}"] = EventTermCfg(
        mode="startup",
        func=dr.joint_friction,
        params={"asset_cfg": joints, "operation": "abs", "ranges": (0.10 * kf, 0.20 * kf)},
      )
      cfg.events[f"motor_armature{tag}"] = EventTermCfg(
        mode="startup",
        func=dr.joint_armature,
        params={"asset_cfg": joints, "operation": "abs", "ranges": (0.008 * ka, 0.012 * ka)},
      )

  if mass_dr:
    # The weighed leg (2026-12-15) still has a few % to argue about (the bench's hip pitch read 8% under the CAD's
    # sum, the knee and roll within 2%): every leg body's mass and inertia scale together (density e^(2 alpha)),
    # per robot, so the walk can't rely on one exact leg.
    a = (math.log(1.0 - mass_dr) / 2, math.log(1.0 + mass_dr) / 2)
    cfg.events["leg_mass"] = EventTermCfg(
      mode="startup",
      func=dr.pseudo_inertia,
      params={"asset_cfg": SceneEntityCfg("robot", body_names=(r".*_(hip_yaw_link|hip_roll_link|thigh|shin|ankle_pitch_link|foot)",)),
              "alpha_range": a},
    )

  cfg.viewer.body_name = "torso"
  cfg.viewer.distance = 1.4

  if play:
    cfg.episode_length_s = int(1e9)
    cfg.observations["actor"].enable_corruption = False
    cfg.events.pop("push_robot", None)
    cfg.curriculum = {}
    twist.ranges.lin_vel_x = (-0.20, top_speed)
    twist.ranges.lin_vel_y = (-0.15, 0.15)
    twist.ranges.ang_vel_z = (-1.0, 1.0)
    cfg.events["randomize_terrain"] = EventTermCfg(
      func=envs_mdp.randomize_terrain, mode="reset", params={}
    )

  return cfg


# Gait clock for the ~0.6 m robot. Unitree's G1 recipe (0.8 s cycle, 8 cm swing,
# 55% stance) scaled to our ~0.29 m leg: period by sqrt(leg ratio) (Froude),
# swing height by leg ratio.
GAIT_PERIOD = 0.6  # s per full left+right cycle
GAIT_STANCE = 0.55  # fraction of the cycle each foot is down
GAIT_SWING_HEIGHT = 0.04  # m, peak foot lift mid-swing
GAIT_MOVING = 0.1  # command magnitude below which both feet stay down
GAIT_FOOT_GROUND = 0.0  # foot-height sensor reading with the foot flat (measured 0.0002 m)
# Refined: cycle time shortens with commanded speed like a person's cadence
# (Froude-scaled: ~0.70 s for our 0.4 m/s stroll, ~0.58 s at 0.7 m/s). The fixed
# 0.6 s clock made cruise steps short and quick (~10 cm, 0.35 leg lengths).
GAIT_PERIOD_BY_SPEED = (0.2, 0.7, 0.75, 0.58)  # (v_slow, v_fast, T_slow, T_fast)
# Longer, more human strides (the builder, 2026-11-30): ~2.3 steps/s and ~17 cm steps at 0.4 m/s on leg D (the
# clock above gives ~2.9 steps/s, ~12.7 cm; a person scaled to this leg strolls ~1.7 steps/s, ~23 cm).
GAIT_PERIOD_HUMAN = (0.2, 0.7, 0.95, 0.72)
GAIT_SWING_HEIGHT_D = 0.045  # the longer leg lifts a little more


def _add_gait_clock(cfg: ManagerBasedRlEnvCfg, contact_sensor: str, refined: bool = False, period=None,
                    swing_height: float | None = None) -> None:
  """Replace the indirect foot-shaping terms with a gait clock (see gait.py).

  refined=True is the fine-tune pass on top of a walking policy (resume from a
  Gait checkpoint, never from scratch: early in training the action noise makes
  the stronger smoothness penalty dominate and the policy learns to fall).
  """
  period = period or (GAIT_PERIOD_BY_SPEED if refined else GAIT_PERIOD)
  phase_obs = ObservationTermCfg(func=gait.gait_phase, params={"period": period})
  for group in ("actor", "critic"):
    cfg.observations[group].terms["gait_phase"] = phase_obs

  # The clock does these terms' job directly; they were the ones being gamed.
  for name in ("air_time", "foot_swing_height", "foot_clearance"):
    cfg.rewards[name].weight = 0.0

  clock = {
    "command_name": "twist",
    "period": period,
    "stance_ratio": GAIT_STANCE,
    "command_threshold": GAIT_MOVING,
  }
  cfg.rewards["gait_contact"] = RewardTermCfg(
    func=gait.gait_contact,
    weight=0.5,
    params={"sensor_name": contact_sensor, **clock},
  )
  cfg.rewards["gait_swing_height"] = RewardTermCfg(
    func=gait.gait_swing_height,
    weight=-1.0,
    params={
      "height_sensor_name": "foot_height_scan",
      "target_height": swing_height or GAIT_SWING_HEIGHT,
      "ground_height": GAIT_FOOT_GROUND,
      **clock,
    },
  )
  # A fall must never be a good deal again (dt-scaled: -200 -> -4 per fall,
  # vs ~+88 for a full upright episode).
  cfg.rewards["termination"] = RewardTermCfg(func=envs_mdp.is_terminated, weight=-200.0)

  # Room to flex the leg into a real step.
  std = cfg.rewards["pose"].params["std_walking"]
  std[r".*hip_pitch.*"] = 0.4
  std[r".*knee.*"] = 0.5

  if refined:
    # ~25% of the walk's foot lifts were touchdown bounces (<1 cm of travel).
    # dt-scaled: -5 -> -0.1 per bounce, ~4% of reward at the measured rate.
    cfg.rewards["touchdown_bounce"] = RewardTermCfg(
      func=gait.touchdown_bounce,
      weight=-5.0,
      params={"sensor_name": contact_sensor, "min_air_time": 0.1},
    )
    # No torso-lean term: the measured torso tilt is ~1 deg; the visible lean
    # is the bent-knee crouch of the default pose, which a fine-tune can't move.
    # Smoothness was effectively off (0.4% of reward) and the swings looked jerky.
    cfg.rewards["action_rate_l2"].weight = -0.5
    # Mild efficiency push: the right hip ran at 95% of its continuous rating
    # at 0.7 m/s. ~2-3% of reward at the measured RMS torques.
    cfg.rewards["joint_torques"] = RewardTermCfg(func=envs_mdp.joint_torques_l2, weight=-1e-3)


def v1_ppo_runner_cfg(name: str = "v1_velocity") -> RslRlOnPolicyRunnerCfg:
  return RslRlOnPolicyRunnerCfg(
    actor=RslRlModelCfg(
      hidden_dims=(256, 256, 128),
      activation="elu",
      obs_normalization=True,
      distribution_cfg={
        "class_name": "GaussianDistribution",
        "init_std": 1.0,
        "std_type": "scalar",
      },
    ),
    critic=RslRlModelCfg(
      hidden_dims=(256, 256, 128),
      activation="elu",
      obs_normalization=True,
    ),
    algorithm=RslRlPpoAlgorithmCfg(
      value_loss_coef=1.0,
      use_clipped_value_loss=True,
      clip_param=0.2,
      entropy_coef=0.01,
      num_learning_epochs=5,
      num_mini_batches=4,
      learning_rate=1.0e-3,
      schedule="adaptive",
      gamma=0.99,
      lam=0.95,
      desired_kl=0.01,
      max_grad_norm=1.0,
    ),
    experiment_name=name,
    save_interval=100,
    num_steps_per_env=STEPS_PER_ITER,
    max_iterations=3000,
  )
