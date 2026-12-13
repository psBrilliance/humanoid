"""mjlab robot config for V1: actuators, collisions, initial pose."""

from mjlab.actuator.builtin_actuator import (
  BuiltinDcMotorActuatorCfg,
  DcMotorDatasheetParams,
  DcMotorInputMode,
)
from mjlab.entity import EntityArticulationInfoCfg, EntityCfg
from mjlab.utils.spec_config import CollisionCfg

from humanoid.v1.mjcf import build_spec, stand_qpos, standing_height
from humanoid.v1.spec import V1Spec

FOOT_PADS = r"^(left|right)_foot[1-4]_collision$"

# Policy action -> joint target offset (rad).
ACTION_SCALE = 0.25


def servo_actuator_cfgs(s: V1Spec) -> tuple[BuiltinDcMotorActuatorCfg, ...]:
  """Every leg joint uses s.servo, except joints in s.joint_servos (the push-rod ankle's two motors
  seen from each ankle joint), each modelled as a position-controlled DC motor."""
  if not s.joint_servos:
    return (servo_actuator_cfg(s.servo, (".*_joint",)),)
  plain = [j for j in s.leg_joint_names if j not in s.joint_servos]
  out = [servo_actuator_cfg(s.servo, (rf".*_({'|'.join(plain)})_joint",))]
  out += [servo_actuator_cfg(sv, (rf".*_{j}_joint",)) for j, sv in s.joint_servos.items()]
  return tuple(out)


def servo_actuator_cfg(servo, names: tuple[str, ...]) -> BuiltinDcMotorActuatorCfg:
  """A servo modelled as a position-controlled DC motor.

  Torque falls off with speed (back-EMF) and is capped by the supply voltage, which
  is what limits a hobby servo in practice.
  """
  return BuiltinDcMotorActuatorCfg(
    target_names_expr=names,
    motor_params=DcMotorDatasheetParams(
      nominal_voltage=servo.nominal_voltage,
      stall_torque=servo.stall_torque,
      no_load_speed=servo.no_load_speed,
    ),
    mode=DcMotorInputMode.POSITION,
    stiffness=servo.kp_volts_per_rad,
    damping=servo.kd,
    voltage_limit=servo.nominal_voltage,
    armature=servo.armature,
    frictionloss=servo.frictionloss,
    gear=servo.gear,
    effort_limit=servo.effort_limit,
  )


def get_v1_robot_cfg(s: V1Spec | None = None) -> EntityCfg:
  s = s or V1Spec()
  return EntityCfg(
    init_state=EntityCfg.InitialStateCfg(
      pos=(0.0, 0.0, standing_height(s) + 0.002),
      joint_pos=stand_qpos(s),
      joint_vel={".*": 0.0},
    ),
    collisions=(
      CollisionCfg(
        geom_names_expr=(".*_collision",),
        contype=1,
        conaffinity=1,
        condim={FOOT_PADS: 3, ".*_collision": 1},
        priority={FOOT_PADS: 1, ".*": 0},
        friction={FOOT_PADS: (0.8,)},
      ),
    ),
    spec_fn=lambda: build_spec(s),
    articulation=EntityArticulationInfoCfg(
      actuators=servo_actuator_cfgs(s),
      soft_joint_pos_limit_factor=0.9,
    ),
  )
