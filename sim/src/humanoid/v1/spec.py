"""Parametric description of the V1 humanoid.

Everything about V1's body lives here. The simulation model (mjcf.py) and, later,
the printable parts are both generated from this one spec, so a design change is
retrained in sim before anything is printed.

Axes: x forward, y left, z up. Lengths in metres, masses in kg.
"""

import math
from dataclasses import dataclass, field

from humanoid.v1.layout import LegLayout


@dataclass(frozen=True)
class ServoSpec:
  """A serial-bus servo, described at the output shaft.

  The Feetech numbers below are datasheet values written from memory. They are
  placeholders until gate G2 (pendulum identification on a real unit) replaces
  them with measured ones.
  """

  name: str
  nominal_voltage: float  # V
  stall_torque: float  # N*m at nominal voltage
  no_load_speed: float  # rad/s at nominal voltage
  mass: float = 0.055
  size: tuple[float, float, float] = (0.0452, 0.0247, 0.035)  # body box, full extents
  armature: float = 0.028  # reflected rotor inertia, kg*m^2 (Open Duck's identified value)
  frictionloss: float = 0.05  # dry friction, N*m
  # Position error at which the servo's controller saturates at full voltage.
  saturation_error: float = 0.10  # rad
  kd: float = 0.0  # velocity (damping) gain, V/(rad/s); 0 is fine for a self-damped servo
  gear: float = 1.0  # motor->joint reduction (1 for a servo quoted at its output)
  effort_limit: float | None = None  # output torque cap, N*m (None = use motor stall)

  @property
  def kp_volts_per_rad(self) -> float:
    return self.nominal_voltage / self.saturation_error


# A built-your-own QDD actuator: CANING 5010 360KV motor + 7:1 printed cycloidal.
# Motor Kt ~= 8.27/360 ~= 0.023 Nm/A; ESC 20-40A. Modelled at the OUTPUT (after the
# 7:1 reduction) so the torque-speed line is the joint's. Pre-bench estimates.
QDD_5010_7TO1 = ServoSpec(
  name="qdd_5010_360kv_7to1",
  nominal_voltage=24.0,  # 6S
  stall_torque=5.6,  # output stall (0.80 N*m motor x 7)
  no_load_speed=129.0,  # output no-load rad/s (905 motor / 7) ~= 1230 rpm, plenty
  mass=0.28,  # whole actuator module: motor + printed gearbox + housing
  size=(0.052, 0.052, 0.045),  # ~50mm puck
  armature=0.0015,  # LOW reflected inertia at the joint -> backdrivable (the QDD point)
  frictionloss=0.08,  # printed cycloidal friction
  saturation_error=0.12,  # position-hold gain; backdrivability is from low armature, not a soft gain
  kd=0.6,  # explicit damping (fast motor has little back-EMF damping of its own)
  gear=1.0,  # already output-referred
  effort_limit=5.6,  # output peak torque cap, N*m
)


# Same motor, more reduction: trades surplus joint speed (we have ~5x more than a
# walk needs) for torque. ~8.0 N*m peak. Reflected inertia scales with ratio^2, so
# armature rises from the 7:1 value by (10/7)^2 ~= 2.0x, still low/backdrivable.
QDD_5010_10TO1 = ServoSpec(
  name="qdd_5010_360kv_10to1",
  nominal_voltage=24.0,  # 6S
  stall_torque=8.0,  # output stall (0.80 N*m motor x 10)
  no_load_speed=90.5,  # output no-load rad/s (905 motor / 10) ~= 864 rpm, still plenty
  mass=0.30,  # slightly heavier gearbox than the 7:1
  size=(0.055, 0.055, 0.050),  # ~55mm puck
  armature=0.0031,  # 3.06e-5 rotor x 10^2; up from 7:1 but still backdrivable
  frictionloss=0.10,  # a touch more drag from the higher reduction
  saturation_error=0.12,
  kd=0.6,
  gear=1.0,  # already output-referred
  effort_limit=8.0,  # output peak torque cap, N*m
)


# An off-the-shelf integrated FOC QDD actuator (ROBSTRIDE 01): motor + 7.75:1
# planetary + encoder + driver in one sealed can. 17 N*m peak, 36 V, 380 g.
# MIT-mode torque control and backdrivable, so it keeps the QDD compliance we
# need -- with no gearbox to build or controller to calibrate (x12). Numbers are
# from the manufacturer datasheet; armature is still an estimate until G2 bench.
# Datasheet: peak 17 N*m @ 23 Apk, RATED (continuous) 6 N*m @ 7 Apk, no-load
# 315 rpm, Kt 1.22 N*m/Arms, 24-48 V range, CAN 1 Mbps, 14-bit encoder.
ROBSTRIDE_01 = ServoSpec(
  name="robstride_01",
  nominal_voltage=36.0,
  stall_torque=17.0,  # output peak torque, N*m (current-limited at 23 Apk)
  no_load_speed=33.0,  # output no-load rad/s (315 rpm, datasheet)
  mass=0.38,  # whole integrated actuator
  size=(0.090, 0.090, 0.045),  # ~90 mm dia puck
  armature=0.0075,  # reflected rotor inertia at ~7.75^2; still backdrivable (MIT-mode)
  frictionloss=0.15,  # planetary drag
  saturation_error=0.12,
  kd=0.6,
  gear=1.0,  # already output-referred
  effort_limit=17.0,  # output peak torque cap, N*m
)

# The same actuator with the bench-measured numbers (pi/README.md, 2026-11-23;
# one motor, unloaded): reflected inertia ~0.010 kg*m^2 from step-response fits (the
# datasheet estimate above is 0.0075). Friction measured 0.195 static, 0.09-0.17
# running, so 0.15 stays nominal and the task randomises 0.10-0.20 (actuator_dr).
# Torque output matched a hook scale to ~1% up to 8 N*m.
ROBSTRIDE_01_MEASURED = ServoSpec(
  name="robstride_01",
  nominal_voltage=36.0,
  stall_torque=17.0,
  no_load_speed=33.0,
  mass=0.38,
  size=(0.090, 0.090, 0.045),
  armature=0.010,
  frictionloss=0.15,
  saturation_error=0.12,
  kd=0.6,
  gear=1.0,
  effort_limit=17.0,
)


STS3215_12V = ServoSpec(
  name="sts3215_12v",
  nominal_voltage=12.0,
  stall_torque=2.94,  # 30 kg*cm
  no_load_speed=4.71,  # 45 rpm
)

STS3215_7V4 = ServoSpec(
  name="sts3215_7v4",
  nominal_voltage=7.4,
  stall_torque=1.91,  # 19.5 kg*cm
  no_load_speed=4.71,  # 45 rpm
)


@dataclass(frozen=True)
class V1Spec:
  servo: ServoSpec = STS3215_12V
  # Real-size leg (motor envelopes, plates, foot) from the CAD layout study. When
  # set, the leg is built from it instead of the box/capsule placeholders below,
  # with every motor as a collision cylinder so the policy can't learn poses the
  # real legs can't reach (e.g. crossing them).
  layout: LegLayout | None = None
  # Per-joint servo overrides (joint name without side, e.g. "ankle_pitch"): the push-rod ankle's
  # two motors acting through their levers, seen from the joint (pushrod_servo).
  joint_servos: dict = field(default_factory=dict)
  thigh_mass: float | None = None  # per thigh / shin structure (None: limb_mass)
  hip_yaw_link_mass: float | None = None  # the designed hip's links (None: bracket_mass), leg/hip.py
  hip_roll_link_mass: float | None = None
  shin_mass: float | None = None
  # The weighed leg (real layouts only, leg_mass.py): per leg body ("yaw", "roll", "thigh", "shin", "ankle", "foot"),
  # everything on it that is not a motor as one box: (mass kg, centre (x, y, z) m, half-size (x, y, z) m) in the
  # body's frame, LEFT leg (the right is mirrored). Replaces the per-part structure masses above; the motors stay.
  leg_masses: dict | None = None

  # Legs.
  hip_spacing: float = 0.090  # distance between left and right hip yaw axes
  hip_yaw_drop: float = 0.025  # torso origin down to the hip yaw link
  hip_roll_drop: float = 0.030  # hip yaw link down to the roll/pitch axes
  thigh_length: float = 0.090  # hip pitch axis to knee axis
  shin_length: float = 0.090  # knee axis to ankle axes
  ankle_height: float = 0.035  # ankle axes down to the foot plate
  limb_radius: float = 0.014

  # Feet.
  foot_length: float = 0.090
  foot_width: float = 0.050
  foot_forward_offset: float = 0.015  # foot centre ahead of the ankle
  foot_pad_radius: float = 0.006  # corner contact pads

  # Torso, head, arms (arms are fixed in V1; powered in a later version).
  pelvis_half: tuple[float, float, float] = (0.030, 0.065, 0.020)
  chest_half: tuple[float, float, float] = (0.035, 0.060, 0.060)
  chest_z: float = 0.085
  head_radius: float = 0.030
  head_z: float = 0.185
  arm_y: float = 0.078
  arm_top_z: float = 0.130
  arm_bottom_z: float = 0.020

  # Masses of everything that is not a leg servo.
  pelvis_mass: float = 0.060
  chest_structure_mass: float = 0.120
  electronics_mass: float = 0.150  # controller, IMU, wiring; battery later
  head_mass: float = 0.050
  arm_mass: float = 0.100  # each
  bracket_mass: float = 0.015  # each small joint bracket
  limb_mass: float = 0.025  # each thigh or shin tube
  foot_mass: float = 0.030

  # Joint limits (rad). Roll and yaw are given for the LEFT leg and mirrored.
  hip_yaw_range: tuple[float, float] = (-0.4, 0.7)
  hip_roll_range: tuple[float, float] = (-0.3, 0.7)
  hip_pitch_range: tuple[float, float] = (-1.6, 1.0)
  knee_range: tuple[float, float] = (0.0, 2.0)
  ankle_pitch_range: tuple[float, float] = (-1.0, 1.0)
  ankle_roll_range: tuple[float, float] = (-0.5, 0.5)

  # Default standing pose (knees slightly bent).
  stand_pose: dict[str, float] = field(
    default_factory=lambda: {
      "hip_pitch": -0.25,
      "knee": 0.50,
      "ankle_pitch": -0.25,
    }
  )

  @property
  def leg_joint_names(self) -> tuple[str, ...]:
    return ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")


def v2_qdd_spec(servo: ServoSpec = QDD_5010_7TO1) -> "V1Spec":
  """~0.6 m QDD humanoid: same generator, bigger body, QDD actuators.

  `servo` picks the actuator (gearbox ratio) to simulate.
  """
  from dataclasses import replace

  return replace(
    V1Spec(),
    servo=servo,
    hip_spacing=0.110,
    hip_yaw_drop=0.030,
    hip_roll_drop=0.040,
    thigh_length=0.120,
    shin_length=0.120,
    ankle_height=0.045,
    limb_radius=0.018,
    foot_length=0.110,
    foot_width=0.060,
    foot_forward_offset=0.020,
    pelvis_half=(0.035, 0.080, 0.025),
    chest_half=(0.045, 0.075, 0.075),
    chest_z=0.105,
    head_radius=0.035,
    head_z=0.225,
    arm_y=0.095,
    arm_top_z=0.160,
    arm_bottom_z=0.025,
    pelvis_mass=0.100,
    chest_structure_mass=0.200,
    electronics_mass=0.350,  # controllers (x12 moteus), wiring, IMU; battery extra
    head_mass=0.100,
    arm_mass=0.150,
    bracket_mass=0.030,
    limb_mass=0.060,
    foot_mass=0.060,
  )


def pushrod_servo(base: ServoSpec, ratio: float, effort_limit: float) -> ServoSpec:
  """Two motors driving one joint through levers of ratio `ratio` (motor turns per joint turn), as
  one equivalent joint actuator: torque 2*ratio, speed 1/ratio, inertia 2*ratio^2, friction 2*ratio.
  `effort_limit` is a box chosen so that no mix of pitch and roll asks one motor for more than its
  peak (pitch 25 / 2.5 + roll 12 / 1.71 = 17 N*m)."""
  from dataclasses import replace

  return replace(base, name=f"{base.name}_pushrod", stall_torque=2 * ratio * base.stall_torque,
                 no_load_speed=base.no_load_speed / ratio, armature=2 * ratio**2 * base.armature,
                 frictionloss=2 * ratio * base.frictionloss, effort_limit=effort_limit, mass=0.0)


PUSHROD_EFFORT = {"ankle_pitch": 25.0, "ankle_roll": 12.0}


def v3_spec(layout: LegLayout, servo: ServoSpec | None = None, weighed: bool = False) -> "V1Spec":
  """V2 body (ROBSTRIDE 01) on a real-size leg layout. Leg structure masses are
  pre-CAD estimates (PLA/PETG plates and brackets) until the brackets exist.
  `servo` defaults to the datasheet ROBSTRIDE_01 (ROBSTRIDE_01_MEASURED: bench values).
  `weighed`: leg D's structure as the CAD adds it up and the bench weighed it (leg_mass.py, 2026-12-15), not the
  per-part estimates below (which left the leg ~0.5 kg and the knee's load 13% light)."""
  from dataclasses import replace

  mm = 0.001
  if weighed:
    from humanoid.v1.leg_mass import weighed_leg_d

    # the table is in leg D's body frames on the designed hip (yaw link 92.75 above H, roll axis 40 above it)
    assert layout.pushrod_ankle and layout.hip_roll_rise == 40.0 and layout.yaw_out_z == 102.5, layout.name
    return replace(v3_spec(layout, servo), leg_masses=weighed_leg_d())
  return replace(
    v2_qdd_spec(servo or ROBSTRIDE_01),
    layout=layout,
    hip_spacing=layout.hip_spacing * mm,
    thigh_length=layout.thigh * mm,
    shin_length=layout.shin * mm,
    ankle_height=layout.ankle_h * mm,
    foot_length=(layout.foot_heel + layout.foot_toe) * mm,
    foot_width=layout.foot_w * mm,
    foot_forward_offset=(layout.foot_toe - layout.foot_heel) / 2 * mm,
    pelvis_half=(0.045, layout.hip_spacing / 2 * mm + 0.045, 0.030),
    bracket_mass=0.045,  # yaw and roll brackets, ankle link
    limb_mass=0.090,  # thigh / shin plate pair incl. bosses and bearing
    **({"foot_mass": 0.110} if not layout.pushrod_ankle else {}),  # 160 x 80 sole + TPU pads
    **(_pushrod_fields(layout, servo or ROBSTRIDE_01) if layout.pushrod_ankle else {}),
    # leg/hip.py (2026-12-06), PETG at ~60% of solid + hardware: yaw link H5-H7 164 g solid + half the 6808 + bolts;
    # roll link H1-H4 167 g solid + the 608, axle and bolts
    **({"hip_yaw_link_mass": 0.125, "hip_roll_link_mass": 0.130} if layout.hip_roll_rise else {}),
  )


def _pushrod_fields(layout: LegLayout, servo: ServoSpec) -> dict:
  k_pitch = (-layout.rod_x) / layout.crank  # 1.25
  k_roll = layout.rod_y / layout.crank  # 0.857
  return dict(
    joint_servos={"ankle_pitch": pushrod_servo(servo, k_pitch, PUSHROD_EFFORT["ankle_pitch"]),
                  "ankle_roll": pushrod_servo(servo, k_roll, PUSHROD_EFFORT["ankle_roll"])},
    # CAD-based estimates (ABS, ~60% of solid): thigh T1-T4 at 210 mm; shin with the calf brackets,
    # cranks and rods; the ankle link is now the small cross block; the foot gains the rod-end yokes.
    # the ankle can't go past what the rods reach (the Gait2-D walk only went there after falls)
    ankle_pitch_range=tuple(math.radians(a) for a in layout.pushrod_stops[0]),
    ankle_roll_range=tuple(math.radians(a) for a in layout.pushrod_stops[1]),
    thigh_mass=0.180,
    # 2026-11-30, from the designed parts (cad leg/shin_pr.py + ankle.py, PETG/ABS at ~40-60% of solid
    # + bearings, axles, rods, rod ends, screws): shin structure + cranks + rods ~290 g (was 200, a guess); the
    # foot with its bearing cheeks, heel posts and swivel yokes ~265 g (was 140)
    shin_mass=0.290,
    foot_mass=0.265,
  )
