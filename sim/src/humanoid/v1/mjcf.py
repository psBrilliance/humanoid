"""Generate the V1 simulation model (MuJoCo XML) from a V1Spec.

Run `./sim/run python -m humanoid.v1.mjcf` to print a mass/height summary and write
the XML to build/v1.xml for inspection.
"""

from pathlib import Path

import mujoco

from humanoid.v1.layout import MOTOR_CENTRE, MOTOR_LEN, MOTOR_R
from humanoid.v1.spec import V1Spec

MM = 0.001

SIDES = (("left", 1.0), ("right", -1.0))


def _fmt(*v: float) -> str:
  return " ".join(f"{x:.5g}" for x in v)


def _servo(name: str, s: V1Spec, pos=(0.0, 0.0, 0.0), upright: bool = True) -> str:
  sx, sy, sz = s.servo.size
  half = (sx / 2, sy / 2, sz / 2) if upright else (sz / 2, sy / 2, sx / 2)
  return (
    f'<geom name="{name}" class="servo" size="{_fmt(*half)}" pos="{_fmt(*pos)}" '
    f'mass="{s.servo.mass}"/>'
  )


def _mirror(rng: tuple[float, float], sign: float) -> tuple[float, float]:
  return rng if sign > 0 else (-rng[1], -rng[0])


def _motor(name: str, a: tuple, b: tuple, mass: float) -> str:
  """A real-size ROBSTRIDE 01 as a cylinder from a to b (metres): a visual geom
  carrying the mass, plus a massless collision twin (legs can hit each other)."""
  r = MOTOR_R * MM
  return (
    f'<geom name="{name}_motor" class="servo" type="cylinder" size="{_fmt(r)}" fromto="{_fmt(*a, *b)}" mass="{mass}"/>'
    f'<geom name="{name}_motor_collision" class="collision" type="cylinder" size="{_fmt(r)}" fromto="{_fmt(*a, *b)}"/>'
  )


def _axis_cyl(centre: tuple, axis: int) -> tuple[tuple, tuple]:
  """Endpoints of a motor-length cylinder centred at `centre` along x/y/z (0/1/2)."""
  h = MOTOR_LEN / 2 * MM
  a, b = list(centre), list(centre)
  a[axis] -= h
  b[axis] += h
  return tuple(a), tuple(b)


def _leg_real(side: str, sign: float, s: V1Spec) -> str:
  """Leg built from the CAD layout study (humanoid.v1.layout): every motor at its
  real place and size, thigh/shin plates and the sole as collision boxes."""
  L = s.layout
  m = MM
  mass = s.servo.mass
  yaw_z = -0.030  # yaw link a little below the torso origin; H is hip_drop below it
  zh = -(L.hip_drop * m + yaw_z)  # H in the yaw link frame (negative)
  side_y = sign * L.motor_side_y * m
  lx, py = L.link_half_x * m, L.plate_y * m
  lt, ls, ah = L.thigh * m, L.shin * m, L.ankle_h * m
  # the roll joint (and the foot body) hangs roll_drop below the pitch axis; the sole stays ankle_h below A
  fe = L.roll_drop * m
  af = ah - fe  # sole below the foot body's origin
  pad = s.foot_pad_radius
  heel, toe, hw = L.foot_heel * m, L.foot_toe * m, L.foot_w / 2 * m
  fx, hx = (toe - heel) / 2, (toe + heel) / 2
  sole_z = -af + pad + 0.003  # sole plate centre: its bottom sits at the pad centres
  pads = "\n".join(
    f'              <geom name="{side}_foot{i}_collision" class="foot_pad" '
    f'pos="{_fmt(fx + dx * (hx - pad), dy * (hw - pad), -af + pad)}"/>'
    for i, (dx, dy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)), start=1)
  )
  yaw = _mirror(s.hip_yaw_range, sign)
  roll = _mirror(s.hip_roll_range, sign)
  aroll = _mirror(s.ankle_roll_range, sign)
  rise = L.hip_roll_rise * m  # roll axis above the pitch axis H (0 = crossing axes)
  roll_c = (-(L.roll_out_x + MOTOR_CENTRE) * m, 0.0, zh + rise)
  ym = s.hip_yaw_link_mass if s.hip_yaw_link_mass is not None else s.bracket_mass
  rm = s.hip_roll_link_mass if s.hip_roll_link_mass is not None else s.bracket_mass
  yaw_brk_z = zh + 0.045 if not rise else zh + rise + 0.030  # the designed yaw link sits above the roll axis
  roll_brk = (-0.02, 0, 0.03) if not rise else (-0.015, 0, -0.4 * rise)  # the designed roll link reaches down to H
  aroll_c = (-(L.ankle_roll_x + MOTOR_CENTRE) * m, 0.0, 0.0)
  tm = s.thigh_mass if s.thigh_mass is not None else s.limb_mass
  sm = s.shin_mass if s.shin_mass is not None else s.limb_mass
  am, fm = s.bracket_mass, s.foot_mass
  lump = dict.fromkeys(("yaw", "roll", "thigh", "shin", "ankle", "foot"), "")
  if s.leg_masses:
    # the weighed leg: the visual pieces carry nothing, each body's non-motor mass sits in one invisible box
    ym = rm = tm = sm = am = fm = 0.0
    for b, (bm, c, h) in s.leg_masses.items():
      lump[b] = (f'<geom name="{side}_{b}_mass" class="visual" type="box" size="{_fmt(*h)}" '
                 f'pos="{_fmt(c[0], sign * c[1], c[2])}" mass="{bm}" rgba="0 0 0 0"/>')
  if L.pushrod_ankle:
    # Both ankle motors on the shin (axes along y), each body offset 4.75 mm in y from its crank side;
    # the rods as thin collision capsules (they swing a little with the cranks; fixed here).
    shin_motors = "".join(
      _motor(f"{side}_ankle_{n}", *_axis_cyl((x * m, sign * dy * m, -ls + h * m), 1), mass)
      for n, (x, h), dy in (("lo", L.calf_lo, 4.75), ("hi", L.calf_hi, -4.75)))
    rods = "".join(
      f'<geom name="{side}_rod_{n}_collision" class="collision" type="capsule" size="0.004" '
      f'fromto="{_fmt(L.rod_x * m, sign * ry * m, -ls + h * m, L.rod_x * m, sign * ry * m, -ls + 0.012)}"/>'
      for n, (_x, h), ry in (("lo", L.calf_lo, -L.rod_y), ("hi", L.calf_hi, L.rod_y)))
    ankle_motor = shin_motors + rods
    aroll_motor = ""
  else:
    ankle_motor = _motor(f"{side}_ankle_pitch", *_axis_cyl((0, side_y, -ls), 1), mass)
    aroll_motor = _motor(f"{side}_ankle_roll", *_axis_cyl(aroll_c, 0), mass)
  plates = lambda part, length, lm: (
    f'<geom name="{side}_{part}_plates" class="visual" type="box" size="{_fmt(lx, py, length / 2)}" pos="{_fmt(0, 0, -length / 2)}" mass="{lm}"/>'
    f'<geom name="{side}_{part}_collision" class="collision" type="box" size="{_fmt(lx, py, length / 2)}" pos="{_fmt(0, 0, -length / 2)}"/>'
  )
  return f"""
    <body name="{side}_hip_yaw_link" pos="{_fmt(0, sign * s.hip_spacing / 2, yaw_z)}">
      <joint name="{side}_hip_yaw_joint" axis="0 0 1" range="{_fmt(*yaw)}"/>
      <geom name="{side}_hip_yaw_bracket" class="visual" type="box" size="0.03 0.03 0.006" pos="{_fmt(-0.02, 0, yaw_brk_z)}" mass="{ym}"/>{lump["yaw"]}
      {_motor(f"{side}_hip_roll", *_axis_cyl(roll_c, 0), mass)}
      <body name="{side}_hip_roll_link" pos="{_fmt(0, 0, zh + rise)}">
        <joint name="{side}_hip_roll_joint" axis="1 0 0" range="{_fmt(*roll)}"/>
        <geom name="{side}_hip_roll_bracket" class="visual" type="box" size="0.03 0.02 0.006" pos="{_fmt(*roll_brk)}" mass="{rm}"/>{lump["roll"]}
        {_motor(f"{side}_hip_pitch", *_axis_cyl((0, side_y, -rise), 1), mass)}
        <body name="{side}_thigh" pos="{_fmt(0, 0, -rise)}">
          <joint name="{side}_hip_pitch_joint" axis="0 1 0" range="{_fmt(*s.hip_pitch_range)}"/>
          {plates("thigh", lt, tm)}{lump["thigh"]}
          {_motor(f"{side}_knee", *_axis_cyl((0, side_y, -lt), 1), mass)}
          <body name="{side}_shin" pos="{_fmt(0, 0, -lt)}">
            <joint name="{side}_knee_joint" axis="0 1 0" range="{_fmt(*s.knee_range)}"/>
            {plates("shin", ls, sm)}{lump["shin"]}
            {ankle_motor}
            <body name="{side}_ankle_pitch_link" pos="{_fmt(0, 0, -ls)}">
              <joint name="{side}_ankle_pitch_joint" axis="0 1 0" range="{_fmt(*s.ankle_pitch_range)}"/>
              <geom name="{side}_ankle_bracket" class="visual" type="box" size="0.03 0.02 0.006" pos="{_fmt(-0.03, 0, 0.03)}" mass="{am}"/>{lump["ankle"]}
              {aroll_motor}
              <body name="{side}_foot" pos="{_fmt(0, 0, -fe)}">
                <joint name="{side}_ankle_roll_joint" axis="1 0 0" range="{_fmt(*aroll)}"/>
                <geom name="{side}_foot_plate" class="visual" type="box" size="{_fmt(hx, hw, 0.003)}" pos="{_fmt(fx, 0, sole_z)}" mass="{fm}"/>{lump["foot"]}
                <geom name="{side}_sole_collision" class="collision" type="box" size="{_fmt(hx, hw, 0.003)}" pos="{_fmt(fx, 0, sole_z)}"/>
                <site name="{side}_foot" pos="{_fmt(fx, 0, -af)}" size="0.005" rgba="1 0 0 1"/>
{pads}
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""


def _leg(side: str, sign: float, s: V1Spec) -> str:
  r = s.limb_radius
  lt, ls, ah = s.thigh_length, s.shin_length, s.ankle_height
  fx = s.foot_forward_offset
  hx, hy = s.foot_length / 2, s.foot_width / 2
  pad = s.foot_pad_radius
  pad_z = -ah - pad
  pads = "\n".join(
    f'              <geom name="{side}_foot{i}_collision" class="foot_pad" '
    f'pos="{_fmt(fx + dx * (hx - pad), dy * (hy - pad), pad_z)}"/>'
    for i, (dx, dy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1)), start=1)
  )
  yaw = _mirror(s.hip_yaw_range, sign)
  roll = _mirror(s.hip_roll_range, sign)
  aroll = _mirror(s.ankle_roll_range, sign)
  return f"""
    <body name="{side}_hip_yaw_link" pos="{_fmt(0, sign * s.hip_spacing / 2, -s.hip_yaw_drop)}">
      <joint name="{side}_hip_yaw_joint" axis="0 0 1" range="{_fmt(*yaw)}"/>
      <geom name="{side}_hip_yaw_bracket" class="visual" type="box" size="0.02 0.016 0.006" mass="{s.bracket_mass}"/>
      {_servo(f"{side}_hip_roll_servo", s, pos=(-0.012, 0, -s.hip_roll_drop / 2), upright=False)}
      <body name="{side}_hip_roll_link" pos="{_fmt(0, 0, -s.hip_roll_drop)}">
        <joint name="{side}_hip_roll_joint" axis="1 0 0" range="{_fmt(*roll)}"/>
        <geom name="{side}_hip_roll_bracket" class="visual" type="box" size="0.016 0.02 0.006" mass="{s.bracket_mass}"/>
        {_servo(f"{side}_hip_pitch_servo", s, pos=(0, 0, -0.012))}
        <body name="{side}_thigh">
          <joint name="{side}_hip_pitch_joint" axis="0 1 0" range="{_fmt(*s.hip_pitch_range)}"/>
          <geom name="{side}_thigh_tube" class="visual" type="capsule" size="{r}" fromto="0 0 -0.03 0 0 {_fmt(-lt + 0.025)}" mass="{s.limb_mass}"/>
          <geom name="{side}_thigh_collision" class="collision" type="capsule" size="{r}" fromto="0 0 -0.035 0 0 {_fmt(-lt + 0.01)}"/>
          {_servo(f"{side}_knee_servo", s, pos=(0, 0, -lt + 0.008))}
          <body name="{side}_shin" pos="{_fmt(0, 0, -lt)}">
            <joint name="{side}_knee_joint" axis="0 1 0" range="{_fmt(*s.knee_range)}"/>
            <geom name="{side}_shin_tube" class="visual" type="capsule" size="{r}" fromto="0 0 -0.02 0 0 {_fmt(-ls + 0.025)}" mass="{s.limb_mass}"/>
            <geom name="{side}_shin_collision" class="collision" type="capsule" size="{r}" fromto="0 0 -0.02 0 0 {_fmt(-ls + 0.02)}"/>
            {_servo(f"{side}_ankle_pitch_servo", s, pos=(0, 0, -ls + 0.008))}
            <body name="{side}_ankle_pitch_link" pos="{_fmt(0, 0, -ls)}">
              <joint name="{side}_ankle_pitch_joint" axis="0 1 0" range="{_fmt(*s.ankle_pitch_range)}"/>
              <geom name="{side}_ankle_bracket" class="visual" type="box" size="0.016 0.016 0.006" mass="{s.bracket_mass}"/>
              {_servo(f"{side}_ankle_roll_servo", s, pos=(-0.012, 0, -0.008), upright=False)}
              <body name="{side}_foot">
                <joint name="{side}_ankle_roll_joint" axis="1 0 0" range="{_fmt(*aroll)}"/>
                <geom name="{side}_foot_plate" class="visual" type="box" size="{_fmt(hx, hy, 0.003)}" pos="{_fmt(fx, 0, -ah)}" mass="{s.foot_mass}"/>
                <site name="{side}_foot" pos="{_fmt(fx, 0, pad_z - pad)}" size="0.005" rgba="1 0 0 1"/>
{pads}
              </body>
            </body>
          </body>
        </body>
      </body>
    </body>"""


def build_xml(s: V1Spec | None = None) -> str:
  s = s or V1Spec()
  px, py, pz = s.pelvis_half
  cx, cy, cz = s.chest_half
  arms = "\n".join(
    f'    <geom name="{side}_arm" class="visual" type="capsule" size="0.012" '
    f'fromto="{_fmt(0, sign * s.arm_y, s.arm_top_z, 0, sign * s.arm_y, s.arm_bottom_z)}" '
    f'mass="{s.arm_mass}"/>'
    for side, sign in SIDES
  )
  if s.layout is None:
    hip_servos = "\n".join(
      "    " + _servo(f"{side}_hip_yaw_servo", s, pos=(0, sign * s.hip_spacing / 2, 0.0))
      for side, sign in SIDES
    )
    legs = "".join(_leg(side, sign, s) for side, sign in SIDES)
  else:  # real-size leg; torso origin = centre of the hip-yaw motors
    hip_servos = "\n".join(
      "    " + _motor(f"{side}_hip_yaw", *_axis_cyl((0.0, sign * s.hip_spacing / 2, 0.0), 2), s.servo.mass)
      for side, sign in SIDES
    )
    legs = "".join(_leg_real(side, sign, s) for side, sign in SIDES)
  return f"""<mujoco model="humanoid_v1">
  <compiler angle="radian" autolimits="true"/>
  <default>
    <joint limited="true"/>
    <default class="visual">
      <geom contype="0" conaffinity="0" group="2" rgba="0.82 0.82 0.85 1"/>
    </default>
    <default class="servo">
      <geom type="box" contype="0" conaffinity="0" group="2" rgba="0.15 0.15 0.17 1"/>
    </default>
    <default class="collision">
      <geom group="3" mass="0" rgba="0.3 0.6 0.9 0.3"/>
    </default>
    <default class="foot_pad">
      <geom type="sphere" size="{s.foot_pad_radius}" group="3" mass="0" rgba="0.9 0.5 0.2 1"/>
    </default>
  </default>
  <worldbody>
  <body name="torso" pos="0 0 0.4">
    <freejoint name="floating_base_joint"/>
    <site name="imu" pos="0 0 {_fmt(s.chest_z)}" size="0.008" rgba="0 0.8 0 1"/>
    <geom name="pelvis" class="visual" type="box" size="{_fmt(px, py, pz)}" mass="{s.pelvis_mass}"/>
    <geom name="chest" class="visual" type="box" size="{_fmt(cx, cy, cz)}" pos="0 0 {_fmt(s.chest_z)}" mass="{s.chest_structure_mass + s.electronics_mass}"/>
    <geom name="torso_collision" class="collision" type="box" size="{_fmt(cx, cy, cz)}" pos="0 0 {_fmt(s.chest_z)}"/>
    <geom name="head" class="visual" type="sphere" size="{s.head_radius}" pos="0 0 {_fmt(s.head_z)}" mass="{s.head_mass}"/>
{arms}
{hip_servos}{legs}
  </body>
  </worldbody>
  <sensor>
    <gyro name="imu_ang_vel" site="imu"/>
    <velocimeter name="imu_lin_vel" site="imu"/>
    <accelerometer name="imu_lin_acc" site="imu"/>
    <subtreeangmom name="root_angmom" body="torso"/>
  </sensor>
</mujoco>
"""


def build_spec(s: V1Spec | None = None) -> mujoco.MjSpec:
  return mujoco.MjSpec.from_string(build_xml(s))


def stand_qpos(s: V1Spec) -> dict[str, float]:
  """Default joint angles keyed by full joint name."""
  out: dict[str, float] = {}
  for side, _ in SIDES:
    for j in s.leg_joint_names:
      out[f"{side}_{j}_joint"] = s.stand_pose.get(j, 0.0)
  return out


def standing_height(s: V1Spec | None = None) -> float:
  """Torso-origin height that puts the foot pads on the ground in the stand pose."""
  s = s or V1Spec()
  model = build_spec(s).compile()
  data = mujoco.MjData(model)
  for name, q in stand_qpos(s).items():
    data.qpos[model.joint(name).qposadr[0]] = q
  data.qpos[2] = 0.0
  mujoco.mj_kinematics(model, data)
  lowest = min(
    data.geom_xpos[g][2] - model.geom_size[g][0]
    for g in range(model.ngeom)
    if "_foot" in model.geom(g).name and model.geom(g).name.endswith("_collision")
  )
  return -lowest


def summary(s: V1Spec | None = None) -> dict[str, float]:
  s = s or V1Spec()
  model = build_spec(s).compile()
  h = standing_height(s)
  return {
    "mass_kg": float(model.body_subtreemass[model.body("torso").id]),
    "leg_joints": model.nu if model.nu else model.njnt - 1,
    "torso_origin_height_m": h,
    "standing_height_m": h + s.head_z + s.head_radius,
  }


if __name__ == "__main__":
  spec = V1Spec()
  out = Path(__file__).resolve().parents[3] / "build" / "v1.xml"
  out.parent.mkdir(exist_ok=True)
  out.write_text(build_xml(spec))
  for k, v in summary(spec).items():
    print(f"{k}: {v:.3f}" if isinstance(v, float) else f"{k}: {v}")
  print(f"wrote {out}")
