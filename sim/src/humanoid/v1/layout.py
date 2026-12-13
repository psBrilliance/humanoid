"""Real-size leg layout, shared by the CAD study and the simulator.

Stdlib only: the CAD environment (cad, `./cad/run`) imports this module
too, and must never pull in MuJoCo or torch. All lengths in millimetres; the
simulator converts to metres.

Every motor is a ROBSTRIDE 01: dia 78.5 housing, 40.5 mm from the rear cap to
the output face, output face 4 mm proud of the housing. A motor whose OUTPUT
drives a body is carried by that body's parent. Left leg (y = outboard); the
right leg is the mirror image.

  hip yaw     M1  pelvis      axis vertical, output down, output face yaw_out_z above H
  hip roll    M2  yaw link    axis x, behind the hip, output face roll_out_x behind H
  hip pitch   M3  roll link   axis y, outboard, output face at y = +plate_y
  knee        M4  thigh       axis y, outboard at the knee (same plane as M3)
  ankle pitch M5  shin        axis y, outboard at the ankle
  ankle roll  M6  ankle link  axis x, over the heel, output face ankle_roll_x behind A

H = hip centre (roll and pitch axes intersect), K = knee, A = ankle centre
(pitch and roll axes intersect). Thigh and shin are pairs of plates spanning
y = -plate_y..+plate_y. The study (cad/src/humanoid_cad/leg/layout.py)
checks all of this for collisions.
"""

from __future__ import annotations

from dataclasses import dataclass, field

MOTOR_R = 39.25  # housing radius
MOTOR_LEN = 40.5  # rear cap to output face
MOTOR_OUT = 4.0  # output face, ahead of the housing's front face
MOTOR_CENTRE = MOTOR_LEN / 2  # motor's centre, measured back from the output face
MOTOR_MASS = 0.38  # kg


@dataclass(frozen=True)
class LegLayout:
  name: str
  hip_spacing: float = 130.0  # between the two hip yaw axes
  thigh: float = 120.0  # H -> K
  shin: float = 120.0  # K -> A
  ankle_h: float = 65.0  # A -> bottom of the sole
  yaw_out_z: float = 56.0
  roll_out_x: float = 45.0
  plate_y: float = 22.0
  link_half_x: float = 16.0
  ankle_roll_x: float = 42.0
  foot_toe: float = 70.0  # foot spans x = -foot_heel..+foot_toe from A
  foot_heel: float = 90.0
  foot_w: float = 80.0
  sole_t: float = 8.0  # sole plate + pads
  # Push-rod ankle (2026-11-30, docs/LEG_DESIGN.md): both ankle motors sit on the shin (axes along y,
  # cranks 35 mm) and drive the foot through two rods to points 43.75 mm behind the ankle, +-30 mm apart.
  # Motor centres (x, height above the ankle centre), from cad leg/calf_layout.py: the lower one
  # in the shin line (crank back), the upper one behind it as the calf (crank forward).
  pushrod_ankle: bool = False
  calf_lo: tuple[float, float] = (-8.75, 74.0)
  calf_hi: tuple[float, float] = (-78.75, 126.0)
  rod_x: float = -43.75
  rod_y: float = 30.0
  crank: float = 35.0
  pushrod_stops: tuple = ((-35.0, 20.0), (-15.0, 15.0))  # ankle pitch, roll (deg): what the linkage reaches (pushrod.STOPS)
  # The ankle roll axis this far below the pitch axis (2026-11-30, leg D's ankle in CAD: a cross with both axes
  # meeting at the ankle centre doesn't fit between the shin's cheeks; ~22 mm down it does, like the human
  # subtalar joint below the ankle joint). The foot body hangs from the roll joint; the sole stays ankle_h below A.
  roll_drop: float = 0.0
  # The hip ROLL axis this far ABOVE the pitch axis (2026-12-06, leg D's hip in CAD, cad leg/hip.py): the roll
  # link's front 608 hub can't sit at H, where the thigh's hubs are (r 22). The roll motor rises with it; H (the pitch
  # axis, where the thigh hangs) stays hip_drop below the torso origin.
  hip_roll_rise: float = 0.0
  # Joint ranges the CAD study checks (deg, left leg): the walk's use (incl.
  # shoves, scripts/joint_envelope.py) plus margin, and deeper hip/knee bends
  # for stairs later.
  ranges: dict = field(
    default_factory=lambda: {
      "hip_yaw": (-25.0, 25.0),
      "hip_roll": (-20.0, 20.0),
      "hip_pitch": (-70.0, 30.0),
      "knee": (0.0, 100.0),
      "ankle_pitch": (-35.0, 20.0),
      "ankle_roll": (-20.0, 20.0),
    }
  )

  @property
  def hip_drop(self) -> float:
    """Torso origin (centre of the hip-yaw motors) down to H."""
    return self.yaw_out_z + MOTOR_CENTRE

  @property
  def motor_side_y(self) -> float:
    """Centre of an outboard (pitch-axis) motor, outboard of its joint centre."""
    return self.plate_y + MOTOR_CENTRE

  @property
  def standing_leg(self) -> float:
    """H to the bottom of the sole, leg straight."""
    return self.thigh + self.shin + self.ankle_h


VARIANTS = {
  # First try on today's sim proportions: hips 110 apart, ankle 50 high. The
  # study showed the ankle-pitch motor touching the ground when the foot tilts
  # and the hip-roll motors bumping when both legs turn.
  "A0": LegLayout("A0", hip_spacing=110.0, yaw_out_z=48.0, ankle_h=50.0),
  "A": LegLayout("A", thigh=120.0, shin=120.0),
  "B": LegLayout("B", thigh=140.0, shin=140.0),
  "C": LegLayout("C", thigh=160.0, shin=155.0),
  # D: C with the push-rod ankle (the builder, 2026-11-30: motor health first, taller is fine). The shin grows
  # to fit both ankle motors (calf_layout.py: shortest that works ~200-210, knee bends to ~98 deg); the
  # thigh grows with it for human proportions.
  "D": LegLayout("D", thigh=210.0, shin=205.0, pushrod_ankle=True, roll_drop=22.0),
  # Dp: D with the option-2 foot (the builder, 2026-12-03): two 5 mm TPU pads (heel + ball, an arch between) screwed under
  # the same sole instead of one 2 mm pad, so the sole stands 3 mm taller. The sim's four corner contacts already sit
  # on the pads. The CAD keeps reading "D" (its sole position is unchanged; ankle.py PAD_H adds the 3 mm).
  "Dp": LegLayout("Dp", thigh=210.0, shin=205.0, pushrod_ankle=True, roll_drop=22.0, ankle_h=68.0),
  # Dh: Dp with the hip as designed (2026-12-06, leg/hip.py): roll axis 40 above the pitch axis, the yaw motor's output
  # 102.5 above H (the 6808 cartridge under it), so the leg hangs 46.5 mm lower from the torso.
  "Dh": LegLayout("Dh", thigh=210.0, shin=205.0, pushrod_ankle=True, roll_drop=22.0, ankle_h=68.0, yaw_out_z=102.5,
                  hip_roll_rise=40.0),
}
