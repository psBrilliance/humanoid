"""A whole hand in MuJoCo: four fingers and a thumb, each pulled by cords from servos in the forearm, gripping a leash
handle (2026-12-24; why and what for: docs/HAND_OPTIONS.md; one finger on its own: finger.py, whose servo, spool and
finger designs this reuses).

Plain MuJoCo on the CPU. Units: metres, newtons, seconds, radians. The hand frame is the world frame: a right hand,
palm down (the palm faces -z), fingers along +x from their knuckles at x ~ 0, thumb on the +y side. The hand is held
still (the arm holds it); what moves is the fingers, the thumb, the servos and the handle.

Each finger is finger.py's finger (its own lengths), curled by one cord from its own servo, or by one servo for all four
through a floating-pulley tree (a whiffletree: every finger gets the same cord tension, and a finger that meets the
handle early stops while the others keep closing). The thumb has two servos: one swings it round from beside the palm
to face the fingers (opposition, a direct drive), one curls it with a cord like a finger.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import mujoco
import numpy as np

from humanoid.hand.finger import DEG, MG996R, MM, PALM_Z, Design, Servo, Spool, _f

# The four fingers: knuckle (MCP) position in the hand frame, phalanx lengths, half-thicknesses. Adult hand, roughly.
FINGERS = {
  "index": ((0.0, 27 * MM, 0.0), (45 * MM, 26 * MM, 22 * MM), (8.5 * MM, 7.5 * MM, 7.0 * MM)),
  "middle": ((3 * MM, 9 * MM, 0.0), (49 * MM, 30 * MM, 24 * MM), (8.5 * MM, 7.5 * MM, 7.0 * MM)),
  "ring": ((0.0, -9 * MM, 0.0), (46 * MM, 28 * MM, 23 * MM), (8.25 * MM, 7.25 * MM, 6.75 * MM)),
  "little": ((-7 * MM, -27 * MM, 0.0), (36 * MM, 21 * MM, 20 * MM), (7.5 * MM, 6.5 * MM, 6.0 * MM)),
}
F_JOINTS = ("mcp", "pip", "dip")
F_RANGES = (90 * DEG, 100 * DEG, 80 * DEG)
LINKS = ("prox", "mid", "dist")

# The thumb: its base joint (CMC) sits at the palm's heel on the thumb side; its plane is just outside the index
# finger's, so it wraps round the handle beside the index instead of running into it. Swung round (opposed), it hangs
# down behind the handle, tilted 15 deg forward: its base joint then presses it onto the handle's back and its outer
# joints curl it under. (Nearer the knuckles, its metacarpal ran into the handle after 8 deg and it never wrapped.)
THUMB_CMC = (-61 * MM, 47 * MM, -2 * MM)
THUMB_SPLAY = 75 * DEG  # opened: the thumb lies in the palm's plane, this far out from the fingers' direction
THUMB_LENGTHS = (46 * MM, 32 * MM, 27 * MM)  # metacarpal, proximal, distal
THUMB_RADII = (10 * MM, 9.5 * MM, 8.5 * MM)
T_JOINTS = ("cmc", "mcp", "ip")  # the curl joints (the opposition swing is "thumb_rot")
T_RANGES = (50 * DEG, 60 * DEG, 80 * DEG)
OPPOSE_MAX = 100 * DEG

PALM_HALF = (42 * MM, 40 * MM, -PALM_Z)  # the palm block: knuckles at its front edge, its face at z = PALM_Z
FOREARM_LEN = 230 * MM

# The thumb curls base joint first (its preloads hold the outer joints straight until it's round the handle).
THUMB_CURL = Design("thumb", "thumb curl", "-", "flexor", Spool(15 * MM, 5 * MM), arms=(8 * MM, 7 * MM, 5 * MM),
                    springs=(0.010, 0.012, 0.008), preload=(0.0, 0.030, 0.020))
THUMB_CURL_SPEED = 3.0  # rad/s of servo target: swung any faster, the thumb's own inertia makes the tip curl first

# The heel of the palm: a pad across the palm's face behind the handle (a real palm's thenar and hypothenar pads; a
# printed palm's rubber pad), so a squeezed handle has a pocket to sit in instead of sliding off toward the wrist.
HEEL_X, HEEL_R, HEEL_Y = -48 * MM, 10 * MM, (-36 * MM, 30 * MM)

# A serial bus servo (the SO-100 arm's): settable torque limit, position/load/temperature read back, daisy-chained.
# Datasheet figures for the 7.4 V version; its inertia is an estimate.
STS3215 = Servo(name="Feetech STS3215 bus servo at 7.4 V", stall=1.91, no_load_speed=4.7, inertia=0.012,
                stall_current=2.7, volts=7.4, torque_limit=True)


@dataclass(frozen=True)
class HandDesign:
  """A whole hand: every finger built as `finger` (a finger.py Design), each on its own `finger_servo`, or all four on
  one through a whiffletree; the thumb curled by `thumb` on `thumb_servo` and swung round by another `thumb_servo`."""

  key: str
  title: str
  origin: str
  finger: Design
  finger_servo: Servo = MG996R
  whiffletree: bool = False
  thumb: Design = THUMB_CURL
  thumb_servo: Servo = MG996R
  # Friction between each cord and its channels (capstan: tension changes by e^(mu x bend) round a bend). 0: none;
  # ~0.1 Dyneema in PTFE tube; ~0.25 Dyneema in bare printed channels. Every cord bends `routing_bend` between its
  # spool and the knuckle (forearm, wrist guide, palm) and then round each joint by that joint's angle.
  channel_mu: float = 0.0
  routing_bend: float = math.pi / 2
  notes: str = ""

  @property
  def servos(self) -> list[tuple[str, Servo]]:
    """(name, servo) of every servo, in actuator order."""
    fingers = [("fingers", self.finger_servo)] if self.whiffletree else [(f, self.finger_servo) for f in FINGERS]
    return fingers + [("thumb_curl", self.thumb_servo), ("thumb_rot", self.thumb_servo)]


@dataclass(frozen=True)
class Handle:
  """A leash handle: a rigid bar across the palm (free to move once the hand has it), or none."""

  d: float = 30 * MM
  length: float = 120 * MM
  friction: float = 0.7  # rubbery (TPU) finger pads; ~0.4 for bare PLA / PETG
  mass: float = 0.05
  offset: tuple[float, float, float] = (0.0, 0.0, 0.0)  # moved from its usual place (a different way of taking it)

  def home(self) -> tuple[float, float, float]:
    """Where it starts: against the palm's face, its front edge just ahead of the knuckles (plus `offset`)."""
    r = self.d / 2
    ox, oy, oz = self.offset
    return (4 * MM - r + ox, 4 * MM + oy, PALM_Z - r + oz)


def _thumb_frame() -> tuple[np.ndarray, str]:
  """The thumb's own frame when opened (x along it, curls toward its -z, like a finger), as a MuJoCo quaternion, and
  the opposition axis in that frame. Opposition turns it about the hand's -x (the fingers' direction, reversed): its
  side toward +y swings down under the palm, so the opposed thumb points down and forward and curls up toward the
  fingers, wrapping round a handle from the other side."""
  c, s = math.cos(THUMB_SPLAY), math.sin(THUMB_SPLAY)
  ex, ey, ez = np.array([c, s, 0.0]), np.array([0.0, 0.0, -1.0]), np.array([-s, c, 0.0])
  R = np.column_stack([ex, ey, ez])
  q = np.zeros(4)
  mujoco.mju_mat2Quat(q, R.flatten())
  axis = R.T @ np.array([-1.0, 0.0, 0.0])
  return q, _f(*axis)


def _chain(prefix: str, joints: tuple, lengths: tuple, radii: tuple, ranges: tuple, d: Design, cls: str,
           inner: str = "") -> str:
  """Three links along +x, each hinged about y, curling toward -z, sprung open with the design's springs/preload.
  `inner` goes in the first body (before its children)."""
  springs, preload = (d.springs, d.preload) if d.drive != "coupled" else ((d.springs[0], 0, 0), (d.preload[0], 0, 0))

  def joint(i: int) -> str:
    k = springs[i]
    ref = -preload[i] / k if k > 0 else 0.0
    return (f'<joint name="{prefix}_{joints[i]}" type="hinge" axis="0 1 0" range="0 {ranges[i]:.6g}" '
            f'stiffness="{k:.6g}" springref="{ref:.6g}" damping="0.001" armature="1e-6"/>')

  (l1, l2, l3), (r1, r2, r3) = lengths, radii
  return f"""
        {joint(0)}{inner}
        <geom name="{prefix}_prox" class="{cls}" type="capsule" fromto="{_f(0, 0, 0, l1, 0, 0)}" size="{r1:.6g}"/>
        <body name="{prefix}_mid" pos="{_f(l1, 0, 0)}">
          {joint(1)}
          <geom name="{prefix}_mid" class="{cls}" type="capsule" fromto="{_f(0, 0, 0, l2, 0, 0)}" size="{r2:.6g}"/>
          <body name="{prefix}_dist" pos="{_f(l2, 0, 0)}">
            {joint(2)}
            <geom name="{prefix}_dist" class="{cls}" type="capsule" fromto="{_f(0, 0, 0, l3 - r3, 0, 0)}" size="{r3:.6g}"/>
            <site name="{prefix}_tip" pos="{_f(l3, 0, 0)}" size="0.002"/>
          </body>
        </body>"""


def build_hand_xml(hd: HandDesign, handle: Handle | None = None) -> str:
  """The MuJoCo model of hand design hd, with a leash handle across the palm (or none)."""
  fd, td = hd.finger, hd.thumb
  cord = 'limited="true" range="-1 0" solreflimit="0.0005 1" solimplimit="0.95 0.99 0.0001"'
  tendons, equality, servo_bodies, actuators = [], [], [], []
  bx, by = -PALM_HALF[0] * 2 - 40 * MM, 0.0

  def servo_body(i: int, name: str, sv: Servo, spool: Spool | None) -> None:
    """The servo `name` in the forearm: its output hinge (the motor's inertia and back-EMF), and for a cord servo
    its carriage, tied to the hinge through the spool's shape (cord = r0 angle + a angle^2)."""
    x, y, z = bx - 48 * MM * (i // 2), (-12 if i % 2 else 12) * MM, 0.0
    servo_bodies.append(
      f'<geom name="{name}_case" class="servo" type="box" size="0.0215 0.0100 0.0203" pos="{_f(x, y, z)}"/>')
    if spool is None:
      return
    r0 = spool.r_start
    a2 = 0.0 if spool.round else (spool.r_end - r0) / (2 * sv.travel)
    servo_bodies.append(f"""
    <body name="{name}_servo" pos="{_f(x, y, z + 0.026)}">
      <joint name="{name}_spool" type="hinge" axis="0 1 0" range="0 {sv.travel:.6g}" armature="{sv.inertia:.6g}"
             damping="{sv.stall / sv.no_load_speed:.6g}"/>
      <geom class="spool" type="cylinder" size="{_f(r0, 0.004)}" quat="0.707107 0.707107 0 0" mass="0.005"/>
    </body>
    <body name="{name}_carriage" pos="{_f(x + 0.03, y, z + 0.026)}">
      <joint name="{name}_car" type="slide" axis="1 0 0" range="-0.08 0.001"/>
      <geom class="spool" type="box" size="0.003 0.003 0.002" mass="0.002"/>
    </body>""")
    equality.append(f'<joint joint1="{name}_car" joint2="{name}_spool" polycoef="0 {-r0:.6g} {-a2:.6g} 0 0" '
                    'solref="0.0005 1"/>')
    actuators.append(f'<motor name="{name}" joint="{name}_spool" ctrllimited="false"/>')

  def takeup(prefix: str, joints: tuple, d: Design, scale: float = 1.0) -> str:
    """The cord one digit takes up as it curls: sum of moment arm x joint angle (a linkage: at the knuckle only)."""
    arms = d.arms if d.drive != "coupled" else (d.arms[0],)
    return "".join(f'<joint joint="{prefix}_{j}" coef="{-scale * r:.6g}"/>' for j, r in zip(joints, arms))

  # finger servos and cords
  i = 0
  if hd.whiffletree:
    servo_body(i, "fingers", hd.finger_servo, fd.spool)
    i += 1
    tendons.append(f'<fixed name="fingers_flexor" {cord}><joint joint="fingers_car" coef="-1"/>' +
                   "".join(takeup(f, F_JOINTS, fd, 1 / len(FINGERS)) for f in FINGERS) + '</fixed>')
  else:
    for f in FINGERS:
      servo_body(i, f, hd.finger_servo, fd.spool)
      i += 1
      tendons.append(f'<fixed name="{f}_flexor" {cord}><joint joint="{f}_car" coef="-1"/>{takeup(f, F_JOINTS, fd)}</fixed>')
  for f in FINGERS:
    if fd.drive == "pair":
      tendons.append(f'<fixed name="{f}_extensor" {cord}><joint joint="{"fingers" if hd.whiffletree else f}_car" '
                     f'coef="1"/>' + "".join(f'<joint joint="{f}_{j}" coef="{r:.6g}"/>'
                                             for j, r in zip(F_JOINTS, fd.back_arms or fd.arms)) + '</fixed>')
    if fd.drive == "coupled":
      a, b = fd.coupling
      equality.append(f'<joint joint1="{f}_pip" joint2="{f}_mcp" polycoef="0 {a:.6g} 0 0 0" solref="0.0005 1"/>'
                      f'<joint joint1="{f}_dip" joint2="{f}_pip" polycoef="0 {b:.6g} 0 0 0" solref="0.0005 1"/>')
  # thumb: a curl cord, and the opposition swing driven straight by its servo
  servo_body(i, "thumb_curl", hd.thumb_servo, td.spool)
  servo_body(i + 1, "thumb_rot", hd.thumb_servo, None)
  tendons.append(f'<fixed name="thumb_flexor" {cord}><joint joint="thumb_curl_car" coef="-1"/>'
                 f'{takeup("thumb", T_JOINTS, td)}</fixed>')
  sv = hd.thumb_servo
  actuators.append('<motor name="thumb_rot" joint="thumb_rot" ctrllimited="false"/>')

  fingers = "".join(
    f'<body name="{f}_prox" pos="{_f(*base)}">{_chain(f, F_JOINTS, lengths, radii, F_RANGES, fd, "finger")}</body>'
    for f, (base, lengths, radii) in FINGERS.items())
  tq, rot_axis = _thumb_frame()
  thumb = f"""
      <body name="thumb_base" pos="{_f(*THUMB_CMC)}" quat="{_f(*tq)}">
        <joint name="thumb_rot" type="hinge" axis="{rot_axis}" range="0 {OPPOSE_MAX:.6g}"
               armature="{sv.inertia:.6g}" damping="{sv.stall / sv.no_load_speed:.6g}"/>
        <geom class="spool" type="sphere" size="0.004" mass="0.002"/>
        <body name="thumb_prox">{_chain("thumb", T_JOINTS, THUMB_LENGTHS, THUMB_RADII, T_RANGES, td, "thumb")}</body>
      </body>"""

  handle_xml = ""
  if handle is not None:
    # the fixture that holds the handle while the hand closes on it: a weld to the world, switched off to let go
    equality.append('<weld name="fixture" body1="handle" solref="0.0005 1" solimp="0.99 0.999 0.0001"/>')
    hx, hy, hz = handle.home()
    handle_xml = f"""
    <body name="handle" pos="{_f(hx, hy, hz)}">
      <freejoint name="handle"/>
      <geom name="handle" type="cylinder" size="{_f(handle.d / 2, handle.length / 2)}" quat="0.707107 0.707107 0 0"
            mass="{handle.mass:.6g}" rgba="0.55 0.36 0.2 1"/>
      <site name="leash" pos="0 0 0" size="0.003"/>
    </body>"""
  friction = handle.friction if handle is not None else 0.7
  px, py, pz = PALM_HALF
  excludes = "".join(f'<exclude body1="palm" body2="{f}_prox"/>' for f in FINGERS)
  excludes += '<exclude body1="palm" body2="thumb_prox"/><exclude body1="palm" body2="thumb_base"/>'

  return f"""<mujoco model="hand_{hd.key}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.0002" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <visual><global offwidth="1280" offheight="960"/><quality shadowsize="4096"/></visual>
  <default>
    <geom friction="{friction:.6g} 0.005 0.0001" solref="0.0005 1" solimp="0.95 0.99 0.0005" condim="3" density="800"/>
    <joint solreflimit="0.0005 1" solimplimit="0.95 0.99 0.0001" solreffriction="0.001 1"/>
    <!-- fingers (contype 2) don't touch each other (they curl in their own planes); they touch the palm, thumb and handle -->
    <default class="finger"><geom contype="2" conaffinity="1" rgba="0.92 0.91 0.87 1"/></default>
    <default class="thumb"><geom contype="1" conaffinity="3" rgba="0.92 0.91 0.87 1"/></default>
    <default class="servo"><geom contype="0" conaffinity="0" mass="{SERVO_CASE_KG}" rgba="0.15 0.15 0.18 1"/></default>
    <default class="spool"><geom contype="0" conaffinity="0" rgba="0.9 0.45 0.1 1"/></default>
    <default class="shell"><geom contype="0" conaffinity="0" mass="0" rgba="0.7 0.72 0.78 0.25"/></default>
  </default>
  <asset>
    <texture name="grid" type="2d" builtin="checker" rgb1="0.85 0.86 0.88" rgb2="0.78 0.79 0.82" width="512" height="512"/>
    <material name="grid" texture="grid" texrepeat="12 12"/>
  </asset>
  <worldbody>
    <light pos="0.1 0.3 0.6" dir="-0.1 -0.3 -1" diffuse="0.8 0.8 0.8"/>
    <light pos="-0.3 -0.3 0.4" dir="0.3 0.3 -1" diffuse="0.35 0.35 0.35"/>
    <geom name="floor" type="plane" pos="0 0 -0.25" size="1 1 0.01" material="grid" contype="0" conaffinity="0"/>
    <body name="palm">
      <geom name="palm" type="box" pos="{_f(-px, 1 * MM, 0)}" size="{_f(px, py, pz)}" contype="1" conaffinity="3"
            rgba="0.85 0.84 0.8 1"/>
      <geom name="heel" type="capsule" fromto="{_f(HEEL_X, HEEL_Y[0], PALM_Z, HEEL_X, HEEL_Y[1], PALM_Z)}"
            size="{HEEL_R:.6g}" contype="1" conaffinity="3" rgba="0.3 0.3 0.32 1"/>
      <geom name="forearm" class="shell" type="box" pos="{_f(-2 * px - FOREARM_LEN / 2, 0, 0.004)}"
            size="{_f(FOREARM_LEN / 2, 0.032, 0.03)}"/>
      {"".join(servo_bodies[k] for k in range(len(servo_bodies)) if servo_bodies[k].startswith("<geom"))}
      {fingers}
      {thumb}
    </body>
    {"".join(b for b in servo_bodies if not b.startswith("<geom"))}
    {handle_xml}
  </worldbody>
  <contact>{excludes}</contact>
  <tendon>{"".join(tendons)}</tendon>
  <equality>{"".join(equality)}</equality>
  <actuator>{"".join(actuators)}</actuator>
</mujoco>"""


class HandSim:
  """A hand design, optionally with a handle. Set cmd[name] (servo targets, rad) and call run()."""

  def __init__(self, hd: HandDesign, handle: Handle | None = None):
    self.design, self.handle = hd, handle
    self.m = mujoco.MjModel.from_xml_string(build_hand_xml(hd, handle))
    self.d = mujoco.MjData(self.m)
    m = self.m
    self.names = [n for n, _ in hd.servos]
    joint = {n: (n if n == "thumb_rot" else f"{n}_spool") for n in self.names}
    self.sq = np.array([m.jnt_qposadr[m.joint(joint[n]).id] for n in self.names])
    self.sv = np.array([m.jnt_dofadr[m.joint(joint[n]).id] for n in self.names])
    self.act = np.array([m.actuator(n).id for n in self.names])
    self.stall = np.array([s.stall for _, s in hd.servos])
    self.w0 = np.array([s.no_load_speed for _, s in hd.servos])
    self.err = np.array([s.full_drive_err for _, s in hd.servos])
    self.cmd = dict.fromkeys(self.names, 0.0)
    self.cap = dict.fromkeys(self.names, 1.0)  # the most each board drives its motor (1 = stall): grip strength
    self.tau = np.zeros(len(self.names))
    self.cords = {n: m.tendon(f"{n}_flexor").id for n in (["fingers"] if hd.whiffletree else list(FINGERS))
                  + ["thumb"]}
    self.digit_q = {f: [m.jnt_qposadr[m.joint(f"{f}_{j}").id] for j in F_JOINTS] for f in FINGERS}
    self.digit_q["thumb"] = [m.jnt_qposadr[m.joint(f"thumb_{j}").id] for j in T_JOINTS]
    self.force = np.zeros(3)  # the leash's pull on the handle (world frame, N)
    self._friction_setup()
    if handle is not None:
      self.hb = m.body("handle").id
      jid = m.joint("handle").id
      self.hq, self.hv = m.jnt_qposadr[jid], m.jnt_dofadr[jid]
      self.h_home = self.d.qpos[self.hq:self.hq + 7].copy()
      self.h_ref = None  # where the handle settled in the grip
      self.fixture = m.equality("fixture").id
    self.hold = False  # True: the fixture holds the handle still
    mujoco.mj_forward(m, self.d)

  @property
  def t(self) -> float:
    return self.d.time

  @property
  def hold(self) -> bool:
    return self.handle is not None and bool(self.d.eq_active[self.fixture])

  @hold.setter
  def hold(self, on: bool) -> None:
    """The fixture: a weld the solver holds (resetting the handle's position every step instead made the squeezing
    fingers chatter against it at ~60 rad/s)."""
    if self.handle is not None:
      self.d.eq_active[self.fixture] = 1 if on else 0

  def servo_angle(self, name: str) -> float:
    return float(self.d.qpos[self.sq[self.names.index(name)]])

  def angles(self, digit: str) -> np.ndarray:
    return self.d.qpos[self.digit_q[digit]].copy()

  def cord_tension(self, name: str) -> float:
    d, tid = self.d, self.cords[name]
    for i in range(d.nefc):
      if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON and d.efc_id[i] == tid:
        return abs(float(d.efc_force[i]))
    return 0.0

  def _control(self) -> None:
    th, om = self.d.qpos[self.sq], self.d.qvel[self.sv]
    cmd = np.array([self.cmd[n] for n in self.names])
    cap = np.array([self.cap[n] for n in self.names])
    drive = np.clip((cmd - th) / self.err, -cap, cap)
    self.d.ctrl[self.act] = self.stall * drive  # back-EMF: the servo joints' damping
    self.tau = self.stall * (drive - om / self.w0)

  def _friction_setup(self) -> None:
    """Each cord branch (a finger, or the thumb): its tendon, its share of that tendon's tension (a quarter per
    finger on a whiffletree), its carriage's dof, and its joints' dof addresses and moment arms, spool side first."""
    hd, m = self.design, self.m
    self.branches = []
    if hd.channel_mu <= 0:
      return
    fd = hd.finger
    f_arms = fd.arms if fd.drive != "coupled" else (fd.arms[0],)
    car = lambda n: m.jnt_dofadr[m.joint(f"{n}_car").id]  # noqa: E731
    for f in FINGERS:
      tendon = "fingers" if hd.whiffletree else f
      share = 1 / len(FINGERS) if hd.whiffletree else 1.0
      self.branches.append((self.cords[tendon], share, car(tendon),
                            [m.jnt_dofadr[m.joint(f"{f}_{j}").id] for j in F_JOINTS[:len(f_arms)]], np.array(f_arms)))
    self.branches.append((self.cords["thumb"], 1.0, car("thumb_curl"),
                          [m.jnt_dofadr[m.joint(f"thumb_{j}").id] for j in T_JOINTS], np.array(hd.thumb.arms)))
    self._fstate = [np.zeros(1 + len(br[3])) for br in self.branches]  # routing + each joint
    self._T = np.zeros(m.ntendon)

  FRICTION_SLIP = 0.0005  # m of cord sliding over which a channel's friction builds up fully (Dahl model)

  def _channel_friction(self) -> None:
    """Capstan friction in the cord channels, with memory. Going from the spool toward the fingertip, a cord's
    tension falls by e^(-mu x bend) round each bend where it last slid toward the spool (the servo winding in: less
    pull reaches the outer joints) and rises by e^(+mu x bend) where it last slid toward the tip (the finger pried
    open drags cord out: the channels resist). Each bend has a friction state s in [-1, 1] that follows the cord's
    sliding there (a Dahl model: it reaches +-1 after FRICTION_SLIP of sliding one way) and stays put while the cord
    is still, as real friction does. (MuJoCo's own dry friction forgets at rest: the squeeze came out the same with
    and without friction.) The cord slides through a joint's channel as fast as the joints beyond it take cord up;
    each joint is pulled by the tension in the middle of its bend, added here as joint torques."""
    d, m, hd = self.d, self.m, self.design
    mu, dt = hd.channel_mu, m.opt.timestep
    n = d.nefc
    T = np.zeros(m.ntendon)
    lim = d.efc_type[:n] == mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON
    T[d.efc_id[:n][lim]] = np.abs(d.efc_force[:n][lim])
    self._T += 0.2 * (T - self._T)  # smoothed over ~1 ms: the solver's tension from the last step
    for b, (tid, share, car, dofs, arms) in enumerate(self.branches):
      q, qd = d.qpos[dofs], d.qvel[dofs]  # hinge joints: qpos and dof addresses coincide
      take = np.cumsum((arms * qd)[::-1])[::-1]  # m/s through each joint's channel, + toward the spool
      slide = np.concatenate([[-d.qvel[car]], take]) * dt  # the routing slides as the carriage moves
      st = self._fstate[b]
      st += slide / self.FRICTION_SLIP * (1.0 - st * np.sign(slide))
      np.clip(st, -1.0, 1.0, out=st)
      bends = np.concatenate([[hd.routing_bend], np.maximum(q, 0.0)])
      before = np.concatenate([[0.0], np.cumsum(bends * st)[:-1]])  # friction exponent up to each bend's start
      f = np.exp(-mu * (before[1:] + 0.5 * bends[1:] * st[1:]))
      d.qfrc_applied[dofs] = share * arms * self._T[tid] * (f - 1.0)

  def step(self) -> None:
    self._control()
    if self.branches:
      self._channel_friction()
    if self.handle is not None:
      self.d.xfrc_applied[self.hb, :3] = self.force
    mujoco.mj_step(self.m, self.d)

  def run(self, seconds: float, every: float = 0.0, log=None) -> None:
    n = int(round(seconds / self.m.opt.timestep))
    k = max(1, int(round(every / self.m.opt.timestep))) if every else 0
    for i in range(n):
      self.step()
      if k and i % k == 0 and log is not None:
        log(self)

  def handle_pos(self) -> np.ndarray:
    return self.d.qpos[self.hq:self.hq + 3].copy()

  def handle_offset(self) -> float:
    """How far the handle has moved from where it settled in the grip (m)."""
    ref = self.h_ref if self.h_ref is not None else self.h_home[:3]
    return float(np.linalg.norm(self.handle_pos() - ref))

  def touching(self, other: str = "handle") -> dict[str, float]:
    """Normal force (N) on geom `other` from each digit (summed over its links) and the palm."""
    m, d = self.m, self.d
    oid = m.geom(other).id
    who = {m.geom(f"{f}_{ln}").id: f for f in [*FINGERS, "thumb"] for ln in LINKS}
    who[m.geom("palm").id] = who[m.geom("heel").id] = "palm"
    out = dict.fromkeys([*FINGERS, "thumb", "palm"], 0.0)
    f6 = np.zeros(6)
    for i in range(d.ncon):
      c = d.contact[i]
      g1, g2 = int(c.geom[0]), int(c.geom[1])
      if oid in (g1, g2):
        g = g2 if g1 == oid else g1
        if g in who:
          mujoco.mj_contactForce(m, d, i, f6)
          out[who[g]] += abs(f6[0])
    return out


# --- what the hand does ---------------------------------------------------------------------------------------------

OPPOSE = 90 * DEG  # how far the thumb swings round for a power grip
GRIPS = ("power", "hook")  # power: fingers and thumb round the handle; hook: fingers only, the thumb left open


def close(sim: HandSim, grip: str = "power", seconds: float = 0.8) -> None:
  """Close the hand on the handle. Power grip: the thumb swings round first, out of the handle's way (as a hand
  takes a handle: thumb clear, handle into the palm), then every finger servo is told to go all the way and the thumb
  curls round the handle's back once the fingers are under way. Hook: fingers only, the thumb left open."""
  hd = sim.design
  if grip == "power":
    if sim.handle is not None:  # the handle arrives once the thumb is round
      g = sim.m.geom("handle").id
      saved = sim.m.geom_contype[g], sim.m.geom_conaffinity[g]
      sim.m.geom_contype[g] = sim.m.geom_conaffinity[g] = 0
    sim.cmd["thumb_rot"] = OPPOSE
    sim.run(0.3)
    if sim.handle is not None:
      sim.m.geom_contype[g], sim.m.geom_conaffinity[g] = saved
  for n, sv in hd.servos:
    if n not in ("thumb_curl", "thumb_rot"):
      sim.cmd[n] = sv.travel
  if grip == "power":
    sim.run(seconds * 0.3)
    _ramp(sim, "thumb_curl", hd.thumb_servo.travel, THUMB_CURL_SPEED, seconds * 0.7)
  else:
    sim.run(seconds)


def _ramp(sim: HandSim, name: str, target: float, speed: float, seconds: float) -> None:
  """Move servo `name`'s target toward `target` at `speed` rad/s for `seconds` (the controller easing it in)."""
  dt = sim.m.opt.timestep
  for _ in range(int(round(seconds / dt))):
    sim.cmd[name] = min(target, sim.cmd[name] + speed * dt)
    sim.step()


def hold_here(sim: HandSim) -> None:
  """Leave every servo at its last position (what a position servo holds when nothing new is sent)."""
  for n in sim.names:
    sim.cmd[n] = sim.servo_angle(n)


def grasp(hd: HandDesign, handle: Handle, grip: str = "power", cap: float = 1.0) -> HandSim:
  """The handle is held across the palm (as if hung there); the hand closes on it at full speed and keeps squeezing:
  every servo told to close all the way, its torque limit then lowered to `cap` of stall (a bus servo's torque limit:
  the grip-strength setting). Then the fixture lets go and the grip settles. Returns the sim, gripping.

  (Holding position instead, the servos stop pressing as soon as the handle shifts: it slid 13 mm into a pocket of
  the closed fingers and sat there loose, at 1 N. That holds a leash only after the handle has moved.)"""
  sim = HandSim(hd, handle)
  sim.hold = True
  close(sim, grip)  # at full speed: a lower limit also caps a servo's speed (top speed = limit x no-load speed)
  sim.cap = dict.fromkeys(sim.names, cap)  # then down to the grip setting
  sim.run(0.1)
  sim.hold = False
  sim.run(0.3)
  sim.h_ref = sim.handle_pos()
  return sim


# Leash pulls, in the hand frame. A leash handle gets pulled every way as the dog moves; along the handle (out the
# little-finger end) only friction holds it.
PULLS = {
  "away from the palm": (0.0, 0.0, -1.0),
  "toward the fingertips": (1.0, 0.0, 0.0),
  "toward the wrist": (-1.0, 0.0, 0.0),
  "along the handle": (0.0, -1.0, 0.0),
}


def _pull(sim: HandSim, u, rate: float, upto: float, dwell: float = 0.0) -> float | None:
  """Pull the handle along u, rising at `rate` N/s to `upto` N, then hold that `dwell` s. Returns the force at which
  it gave way (moved a quarter of its diameter), or None if it held."""
  u = np.asarray(u, dtype=float)
  dt = sim.m.opt.timestep
  lim = sim.handle.d / 4
  for i in range(int(round(upto / rate / dt))):
    sim.force = rate * i * dt * u
    sim.step()
    if sim.handle_offset() > lim:
      return rate * i * dt
  sim.force = upto * u
  for _ in range(int(round(dwell / dt))):
    sim.step()
    if sim.handle_offset() > lim:
      return upto
  return None


def test_pull(hd: HandDesign, handle: Handle, direction: str, grip: str = "power", rate: float = 300.0,
              upto: float = 400.0) -> dict:
  """Grip at full strength, then pull the handle until it gives way (or `upto` N)."""
  sim = grasp(hd, handle, grip)
  touch = {k: round(v, 1) for k, v in sim.touching().items() if v > 0.05}
  out = _pull(sim, PULLS[direction], rate, upto)
  return {"holds_N": round(out if out is not None else upto, 1), "held_to_cap": out is None, "touching": touch,
          "cords_N": {n: round(sim.cord_tension(n)) for n in sim.cords}}


# Torque limits tried for the effort search, strongest first: coarse down to half, then 2.5% steps.
EFFORT_GRID = (1.0, 0.9, 0.8, 0.7, 0.6) + tuple(round(0.5 - 0.025 * i, 3) for i in range(20))


def hold_effort(hd: HandDesign, handle: Handle, direction: str, load: float, grip: str = "power",
                grid: tuple = EFFORT_GRID) -> float | None:
  """The least drive (share of stall torque, so of stall current: the heat) every servo needs for the grip to hold a
  steady `load` N pull for 0.5 s: going down `grid` from full strength, the last setting before the first one that
  lets go. Not by halving: near the edge, holding isn't monotone in strength (the handle settles a little differently
  each time; one grip held 70 N at 30% and let go at 40%), so halving could land on a lucky setting with weaker ones
  above it. None: not even at full drive."""
  last = None
  for cap in grid:
    if _pull(grasp(hd, handle, grip, cap), PULLS[direction], 400.0, load, dwell=0.5) is not None:
      return last
    last = cap
  return last


SNUG = 0.15  # torque limit for closing snug on the handle before holding position


def hold_position_current(hd: HandDesign, handle: Handle, direction: str, load: float, grip: str = "power",
                          seconds: float = 0.5, snug: float = SNUG) -> dict:
  """Close snug (torque limit `snug`), then just hold position (every servo told to stay where it is: it draws only
  what the leash pushes back on it), then pull a steady `load` N: did it hold, how far the handle gave, and the current
  the servos then draw (mean share of stall over the last 0.2 s, summed over the curling servos, times their stall
  current). (Closing at full strength first, the servos go on holding that whole squeeze: more current than needed.)"""
  sim = grasp(hd, handle, grip, cap=snug)
  sim.cap = dict.fromkeys(sim.names, 1.0)
  hold_here(sim)
  sim.run(0.2)
  sim.h_ref = sim.handle_pos()
  out = _pull(sim, PULLS[direction], 400.0, load, dwell=seconds)
  if out is not None:
    return {"holds": False, "amps": None, "moved_mm": None}
  draw = []
  squeezing = [i for i, n in enumerate(sim.names) if n != "thumb_rot"]
  amps = np.array([s.stall_current for _, s in hd.servos])
  for _ in range(int(round(0.2 / sim.m.opt.timestep))):
    sim.step()
    draw.append(float((np.abs(sim.tau[squeezing]) / sim.stall[squeezing] * amps[squeezing]).sum()))
  return {"holds": sim.handle_offset() <= handle.d / 4, "amps": round(float(np.mean(draw)), 2),
          "moved_mm": round(sim.handle_offset() / MM, 1)}


def test_yank(hd: HandDesign, handle: Handle, force: float, direction: str, seconds: float = 0.1,
              grip: str = "power") -> dict:
  """Grip, then yank (`force` N for `seconds`, then nothing): did it give way at any moment, the peak cord tension
  and how far each servo was forced back."""
  sim = grasp(hd, handle, grip)
  th0 = {n: sim.servo_angle(n) for n in sim.names}
  peak = {"cord": 0.0, "slip": 0.0, "give": 0.0}

  def log(s: HandSim) -> None:
    peak["cord"] = max([peak["cord"]] + [s.cord_tension(n) for n in s.cords])
    peak["slip"] = max(peak["slip"], s.handle_offset())
    peak["give"] = max([peak["give"]] + [th0[n] - s.servo_angle(n) for n in s.names if n != "thumb_rot"])

  sim.force = force * np.asarray(PULLS[direction], dtype=float)
  sim.run(seconds, every=0.0005, log=log)
  sim.force = np.zeros(3)
  sim.run(0.3, every=0.0005, log=log)
  return {"gave_way": bool(peak["slip"] > handle.d / 4), "peak_cord_N": round(peak["cord"]),
          "servo_gave_deg": round(peak["give"] / DEG, 1)}


def yank_limit(hd: HandDesign, handle: Handle, direction: str, seconds: float = 0.1, top: float = 600.0,
               steps: int = 6, grip: str = "power") -> dict:
  """The biggest `seconds`-long yank the grip survives (by halving up to `top` N), and the cord tension then."""
  r = test_yank(hd, handle, top, direction, seconds, grip)
  if not r["gave_way"]:
    return {"survives_N": top, "capped": True, **r}
  lo, hi = 0.0, top
  for _ in range(steps):
    mid = (lo + hi) / 2
    lo, hi = (lo, mid) if test_yank(hd, handle, mid, direction, seconds, grip)["gave_way"] else (mid, hi)
  r = test_yank(hd, handle, lo, direction, seconds, grip) if lo > 0 else {"peak_cord_N": 0, "servo_gave_deg": 0.0}
  return {"survives_N": round(lo), "capped": False, "peak_cord_N": r["peak_cord_N"],
          "servo_gave_deg": r["servo_gave_deg"]}


def test_close(hd: HandDesign) -> dict:
  """Close the empty hand (power grip sequence): how long until every finger is 90% shut, and whether all close."""
  sim = HandSim(hd)
  log = []

  def rec(s: HandSim) -> None:
    log.append((s.t, {f: s.angles(f).sum() for f in FINGERS}))

  hd_ = sim.design
  for n, sv in hd_.servos:
    if n not in ("thumb_curl", "thumb_rot"):
      sim.cmd[n] = sv.travel
  sim.cmd["thumb_rot"] = OPPOSE
  dt = sim.m.opt.timestep
  for i in range(int(round(1.0 / dt))):
    sim.cmd["thumb_curl"] = min(hd_.thumb_servo.travel, sim.cmd["thumb_curl"] + THUMB_CURL_SPEED * dt)
    sim.step()
    if i % 10 == 0:
      rec(sim)
  final = {f: sim.angles(f) for f in FINGERS}
  full = sum(F_RANGES)
  t90 = next((t for t, a in log if all(v >= 0.9 * full for v in a.values())), float("nan"))
  return {
    "close_s": round(t90, 3),
    "closes_fully": bool(all(a.sum() >= 0.95 * full for a in final.values())),
    "final_deg": {f: [round(float(x) / DEG) for x in a] for f, a in final.items()},
    "thumb_deg": [round(float(x) / DEG) for x in sim.angles("thumb")],
  }


SERVO_CASE_KG = 0.055  # an MG996R; the "servo" geom class carries it


def hand_mass(hd: HandDesign) -> dict:
  """Mass (kg) of the printed hand (fingers, thumb, palm at a printed part's density) and of its servos."""
  m = HandSim(hd).m
  names = [m.body(b).name for b in range(m.nbody)]
  drive = sum(m.body_mass[b] for b, n in enumerate(names) if n.endswith(("_servo", "_carriage")))
  servos = SERVO_CASE_KG * len(hd.servos)
  return {"servos_kg": round(servos, 3), "hand_kg": round(float(m.body_mass.sum() - drive - servos), 3)}
