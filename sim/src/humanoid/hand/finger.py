"""One printed finger driven by a servo in the forearm, in MuJoCo: the designs as numbers, the model, the servo and
the tests every design goes through (2026-12-24; why and what for: docs/HAND_OPTIONS.md).

Plain MuJoCo on the CPU (no mjlab, no GPU). Units: metres, newtons, seconds, radians.

The finger is a human-size index finger lying along +x from its knuckle (MCP) at the origin; it curls toward -z, the
palm side. The palm is a block behind the knuckle. Each cord runs in channels with a constant moment arm at each joint
(a fixed tendon, see build_xml). The servo's spool sits in the forearm: it is modelled as a carriage on a slide that
winds in the cord, and the spool's radius links the two (cord wound in = radius x spool angle; a spiral spool's radius
changes with the angle). Cords are stiff one-way limits (they pull, never push): MuJoCo's time-constant mode (0.5 ms),
which stays stiff whatever mass the cord moves. (Its direct-stiffness mode scales with that mass: a "40 kN/m" cord
stretched ~10 mm.)
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import mujoco
import numpy as np

MM = 0.001
DEG = math.pi / 180

# The finger: an adult index finger, roughly (proximal, middle, distal phalanx), and how far each joint bends.
LENGTHS = (45 * MM, 26 * MM, 22 * MM)
RADII = (8.5 * MM, 7.5 * MM, 7.0 * MM)  # half the finger's thickness at each phalanx
RANGES = (90 * DEG, 100 * DEG, 80 * DEG)  # MCP, PIP, DIP
JOINTS = ("mcp", "pip", "dip")
LINKS = ("prox", "mid", "dist")
PALM_Z = -12 * MM  # the palm's face, a little below the finger's centre line
THUMB_R = 10 * MM  # a thumb ~20 mm thick
FOREARM_X = -150 * MM  # where the spool's cord comes from


@dataclass(frozen=True)
class Servo:
  """A hobby position servo as a DC motor behind a gearbox: its board drives the motor in proportion to how far the
  output is from the target (full drive from `full_drive_err` away), and the motor's torque is stall x (drive - speed /
  no-load speed). The speed term is the motor's back-EMF: it brakes the servo whenever it turns, so it settles on its
  target instead of coasting into its end stop, and it makes a servo that is forced backwards push harder than stall."""

  name: str = "MG996R at 6 V"
  stall: float = 1.08  # N m (11 kg cm: the datasheet figure; clones often measure less)
  no_load_speed: float = 7.0  # rad/s (0.15 s per 60 deg)
  travel: float = math.pi
  inertia: float = 0.0065  # kg m^2 at the output (rotor x gear ratio squared): an estimate, not measured
  full_drive_err: float = 5 * DEG
  stall_current: float = 2.5  # A at stall (the datasheet figure): held at a share of stall torque, it draws that share
  volts: float = 6.0
  torque_limit: bool = False  # can it be told to push with less than full torque (bus servos)? A PWM servo can't


MG996R = Servo()


@dataclass(frozen=True)
class Spool:
  """The cord spool on the servo horn. r_start: its radius where the cord leaves it with the finger open; r_end: at
  full servo travel. Equal (or r_end None): an ordinary round spool. r_end < r_start: a spiral, which pulls a lot of
  cord quickly while the finger swings shut and then winds slowly and strongly once it's gripping."""

  r_start: float
  r_end: float | None = None

  @property
  def round(self) -> bool:
    return self.r_end is None or self.r_end == self.r_start

  def radius(self, th: float, travel: float) -> float:
    if self.round:
      return self.r_start
    return self.r_start + (self.r_end - self.r_start) * min(max(th, 0.0), travel) / travel

  def cord(self, th: float, travel: float) -> float:
    """Cord wound in after th radians."""
    if self.round:
      return self.r_start * th
    return self.r_start * th + (self.r_end - self.r_start) * th * th / (2 * travel)

  def label(self) -> str:
    if self.round:
      return f"round, r {self.r_start / MM:.0f} mm"
    return f"spiral, r {self.r_start / MM:.0f} -> {self.r_end / MM:.0f} mm"


@dataclass(frozen=True)
class Design:
  """One way of driving the finger. drive: "flexor" (one cord curls it, springs open it), "pair" (a curling cord and
  an opening cord on the same spool, one winding in while the other pays out), "coupled" (a linkage ties the three
  joints together on one fixed curl path, pulled at the knuckle)."""

  key: str
  title: str
  origin: str  # "proven: <who uses it>" or "ours"
  drive: str
  spool: Spool
  arms: tuple[float, float, float] = (8 * MM, 6.5 * MM, 4.5 * MM)  # cord moment arm at MCP, PIP, DIP
  springs: tuple[float, float, float] = (0.010, 0.015, 0.010)  # N m/rad opening each joint
  # N m each spring already pushes with the joint straight (against its stop): a joint stays straight until the cord's
  # pull on it (tension x moment arm) beats this, so with none at the knuckle and some at the outer joints the
  # knuckle swings first and the outer joints only curl once the finger meets something (it wraps instead of hooking)
  preload: tuple[float, float, float] = (0.0, 0.020, 0.012)
  coupling: tuple[float, float] = (1.1, 0.8)  # coupled only: PIP = a x MCP, DIP = b x PIP
  back_arms: tuple[float, float, float] | None = None  # pair only: the opening cord's moment arms (None: same)
  notes: str = ""

  def cord_needed(self) -> float:
    """Cord the finger takes to curl all the way."""
    if self.drive == "coupled":
      return self.arms[0] * RANGES[0]
    return sum(r * q for r, q in zip(self.arms, RANGES))


@dataclass(frozen=True)
class Scene:
  """What the finger works against: nothing ("free"), a bar held across the palm like a leash handle ("bar"), or a
  flat plate under the fingertip ("plate", a pinch)."""

  kind: str = "free"
  bar_d: float = 30 * MM
  friction: float = 0.7  # printed part with a rubbery (TPU) pad; ~0.4 for bare PLA/PETG

  def bar_pos(self) -> tuple[float, float]:
    """The bar's centre: against the palm's face, its front edge just ahead of the knuckle."""
    r = self.bar_d / 2
    return 4 * MM - r, PALM_Z - r

  def thumb_pos(self) -> tuple[float, float]:
    """A thumb lying across the palm right behind the bar, at its height: it closes the ring the finger can't close
    alone (one finger against a flat palm squeezes a round bar out of the gap at the back, like a pinched seed)."""
    bx, bz = self.bar_pos()
    return bx - self.bar_d / 2 - THUMB_R - 0.5 * MM, bz


def _f(*v: float) -> str:
  return " ".join(f"{x:.6g}" for x in v)


def build_xml(d: Design, sc: Scene, servo: Servo = MG996R) -> str:
  """The MuJoCo model of design d in scene sc, driven by `servo`.

  Each cord is a MuJoCo *fixed* tendon: a constraint that the cord the spool has wound in can't exceed what the finger
  takes up, sum(moment arm x joint angle). That is a cord running in channels (a real finger's tendon sheath) with a
  constant moment arm at each joint: it can go slack but not stretch. (Routing the cord through sites and pulleys
  instead made it bowstring across the palm side of each joint, which a sheath stops: its moment arm wandered and
  flipped sign, and the finger stalled.)"""
  (l1, l2, l3), (r1, r2, r3) = LENGTHS, RADII
  rm, rp, rd = d.arms
  km, kpip, kdip = d.springs
  y_axis = 'quat="0.707107 0.707107 0 0"'  # a cylinder's axis (its z) turned onto y
  if d.drive == "coupled":
    springs, preload = (km, 0.0, 0.0), (d.preload[0], 0.0, 0.0)
  else:
    springs, preload = (km, kpip, kdip), d.preload

  def joint(name: str, i: int) -> str:
    ref = -preload[i] / springs[i] if springs[i] > 0 else 0.0  # spring's rest angle, behind the straight stop
    return (f'<joint name="{name}" type="hinge" axis="0 1 0" range="0 {RANGES[i]:.6g}" '
            f'stiffness="{springs[i]:.6g}" springref="{ref:.6g}" damping="0.001" armature="1e-6"/>')

  cord_opts = 'limited="true" range="-1 0" solreflimit="0.0005 1" solimplimit="0.95 0.99 0.0001"'
  if d.drive == "coupled":  # pulled at the knuckle only; the linkage (equalities below) curls the rest
    flexor = f'<joint joint="car" coef="-1"/><joint joint="mcp" coef="{-rm:.6g}"/>'
  else:
    flexor = "".join([f'<joint joint="car" coef="-1"/>'] +
                     [f'<joint joint="{j}" coef="{-r:.6g}"/>' for j, r in zip(JOINTS, d.arms)])
  tendons = f'<fixed name="flexor" {cord_opts}>{flexor}</fixed>'
  if d.drive == "pair":  # the opening cord, on the back of the finger, pays out as the curling cord winds in
    back = d.back_arms or d.arms
    tendons += (f'<fixed name="extensor" {cord_opts}><joint joint="car" coef="1"/>' +
                "".join(f'<joint joint="{j}" coef="{r:.6g}"/>' for j, r in zip(JOINTS, back)) + '</fixed>')

  scene = ""
  if sc.kind == "bar":
    bx, bz = sc.bar_pos()
    scene = (f'<body name="bar" pos="{_f(bx, 0, bz)}">'
             '<joint name="bar_x" type="slide" axis="1 0 0" damping="0.2"/>'
             '<joint name="bar_z" type="slide" axis="0 0 1" damping="0.2"/>'
             '<joint name="bar_r" type="hinge" axis="0 1 0" damping="0.0002"/>'
             f'<geom name="bar" type="cylinder" size="{_f(sc.bar_d / 2, 0.02)}" {y_axis} mass="0.02" rgba="0.6 0.5 0.3 1"/>'
             '</body>')
    tx, tz = sc.thumb_pos()
    scene += f'<geom name="thumb" type="cylinder" size="{_f(THUMB_R, 0.02)}" pos="{_f(tx, 0, tz)}" {y_axis} rgba="0.85 0.75 0.7 1"/>'
  elif sc.kind == "plate":
    # a tabletop under the whole finger (a shorter plate let a folding finger slide off its near edge)
    scene = f'<geom name="plate" type="box" pos="{_f(0.050, 0, -0.045)}" size="0.065 0.02 0.005" rgba="0.5 0.5 0.5 1"/>'

  equality = ""
  if d.drive == "coupled":
    a, b = d.coupling
    equality = (f'<joint joint1="pip" joint2="mcp" polycoef="0 {a:.6g} 0 0 0" solref="0.0005 1"/>'
                f'<joint joint1="dip" joint2="pip" polycoef="0 {b:.6g} 0 0 0" solref="0.0005 1"/>')

  # The servo: its output shaft is the hinge "spool" (the motor's inertia through the gearbox as armature; its
  # back-EMF as damping, stall / no-load speed; its end stops as the range), driven by the motor torque. The cord
  # carriage follows the spool through the spool's shape: cord wound in = r0 x angle + a x angle^2 (a = 0 for a round
  # spool), which a joint equality's polynomial holds exactly.
  r0 = d.spool.r_start
  a2 = 0.0 if d.spool.round else (d.spool.r_end - r0) / (2 * servo.travel)
  equality += f'<joint joint1="car" joint2="spool" polycoef="0 {-r0:.6g} {-a2:.6g} 0 0" solref="0.0005 1"/>'
  spool_joint = (f'<joint name="spool" type="hinge" axis="0 1 0" range="0 {servo.travel:.6g}" '
                 f'armature="{servo.inertia:.6g}" damping="{servo.stall / servo.no_load_speed:.6g}"/>')

  return f"""<mujoco model="finger_{d.key}">
  <compiler angle="radian" autolimits="true"/>
  <option timestep="0.0002" gravity="0 0 0" integrator="implicitfast" cone="elliptic" impratio="10"/>
  <default>
    <!-- stiff contacts: MuJoCo's defaults let the finger sink 5-12 mm into a bar under a full-strength grip -->
    <geom friction="{sc.friction:.6g} 0.005 0.0001" solref="0.0005 1" solimp="0.95 0.99 0.0005" condim="3" density="800"/>
    <joint solreflimit="0.0005 1" solimplimit="0.95 0.99 0.0001"/>
  </default>
  <worldbody>
    <body name="servo" pos="{_f(FOREARM_X, 0, 0)}">
      {spool_joint}
      <geom type="cylinder" size="{_f(r0, 0.004)}" contype="0" conaffinity="0" mass="0.005"/>
    </body>
    <body name="carriage" pos="{_f(FOREARM_X + 0.02, 0, 0)}">
      <joint name="car" type="slide" axis="1 0 0" range="-0.08 0.001"/>
      <geom type="box" size="0.004 0.004 0.002" contype="0" conaffinity="0" mass="0.002"/>
    </body>
    <body name="palm">
      <geom name="palm" type="box" pos="{_f(-0.040, 0, 0)}" size="{_f(0.035, 0.012, -PALM_Z)}" rgba="0.8 0.8 0.75 1"/>
      <body name="prox">
        {joint("mcp", 0)}
        <geom name="prox" type="capsule" fromto="{_f(0, 0, 0, l1, 0, 0)}" size="{r1:.6g}" rgba="0.85 0.85 0.8 1"/>
        <body name="mid" pos="{_f(l1, 0, 0)}">
          {joint("pip", 1)}
          <geom name="mid" type="capsule" fromto="{_f(0, 0, 0, l2, 0, 0)}" size="{r2:.6g}" rgba="0.85 0.85 0.8 1"/>
          <body name="dist" pos="{_f(l2, 0, 0)}">
            {joint("dip", 2)}
            <geom name="dist" type="capsule" fromto="{_f(0, 0, 0, l3 - r3, 0, 0)}" size="{r3:.6g}" rgba="0.85 0.85 0.8 1"/>
          </body>
        </body>
      </body>
    </body>
    {scene}
  </worldbody>
  <contact><exclude body1="palm" body2="prox"/></contact>
  <tendon>{tendons}</tendon>
  <equality>{equality}</equality>
  <actuator><motor name="servo" joint="spool" ctrllimited="false"/></actuator>
</mujoco>"""


class FingerSim:
  """A design in a scene, with the servo driving the spool. Set th_cmd (servo target, rad) and call run()."""

  def __init__(self, d: Design, sc: Scene, servo: Servo = MG996R):
    self.design, self.scene, self.servo = d, sc, servo
    self.m = mujoco.MjModel.from_xml_string(build_xml(d, sc, servo))
    self.d = mujoco.MjData(self.m)
    m = self.m
    self.q = [m.jnt_qposadr[m.joint(j).id] for j in JOINTS]
    self.car_q = m.jnt_qposadr[m.joint("car").id]
    self.spool_q = m.jnt_qposadr[m.joint("spool").id]
    self.spool_v = m.jnt_dofadr[m.joint("spool").id]
    self.cords = [m.tendon(n).id for n in ("flexor", "extensor") if self._has_tendon(n)]
    self.bar = m.body("bar").id if sc.kind == "bar" else None
    if self.bar is not None:
      self.bar_q = [m.jnt_qposadr[m.joint(n).id] for n in ("bar_x", "bar_z", "bar_r")]
      self.bar_v = [m.jnt_dofadr[m.joint(n).id] for n in ("bar_x", "bar_z", "bar_r")]
      self.bar_home = self.d.qpos[self.bar_q].copy()
    self.hold_bar = False  # True: a fixture holds the bar still (while the finger closes on it)
    self.th_cmd = 0.0
    self.drive_cap = 1.0  # the most the board drives the motor (1 = full, stall torque): a grip-strength setting
    self.bar_p0 = None  # where the bar settled in the grip
    self.tau = 0.0
    self.force = np.zeros(3)  # external force on the bar (world frame)
    mujoco.mj_forward(m, self.d)

  def _has_tendon(self, name: str) -> bool:
    try:
      self.m.tendon(name)
      return True
    except KeyError:
      return False

  @property
  def t(self) -> float:
    return self.d.time

  @property
  def theta(self) -> float:
    """Servo output angle (rad)."""
    return float(self.d.qpos[self.spool_q])

  def angles(self) -> np.ndarray:
    return self.d.qpos[self.q].copy()

  def cord_tension(self) -> float:
    """Tension in the curling cord (N)."""
    d, tid = self.d, self.cords[0]
    for i in range(d.nefc):
      if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_TENDON and d.efc_id[i] == tid:
        return abs(float(d.efc_force[i]))
    return 0.0

  def _control(self) -> None:
    """The servo board: drive in proportion to the angle error. self.tau is the motor's own torque (drive minus its
    back-EMF), so tau / stall is how hard the motor works, i.e. its current: what heats it."""
    sv = self.servo
    th, om = self.d.qpos[self.spool_q], self.d.qvel[self.spool_v]
    drive = float(np.clip((self.th_cmd - th) / sv.full_drive_err, -self.drive_cap, self.drive_cap))
    self.d.ctrl[0] = sv.stall * drive  # the back-EMF part is the spool joint's damping
    self.tau = sv.stall * (drive - om / sv.no_load_speed)

  def step(self) -> None:
    self._control()
    if self.bar is not None:
      if self.hold_bar:
        self.d.qpos[self.bar_q] = self.bar_home
        self.d.qvel[self.bar_v] = 0.0
      self.d.xfrc_applied[self.bar, :3] = self.force
    mujoco.mj_step(self.m, self.d)

  def run(self, seconds: float, every: float = 0.0, log=None) -> None:
    """Step for `seconds`; every `every` s call log(self) (0 = never)."""
    n = int(round(seconds / self.m.opt.timestep))
    k = max(1, int(round(every / self.m.opt.timestep))) if every else 0
    for i in range(n):
      self.step()
      if k and i % k == 0 and log is not None:
        log(self)

  def bar_offset(self) -> float:
    """How far the bar has moved from where it settled in the grip (m), or from its start before that."""
    ref = self.bar_p0 if self.bar_p0 is not None else self.bar_home[:2]
    return float(np.linalg.norm(self.d.qpos[self.bar_q[:2]] - ref))

  def contact_forces(self, other: str) -> dict[str, float]:
    """Normal force (N) between each finger link (and the palm) and geom `other`."""
    m, d = self.m, self.d
    oid = m.geom(other).id
    names = {m.geom(n).id: n for n in (*LINKS, "palm") + (("thumb",) if self.scene.kind == "bar" else ())}
    out = {n: 0.0 for n in names.values()}
    f6 = np.zeros(6)
    for i in range(d.ncon):
      c = d.contact[i]
      g1, g2 = int(c.geom[0]), int(c.geom[1])
      if oid in (g1, g2):
        g = g2 if g1 == oid else g1
        if g in names:
          mujoco.mj_contactForce(m, d, i, f6)
          out[names[g]] += abs(f6[0])
    return out

  def picture(self) -> dict:
    """Where everything is, for a side-view drawing."""
    m, d = self.m, self.d
    caps = []
    for n in LINKS:
      g = m.geom(n).id
      c, ax, half = d.geom_xpos[g], d.geom_xmat[g].reshape(3, 3)[:, 2], m.geom_size[g][1]
      caps.append(((c - ax * half)[[0, 2]].tolist(), (c + ax * half)[[0, 2]].tolist(), float(m.geom_size[g][0])))
    cords = []
    sides = [(-1, self.design.arms)]
    if self.design.drive == "pair":
      sides.append((+1, self.design.back_arms or self.design.arms))
    for sign, arms in sides:
      reach = arms if self.design.drive != "coupled" else (arms[0], 0.0, 0.0)
      pts = [[-0.02, sign * reach[0]]]
      for i, (n, ln) in enumerate(zip(LINKS, (LENGTHS[0], LENGTHS[1], 10 * MM))):
        if reach[i] == 0.0:
          break
        b_id = m.body(n).id
        R, o = d.xmat[b_id].reshape(3, 3), d.xpos[b_id]
        nxt = reach[i + 1] if i + 1 < 3 and reach[i + 1] > 0 else reach[i]
        for x, r in ((0.0, reach[i]), (ln, nxt)):
          pts.append((o + R @ np.array([x, 0.0, sign * r]))[[0, 2]].tolist())
      cords.append(pts)
    out = {"caps": caps, "cords": cords, "contacts": [d.contact[i].pos[[0, 2]].tolist() for i in range(d.ncon)]}
    if self.bar is not None:
      out["bar"] = (d.xpos[self.bar][[0, 2]].tolist(), self.scene.bar_d / 2)
      out["thumb"] = (list(self.scene.thumb_pos()), THUMB_R)
    return out


# --- the tests ------------------------------------------------------------------------------------------------------

def test_free(d: Design, servo: Servo = MG996R) -> tuple[dict, dict]:
  """Close the empty finger as fast as the servo goes: how long it takes, whether it closes all the way."""
  sim = FingerSim(d, Scene("free"), servo)
  sim.th_cmd = servo.travel
  log = []
  sim.run(1.0, every=0.002, log=lambda s: log.append((s.t, s.angles().sum())))
  final = sim.angles()
  total = final.sum()
  t90 = next((t for t, a in log if a >= 0.9 * total), float("nan"))
  return {
    "close_s": round(t90, 3),
    "final_deg": [round(float(a) / DEG) for a in final],
    "closes_fully": bool(all(a >= 0.95 * r for a, r in zip(final, RANGES))),
    "cord_needed_mm": round(d.cord_needed() / MM, 1),
    "cord_available_mm": round(d.spool.cord(servo.travel, servo.travel) / MM, 1),
  }, sim.picture()


def grasp(d: Design, bar_d: float, friction: float = 0.7, servo: Servo = MG996R, cap: float = 1.0) -> FingerSim:
  """A bar (free to move) lies across the palm against the thumb; the finger closes on it (servo told to go all the
  way, its drive limited to `cap`) and pushes it into the pocket of palm and thumb, as a hand takes a leash handle.
  Then the servo holds where it got to and the grip settles. Returns the sim, gripping."""
  sim = FingerSim(d, Scene("bar", bar_d, friction), servo)
  sim.drive_cap = cap
  sim.th_cmd = servo.travel
  sim.run(0.8)
  sim.th_cmd = sim.theta  # hold position from here (what a position servo does when left at its last command)
  sim.run(0.3)
  sim.bar_p0 = sim.d.qpos[sim.bar_q[:2]].copy()
  return sim


# Pull directions, in the hand's frame. A leash handle in a fist gets pulled every way as the dog moves; with the
# thumb behind the bar, its way out is between the fingertip and the thumb (down and back).
_D = 0.5 ** 0.5
PULLS = {"away from the palm": (0.0, 0.0, -1.0), "toward the fingertips": (1.0, 0.0, 0.0),
         "between tip and thumb": (-_D, 0.0, -_D)}


def _pull(sim: FingerSim, u: np.ndarray, bar_d: float, rate: float, upto: float, dwell: float = 0.0) -> float | None:
  """Pull the gripped bar along u, rising at `rate` N/s to `upto` N, then hold that `dwell` s. Returns the force it
  came out at (moved half its radius from its seat), or None if it stayed."""
  dt = sim.m.opt.timestep
  for i in range(int(round(upto / rate / dt))):
    f = rate * i * dt
    sim.force = f * u
    sim.step()
    if sim.bar_offset() > bar_d / 4:
      return f
  sim.force = upto * u
  for _ in range(int(round(dwell / dt))):
    sim.step()
    if sim.bar_offset() > bar_d / 4:
      return upto
  return None


def test_pull(d: Design, bar_d: float, direction: str, friction: float = 0.7, servo: Servo = MG996R,
              rate: float = 100.0, cap_n: float = 300.0) -> dict:
  """Grip the bar at full servo strength, then pull it until it comes out (or `cap_n` N)."""
  sim = grasp(d, bar_d, friction, servo)
  touching = [k for k, v in sim.contact_forces("bar").items() if v > 0.01 and k != "palm"]
  out = _pull(sim, np.array(PULLS[direction]), bar_d, rate, cap_n)
  return {"holds_N": out if out is not None else cap_n, "held_to_cap": out is None, "touching": touching}


def hold_effort(d: Design, bar_d: float, direction: str, load: float = 50.0, friction: float = 0.7,
                servo: Servo = MG996R, steps: int = 7) -> float | None:
  """The least servo drive (fraction of stall torque, i.e. of stall current: what heats it) at which the grip still
  holds a `load` N pull for 0.3 s. Found by halving: grip with the drive capped, pull, see if it holds.
  None: it doesn't hold even at full drive."""
  def holds(cap: float) -> bool:
    sim = grasp(d, bar_d, friction, servo, cap)
    return _pull(sim, np.array(PULLS[direction]), bar_d, 200.0, load, dwell=0.3) is None

  if not holds(1.0):
    return None
  lo, hi = 0.0, 1.0
  for _ in range(steps):
    mid = (lo + hi) / 2
    if holds(mid):
      hi = mid
    else:
      lo = mid
  return hi


def test_yank(d: Design, bar_d: float = 30 * MM, friction: float = 0.7, servo: Servo = MG996R,
              force: float = 25.0, seconds: float = 0.05, direction: str = "away from the palm") -> dict:
  """Grip the bar (full strength), then yank it (`force` N for `seconds`, then let go): the peak cord tension, how far
  the servo was forced back, whether the grip gave way (the bar slipped a quarter of its diameter at any moment: the
  pull test's rule, so a grip that springs back after giving way doesn't count as holding)."""
  sim = grasp(d, bar_d, friction, servo)
  th0 = sim.theta
  peak = {"cord": 0.0, "give": 0.0, "slip": 0.0}

  def log(s):
    peak["cord"] = max(peak["cord"], s.cord_tension())
    peak["give"] = max(peak["give"], th0 - s.theta)
    peak["slip"] = max(peak["slip"], s.bar_offset())

  sim.force = force * np.array(PULLS[direction])
  sim.run(seconds, every=0.0005, log=log)
  sim.force = np.zeros(3)
  sim.run(0.3, every=0.0005, log=log)
  return {"peak_cord_N": round(peak["cord"]), "servo_gave_deg": round(peak["give"] / DEG, 1),
          "came_out": bool(peak["slip"] > bar_d / 4)}


def yank_limit(d: Design, bar_d: float = 30 * MM, friction: float = 0.7, servo: Servo = MG996R,
               seconds: float = 0.05, top: float = 200.0, steps: int = 7) -> dict:
  """The biggest `seconds`-long yank away from the palm the grip survives (found by halving between 0 and `top` N),
  with the peak cord tension and servo give at that yank: what the cord, its anchors and the servo's gears must take."""
  if not test_yank(d, bar_d, friction, servo, top, seconds)["came_out"]:
    return {"survives_N": top, "capped": True, **test_yank(d, bar_d, friction, servo, top, seconds)}
  lo, hi = 0.0, top
  for _ in range(steps):
    mid = (lo + hi) / 2
    if test_yank(d, bar_d, friction, servo, mid, seconds)["came_out"]:
      hi = mid
    else:
      lo = mid
  r = test_yank(d, bar_d, friction, servo, lo, seconds)
  return {"survives_N": round(lo), "capped": False, "peak_cord_N": r["peak_cord_N"],
          "servo_gave_deg": r["servo_gave_deg"]}


def test_pinch(d: Design, friction: float = 0.7, servo: Servo = MG996R) -> tuple[dict, dict]:
  """Press the fingertip down on a flat plate (full servo command): force at the tip vs on the rest of the finger,
  and the joint angles (an underactuated finger tends to fold instead of pressing with its tip)."""
  sim = FingerSim(d, Scene("plate", friction=friction), servo)
  sim.th_cmd = servo.travel
  sim.run(1.0)
  f = sim.contact_forces("plate")
  return {
    "tip_N": round(f["dist"], 1),
    "middle_N": round(f["mid"] + f["prox"], 1),
    "final_deg": [round(float(a) / DEG) for a in sim.angles()],
  }, sim.picture()
