"""The standard leg joint: one RS01 driving a child link, with an idler bearing opposite,
exactly as the L4 knee test proved it on the real motor (2026-11-29: turns freely, both hard
stops found 117 deg apart and repeatable to 0.5 deg, 10 round trips at 57 deg/s with no catch).
The L2 leg builds its pitch and roll joints from this; knee_test.py is the first user.

Frame F (mm): the joint motor's own frame (rs01.py: +Z out of the output, z = 0 at the front
housing face), turned about its axis by `Joint.spin` (sets where the XT30 points). X and Y
are the joint's "front" and "towards the parent link" directions; the child link turns about
-Z by q (q > 0 swings it back, as the knee bends).

Each joint contributes four features, each split into solid to add and space to cut, so a
link fuses its features with its own plates and beams first and cuts every hole after (a
beam added after a cut would fill the hole back in):
  parent_outer  ring on the motor's front face (spigot bore, front M3s) + cup round the housing
  parent_inner  plate with the idler axle hole, a boss on the bearing's inner race, stop blocks
  child_outer   hub on the motor output: contact boss, centring boss, 6 x M4 + washers
  child_inner   hub with the 608-2RS pocket and its lip

Stack along the axis, outboard -> inboard (F z; the knee test's leg y = 26 - z):
  Z -36.5..0     motor: housing + rear cap
  Z -14..4       parent outer: cup round the housing (1.25 radial gap), ring on the front face
  Z 4..5.5       child's contact boss on the output (1.5 gap to the ring)
  Z 5.5..17.5    child outer hub, 6 x M4 into the output
  Z 17.5..38.3   open middle: the axle nut (links bridge their outer and inner plates here, away from the hub)
  Z 38.3..46.5   child inner hub, 608-2RS pressed in
  Z 46.5..48     boss on the parent inner plate, touching only the bearing's inner race
  Z 48..56       parent inner plate
  Z 56..61.5     head of the shoulder bolt (ISO 7379, 8 x 16, M6); the nut sits inside on the
                 inner race: 8 + 1.5 + 7 = 16.5 > 16, so the nut clamps the race.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import cadquery as cq
import numpy as np

from humanoid_cad import rs01
from humanoid_cad.features import ORIGIN, Z, chamfer_cone, disc, holes_on_circle, ring
from humanoid_cad.measured import value
from humanoid_cad.rs01 import polar
from humanoid_cad.tolerances import BEARING_BORE, CENTRE, CLEAR, PIN_LOCATE

GAP_MOVING = 1.5  # child vs anything on the parent
MESH_TOL = 0.1  # the sweep works on meshes: allow this much meshing error on a gap

# --- parent outer: ring on the motor's front face + cup -------------------------------------
RING_Z = (rs01.Z_FRONT, rs01.Z_OUTPUT)  # 0..4: the child's contact boss starts at the output face
BORE = rs01.SPIGOT_D + 2 * CENTRE - 0.2  # 43.2: the C3 ring that fit "perfect" (FITLOG)
RING_R = 46.0
CUP_Z, CUP_IR = (-14.0, 0.0), rs01.HOUSING_D / 2 + 1.25  # cup round the housing, 1.25 radial gap
M3_SCREW = 12.0  # M3 x 12: 4 mm ring + 8 mm thread (front holes take 9 by hand, measured 2026-11-28)
M3_HEAD_D, M3_HEAD_H = 5.5, 3.0
M3_WASHER_D, M3_WASHER_T = 7.0, 0.5  # washers spread the clamp on the ABS ring

# --- parent inner: plate + boss --------------------------------------------------------------
TI_Z = (48.0, 56.0)
TI_R = 46.0
BOSS_D, BOSS_Z = 11.5, (46.5, 48.0)  # the 608's inner race is ~12 across; its seals start outside that
AXLE_D = 8.2  # 8 mm shoulder (prints ~0.1-0.2 small); ream with an 8 mm drill if it's tight

# --- child outer: hub on the output -----------------------------------------------------------
HUB_R = 22.0
CONTACT_D, CONTACT_H = 29.4, 1.5  # bears on the dia 30 output face only (as on A1)
SO_Z = (rs01.Z_OUTPUT + CONTACT_H, rs01.Z_OUTPUT + CONTACT_H + 12.0)  # 5.5..17.5
OUT_SCREW, WASHER_T, WASHER_OD = 16.0, 0.8, 9.0  # M4 x 16 + washer -> 5.5 mm into the output (<= 6)

# --- child inner: 608 hub --------------------------------------------------------------------------
BEARING_OD, BEARING_W, BEARING_LIP_D = 22.0, 7.0, 19.0  # 608-2RS 8 x 22 x 7
LIP_T = 1.2
SI_Z = (BOSS_Z[0] - BEARING_W - LIP_T, BOSS_Z[0])  # 38.3..46.5
POCKET_D = BEARING_BORE["608"]  # 22.0 in ABS: firm thumb press, holds (the printed L4d, 2026-11-29)

# --- hardware ----------------------------------------------------------------------------------------
SHOULDER_L, HEAD_D, HEAD_H, THREAD_L = 16.0, 12.8, 5.5, 11.25  # uxcell ISO 7379 8 x 16 M6 (listing 2026-11-28): head 12.8 x 5.5, 4 mm hex
NUT_AF, NUT_H = 10.0, 5.0


def _box(x0, x1, y0, y1, z0, z1) -> cq.Solid:
  return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


def _rot(shape: cq.Shape, deg: float) -> cq.Shape:
  return shape.rotate(ORIGIN, Z, deg) if deg else shape


@dataclass
class Feature:
  """Solid to add and space to cut, in the joint's frame F."""
  add: list = field(default_factory=list)
  cut: list = field(default_factory=list)


def solid(*items) -> cq.Shape:
  """Fuse every Feature's adds (and bare shapes), then cut every Feature's cuts, in order."""
  adds = [s for it in items for s in (it.add if isinstance(it, Feature) else [it])]
  cuts = [s for it in items if isinstance(it, Feature) for s in it.cut]
  body = adds[0]
  for s in adds[1:]:
    body = body.fuse(s)
  for s in cuts:
    body = body.cut(s)
  return body


@dataclass(frozen=True)
class Joint:
  """One standard joint. Only what differs between joints; the stack above is the same for all."""
  name: str
  q_min: float  # hard stops (deg): the child's inner plate meets a block on the parent's inner plate
  q_max: float
  spin: float = 160.0  # motor turned about its axis (XT30 window 298 + spin, in F)
  m3_theta: tuple = (320.0, 0.0, 40.0, 80.0, 120.0)  # F angles of the front M3s used (the rest lie in the child's sweep)
  child_half_w: float = 16.0  # half width of the child's inner plate where it meets the stops
  stop_t: float = 8.0  # stop block thickness (along the child plate's swing)
  stop_r: tuple = (26.0, 44.0)  # radial span of the stop blocks (and of the child edge they meet)

  def __post_init__(self):
    assert self.spin % 40 == 0, "the 9 front M3 holes repeat every 40 deg"

  # --- frames ---
  def child_pose(self, shape_f: cq.Shape, q: float) -> cq.Shape:
    return _rot(shape_f, -q)

  def to_motor(self, shape_f: cq.Shape) -> cq.Shape:
    """F -> the motor's own frame (for the fit and hole checks against the STEP)."""
    return _rot(shape_f, -self.spin)

  def motor_angles(self, thetas) -> tuple[float, ...]:
    return tuple(sorted((t - self.spin) % 360 for t in thetas))

  def motor(self) -> cq.Shape:
    return _rot(rs01.static_body(), self.spin)

  def xt30(self) -> cq.Shape:
    return _rot(rs01.xt30_keepout(plug_w=value("rs01.xt30_plug_width"), reach=value("rs01.xt30_plug_reach")), self.spin)

  # --- features ---
  def parent_outer(self) -> Feature:
    return Feature(
      add=[disc(2 * RING_R, *RING_Z), ring(2 * RING_R, 0, *CUP_Z)],
      cut=[disc(2 * CUP_IR, CUP_Z[0] - 1, RING_Z[0]),  # room for the housing
           disc(BORE, RING_Z[0] - 1, RING_Z[1] + 1),
           chamfer_cone(BORE / 2, 1.2, RING_Z[0], into=+1),  # clears the fillet at the spigot base
           holes_on_circle(rs01.BOLT_CIRCLE_D, self.m3_theta, CLEAR["M3"], RING_Z[0] - 1, RING_Z[1] + 1)])

  def stop_block(self, q_stop: float, side: int) -> cq.Shape:
    """A block the child inner plate's leading edge meets flat at q_stop (side +1 = the
    front edge, for straightening; -1 = the back edge, for bending)."""
    w, t = self.child_half_w, self.stop_t
    x0, x1 = (w, w + t) if side > 0 else (-w - t, -w)
    blk = _box(x0, x1, -self.stop_r[1], -self.stop_r[0], SI_Z[0] + 0.5, TI_Z[0] + 0.01)
    return self.child_pose(blk, q_stop)

  def stops(self) -> dict[str, cq.Shape]:
    return {"stop straight": self.stop_block(self.q_min, +1), "stop bent": self.stop_block(self.q_max, -1)}

  def parent_inner(self, stops: bool = True) -> Feature:
    add = [disc(2 * TI_R, *TI_Z), disc(BOSS_D, *BOSS_Z)]
    if stops:
      add += list(self.stops().values())
    return Feature(add=add, cut=[disc(AXLE_D, BOSS_Z[0] - 1, TI_Z[1] + 1),
                                 chamfer_cone(AXLE_D / 2, 0.6, TI_Z[1], into=-1)])  # bed side: elephant's foot

  def child_outer(self) -> Feature:
    z_face = rs01.Z_OUTPUT
    boss_d = rs01.RECESS_D - 2 * PIN_LOCATE
    out_m4 = [a + self.spin for a in rs01.OUTPUT_M4_ANGLES]  # the output turns: match its holes at assembly
    under_head = OUT_SCREW - WASHER_T - 5.5
    return Feature(
      add=[disc(2 * HUB_R, *SO_Z), disc(CONTACT_D, z_face, SO_Z[0]), disc(boss_d, z_face - 2.5, z_face),
           cq.Solid.makeCone(boss_d / 2 - 0.5, boss_d / 2, 0.5, cq.Vector(0, 0, z_face - 3.0))],
      cut=[holes_on_circle(rs01.OUTPUT_BOLT_D, out_m4, CLEAR["M4"], z_face - 1, SO_Z[1] + 1),
           holes_on_circle(rs01.OUTPUT_BOLT_D, out_m4, WASHER_OD + 0.5, z_face + under_head, SO_Z[1] + 1)])

  def child_inner(self) -> Feature:
    return Feature(add=[disc(2 * HUB_R, *SI_Z)],
                   cut=[disc(POCKET_D, SI_Z[1] - BEARING_W, SI_Z[1] + 1),
                        disc(BEARING_LIP_D, SI_Z[0] - 1, SI_Z[1]),
                        chamfer_cone(POCKET_D / 2, 0.6, SI_Z[1], into=-1)])  # bed side: lead-in for the press

  # --- hardware (it turns with the parent) ---
  def hardware(self) -> dict[str, cq.Shape]:
    step = TI_Z[1] - SHOULDER_L  # end of the shoulder, 0.5 mm inside the bearing's inner race
    hw = {
      "axle head": disc(HEAD_D, TI_Z[1], TI_Z[1] + HEAD_H),
      "axle": disc(8.0, step, TI_Z[1]).fuse(disc(6.0, step - THREAD_L, step)),
      "axle nut": cq.Workplane("XY").workplane(offset=SI_Z[1] - BEARING_W - NUT_H).polygon(6, NUT_AF / math.cos(math.pi / 6)).extrude(NUT_H).val(),
    }
    for t in self.m3_theta:
      xy = polar(rs01.BOLT_CIRCLE_D / 2, t)
      w = RING_Z[1] + M3_WASHER_T
      hw[f"M3 head {t:.0f}"] = disc(M3_WASHER_D, RING_Z[1], w, *xy).fuse(disc(M3_HEAD_D, w, w + M3_HEAD_H, *xy))
    return hw

  def check_stack(self) -> int:
    """The axle and screw stacks work out; returns the M3 thread length into the motor."""
    stack = TI_Z[1] - TI_Z[0] + (BOSS_Z[1] - BOSS_Z[0]) + BEARING_W
    assert SHOULDER_L < stack <= SHOULDER_L + 1.0, "the nut must clamp the race, with >= 6 mm of race on the shoulder"
    depth = value("rs01.front_m3_thread_depth")
    m3_in = M3_SCREW - (RING_Z[1] - RING_Z[0]) - M3_WASHER_T
    assert m3_in <= depth - 1.0, "M3 would bottom out in the front holes"
    return m3_in


# --- the sweep: the child moves through its range against everything on the parent -------------------
def _mesh(shape: cq.Shape):
  verts, tris = shape.tessellate(0.05, 0.08)
  return np.array([(p.x, p.y, p.z) for p in verts]), np.array(tris, dtype=np.int32)


def _bvh(shape: cq.Shape):
  import fcl

  v, f = _mesh(shape)
  m = fcl.BVHModel()
  m.beginModel(len(v), len(f))
  m.addSubModel(v, f)
  m.endModel()
  return fcl.CollisionObject(m, fcl.Transform())


def _gap(a, b) -> float:
  import fcl

  if fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()):
    return 0.0
  return fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())


def sweep(joint: Joint, static: dict[str, cq.Shape], moving: dict[str, cq.Shape], step: float = 1.0,
          child: str = "shin") -> tuple[list[str], list[str], dict]:
  """(problems, lines, data): `moving` (in F, at q = 0) keeps >= GAP_MOVING from every `static` part
  between the stops, and each stop block ("stop straight" / "stop bent" in `static`) is the first
  thing the child's inner plate ("<child> inner") touches, within 0.75 deg of its angle."""
  import fcl

  out, lines = [], []
  sobj = {k: _bvh(v) for k, v in static.items() if k != "motor"}
  mobj = {k: _bvh(v) for k, v in moving.items()}

  def gaps(q: float) -> dict[tuple[str, str], float]:
    c, s = math.cos(math.radians(-q)), math.sin(math.radians(-q))
    tf = fcl.Transform(np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]]), np.zeros(3))
    res = {}
    for mk, mo in mobj.items():
      mo.setTransform(tf)
      for sk, so in sobj.items():
        res[(mk, sk)] = _gap(mo, so)
    return res

  worst = {}
  for q in np.arange(joint.q_min + step, joint.q_max - step / 2, step):
    for k, g in gaps(float(q)).items():
      if k not in worst or g < worst[k][0]:
        worst[k] = (g, float(q))
  closest = sorted(worst.items(), key=lambda kv: kv[1][0])
  for (mk, sk), (g, q) in [kv for kv in closest if not kv[0][1].startswith("stop")][:4]:
    lines.append(f"  {mk} vs {sk}: closest {g:.2f} mm at {q:+.0f} deg")
  for (mk, sk), (g, q) in closest:
    if sk.startswith("stop"):
      continue  # closing in on a stop is the point; below checks it is what gets hit
    if g < GAP_MOVING - MESH_TOL:
      out.append(f"{mk} comes within {g:.2f} mm of {sk} at {joint.name} {q:+.0f} deg (needs {GAP_MOVING})")

  info = {}
  for name, q_stop, sign in (("straight", joint.q_min, -1), ("bent", joint.q_max, +1)):
    first = None
    for d in np.arange(-3.0, 6.01, 0.5):  # from 3 deg before the stop to 6 deg past it
      q = q_stop + sign * d
      hit = sorted({f"{mk} -> {sk}" for (mk, sk), g in gaps(float(q)).items() if g < 0.05})
      if hit:
        first = (float(q), hit)
        break
    info[name] = first
    if first is None:
      out.append(f"nothing stops the {child} {name} (checked to {q_stop + sign * 6:+.0f} deg)")
    elif abs(first[0] - q_stop) > 0.75 or first[1] != [f"{child} inner -> stop {name}"]:
      out.append(f"{name} stop: the {child} first touches {first[1]} at {first[0]:+.1f} deg (wanted the stop block at {q_stop:+.0f})")
    lines.append(f"  {name} stop: first contact at {first[0]:+.1f} deg: {', '.join(first[1])}" if first else f"  {name}: no stop")
  return out, lines, {"worst": worst, "stops": info}
