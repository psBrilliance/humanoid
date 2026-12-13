"""An L2 leg link between two standard joints (leg/joint.py): the CHILD of the joint at its top
end (y = 0) and the PARENT of the joint at its bottom end (y = -length). The shin (knee ->
ankle pitch) and the thigh (hip pitch -> knee) are both this.

Why four pieces: at its top the link sits INSIDE the parent's plates (its hubs ride on the top
motor's output and a 608), at its bottom it sits OUTSIDE the next link's (it holds the bottom
motor by its front face and carries that joint's axle). So each side steps by about 13 mm along
the axis between the joints, and a stepped plate can't print flat. Each end is a knee-test pair
instead, and the pairs overlap and bolt together in the middle:

  1 top outer     hub on the top motor's output (= L4c) + bar down to the outer lap
  2 top inner     608 hub (= L4d) + bar down to the inner lap
  3 bottom outer  ring + cup on the bottom motor's front face (= L4a) + beam up to the outer lap
  4 bottom inner  bottom axle plate + stop blocks (= L4b) + column to piece 3 + plate up to the inner lap

Frame: the top joint's frame F (knee_test.py): X forward, Y up (towards the parent), Z along the
axis (outboard motor at z < 0). The bottom axis is at y = -length, parallel, both motors turned
by their joints' `spin`. Every piece prints flat with no supports (to_print(flip=True)), like its
knee-test twin.
"""

from __future__ import annotations

from dataclasses import dataclass

import cadquery as cq

from humanoid_cad import rs01
from humanoid_cad.features import disc, to_print
from humanoid_cad.leg import joint as J
from humanoid_cad.leg.joint import BOSS_Z, CUP_Z, RING_Z, SI_Z, SO_Z, TI_Z, _box
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, COUNTERBORE, INSERT_HOLE, PIN_LOCATE

MATERIAL = "ABS"
HALF_W = 16.0  # plate half width (layout link_half_x); the stop blocks meet these edges
CLAMP = 8.0  # plastic under each M4 head -> 8 mm into the insert (M4 x 16)
INNER_LAP_Z0 = 30.0  # piece 2 thickens toward the middle in the lap, for its inserts (the top nut is far up at the axle)

# --- the lead channel (Link(leads=True): the thigh; the builder OK'd the route 2026-12-12, assembly/pictures/
# thigh_shin_lead_route.png). The two ankle leads and the knee motor's lead run up the INSIDE of the link, between
# its plates (z 17.5..30 along the lap, 17.5..38.3 above it), and leave it 30 mm below the top axis into the hip's
# trough (hip.THIGH_LEAD). The spade joints stay outside the channel (the builder 2026-12-10). y below is measured up
# from the bottom axis.
LEAD_SLOT = ((-7.0, 31.0), (7.0, 31.0), (7.0, 22.0), (0.0, 15.0), (-7.0, 22.0))  # (x, z) round piece 4's column
# slot (the ankle leads): 14 wide, its roof a 45 deg point (piece 4 prints inboard face down, so the roof prints last:
# no 14 mm bridge); above the column's inserts (z 4..13). Takes the two leads (8.7 round) with 1 mm all round.
LEAD_HOLE = (122.0, 134.0, 10.0)  # y centres of a 10 mm wide slot through piece 3 + piece 1's lap: the knee motor's lead in
LOOP = dict(y=(74.0, 80.0), x=(7.0, 10.0), open_z=9.0, bar=3.0)  # a printed loop on piece 3's outboard face: the knee
# motor's own tail (its plug's keep-out ends 66.5 up); the opening (14 x 9) passes an insulated 14 AWG spade
POSTS_Y = (80.0, 145.0)  # piece 2: a post at each edge (front, back) at these heights keeps the leads between the plates
POST = (4.0, 6.0)  # x, y size; down from the lap block (z 30) to 0.5 short of piece 1 (z 17.5)


MOUTH_C = 1.5  # 45 deg chamfer round the lead slots' mouths: the leads bend over them as the knee bends


def offset_poly(pts, c: float) -> list[tuple[float, float]]:
  """A convex polygon (2D points, either winding) grown outward by c."""
  n = len(pts)
  area = sum(pts[i][0] * pts[(i + 1) % n][1] - pts[(i + 1) % n][0] * pts[i][1] for i in range(n))
  sgn = 1.0 if area > 0 else -1.0
  lines = []
  for i in range(n):
    (x0, z0), (x1, z1) = pts[i], pts[(i + 1) % n]
    dx, dz = x1 - x0, z1 - z0
    L = (dx * dx + dz * dz) ** 0.5
    lines.append(((x0 + sgn * dz / L * c, z0 - sgn * dx / L * c), (dx, dz)))
  out = []
  for i in range(n):
    (p, d), (q, e) = lines[i - 1], lines[i]
    det = -d[0] * e[1] + d[1] * e[0]
    t = (-(q[0] - p[0]) * e[1] + (q[1] - p[1]) * e[0]) / det
    out.append((p[0] + t * d[0], p[1] + t * d[1]))
  return out


def _xz_wire(pts, y: float) -> cq.Wire:
  return cq.Wire.makePolygon([cq.Vector(x, y, z) for x, z in pts], close=True)


def slot_along_y(pts, y0: float, y1: float) -> cq.Shape:
  """A slot with the (x, z) profile `pts` running along y from y0 to y1."""
  return cq.Solid.makeLoft([_xz_wire(pts, y0), _xz_wire(pts, y1)], True)


def mouth_chamfer(inner, outer, y_face: float, into: int, depth: float = MOUTH_C) -> cq.Shape:
  """Cut that chamfers a slot's mouth where it leaves a face at y_face: from the `outer` (x, z) profile at the face to the
  slot's own `inner` profile `depth` into the material; `into` (+1 / -1) is the direction from the face into it."""
  return cq.Solid.makeLoft([_xz_wire(outer, y_face - into * 0.02), _xz_wire(inner, y_face + into * depth)], True)


def _bolts(points, z_head_face: float, z_thru_end: float, z_insert_face: float, head_up: bool) -> tuple[J.Feature, J.Feature]:
  """(clearance + counterbore in the clamped piece, insert holes in the other): M4 x 16, CLAMP of plastic under the head."""
  s = 1 if head_up else -1  # head on the +z face (s = 1) or the -z face
  clamp = [h for x, y in points for h in (
    disc(CLEAR["M4"], min(z_head_face, z_thru_end) - 1, max(z_head_face, z_thru_end) + 1, x, y),
    disc(COUNTERBORE["M4"], *sorted((z_head_face + s, z_thru_end + s * CLAMP)), x, y))]
  inserts = [disc(INSERT_HOLE["M4"], *sorted((z_insert_face, z_insert_face - s * 9.0)), x, y) for x, y in points]
  return J.Feature(cut=clamp), J.Feature(cut=inserts)


@dataclass(frozen=True)
class Link:
  name: str  # "shin"
  prefix: str  # "S": pieces S1..S4
  length: float  # top axis -> bottom axis
  top: J.Joint  # this link is its child
  bottom: J.Joint  # this link is its parent
  top_label: str = "top"  # "knee"
  bottom_label: str = "bottom"  # "ankle"
  leads: bool = False  # the lead channel (see LEAD_SLOT): the thigh
  # --- where the pieces meet (y in F): laps clear of both joints' rings, the column above the bottom motor's M3 heads
  @property
  def lap(self) -> tuple[float, float]:
    return (-self.length + 60.0, -60.0)

  @property
  def lap_bolts(self):
    return ((-8.0, self.lap[1] - 7.0), (8.0, self.lap[1] - 7.0), (0.0, self.lap[0] + 7.0))

  @property
  def col(self) -> tuple[float, float]:
    return (-self.length + 44.0, -self.length + 58.0)  # the bottom motor's M3 heads reach r 40

  @property
  def col_bolts(self):
    return ((-8.0, -self.length + 51.0), (8.0, -self.length + 51.0))

  # --- frames ---
  @property
  def B(self) -> cq.Vector:
    return cq.Vector(0, -self.length, 0)

  def at_bottom(self, shape: cq.Shape) -> cq.Shape:
    """Bottom joint's frame -> this link's frame."""
    return shape.translate(self.B)

  def from_bottom(self, shape: cq.Shape) -> cq.Shape:
    return shape.translate(-self.B)

  def _feat(self, f: J.Feature) -> J.Feature:
    return J.Feature(add=[self.at_bottom(s) for s in f.add], cut=[self.at_bottom(s) for s in f.cut])

  def _laps(self):
    # outer: heads on piece 3's outboard face (z -14), through it (z -14..4) into piece 1's lap face (z 4)
    p3_lap, p1_ins = _bolts(self.lap_bolts, CUP_Z[0], RING_Z[1], RING_Z[1], head_up=False)
    # inner: heads on piece 4's inboard face (z 56), through it (46.5..56) into piece 2's lap face (z 46.5)
    p4_lap, p2_ins = _bolts(self.lap_bolts, TI_Z[1], BOSS_Z[0], BOSS_Z[0], head_up=True)
    # column: heads on piece 3's outboard face, into the column's foot (z 4)
    p3_col, p4_col = _bolts(self.col_bolts, CUP_Z[0], RING_Z[1], RING_Z[1], head_up=False)
    return p1_ins, p2_ins, J.Feature(cut=p3_lap.cut + p3_col.cut), J.Feature(cut=p4_lap.cut + p4_col.cut)

  # --- the lead channel's features (leads=True) ---
  def _lead_hole(self) -> J.Feature:
    """The knee motor's lead into the channel: a 10 mm wide slot along the link through piece 3 and piece 1's lap."""
    y0, y1, w = (-self.length + LEAD_HOLE[0], -self.length + LEAD_HOLE[1], LEAD_HOLE[2])
    z0, z1 = CUP_Z[0] - 1, SO_Z[1] + 1
    return J.Feature(cut=[disc(w, z0, z1, 0.0, y0), disc(w, z0, z1, 0.0, y1), _box(-w / 2, w / 2, y0, y1, z0, z1)])

  def _loop(self) -> J.Feature:
    y0, y1 = (-self.length + LOOP["y"][0], -self.length + LOOP["y"][1])
    z_face = CUP_Z[0]
    z_bar = z_face - LOOP["open_z"]
    x0, x1 = LOOP["x"]
    return J.Feature(add=[_box(-x1, -x0, y0, y1, z_bar, z_face + 0.01), _box(x0, x1, y0, y1, z_bar, z_face + 0.01),
                          _box(-x1, x1, y0, y1, z_bar - LOOP["bar"], z_bar + 0.01)])

  def _posts(self) -> J.Feature:
    px, py = POST
    return J.Feature(add=[_box(*xs, -self.length + y, -self.length + y + py, SO_Z[1] + 0.5, INNER_LAP_Z0 + 0.01)
                          for y in POSTS_Y for xs in ((-HALF_W, -HALF_W + px), (HALF_W - px, HALF_W))])

  def _lead_slot(self) -> J.Feature:
    outer = offset_poly(LEAD_SLOT, MOUTH_C + 0.02)
    return J.Feature(cut=[slot_along_y(LEAD_SLOT, self.col[0] - 1, self.col[1] + 1),
                          mouth_chamfer(LEAD_SLOT, outer, self.col[0], +1), mouth_chamfer(LEAD_SLOT, outer, self.col[1], -1)])

  def _extra(self, *features) -> tuple:
    return features if self.leads else ()

  # --- the pieces (frame F) ---
  def piece1(self) -> cq.Shape:
    lap = self.lap
    bar = _box(-HALF_W, HALF_W, lap[0], 0.0, *SO_Z)
    lap_block = _box(-HALF_W, HALF_W, *lap, RING_Z[1], SO_Z[1])  # down to piece 3's face (z 4), clear of the parent's ring
    return J.solid(self.top.child_outer(), bar, lap_block, self._laps()[0], *self._extra(self._lead_hole()))

  def piece2(self) -> cq.Shape:
    lap = self.lap
    bar = _box(-HALF_W, HALF_W, lap[0], 0.0, *SI_Z)
    lap_block = _box(-HALF_W, HALF_W, *lap, INNER_LAP_Z0, SI_Z[1])
    return J.solid(self.top.child_inner(), bar, lap_block, self._laps()[1], *self._extra(self._posts()))

  def piece3(self) -> cq.Shape:
    beam = _box(-HALF_W, HALF_W, -self.length, self.lap[1], CUP_Z[0], RING_Z[1])  # from the bottom axis up to the lap
    return J.solid(self._feat(self.bottom.parent_outer()), beam, self._laps()[2], *self._extra(self._loop(), self._lead_hole()))

  def piece4(self, stops: bool = True) -> cq.Shape:
    lap = self.lap
    plate = _box(-HALF_W, HALF_W, -self.length, lap[1], *TI_Z)
    lap_block = _box(-HALF_W, HALF_W, *lap, BOSS_Z[0], TI_Z[1])
    col = _box(-HALF_W, HALF_W, *self.col, RING_Z[1], TI_Z[0])
    return J.solid(self._feat(self.bottom.parent_inner(stops)), plate, lap_block, col, self._laps()[3],
                   *self._extra(self._lead_slot()))

  def bottom_stops(self) -> dict[str, cq.Shape]:
    return {k: self.at_bottom(v) for k, v in self.bottom.stops().items()}

  def bottom_motor(self) -> cq.Shape:
    return self.at_bottom(self.bottom.motor())

  def bottom_hardware(self) -> dict[str, cq.Shape]:
    return {f"{self.bottom_label} {k}": self.at_bottom(v) for k, v in self.bottom.hardware().items()}

  def moving(self, stops: bool = True) -> dict[str, cq.Shape]:
    """The pieces as the top joint's sweep names them ("<name> inner" is the piece that meets the top stops)."""
    n = self.name
    return {f"{n} outer": self.piece1(), f"{n} inner": self.piece2(), f"{n} {self.bottom_label} outer": self.piece3(),
            f"{n} {self.bottom_label} inner": self.piece4(stops)}

  # --- checks ---
  def check_pieces(self) -> list[str]:
    """The four pieces, the bottom stops and the bottom axle touch but don't overlap; nothing blocks the bottom XT30."""
    out = []
    parts = {**self.moving(stops=False), **self.bottom_stops(), **self.bottom_hardware()}
    stops = set(self.bottom_stops())
    names = list(parts)
    for i, a in enumerate(names):
      for b in names[i + 1:]:
        if {a, b} <= stops | {f"{self.name} {self.bottom_label} inner"} or (" axle" in a and " axle" in b):
          continue  # the stops are part of piece 4; the nut is on the axle
        v = parts[a].intersect(parts[b]).Volume()
        if v > 1e-2:
          out.append(f"{a} overlaps {b} ({v:.2f} mm^3)")
    xt = self.at_bottom(self.bottom.xt30())
    for a in (f"{self.name} {self.bottom_label} inner", f"{self.name} outer", f"{self.name} inner"):
      v = parts[a].intersect(xt).Volume()
      if v > 1e-3:
        out.append(f"{a} blocks the {self.bottom_label} motor's XT30 ({v:.1f} mm^3)")
    return out

  def sweep_bottom(self, child: dict[str, cq.Shape], child_name: str, step: float = 1.0):
    """The bottom joint: `child` (bottom joint's frame; "<child_name> inner" meets the stops) against this link."""
    static = {k: self.from_bottom(v) for k, v in {**self.moving(stops=False), **self.bottom_hardware()}.items()}
    static.update(self.bottom.stops())
    return J.sweep(self.bottom, static, child, step, child=child_name)

  # --- parts ---
  def build(self, titles: dict, notes: dict) -> list[Part]:
    self.top.check_stack()
    self.bottom.check_stack()
    fits = {
      1: (self.top, dict(lift=(0.0, 0.0, 1.0), min_gap=PIN_LOCATE - 0.01, uses=("output_m4",), rotating_gap=J.GAP_MOVING), False),
      3: (self.bottom, dict(lift=(0.0, 0.0, 1.0), min_gap=(J.BORE - rs01.SPIGOT_D) / 2 - 0.01, uses=("front_m3",),
                            hole_claims={"front_m3": self.bottom.motor_angles(self.bottom.m3_theta)},
                            keepouts=(("XT30 plug + cable", self.bottom.xt30()),)), True),
    }
    out = []
    for i, body in enumerate((self.piece1(), self.piece2(), self.piece3(), self.piece4()), start=1):
      code = f"{self.prefix}{i}_{self.name}_" + {1: f"{self.top_label}_outer", 2: f"{self.top_label}_inner",
                                                  3: f"{self.bottom_label}_outer", 4: f"{self.bottom_label}_inner"}[i]
      p = Part(code, titles[i], MATERIAL, 1, to_print(body, flip=True, material=MATERIAL), notes=notes[i], extra={"f": body})
      if i in fits:
        joint, fit, bottom = fits[i]
        p.assembled = joint.to_motor(self.from_bottom(body) if bottom else body)
        for k, v in fit.items():
          setattr(p, k, v)
      out.append(p)
    return out
