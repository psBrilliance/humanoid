"""Printed base tiles for the bench rig and the parts that join them.

A tile is a flat deck with a rib grid underneath (stiff and light), printed
deck-face DOWN so the working surface is the smooth bed side. Components bolt
on with M4 screws into heat-set inserts pressed in from the top. Every edge
carries the same pair of joining-strip positions, so tiles of any size bolt
together in any arrangement (strips only hold tiles together; no test load
crosses a seam).

Use frame (what checks and assemblies use): deck top at z = 0, ribs below.
"""

from __future__ import annotations

import cadquery as cq

from humanoid_cad.features import disc, engrave, to_print
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, INSERT_HOLE, INSERT_LEN

DECK, RIB_H, RIB_W, RIM_W, GRID = 3.0, 14.0, 2.4, 4.0, 50.0
BOSS_D = 10.0  # under-deck boss for an M4 insert
M4_INSERT_DEPTH = INSERT_LEN["M4"] + 1.0
# Foot bosses overlap the 4 mm rim by 2 mm (an inset of 14 left them exactly
# tangent to the rim: a zero-thickness contact that made the STL non-manifold).
FOOT_INSET, FOOT_BOSS_D, FOOT_SOCKET_D, FOOT_SOCKET_DEPTH = 12.0, 20.0, 12.0, 6.0
STRIP_OFFSETS = (-50.0, 50.0)  # joining strips at edge midpoint +/- 50 mm
STRIP_HOLES = (8.0, 22.0)  # insert distances from the seam, per tile
ZIP_W, ZIP_L, ZIP_GAP = 4.0, 2.2, 10.0  # zip-tie slot pairs through the deck


def strip_inserts(w: float, d: float) -> list[tuple[float, float]]:
  """Insert positions for joining strips on all four edges (tile centred at 0)."""
  pts = []
  for off in STRIP_OFFSETS:
    for h in STRIP_HOLES:
      if abs(off) + 12 < d / 2:
        pts += [(w / 2 - h, off), (-w / 2 + h, off)]
      if abs(off) + 12 < w / 2:
        pts += [(off, d / 2 - h), (off, -d / 2 + h)]
  return pts


def tile(
  w: float,
  d: float,
  *,
  inserts: list[tuple[float, float]] = (),
  cutouts: list[cq.Shape] = (),
  zip_ties: list[tuple[float, float, float]] = (),
  label: str = "",
) -> cq.Shape:
  """Ribbed base tile in the use frame. `inserts`: extra M4 insert positions;
  `cutouts`: solids removed from the deck (vents, slots); `zip_ties`: (x, y,
  angle) for slot pairs."""
  deck = cq.Solid.makeBox(w, d, DECK, cq.Vector(-w / 2, -d / 2, -DECK))
  zr = -DECK - RIB_H
  outer = cq.Solid.makeBox(w, d, RIB_H, cq.Vector(-w / 2, -d / 2, zr))
  inner = cq.Solid.makeBox(w - 2 * RIM_W, d - 2 * RIM_W, RIB_H, cq.Vector(-w / 2 + RIM_W, -d / 2 + RIM_W, zr))
  body = deck.fuse(outer.cut(inner))
  # Rib grid, anchored on the tile centre so every tile's ribs line up.
  k = int((w / 2) // GRID)
  for i in range(-k, k + 1):
    x = i * GRID
    if abs(x) < w / 2 - RIM_W:
      body = body.fuse(cq.Solid.makeBox(RIB_W, d - 2 * RIM_W, RIB_H, cq.Vector(x - RIB_W / 2, -d / 2 + RIM_W, zr)))
  k = int((d / 2) // GRID)
  for j in range(-k, k + 1):
    y = j * GRID
    if abs(y) < d / 2 - RIM_W:
      body = body.fuse(cq.Solid.makeBox(w - 2 * RIM_W, RIB_W, RIB_H, cq.Vector(-w / 2 + RIM_W, y - RIB_W / 2, zr)))
  # Feet: corner bosses with a socket for a press-fit TPU foot.
  feet = [(sx * (w / 2 - FOOT_INSET), sy * (d / 2 - FOOT_INSET)) for sx in (-1, 1) for sy in (-1, 1)]
  for x, y in feet:
    body = body.fuse(disc(FOOT_BOSS_D, zr, -DECK, x, y))
  # Insert bosses (M4, pressed in from the top).
  all_inserts = list(inserts) + strip_inserts(w, d)
  for x, y in all_inserts:
    body = body.fuse(disc(BOSS_D, -DECK - M4_INSERT_DEPTH - 1.5, -DECK, x, y))
  for x, y in all_inserts:
    body = body.cut(disc(INSERT_HOLE["M4"], -M4_INSERT_DEPTH, 1.0, x, y))
  for x, y in feet:
    body = body.cut(disc(FOOT_SOCKET_D, zr - 1, zr + FOOT_SOCKET_DEPTH, x, y))
  for c in cutouts:
    body = body.cut(c)
  for x, y, ang in zip_ties:
    for s in (-ZIP_GAP / 2, ZIP_GAP / 2):
      slot = cq.Solid.makeBox(ZIP_L, ZIP_W, DECK + 2, cq.Vector(-ZIP_L / 2 + s, -ZIP_W / 2, -DECK - 1))
      body = body.cut(slot.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), ang).translate(cq.Vector(x, y, 0)))
  if label:
    body = engrave(body, label, w / 2 - 40, -d / 2 + 10, size=6.0, depth=0.6)  # on the deck top
  return body


def tile_part(name: str, title: str, body: cq.Shape, notes: str) -> Part:
  return Part(name, title, "PLA", 1, to_print(body, flip=True), notes=notes, extra={"use": body})


# --- joining strip, TPU foot, cable clip -------------------------------------------
STRIP_L, STRIP_W, STRIP_T = 60.0, 24.0, 5.0


def joining_strip() -> Part:
  """Bolts across a seam: 2 x M4 into each tile (holes at 8 and 22 mm from the seam)."""
  s = cq.Workplane("XY").box(STRIP_L, STRIP_W, STRIP_T, centered=(True, True, False)).edges("|Z").fillet(3.0).val()
  for h in STRIP_HOLES:
    for sx in (-1, 1):
      s = s.cut(disc(CLEAR["M4"], -1, STRIP_T + 1, sx * h, 0))
  return Part("K3_joining_strip", "Joining strip (tile seam), x4", "PETG", 4, to_print(s, flip=False),
              notes="2 per seam. M4 x 10 into the tiles' inserts.")


def tpu_foot() -> Part:
  """Press-fit foot: dia 20 x 5 pad + dia 12.4 x 5 stem into the tile's dia 12 socket."""
  pad = disc(FOOT_BOSS_D, 0, 5.0)
  stem = disc(FOOT_SOCKET_D + 0.4, 5.0, 10.0)
  return Part("K3_tpu_foot", "Rubber foot, x12 (3 tiles x 4)", "TPU", 12, to_print(pad.fuse(stem), flip=False),
              notes="TPU 95A. Stem is 0.4 mm oversize: push it into the socket under each tile corner.")


def cable_clip() -> Part:
  """Snap-in "C" clip for a cable bundle up to dia 8.5, screwed down with one M4.
  The profile is drawn in XY (x along the deck, y = up in use) and printed flat,
  so the C's layers run around the ring, not across it."""
  t = 8.0  # clip width (print height)
  prof = (
    cq.Workplane("XY")
    .rect(22.5, 3.0, centered=False).extrude(t).translate((-16.0, 0, 0))  # base x -16..6.5, y 0..3
    # ring sunk 1 mm into the base (touching it at one tangent point split the clip in two)
    .union(cq.Workplane("XY").center(0, 8.5).circle(6.5).extrude(t))
    .cut(cq.Workplane("XY").center(0, 8.5).circle(4.25).extrude(t))
    .cut(cq.Workplane("XY").center(0, 14.0).rect(5.5, 6.0).extrude(t))  # snap-in opening at the top
  )
  clip = prof.val()
  hole = cq.Solid.makeCylinder(CLEAR["M4"] / 2, 5.0, cq.Vector(-11.0, -1.0, t / 2), cq.Vector(0, 1, 0))
  clip = clip.cut(hole)
  return Part("K3_cable_clip", "Cable clip, x10", "PETG", 10, to_print(clip, flip=False),
              notes="Printed lying flat. M4 x 8 through the foot into any spare insert; press cables into the C.")
