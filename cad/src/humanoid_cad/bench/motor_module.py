"""Motor module of the bench rig: the RS01 lies flat, output UP, on an ABS seat;
a PETG lever arm bolted to the output swings horizontally against the hook
scale (torque = force x lever length). The scale anchor, safety stops and the
base tile come later (they need the hook-scale measurement).

  S1  motor seat   ABS. Bolts to the motor's rear face from below (M3), and to
                   the base tile with 4 x M4 into heat-set inserts. Open centre
                   and side vents keep the rear cap (driver electronics) cool for
                   the thermal test; a side slot lets the XT30 plug and cable out.
  A1  lever arm    PETG. 6 x M4 x 16 into the output (5.5 mm engaged), centring
                   boss in the output recess, pin holes at 50/100/150 mm.
"""

from __future__ import annotations

import math

import cadquery as cq

from humanoid_cad import rs01
from humanoid_cad.features import disc, engrave, holes_on_circle, radial_slot, ring, to_print
from humanoid_cad.measured import value
from humanoid_cad.part import Part
from humanoid_cad.tolerances import CLEAR, COUNTERBORE, PIN_LOCATE

# --- seat ---------------------------------------------------------------------
SEAT_H = 18.0  # deck to the motor's rear face (rear cap hangs 9.5 mm clear of the deck)
Z_DECK = rs01.Z_REAR - SEAT_H
WALL_OD, BORE = 84.0, 67.0  # bore 1.5 mm clear of the dia 64 cap step
FLANGE, FLANGE_T, FLANGE_SQ = 110.0, 6.0, 90.0  # 4 x M4 on a 90 mm square, outside the motor
LIP_T = 5.0  # plastic under each motor-screw head -> M3 x 12 = 7 mm into the motor
SCREW_POCKET_D = 7.0  # head pocket from below (M3 head 5.5)
HEAD_POCKET_D, HEAD_POCKET_DEPTH = 7.0, 3.6  # for the motor's own screw heads (3.0 proud)
SLOT_DEPTH = 12.0  # XT30 slot runs this far below the rear face
VENTS = ((60.0, 12.0), (180.0, 12.0))  # (angle, width) side windows
VENT_Z = (Z_DECK + FLANGE_T + 1.5, rs01.Z_REAR - LIP_T - 0.5)
MOTOR_SCREW = 12.0  # M3 x 12
MIN_WALL = 0.8


def seat_screw_angles(slot_w: float) -> tuple[tuple[float, ...], tuple[float, ...]]:
  """Rear M3 positions usable by the seat: a screw pocket that would run into the
  XT30 slot (the 280 deg hole sits right beside the connector) is dropped."""
  r = rs01.BOLT_CIRCLE_D / 2
  keep, drop = [], []
  for a in rs01.REAR_M3_ANGLES:
    d = abs(((a - rs01.WINDOW_ANGLE) + 180) % 360 - 180)
    side = r * math.sin(math.radians(d)) if d < 90 else float("inf")
    (keep if side - SCREW_POCKET_D / 2 - slot_w / 2 >= MIN_WALL else drop).append(a)
  return tuple(keep), tuple(drop)


def motor_seat() -> Part:
  plug_w = value("rs01.xt30_plug_width")
  slot_w = plug_w + 1.0
  screws, dropped = seat_screw_angles(slot_w)

  wall = ring(WALL_OD, 0, Z_DECK, rs01.Z_REAR)
  flange = cq.Solid.makeBox(FLANGE, FLANGE, FLANGE_T, cq.Vector(-FLANGE / 2, -FLANGE / 2, Z_DECK))
  fillet = cq.Solid.makeCone(WALL_OD / 2 + 5, WALL_OD / 2, 5, cq.Vector(0, 0, Z_DECK + FLANGE_T))
  body = wall.fuse(flange).fuse(fillet)
  body = body.cut(disc(BORE, Z_DECK - 1, rs01.Z_REAR + 1))

  # Motor screws come up from below: clearance hole through the lip, head pocket
  # below it (pockets open into the bore, like the coupon's head pockets).
  body = body.cut(holes_on_circle(rs01.BOLT_CIRCLE_D, screws, CLEAR["M3"], Z_DECK - 1, rs01.Z_REAR + 1))
  body = body.cut(holes_on_circle(rs01.BOLT_CIRCLE_D, screws, SCREW_POCKET_D, Z_DECK - 1, rs01.Z_REAR - LIP_T))
  # The motor's own housing screws stand 3 mm proud of the rear face.
  body = body.cut(holes_on_circle(rs01.BOLT_CIRCLE_D, rs01.REAR_HEAD_ANGLES, HEAD_POCKET_D, rs01.Z_REAR - HEAD_POCKET_DEPTH, rs01.Z_REAR + 1))
  # XT30 plug + cable exit, and two vents.
  body = body.cut(radial_slot(rs01.WINDOW_ANGLE, 25.0, WALL_OD / 2 + 8, slot_w, rs01.Z_REAR - SLOT_DEPTH, rs01.Z_REAR + 1))
  for ang, w in VENTS:
    body = body.cut(radial_slot(ang, 25.0, WALL_OD / 2 + 8, w, *VENT_Z))
  # Seat-to-tile screws (M4 into heat-set inserts in the tile), reachable from above.
  h = FLANGE_SQ / 2
  for x, y in ((h, h), (-h, h), (-h, -h), (h, -h)):
    body = body.cut(disc(CLEAR["M4"], Z_DECK - 1, Z_DECK + FLANGE_T + 1, x, y))

  assembled = body
  printed = to_print(body, flip=False, material="ABS")  # flange on the bed: no supports
  keepout = rs01.xt30_keepout(plug_w=plug_w, reach=value("rs01.xt30_plug_reach"))
  notes = (
    f"Uses {len(screws)} of the 6 rear M3 holes ({', '.join(f'{a:.0f}' for a in screws)} deg)"
    + (f"; skips {', '.join(f'{a:.0f}' for a in dropped)} deg, which sits beside the connector slot" if dropped else "")
    + f". Screws: M3 x {MOTOR_SCREW:.0f} from below ({MOTOR_SCREW - LIP_T:.0f} mm into the motor, minus its 1.5 mm counterbore)"
    " -- check the hand-thread depth first (FITLOG). Fit the motor to the seat, then screw the seat to the tile "
    "with 4 x M4 from above. Print flange-down in ABS, enclosure closed; the STL is pre-scaled for ABS shrink."
  )
  return Part(
    "S1_motor_seat",
    "Motor seat (RS01 lies flat, output up)",
    "ABS",
    1,
    printed,
    assembled=assembled,
    lift=(0.0, 0.0, -1.0),
    min_gap=0.3,
    uses=("rear_m3", "rear_heads"),
    hole_claims={"rear_m3": screws},
    keepouts=(("XT30 plug + cable", keepout),),
    notes=notes,
    extra={"screws": screws, "dropped": dropped},
  )


# --- lever arm ------------------------------------------------------------------
ARM_T = 12.0
CONTACT_D, CONTACT_H = 29.4, 1.5  # bears on the dia 30 output face only
HUB_D = 50.0
PIN_HOLES = (50.0, 100.0, 150.0)
PIN_D = CLEAR["M6"]
TIP_R = 11.0
ARM_SCREW, WASHER_T, WASHER_OD = 16.0, 0.8, 9.0


def lever_arm() -> Part:
  z_face = rs01.Z_OUTPUT
  z0 = z_face + CONTACT_H  # underside of hub/beam: 2.0 above the fixed spigot face
  z1 = z0 + ARM_T
  boss_d = rs01.RECESS_D - 2 * PIN_LOCATE

  hub = disc(HUB_D, z0, z1)
  contact = disc(CONTACT_D, z_face, z0)
  centre = disc(boss_d, z_face - 2.5, z_face).fuse(
    cq.Solid.makeCone(boss_d / 2 - 0.5, boss_d / 2, 0.5, cq.Vector(0, 0, z_face - 3.0))
  )
  # Tapered beam along +X with a round tip.
  x_root, x_tip = 15.0, PIN_HOLES[-1]
  w_root, w_tip = 17.0, TIP_R
  beam = (
    cq.Workplane("XY")
    .workplane(offset=z0)
    .polyline([(x_root, -w_root), (x_tip, -w_tip), (x_tip, w_tip), (x_root, w_root)])
    .close()
    .extrude(ARM_T)
    .val()
  )
  tip = disc(2 * TIP_R, z0, z1, x_tip, 0)
  body = hub.fuse(contact).fuse(centre).fuse(beam).fuse(tip)

  # Output screws: M4 x 16 + washer; 9.7 mm of plastic under the washer -> 5.5 mm engaged (<= 6).
  under_head = ARM_SCREW - WASHER_T - 5.5
  body = body.cut(holes_on_circle(rs01.OUTPUT_BOLT_D, rs01.OUTPUT_M4_ANGLES, CLEAR["M4"], z_face - 1, z1 + 1))
  body = body.cut(holes_on_circle(rs01.OUTPUT_BOLT_D, rs01.OUTPUT_M4_ANGLES, WASHER_OD + 0.5, z_face + under_head, z1 + 1))
  for x in PIN_HOLES:
    body = body.cut(disc(PIN_D, z0 - 1, z1 + 1, x, 0))
  for x in PIN_HOLES:  # read from above in use
    body = engrave(body, f"{x:.0f}", x, -8.0 if x > 60 else -10.5, size=4.0, depth=0.5)

  assembled = body
  printed = to_print(body, flip=True, material="PETG")  # screw side on the bed, bosses print last
  return Part(
    "A1_lever_arm",
    "Lever arm (torque = scale reading x 9.81 x lever length)",
    "PETG",
    1,
    printed,
    assembled=assembled,
    lift=(0.0, 0.0, 1.0),
    min_gap=(rs01.RECESS_D - boss_d) / 2 - 0.01,
    uses=("output_m4",),
    rotating_gap=1.5,
    notes="6 x M4 x 16 with washers into the output (5.5 mm of thread). On the motor tile the scale hooks "
    "on an M6 bolt through the 150 mm hole (the anchor lines up with it): torque (N*m) = reading (kg) x 9.81 "
    "x 0.150. The 50/100 mm holes are for other setups. Print screw-side down, 6 walls, 40% gyroid.",
    extra={"pin_holes": PIN_HOLES, "under_head_mm": under_head},
  )


# --- motor tile, scale anchor, safety stops (bench frame: deck top z = 0) -------------
from humanoid_cad.bench import tile as tiles  # noqa: E402

TILE = 286.0  # 300 mm bed, room for a brim
# Layout v2 (2026-11-20): v1 (axis at -85,-85, scale on the 100 mm hole, stops at
# r 90) failed the assembly check -- both stops hit the seat flange and the
# clockwise stop left 3 deg of swing. Scale now hangs on the 150 mm hole, which
# puts the anchor column clear of both stops.
MX, MY = -60.0, -60.0  # motor axis on the tile
Z_OFF = -Z_DECK  # motor frame -> bench frame: the seat's underside sits on the deck
SCALE_HOLE = PIN_HOLES[2]  # 150 mm: 17 N*m = 113 N = 11.6 kg on the scale
SCALE_X = MX + SCALE_HOLE  # the scale pulls along +Y from that hole
ANCHOR_PINS = (44.0, 64.0, 84.0, 104.0)  # anchor pin positions (y); +/-10 mm slot each
ANCHOR_SLOT = 10.0
ARM_Z = (Z_OFF + rs01.Z_OUTPUT + CONTACT_H, Z_OFF + rs01.Z_OUTPUT + CONTACT_H + ARM_T)  # 51.5 .. 63.5
PIN_Z = sum(ARM_Z) / 2
STOPS = ((-25.0, 110.0), (45.0, 115.0))  # (angle from the arm's rest direction, radius)
POST, POST_H, POST_BASE, PAD_T = 22.0, ARM_Z[1] + 8.0, 44.0, 3.0
STOP_ACCESS_D = COUNTERBORE["M4"] + 0.4  # an M4 head (dia 7) drops through with slack


def _to_bench(motor_frame_shape: cq.Shape, angle: float = 0.0) -> cq.Shape:
  s = motor_frame_shape.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), angle) if angle else motor_frame_shape
  return s.translate(cq.Vector(MX, MY, Z_OFF))


def _stop_inserts(angle: float, r: float) -> list[tuple[float, float]]:
  cx, cy = MX + r * math.cos(math.radians(angle)), MY + r * math.sin(math.radians(angle))
  tx, ty = -math.sin(math.radians(angle)), math.cos(math.radians(angle))  # tangential
  return [(cx + s * 14 * tx, cy + s * 14 * ty) for s in (-1, 1)]


def anchor_inserts(y_pin: float) -> list[tuple[float, float]]:
  return [(SCALE_X - 18, y_pin + 25), (SCALE_X + 18, y_pin + 25)]


def motor_tile_body() -> cq.Shape:
  h = FLANGE_SQ / 2
  inserts = [(MX + sx * h, MY + sy * h) for sx in (-1, 1) for sy in (-1, 1)]
  for a, r in STOPS:
    inserts += _stop_inserts(a, r)
  for y in ANCHOR_PINS:
    inserts += anchor_inserts(y)
  vents = [cq.Solid.makeBox(44, 4, tiles.DECK + 2, cq.Vector(MX - 22, MY + dy - 2, -tiles.DECK - 1)) for dy in (-16, -8, 0, 8, 16)]
  zips = [(MX + 40, -128.0, 0.0), (MX - 40, -128.0, 0.0), (120.0, MY, 90.0)]
  return tiles.tile(TILE, TILE, inserts=inserts, cutouts=vents, zip_ties=zips, label="MOTOR")


def motor_tile() -> Part:
  body = motor_tile_body()
  return tiles.tile_part(
    "T1_motor_tile", "Motor tile (base for seat, arm, scale anchor, stops)", body,
    f"Print deck-face DOWN (PLA, brim, lid open). Inserts: 4 for the seat, 2 per stop, and 2 per anchor position "
    f"(y = {', '.join(f'{y:.0f}' for y in ANCHOR_PINS)}) -- install only the anchor pair you use.",
  )


def anchor_bracket() -> Part:
  """Scale anchor: a braced fin with the hook hole at arm height; slotted base."""
  base_t, fin_t, hole_d = 6.0, 12.0, 8.0
  # Fin profile in the y-z plane (y = pull direction), extruded across x.
  prof = [(-35.0, 0.0), (35.0, 0.0), (10.0, PIN_Z + 9.0), (-10.0, PIN_Z + 9.0)]
  fin = cq.Workplane("YZ").polyline(prof).close().extrude(fin_t / 2, both=True).val()
  base = cq.Solid.makeBox(60.0, 70.0, base_t, cq.Vector(-30.0, -35.0, 0.0))
  body = fin.fuse(base)
  hole = cq.Solid.makeCylinder(hole_d / 2, 40.0, cq.Vector(-20.0, 0.0, PIN_Z), cq.Vector(1, 0, 0))
  body = body.cut(hole)
  for sx in (-18.0, 18.0):  # slots along y: +/-10 mm adjustment
    slot = cq.Workplane("XY").center(sx, 25.0).slot2D(2 * ANCHOR_SLOT + CLEAR["M4"], CLEAR["M4"], angle=90).extrude(base_t + 2).translate((0, 0, -1)).val()
    body = body.cut(slot)
  printed = to_print(body.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 1, 0), 90), flip=False, material="PETG")  # on its side
  return Part(
    "A2_scale_anchor", "Scale anchor (hook hole at arm height)", "PETG", 1, printed,
    notes=f"Printed on its side so the fin's layers carry the pull. Hook hole dia {hole_d:.0f} at {PIN_Z:.1f} mm "
    f"(arm height). 2 x M4 x 12 through the slots. Fits a scale chain (hook scale + shackle + turnbuckle) of about "
    f"{ANCHOR_PINS[0] - ANCHOR_SLOT - MY:.0f}-{ANCHOR_PINS[-1] + ANCHOR_SLOT - MY:.0f} mm.",
    extra={"use": body},
  )


def stop_post() -> Part:
  """Safety stop: a post the arm can't pass, TPU pad slips over it."""
  base = cq.Solid.makeBox(POST_BASE, POST_BASE, 6.0, cq.Vector(-POST_BASE / 2, -POST_BASE / 2, 0))
  post = cq.Solid.makeBox(POST, POST, POST_H, cq.Vector(-POST / 2, -POST / 2, 0))
  gus = cq.Solid.makeCone(POST_BASE / 2 - 2, POST / 2, 12.0, cq.Vector(0, 0, 6.0))
  body = base.fuse(post).fuse(gus)
  for s in (-1, 1):
    body = body.cut(disc(CLEAR["M4"], -1, 7.0, 0.0, s * 14.0))  # holes along local y (tangential)
    # Screw access from above (rev 2, 2026-11-29): the first print had the gusset cone
    # over the holes, so no screw could get in. A vertical bore down to the base top
    # clears the cone and grooves the post face ~1 mm (the M4 head reaches 0.5 mm
    # inside the post's footprint).
    body = body.cut(disc(STOP_ACCESS_D, 6.0, POST_H + 1, 0.0, s * 14.0))
  return Part("A3_stop_post", "Safety stop post, x2", "PETG", 2, to_print(body, flip=False, material="PETG"),
              notes="Arm stops: the arm swings freely only in its test range. Rev 2: screw access bores. Drop 2 x M4 x 12 "
                    "down the grooves into the tile's inserts, then slide a TPU sleeve (A3 pad) over the post.",
              extra={"use": body})


PAD_Z = 18.0  # the sleeve slides down the post onto the gusset top
PAD_H = 50.0  # ... and so covers z 18-68, i.e. the arm's 51.5-63.5


def _pad_solid() -> cq.Shape:
  sleeve = cq.Solid.makeBox(POST + 2 * PAD_T, POST + 2 * PAD_T, PAD_H, cq.Vector(-POST / 2 - PAD_T, -POST / 2 - PAD_T, 0))
  return sleeve.cut(cq.Solid.makeBox(POST + 0.2, POST + 0.2, PAD_H + 2, cq.Vector(-POST / 2 - 0.1, -POST / 2 - 0.1, -1)))


def stop_pad() -> Part:
  return Part("A3_stop_pad", "TPU sleeve for a stop post, x2", "TPU", 2, to_print(_pad_solid(), flip=False),
              notes="Slides down each stop post onto the gusset; covers the arm's height and soaks up an impact.")


def bench_scene() -> dict[str, cq.Shape]:
  """Static parts of the motor module placed in the bench frame."""
  scene = {
    "motor tile": motor_tile_body(),
    "seat": _to_bench(motor_seat().assembled),
    "motor": _to_bench(rs01.static_body()),
  }
  for i, (a, r) in enumerate(STOPS):
    p = stop_post().extra["use"].fuse(_pad_solid().translate(cq.Vector(0, 0, PAD_Z)))
    cx, cy = MX + r * math.cos(math.radians(a)), MY + r * math.sin(math.radians(a))
    scene[f"stop {i + 1}"] = p.rotate(cq.Vector(0, 0, 0), cq.Vector(0, 0, 1), a).translate(cq.Vector(cx, cy, 0))
  for y in ANCHOR_PINS:
    scene[f"anchor @y{y:.0f}"] = anchor_bracket().extra["use"].translate(cq.Vector(SCALE_X, y, 0))
  return scene


def assembly_problems() -> tuple[list[str], dict]:
  """Motor-module assembly: no static parts collide, the arm swings freely
  through the test range, and pushed past it the arm MUST hit a stop."""
  out: list[str] = []
  scene = bench_scene()
  names = [n for n in scene if n not in ("motor tile",)]
  for i, a in enumerate(names):
    for b in names[i + 1:]:
      if a.startswith("anchor") and b.startswith("anchor"):
        continue  # alternative positions, only one is used
      v = scene[a].translate(cq.Vector(0, 0, 0.01)).intersect(scene[b]).Volume() if {a, b} != {"seat", "motor"} else 0.0
      if v > 1e-3:
        out.append(f"{a} collides with {b} ({v:.1f} mm^3)")
  arm = lever_arm().assembled
  obstacles = {k: v for k, v in scene.items() if k.startswith(("stop", "anchor"))}

  def hits(angle: float) -> list[str]:
    a = _to_bench(arm, angle)
    return [k for k, v in obstacles.items() if a.intersect(v).Volume() > 1e-3]

  info = {}
  for direction, sign in (("clockwise", -1), ("counter-clockwise", 1)):
    stop_at = None
    for deg in range(1, 60):
      h = hits(sign * deg)
      if h:
        stop_at = (sign * deg, h)
        break
    info[direction] = stop_at
    if stop_at is None:
      out.append(f"arm swings {direction} past 60 deg without hitting a stop")
    elif abs(stop_at[0]) < 5:
      out.append(f"arm only has {abs(stop_at[0]) - 1} deg of free swing {direction} (hits {stop_at[1]})")
    elif not any(k.startswith("stop") for k in stop_at[1]):
      out.append(f"arm hits {stop_at[1]} at {stop_at[0]} deg {direction} before any stop")
  return out, info


def build() -> list[Part]:
  return [motor_seat(), lever_arm(), anchor_bracket(), stop_post(), stop_pad(), motor_tile(),
          tiles.joining_strip(), tiles.tpu_foot(), tiles.cable_clip()]
