"""The four hand-held poses of the ankle calibration, drawn from robstride_move's linkage (2026-12-07: runs 167 / 169
had toe up / down mixed: on this foot the HEEL is the long end)."""
import math, sys, types
sys.modules.setdefault("serial", types.ModuleType("serial"))
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[2] / "pi"))
import robstride_move as rm
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon, FancyArrowPatch

D = math.radians
HEEL, TOE, ANKLE_H, SOLE_T, FOOT_W = 90.0, 70.0, 65.0, 8.0, 80.0
G = rm.ANKLE_GEOM


def pitch_pt(x, z, p):  # a foot point (pitch frame, level) turned by pitch p (+ = toe down)
  return math.cos(p) * x + math.sin(p) * z, -math.sin(p) * x + math.cos(p) * z


def crank_pin(name, th):
  g = G[name]
  return g["cx"] + g["arm"] * rm.ANKLE_RC * math.cos(th), g["cz"] - rm.ANKLE_RC * math.sin(th)


def side(ax, pitch_deg, title, note, toe_arrow=None):
  p = D(pitch_deg)
  th = rm.ankle_ik(p, 0.0)
  ax.add_patch(Polygon([(-9, 240), (9, 240), (9, 5), (-9, 5)], fc="#bbbbbb", ec="#777", zorder=1))  # shin
  ax.text(14, 225, "shin", fontsize=9, color="#555")
  for name, lab, col in (("hi", "M04\ncalf motor\n(behind)", "#4a6fa5"), ("lo", "M05", "#4a6fa5")):
    g = G[name]
    ax.add_patch(Circle((g["cx"], g["cz"]), 39.25, fc="#dfe7f2", ec=col, lw=1.5, zorder=2))
    ax.text(g["cx"], g["cz"], lab, ha="center", va="center", fontsize=8, color="#23395d", zorder=3)
  for name, col in (("hi", "#c0392b"), ("lo", "#e67e22")):
    g = G[name]
    pin = crank_pin(name, th[0 if name == "hi" else 1])
    fx, _fy, fz = rm.ankle_foot_point(g["fy"], p, 0.0)
    ax.plot([g["cx"], pin[0]], [g["cz"], pin[1]], color="#222", lw=5, solid_capstyle="round", zorder=4)  # crank
    ax.plot([pin[0], fx], [pin[1], fz], color=col, lw=2.5, zorder=4)  # rod
  ax.text(-62, 30, "long rod", color="#c0392b", fontsize=8, rotation=90)
  sole = [pitch_pt(x, z, p) for x, z in ((-HEEL, -ANKLE_H), (TOE, -ANKLE_H), (TOE, -ANKLE_H - SOLE_T), (-HEEL, -ANKLE_H - SOLE_T))]
  post = [pitch_pt(x, z, p) for x, z in ((-12, 8), (12, 8), (12, -ANKLE_H), (-12, -ANKLE_H))]
  ax.add_patch(Polygon(post, fc="#d9d9d9", ec="#888", zorder=2))
  fx0 = rm.ANKLE_FOOT_X  # the heel posts: the rods' balls sit on them, at the pitch axis' height when level
  hp = [pitch_pt(x, z, p) for x, z in ((fx0 - 7, 6), (fx0 + 7, 6), (fx0 + 7, -ANKLE_H), (fx0 - 7, -ANKLE_H))]
  ax.add_patch(Polygon(hp, fc="#2b2b2b", ec="#111", zorder=3))
  ax.text(*pitch_pt(fx0 - 10, -30, p), "heel\npost", ha="right", va="center", fontsize=7, color="#333")
  ax.add_patch(Polygon(sole, fc="#f2f2f2", ec="#333", lw=2, zorder=5))
  ax.add_patch(Circle((0, 0), 4, fc="#333", zorder=6))
  hx, hz = pitch_pt(-HEEL, -ANKLE_H - SOLE_T - 14, p)
  tx, tz = pitch_pt(TOE, -ANKLE_H - SOLE_T - 14, p)
  ax.text(hx, hz, "HEEL\n(long end)", ha="center", va="top", fontsize=9, fontweight="bold")
  ax.text(tx, tz, "TOE\n(short end)", ha="center", va="top", fontsize=9, fontweight="bold", color="#1a7f37")
  if toe_arrow:
    a0 = pitch_pt(TOE + 8, -ANKLE_H, 0.0)
    a1 = pitch_pt(TOE + 8, -ANKLE_H, p)
    ax.add_patch(FancyArrowPatch(a0, a1, connectionstyle=f"arc3,rad={0.3 if pitch_deg < 0 else -0.3}", arrowstyle="-|>",
                                 mutation_scale=18, lw=2, color="#1a7f37", zorder=7))
  if pitch_deg:
    ax.plot([0, 120 * math.cos(0)], [-ANKLE_H, -ANKLE_H], ls=":", color="#999", lw=1)  # level reference
  ax.set_title(title, fontsize=12, fontweight="bold")
  ax.text(-40, -175, note, ha="center", va="top", fontsize=9, wrap=True)
  ax.set_xlim(-150, 130); ax.set_ylim(-215, 250); ax.set_aspect("equal"); ax.axis("off")


def front(ax, roll_deg, title, note):
  r = D(roll_deg)
  ax.add_patch(Polygon([(-20, 240), (20, 240), (20, 5), (-20, 5)], fc="#bbbbbb", ec="#777", zorder=1))
  ax.text(28, 225, "shin", fontsize=9, color="#555")
  th = rm.ankle_ik(0.0, r)
  for name, col, lab in (("hi", "#c0392b", "long rod\n(to M04)"), ("lo", "#e67e22", "short rod\n(to M05)")):
    g = G[name]
    pin = crank_pin(name, th[0 if name == "hi" else 1])
    fx, fy, fz = rm.ankle_foot_point(g["fy"], 0.0, r)
    ax.plot([g["y"], fy], [pin[1], fz], color=col, lw=2.5, zorder=4)
    ax.text(g["y"] + (8 if g["y"] > 0 else -8), pin[1] + 6, lab, color=col, fontsize=8, ha="left" if g["y"] > 0 else "right")
  def rp(y, z):  # roll about the axis ANKLE_DROP below the pitch axis (+ = the long rod's side up)
    zz = z + rm.ANKLE_DROP
    return math.cos(r) * y - math.sin(r) * zz, math.sin(r) * y + math.cos(r) * zz - rm.ANKLE_DROP
  sole = [rp(y, z) for y, z in ((-FOOT_W / 2, -ANKLE_H), (FOOT_W / 2, -ANKLE_H), (FOOT_W / 2, -ANKLE_H - SOLE_T), (-FOOT_W / 2, -ANKLE_H - SOLE_T))]
  ax.add_patch(Polygon(sole, fc="#f2f2f2", ec="#333", lw=2, zorder=5))
  for fy0 in (G["hi"]["fy"], G["lo"]["fy"]):  # heel posts up to the balls
    ax.add_patch(Polygon([rp(fy0 + dy, z) for dy, z in ((-7, 6), (7, 6), (7, -ANKLE_H), (-7, -ANKLE_H))], fc="#2b2b2b", ec="#111", zorder=3))
  ax.add_patch(Polygon([rp(dy, z) for dy, z in ((-12, -rm.ANKLE_DROP), (12, -rm.ANKLE_DROP), (12, -ANKLE_H), (-12, -ANKLE_H))],
                       fc="#d9d9d9", ec="#888", zorder=2))
  ax.add_patch(Circle((0, -rm.ANKLE_DROP), 3, fc="#333", zorder=6))
  ax.plot([-60, 60], [-ANKLE_H, -ANKLE_H], ls=":", color="#999", lw=1)
  up = rp(FOOT_W / 2 + 6, -ANKLE_H)
  ax.add_patch(FancyArrowPatch((up[0], -ANKLE_H - 6), (up[0], up[1] + 4), arrowstyle="-|>", mutation_scale=18, lw=2,
                               color="#1a7f37", zorder=7))
  ax.text(up[0] + 4, up[1] - 30, "long rod's\nside UP", color="#1a7f37", fontsize=9, fontweight="bold")
  ax.set_title(title, fontsize=12, fontweight="bold")
  ax.text(0, -175, note, ha="center", va="top", fontsize=9)
  ax.set_xlim(-140, 140); ax.set_ylim(-215, 250); ax.set_aspect("equal"); ax.axis("off")


fig, axs = plt.subplots(1, 4, figsize=(17, 7.2))
side(axs[0], 0.0, "1. LEVEL", "sole at right angles to the shin\n(not to the floor: the shin hangs a bit tilted).\nMove the foot there and hold it still.")
side(axs[1], -35.0, "2. TOE UP to its stop", "the SHORT end lifts toward the front\nof the shin, ~35 deg, until it stops.\nHold it gently against the stop.", toe_arrow=True)
side(axs[2], 20.0, "3. TOE DOWN ~20 deg", "the short end goes down ~20 deg.\nIts stop horn is broken: stop there by eye,\ndon't push further (the short rod meets the shin).", toe_arrow=True)
front(axs[3], 15.0, "4. OUTER EDGE UP to its stop", "seen from the toe end: roll the foot so the\nLONG rod's side goes up, ~15 deg, until it stops.\nThen LET GO when it says so.")
fig.suptitle("Ankle swing hand poses (side views: the calf motor M04 is behind the shin; the HEEL is the long end, under it)",
             fontsize=12)
fig.tight_layout()
fig.savefig(__import__("pathlib").Path(__file__).resolve().with_name("ankle_hand_poses.png"), dpi=85)
for name in ("hi", "lo"):  # sanity: rod lengths as drawn (3D)
  th = rm.ankle_ik(D(-35), 0.0)[0 if name == "hi" else 1]
  pin = crank_pin(name, th); g = G[name]; fx, fy, fz = rm.ankle_foot_point(g["fy"], D(-35), 0.0)
  print(name, "rod", round(math.dist((pin[0], g["y"], pin[1]), (fx, fy, fz)), 2), "should be", g["rod"])

# 2026-12-07 (after run 172): the calibration is now "circle the foot, then end on the corner"; the corner, two views
fig2, axs2 = plt.subplots(1, 2, figsize=(10, 7.2))
side(axs2[0], -35.0, "END: toe UP to its stop ...", "seen from the side: the SHORT end (the toe)\nlifted toward the front of the shin,\nagainst its stop", toe_arrow=True)
front(axs2[1], 15.0, "... AND the long rod's side UP", "seen from the toe end: at the same time,\nroll the LONG rod's side up against its stop.\nHold still until it says 'got it', then LET GO.")
fig2.suptitle("First circle the foot around its whole range (toe down only ~20 deg: its stop is broken), then END like this, both at once",
              fontsize=11)
fig2.tight_layout()
fig2.savefig(__import__("pathlib").Path(__file__).resolve().with_name("ankle_end_corner.png"), dpi=85)
