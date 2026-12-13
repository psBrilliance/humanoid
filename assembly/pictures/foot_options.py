"""Usage: ./cad/run python ../hardware/pictures/foot_options.py [out.png]  (from the repo root: ./cad/run cds into cad)
Quick side-view sketches of the foot options (x forward = toe to the right, y up; mm, real leg D sizes).
Made 2026-12-03 in chat with the builder."""
import sys, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon, Circle, Rectangle, FancyBboxPatch, Arc

HEEL, TOE, ANK = -90.0, 70.0, 65.0  # foot from heel to toe; ankle axis 65 above the ground
SOLE, PAD = 6.0, 2.0
GREY, DARK, TPU, SHELL, OK = "#9aa0a6", "#4a4f55", "#e07b39", "#4a90d9", "#2ca02c"

def leg(ax, tilt=0.0):
    ax.add_patch(Rectangle((-11, ANK + 8), 22, 45, color=DARK, zorder=3))              # shin stub
    ax.add_patch(Rectangle((-12, 18), 24, ANK - 18 + 2, color="#6b7177", zorder=3))     # knuckle + cheeks
    ax.add_patch(Circle((0, ANK), 4, color="white", ec="black", zorder=4))               # ankle axis
    ax.add_patch(Rectangle((-82, 8), 9, 26, color="#6b7177", zorder=3))                  # heel posts (rods)
    ax.plot([-77.5, -62], [34, 110], color="#b05a2b", lw=3, zorder=2)                     # push-rod

def ground(ax, contacts):
    ax.axhline(0, color="#8b5e34", lw=2, zorder=1)
    ax.fill_between([-130, 130], -12, 0, color="#d9c3a5", zorder=0)
    for a, b in contacts:
        ax.plot([a, b], [0, 0], color=OK, lw=6, solid_capstyle="butt", zorder=5)

def finish(ax, title, note):
    ax.set_xlim(-130, 130); ax.set_ylim(-14, 185); ax.set_aspect("equal"); ax.axis("off")
    ax.set_title(title, fontsize=12, fontweight="bold", loc="left")
    ax.text(-128, 183, note, fontsize=8.5, va="top")

def flat_sole(ax, y0=0.0):
    ax.add_patch(Rectangle((HEEL, y0), TOE - HEEL, PAD, color=TPU, zorder=3))
    ax.add_patch(Rectangle((HEEL, y0 + PAD), TOE - HEEL, SOLE, color=GREY, ec=DARK, zorder=3))

fig, axs = plt.subplots(4, 2, figsize=(13, 17))
axs = axs.ravel()

# 0 today
ax = axs[0]; flat_sole(ax); leg(ax); ground(ax, [(HEEL, TOE)])
finish(ax, "Today: flat plate (what the sim trained on)", "160 x 80 mm, whole sole on the ground (green = contact).\nStable and simple; looks like a robot.")

# 1 boot shell
ax = axs[1]; flat_sole(ax); leg(ax); ground(ax, [(HEEL, TOE)])
boot = [(HEEL - 3, 2), (HEEL - 6, 30), (-70, 60), (-30, 105), (28, 105), (24, 70), (40, 52), (TOE + 4, 26), (TOE + 6, 10), (TOE + 2, 2)]
ax.add_patch(Polygon(boot, closed=True, fc=SHELL, ec="#1f4e8c", alpha=0.35, lw=2, zorder=6))
ax.text(-52, 52, "printed armour\nboot shell", ha="center", fontsize=9, color="#1f4e8c", zorder=7)
finish(ax, "1. Boot shell (look only)", "Same flat sole underneath, so the ground sees nothing new: no retraining.\nShaped toe cap, heel and ankle cuff; matches the armoured look.")

# 2 arch + pads
ax = axs[2]
arch = [(HEEL, 6), (-50, 6), (-30, 14), (0, 16), (15, 12), (25, 6), (TOE, 6), (TOE, 12), (25, 12), (15, 18), (0, 22), (-30, 20), (-50, 12), (HEEL, 12)]
ax.add_patch(Polygon(arch, closed=True, fc=GREY, ec=DARK, zorder=3))
ax.add_patch(FancyBboxPatch((HEEL, 0), 38, 6, boxstyle="round,pad=0,rounding_size=3", fc=TPU, ec="#8a4313", zorder=4))
ax.add_patch(FancyBboxPatch((25, 0), 45, 6, boxstyle="round,pad=0,rounding_size=3", fc=TPU, ec="#8a4313", zorder=4))
leg(ax); ground(ax, [(HEEL, HEEL + 38), (25, TOE)])
ax.text(-71, -9, "TPU heel pad", ha="center", fontsize=8.5); ax.text(47, -9, "TPU ball pad", ha="center", fontsize=8.5)
ax.annotate("arch", (0, 16), (0, 40), ha="center", fontsize=9, arrowprops=dict(arrowstyle="->"))
finish(ax, "2. Arch + soft heel and ball pads", "Touches down only at the heel and the ball of the foot.\nThe TPU pads cushion each step: less shock into the knee and ankle motors.\nSim: two contact pads instead of one box, then a short fine-tune.")

# 3 rocker
ax = axs[3]
t = np.linspace(0, 1, 60)
xs = HEEL + (TOE - HEEL) * t
bot = 12 * ((xs - (-5)) / 80) ** 2; bot = np.where(xs > 30, 12 * ((xs + 5) / 80) ** 2 + 0.25 * (xs - 30) ** 1.4 / 5, bot)
bot = bot - bot.min()
top = bot + SOLE + PAD
ax.add_patch(Polygon(list(zip(xs, bot)) + list(zip(xs[::-1], top[::-1])), closed=True, fc=GREY, ec=DARK, zorder=3))
leg(ax); c = xs[bot < 1.0]; ground(ax, [(c.min(), c.max())])
ax.annotate("rounded heel", (HEEL + 3, bot[1] + 3), (HEEL - 25, 45), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
ax.annotate("toe curves up", (TOE - 3, bot[-2] + 3), (TOE - 10, 45), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
finish(ax, "3. Rocker sole (like a shoe)", "Rolls heel-to-toe smoothly when walking.\nLess flat contact when standing still = harder to balance.\nSim: curved contact shape, retrain.")

# 4 passive toe hinge (shown at toe-off: heel lifted, toes flat)
ax = axs[4]
th = np.radians(-22); hx = 35.0
R = np.array([[np.cos(th), -np.sin(th)], [np.sin(th), np.cos(th)]])
def rot(pts):  # rotate the rear foot about the hinge (toe-off pose)
    return [tuple(R @ (np.array(p) - [hx, 0]) + [hx, 0]) for p in pts]
rear = rot([(HEEL, 0), (hx - 2, 0), (hx - 2, SOLE + PAD), (HEEL, SOLE + PAD)])
ax.add_patch(Polygon(rear, closed=True, fc=GREY, ec=DARK, zorder=3))
ax.add_patch(Rectangle((hx + 2, 0), TOE - hx - 2, SOLE + PAD, fc=GREY, ec=DARK, zorder=3))
ax.add_patch(Rectangle((hx - 2.5, 1), 5, SOLE, fc=TPU, ec="#8a4313", zorder=4))
ankle = R @ (np.array([0, ANK]) - [hx, 0]) + [hx, 0]
ax.add_patch(Rectangle((ankle[0] - 11, ankle[1] + 8), 22, 45, angle=0, color=DARK, zorder=3))
ax.add_patch(Circle(tuple(ankle), 4, color="white", ec="black", zorder=4))
ax.add_patch(Rectangle((ankle[0] - 12, ankle[1] - 30), 24, 32, color="#6b7177", zorder=3))
ax.add_patch(Rectangle((HEEL, 0), TOE - HEEL, SOLE + PAD, fill=False, ec="#999", ls="--", zorder=2))
ground(ax, [(hx + 2, TOE)])
ax.annotate("TPU flex hinge\n(no motor)", (hx, 7), (hx + 25, 45), fontsize=8.5, arrowprops=dict(arrowstyle="->"))
finish(ax, "4. Passive toe hinge (shown at toe-off)", "The foot bends at the ball as the heel lifts, like a person pushing off.\nLonger, more natural steps; a spring joint the policy must learn.\nTry it in the sim first (with vs without), then print.")

# 5 motorised toes
ax = axs[5]
flat_sole(ax); leg(ax); ground(ax, [(HEEL, TOE)])
ax.plot([35, 35], [0, SOLE + PAD], color="black", lw=2, zorder=5)
ax.add_patch(Circle((40, 30), 22, fc="#c94c4c", ec="#7a1f1f", alpha=0.85, zorder=6))
ax.text(40, 30, "extra\nmotor", ha="center", va="center", color="white", fontsize=9, fontweight="bold", zorder=7)
finish(ax, "5. Motorised toes", "Most human, but a 13th/14th motor (~0.4 kg each, RS01) at the far end of the leg:\nheavier swing, more wiring and more to learn. Not now.")

# 6 size vs human proportions (top view)
ax = axs[6]
ax.add_patch(FancyBboxPatch((HEEL, -40), 160, 80, boxstyle="round,pad=0,rounding_size=12", fc=GREY, ec=DARK, alpha=0.8))
hum = [(-60, -14), (-50, -19), (-10, -20), (30, -22), (45, -20), (50, -8), (48, 8), (40, 18), (20, 20), (-10, 16), (-45, 15), (-60, 10)]
ax.add_patch(Polygon(hum, closed=True, fc="#f2c38f", ec="#a0632a", lw=2, alpha=0.9))
ax.text(10, -62, "grey: today's 160 x 80 mm foot     tan: a human-proportioned foot for 0.71 m (~110 x 40 mm)", ha="center", fontsize=8.5)
ax.set_xlim(-130, 130); ax.set_ylim(-75, 75); ax.set_aspect("equal"); ax.axis("off")
ax.set_title("Size check (seen from above)", fontsize=12, fontweight="bold", loc="left")
ax.text(-128, 68, "Robot feet are oversized on purpose: much easier to balance.\nShrink only after it walks well for real (and in the sim first).", fontsize=8.5, va="top")

axs[7].axis("off")
axs[7].text(0.02, 0.9, "Legend\n\n", fontsize=12, fontweight="bold", va="top")
for i, (col, txt) in enumerate(((GREY, "printed sole (PETG)"), (TPU, "TPU (soft)"), (SHELL, "armour shell (cosmetic)"), (OK, "touches the ground"),
                                ("#b05a2b", "push-rod from the ankle motors"))):
    axs[7].add_patch(Rectangle((0.03, 0.72 - i * 0.09), 0.08, 0.05, color=col, transform=axs[7].transAxes))
    axs[7].text(0.14, 0.745 - i * 0.09, txt, fontsize=11, va="center", transform=axs[7].transAxes)
axs[7].text(0.02, 0.2, "Side views: toe to the right, ankle axis = white circle.\nSketches, to scale, not final designs.", fontsize=10, transform=axs[7].transAxes)

fig.suptitle("Foot options for the 0.71 m humanoid (leg D sizes)", fontsize=15, fontweight="bold")
fig.tight_layout(rect=(0, 0, 1, 0.97))
fig.savefig(sys.argv[1] if len(sys.argv) > 1 else __file__.replace(".py", ".png"), dpi=90)
