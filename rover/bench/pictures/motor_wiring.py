"""Bench step 3 wiring: one wheel motor (the kit's JGA25-371, 6-wire cable) on one BTS7960 (IBT-2) driver, driven by
the Mega, the motor on the 12 V adapter. Drawn as a map, not to scale: same colour = the same wire.

    python3 rover/bench/pictures/motor_wiring.py      -> motor_wiring.png next to this file

Pins: rover/firmware/README.md (driver.type "two_pwm": left forward PWM D9, reverse D10; left encoder A D2, B D4).
The cable's colours (the builder's photo, 2026-12-17, plug order): white, blue, green, yellow, black, red. The board's
two outer pins go to the motor tabs, so white + red are the motor; blue/black should be the encoder's 5 V/GND and
yellow/green its two signals (one seller's manual; prove it with the meter first, assembly/ROVER_ASSEMBLY.md).
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle
import matplotlib.patheffects as pe

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motor_wiring.png")

WHITE, BLUE, GREEN, YELLOW, BLACK, RED = "#f4f4f4", "#1f5fbf", "#1a9a4a", "#e8c000", "#111111", "#d62728"
JUMP = "#8e44ad"   # jumper wires the builder adds (any colour)
FIVE = "#ff7f0e"   # 5 V jumpers


def box(ax, x0, y0, x1, y1, fc, ec, title, sub=None, tc="white"):
  ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle="round,pad=0,rounding_size=2.5", fc=fc, ec=ec,
                              lw=1.4, zorder=1))
  ax.text((x0 + x1) / 2, y1 - 4.5, title, color=tc, fontsize=10.5, fontweight="bold", ha="center", va="center",
          zorder=2)
  if sub:
    ax.text((x0 + x1) / 2, y1 - 9.5, sub, color=tc, fontsize=7.2, ha="center", va="center", zorder=2, alpha=0.9)


def pin(ax, x, y, label, side, colour="#222"):
  """A pin on a box edge; the label goes inside the box."""
  ax.add_patch(Rectangle((x - 1.3, y - 1.3), 2.6, 2.6, fc=colour, ec="#999", lw=0.5, zorder=6))
  ax.text(x - 2.8 if side == "right" else x + 2.8, y, label, color="white", fontsize=7.6, fontweight="bold",
          va="center", ha="right" if side == "right" else "left", zorder=6)


def wire(ax, pts, colour, lw=2.6):
  xs, ys = zip(*pts)
  edge = "#555" if colour == WHITE else "white"
  ax.plot(xs, ys, color=colour, lw=lw, zorder=4, solid_capstyle="round", solid_joinstyle="round",
          path_effects=[pe.Stroke(linewidth=lw + 2.6, foreground=edge), pe.Normal()])


def wago(ax, x, y, h=7.0, label="WAGO", w=8.0):
  ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h, boxstyle="round,pad=0,rounding_size=1.2", fc="#ff9f1c",
                              ec="#7a4a00", lw=1.0, zorder=5))
  ax.text(x, y, label, fontsize=5.6, fontweight="bold", ha="center", va="center", zorder=6)


def main():
  fig, ax = plt.subplots(figsize=(13, 8.6), dpi=160)

  # ---- the boards
  box(ax, 0, 10, 44, 124, "#1f4e9e", "#0b2340", "ARDUINO MEGA", "the rover's drive board")
  box(ax, 110, 66, 165, 124, "#7a1f1f", "#3d0d0d", "BTS7960 driver", "(IBT-2)")
  box(ax, 200, 90, 252, 116, "#2b2b2b", "#000", "12 V 3 A adapter", "motor power ONLY")
  box(ax, 200, 8, 252, 72, "#9aa3ab", "#4a5158", "WHEEL MOTOR", "JGA25-371 + encoder", tc="#111")

  mega = {"9": 108, "10": 103, "5V": 90, "GND": 73, "4": 39, "2": 31, "GND ": 23}
  names = {"9": "D9", "10": "D10", "5V": "5V", "GND": "GND", "4": "D4", "2": "D2", "GND ": "GND"}
  for k, y in mega.items():
    pin(ax, 44, y, names[k], "right")
  drv_l = {"RPWM": 108, "LPWM": 103, "R_EN": 98, "L_EN": 93, "R_IS": 88, "L_IS": 83, "VCC": 78, "GND": 73}
  for k, y in drv_l.items():
    pin(ax, 110, y, k, "left")
  drv_r = {"B+": 106, "B-": 98, "M+": 82, "M-": 74}
  for k, y in drv_r.items():
    pin(ax, 165, y, k, "right", colour="#2d6a2d")
  ax.text(137, 63, "screw terminals on the right:\nB = battery/supply, M = motor", fontsize=6.6, ha="center",
          va="top", color="#3d0d0d")
  sup = {"+": 106, "-": 98}
  for k, y in sup.items():
    pin(ax, 200, y, k, "left", colour="#2d6a2d")
  plug = {"white": (55, WHITE), "blue": (47, BLUE), "green": (39, GREEN), "yellow": (31, YELLOW),
          "black": (23, BLACK), "red": (15, RED)}
  for k, (y, c) in plug.items():
    ax.add_patch(Rectangle((200 - 1.3, y - 1.3), 2.6, 2.6, fc=c, ec="#333", lw=0.6, zorder=6))
    ax.text(203, y, k, fontsize=7.4, va="center", ha="left", fontweight="bold", color="#111", zorder=6)
  ax.text(226, 33, "6-pin plug\n(top to bottom\nas it sits in\nthe plug)", fontsize=6.6, ha="left", va="center",
          color="#222")

  # ---- the Mega to the driver: 2 signals, 5 V, ground (jumpers)
  wire(ax, [(44, 108), (110, 108)], JUMP)                       # D9 -> RPWM
  wire(ax, [(44, 103), (110, 103)], JUMP)                       # D10 -> LPWM
  wire(ax, [(44, 73), (110, 73)], BLACK)                        # GND -> GND (joins the grounds)
  # 5 V: one lever nut feeds the driver's VCC, R_EN, L_EN and the encoder's blue
  wago(ax, 69, 90, h=21, label="WAGO\n\n5 V\n\n(5 in)", w=11)
  wire(ax, [(44, 90), (63.5, 90)], FIVE)
  wire(ax, [(110, 98), (74.5, 98)], FIVE)
  wire(ax, [(110, 93), (74.5, 93)], FIVE)
  wire(ax, [(110, 78), (92, 78), (92, 86), (74.5, 86)], FIVE)
  wire(ax, [(200, 47), (84, 47), (84, 82), (74.5, 82)], BLUE)   # encoder 5 V
  ax.text(129, 85.5, "<- leave\n    empty", fontsize=6.6, ha="left", va="center", color="white")

  # ---- the encoder signals and ground: cable wire -> lever nut -> jumper -> Mega
  for y, c in ((39, GREEN), (31, YELLOW), (23, BLACK)):
    wire(ax, [(200, y), (44, y)], c)
    wago(ax, 150, y)

  # ---- motor power: the adapter to B+/B-, the motor's red/white to M+/M-
  wire(ax, [(165, 106), (200, 106)], RED, lw=3.4)
  wire(ax, [(165, 98), (200, 98)], BLACK, lw=3.4)
  wire(ax, [(200, 55), (188, 55), (188, 74), (165, 74)], WHITE, lw=3.0)
  wire(ax, [(200, 15), (196, 15), (196, 3), (260, 3), (260, 82), (165, 82)], RED, lw=3.0)

  # ---- callouts
  ax.text(57, 112, "jumpers", fontsize=7, color=JUMP, fontweight="bold")
  ax.text(118, 14, "each thin cable wire -> its own lever nut -> half a jumper -> the Mega", fontsize=7,
          ha="center", color="#7a4a00", fontweight="bold")
  ax.annotate("USB to the Jetson\n(powers the Mega;\nthe only cable in it)", xy=(0, 50), xytext=(-46, 50),
              fontsize=8, fontweight="bold", va="center", arrowprops=dict(arrowstyle="->", lw=1.3))
  ax.annotate("into the SWITCHED power\nstrip: OFF until the test", xy=(252, 103), xytext=(262, 113),
              fontsize=8, fontweight="bold", color="#b00000", va="center",
              arrowprops=dict(arrowstyle="->", lw=1.3, color="#b00000"))
  ax.text(262, 96, "barrel plug -> screw-terminal\nadapter; check + with the\nmeter before connecting", fontsize=7,
          va="top", color="#333")
  ax.text(4, 60, "Pins 2, 4, 9, 10: the\nplain digital pins (not\n14-21). 5V and GND:\nthe power header.\n"
          "Where they sit:\njig_wiring.png", fontsize=6.6, color="white", va="center")

  # ---- the rules, bottom
  rules = ("1. The 12 V wires (B+, B-, M+, M-) never touch the Mega, the 5 V lever nut or the Jetson.\n"
           "2. The adapter's minus goes to B- only. The Mega's ground meets the driver through the GND jumper.\n"
           "3. Meter checks on the motor cable come first (the guide, step C1). No power until they pass.\n"
           "4. The motor lies on the table, wheel off it (or wheel removed). Hands clear; power strip in reach.")
  ax.text(-46, -6, rules, fontsize=8.6, va="top", ha="left", color="#111", linespacing=1.55)

  ax.set_xlim(-50, 300)
  ax.set_ylim(-34, 128)
  ax.set_aspect("equal")
  ax.axis("off")
  ax.set_title("Rover bench step 3: one wheel motor on one BTS7960 (the LEFT side's pins)", fontsize=12.5,
               fontweight="bold")
  fig.savefig(OUT, facecolor="white", bbox_inches="tight", pad_inches=0.15)
  print(OUT)


if __name__ == "__main__":
  main()
