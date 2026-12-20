"""The Jetson case buttons: which 40-pin header pin goes where, and one button's circuit (all three are the same).
A map, not to scale. Plan: assembly/JETSON_CASE_ASSEMBLY.md, "Buttons: wiring".

    python3 assembly/pictures/jetson_buttons_header.py      -> jetson_buttons_header.png next to this file

Jumper colours are a suggestion: red = 5 V, black = ground, orange = 3.3 V, and each button's signal jumper in its
ring's colour (purple for the red button, since red means power). Any colour works if it's labelled.
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "jetson_buttons_header.png")

RED, BLACK, ORANGE, PURPLE, BLUE, WHITE = "#d62728", "#111111", "#ff7f0e", "#8e44ad", "#1f5fbf", "#f4f4f4"
YELLOW, GREEN, GREY = "#e8c000", "#1a9a4a", "#555555"
BG, INK, MUTED = "#1b1d22", "#f0f0f0", "#a8adb5"

# pin -> (jumper colour, label)
USED = {
  2: (RED, "5 V  -> converter VIN+"),
  6: (BLACK, "GND -> converter VIN-"),
  17: (ORANGE, "3.3 V -> the 3 resistors"),
  29: (PURPLE, "RED button  (STOP)"),
  30: (BLACK, "GND -> the 3 green wires"),
  31: (BLUE, "BLUE button  (SNAP/MARK)"),
  33: (WHITE, "WHITE button  (SHUTDOWN)"),
}
WARN = {1: "3.3 V: not this one (use 17)", 4: "5 V: leave empty"}
FREE = {3: "keep free (IMU)", 5: "keep free (IMU)", 32: "keep free"}


def header(ax):
  xo, xe, top, dy = 33.0, 38.0, 90.0, 4.15
  ax.add_patch(FancyBboxPatch((xo - 3.2, top - 19 * dy - 3.2), xe - xo + 6.4, 19 * dy + 6.4,
                              boxstyle="round,pad=0,rounding_size=1.2", fc="#2a2d33", ec="#666", lw=1.0))
  ax.text((xo + xe) / 2, top + 6.5, "40-pin header", color=INK, fontsize=11, fontweight="bold", ha="center")
  ax.text((xo + xe) / 2, top + 3.6, "pin 1 end (marked on the board)", color=MUTED, fontsize=7.5, ha="center")
  ax.text(xe + 4.5, top - 19 * dy - 6.5, "(even pins)", color=MUTED, fontsize=7, ha="left")
  ax.text(xo - 4.5, top - 19 * dy - 6.5, "(odd pins)", color=MUTED, fontsize=7, ha="right")
  for n in range(1, 41):
    row = (n - 1) // 2
    odd = n % 2 == 1
    x, y = (xo if odd else xe), top - row * dy
    fc, ec, lw = "#444", "#777", 0.6
    if n in USED:
      fc, ec, lw = USED[n][0], "#ffffff", 1.6
    elif n in WARN:
      fc, ec, lw = "#444", RED, 1.8
    ax.add_patch(Rectangle((x - 1.6, y - 1.6), 3.2, 3.2, fc=fc, ec=ec, lw=lw, zorder=3))
    tc = BLACK if (n in USED and USED[n][0] in (WHITE, ORANGE)) else INK
    ax.text(x, y, str(n), color=tc, fontsize=6.4, fontweight="bold", ha="center", va="center", zorder=4)
    label, colour, weight = None, INK, "bold"
    if n in USED:
      label = USED[n][1]
    elif n in WARN:
      label, colour = WARN[n], "#ff8a80"
    elif n in FREE:
      label, colour, weight = FREE[n], MUTED, "normal"
    if label:
      if odd:
        ax.plot([x - 2.0, x - 4.0], [y, y], color=colour, lw=0.8)
        ax.text(x - 4.6, y, label, color=colour, fontsize=8, fontweight=weight, ha="right", va="center")
      else:
        ax.plot([x + 2.0, x + 4.0], [y, y], color=colour, lw=0.8)
        ax.text(x + 4.6, y, label, color=colour, fontsize=8, fontweight=weight, ha="left", va="center")
  ax.text(xo - 4.6, top - 19 * dy + 2.0, "counting from the far end:\n33 = 4th, 31 = 5th, 29 = 6th\n(odd row)",
          color=MUTED, fontsize=7.2, ha="right", va="center")


def wire(ax, xs, ys, colour, lw=3.0):
  ax.plot(xs, ys, color="#000", lw=lw + 1.6, solid_capstyle="round", zorder=2)
  ax.plot(xs, ys, color=colour, lw=lw, solid_capstyle="round", zorder=3)


def tag(ax, x, y, text, colour=INK, ha="left", size=8.3, weight="bold"):
  ax.text(x, y, text, color=colour, fontsize=size, fontweight=weight, ha=ha, va="center", zorder=5)


def one_button(ax):
  x0 = 70.0
  ax.text(x0 + 25, 96.5, "One button (all three are wired the same)", color=INK, fontsize=11, fontweight="bold",
          ha="center")
  bx, by = x0 + 6, 72.0
  ax.add_patch(Circle((bx, by), 6.0, fc="#222", ec=BLUE, lw=5, zorder=4))
  ax.add_patch(Circle((bx, by), 3.0, fc="#333", ec="#555", lw=1, zorder=5))
  tag(ax, bx, by + 9.0, "button", MUTED, ha="center", size=7.5, weight="normal")
  # LED side: up and right to the converter (12 V)
  wire(ax, [bx + 4.2, bx + 16, bx + 16], [by + 3.0, by + 3.0, by + 13], RED)
  wire(ax, [bx + 5.2, bx + 22, bx + 22], [by + 0.5, by + 0.5, by + 13], BLACK)
  ax.add_patch(FancyBboxPatch((bx + 12, by + 13), 15, 6.5, boxstyle="round,pad=0,rounding_size=1", fc="#0f3a6b",
                              ec="#5b8fd6", lw=1.2, zorder=4))
  tag(ax, bx + 19.5, by + 16.2, "converter", INK, ha="center", size=7.8)
  tag(ax, bx + 29, by + 16.8, "red -> OUT+ nut, black -> OUT- nut", INK, size=8)
  tag(ax, bx + 29, by + 13.6, "12 V: never near the header", "#ff8a80", size=7.8)
  # switch side: yellow down to the signal splice, green down to the GND nut
  sx, sy = bx + 14, 48.0
  wire(ax, [bx - 1.5, bx - 1.5, sx, sx], [by - 5.8, sy + 8, sy + 8, sy], YELLOW)
  wire(ax, [bx - 4.2, bx - 4.2], [by - 4.4, 30.0], GREEN)
  tag(ax, bx + 3.0, sy + 10.2, "yellow", YELLOW, size=7.8)
  tag(ax, bx - 6.0, 40.0, "green", GREEN, ha="right", size=7.8)
  # the splice
  ax.add_patch(Circle((sx, sy), 1.4, fc=INK, ec="#000", zorder=6))
  tag(ax, sx - 2.2, sy - 3.6, "splice: solder +\nheat-shrink", MUTED, ha="right", size=7.2, weight="normal")
  # 10k resistor from the splice to the 3.3 V nut
  wire(ax, [sx, sx + 9], [sy, sy], "#cfcfcf", lw=1.6)
  ax.add_patch(Rectangle((sx + 9, sy - 1.6), 9, 3.2, fc="#d9c7a0", ec="#000", lw=0.8, zorder=4))
  for i, c in enumerate(["#7b3f00", BLACK, ORANGE]):
    ax.add_patch(Rectangle((sx + 10.3 + i * 1.7, sy - 1.6), 0.9, 3.2, fc=c, ec="none", zorder=5))
  wire(ax, [sx + 18, sx + 26], [sy, sy], "#cfcfcf", lw=1.6)
  tag(ax, sx + 13.5, sy - 4.2, "10k (brown black orange)", MUTED, ha="center", size=7.2, weight="normal")
  # 3.3 V nut
  nut(ax, sx + 26, sy - 3, "3.3 V nut", ORANGE)
  tag(ax, sx + 35, sy + 1.6, "+ orange jumper from pin 17", ORANGE, size=7.8)
  tag(ax, sx + 35, sy - 1.6, "+ the other 2 resistors", MUTED, size=7.5, weight="normal")
  # signal jumper from the splice to its pin
  wire(ax, [sx, sx], [sy, 36], BLUE)
  tag(ax, sx + 2.2, 37.5, "its jumper -> its pin\n(blue -> pin 31 here)", BLUE, size=7.8)
  # GND nut
  nut(ax, bx - 7.7, 24.0, "GND nut", GREY)
  tag(ax, bx + 3.0, 27.6, "+ black jumper from pin 30", INK, size=7.8)
  tag(ax, bx + 3.0, 24.4, "+ the other 2 greens", MUTED, size=7.5, weight="normal")


def nut(ax, x, y, text, colour):
  ax.add_patch(FancyBboxPatch((x, y), 7.5, 6, boxstyle="round,pad=0,rounding_size=0.8", fc="#e6e6e6", ec=colour,
                              lw=2.2, zorder=4))
  tag(ax, x + 3.75, y + 3.0, text.split()[0], "#111", ha="center", size=7.4)
  tag(ax, x + 3.75, y - 1.8, "lever nut", MUTED, ha="center", size=6.6, weight="normal")


def table(ax):
  x0, y0 = 70.0, 14.0
  rows = [("ring", "jumper", "pin", "job"),
          ("red", "purple", "29", "STOP"),
          ("blue", "blue", "31", "SNAP / MARK"),
          ("white", "white", "33", "SHUTDOWN")]
  cols = [0, 12, 24, 32]
  ring = {"red": RED, "blue": BLUE, "white": WHITE}
  jump = {"purple": PURPLE, "blue": BLUE, "white": WHITE}
  for r, row in enumerate(rows):
    y = y0 - r * 3.6
    for c, val in enumerate(row):
      colour = INK if r else MUTED
      if r and c == 0:
        colour = ring[val]
      if r and c == 1:
        colour = jump[val]
      tag(ax, x0 + cols[c], y, val, colour, size=8.5 if r else 7.8, weight="bold" if r else "normal")
  tag(ax, x0 + 48, y0 - 1.8, "Before any jumper goes on the Jetson:\nyellow and green read 0 V with the ring lit\n"
      "(black probe on OUT-), pressed and released.", "#ff8a80", size=7.8)


def main():
  fig, ax = plt.subplots(figsize=(14, 9.2), dpi=130)
  fig.patch.set_facecolor(BG)
  ax.set_facecolor(BG)
  ax.set_xlim(0, 140)
  ax.set_ylim(-1, 100)
  ax.set_aspect("equal")
  ax.axis("off")
  header(ax)
  one_button(ax)
  table(ax)
  fig.savefig(OUT, facecolor=BG, bbox_inches="tight", pad_inches=0.15)
  print(OUT)


if __name__ == "__main__":
  main()
