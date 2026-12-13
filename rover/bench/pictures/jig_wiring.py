"""Bench step 2 wiring: the Uno encoder jig to the Mega, one USB cable (to the Mega). Drawn as the boards lie on the
bench in the builder's photo: Mega on the left, Uno on the right, USB sockets at the bottom.

    python3 rover/bench/pictures/jig_wiring.py      -> jig_wiring.png next to this file
"""
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Rectangle

P = 2.54  # header pitch, mm
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "jig_wiring.png")

# header columns, top to bottom (None = a gap between headers), as printed on each board with its USB at the bottom
MEGA_LEFT = ["SCL 21", "SDA 20", "RX1 19", "TX1 18", "RX2 17", "TX2 16", "RX3 15", "TX3 14", None,
             "RX0 0", "TX0 1", "2", "3", "4", "5", "6", "7", None, "8", "9", "10", "11", "12", "13", "GND", "AREF"]
MEGA_RIGHT = [f"A{i}" for i in range(15, 7, -1)] + [None] + [f"A{i}" for i in range(7, -1, -1)] + [None] + \
             ["VIN", "GND", "GND", "5V", "3.3V", "RESET", "IOREF"]
UNO_LEFT = ["RX 0", "TX 1", "2", "3", "4", "5", "6", "7", None, "8", "9", "10", "11", "12", "13", "GND", "AREF"]
UNO_RIGHT = [f"A{i}" for i in range(5, -1, -1)] + [None, None] + ["VIN", "GND", "GND", "5V", "3.3V", "RESET", "IOREF"]

# (number, colour, Uno pin, Mega pin, what it carries)
WIRES = [
  (1, "#d62728", "5V", "5V", "power: the Mega feeds the Uno"),
  (2, "#111111", "GND", "GND", "ground, shared"),
  (3, "#ff7f0e", "2", "2", "left wheel A"),
  (4, "#1f77b4", "3", "3", "right wheel A"),
  (5, "#e6c200", "4", "4", "left wheel B"),
  (6, "#2ca02c", "5", "5", "right wheel B"),
]


def header(ax, x, y_top, pins, side):
  """Draw a column of pins; returns {label: (x, y)} (first match wins, so 'GND' is the topmost GND)."""
  where = {}
  y = y_top
  for name in pins:
    if name is not None:
      ax.add_patch(Rectangle((x - 1.0, y - 1.0), 2.0, 2.0, fc="#222", ec="#555", lw=0.4, zorder=3))
      tx = x + 2.0 if side == "left" else x - 2.0
      ax.text(tx, y, name, color="white", fontsize=6.2, va="center", ha="left" if side == "left" else "right",
              zorder=4, family="DejaVu Sans")
      key = name.split()[-1] if side == "left" else name
      where.setdefault(key, (x, y))
    y -= P
  return where


def board(ax, x0, w, h, colour, title, left, right):
  ax.add_patch(FancyBboxPatch((x0, 0), w, h, boxstyle="round,pad=0,rounding_size=2", fc=colour, ec="#0b2340",
                              lw=1.2, zorder=1))
  ax.add_patch(Rectangle((x0 + 8, -6), 12, 16, fc="#b8b8b8", ec="#666", lw=0.8, zorder=2))  # USB-B socket
  ax.add_patch(Rectangle((x0 + w - 16, -4), 10, 13, fc="#222", ec="#444", lw=0.8, zorder=2))  # barrel jack
  ax.text(x0 + w / 2, h * 0.55, title, color="white", fontsize=13, fontweight="bold", ha="center", va="center",
          rotation=90, alpha=0.55, zorder=2)
  pins = {}
  pins.update({("L", k): v for k, v in header(ax, x0 + 2.6, h - 7, left, "left").items()})
  pins.update({("R", k): v for k, v in header(ax, x0 + w - 2.6, h - 7, right, "right").items()})
  return pins


def main():
  fig, ax = plt.subplots(figsize=(11, 9.5), dpi=170)
  mega = board(ax, 0, 53.3, 101.6, "#1f4e9e", "MEGA 2560 (the rover)", MEGA_LEFT, MEGA_RIGHT)
  uno = board(ax, 78, 53.3, 68.6, "#178a99", "UNO (the jig)", UNO_LEFT, UNO_RIGHT)

  def spot(pins, name, power):
    return pins[("R", name)] if power else pins[("L", name)]

  for n, colour, upin, mpin, _ in WIRES:
    power = n <= 2
    for pins in (uno, mega):
      x, y = spot(pins, upin if pins is uno else mpin, power)
      # the marker sits just outside the board edge (staggered so neighbours don't overlap), a lead to the pin
      out = (4.6 + 4.2 * (n % 2)) * (1 if power else -1)
      mx = x + out + (2.6 if power else -2.6)
      ax.add_patch(Circle((x, y), 1.15, fc="none", ec=colour, lw=2.0, zorder=5))
      ax.plot([x + (1.1 if power else -1.1), mx], [y, y], color=colour, lw=2.2, zorder=5, solid_capstyle="round")
      ax.add_patch(Circle((mx, y), 1.75, fc=colour, ec="white", lw=1.0, zorder=6))
      ax.text(mx, y, str(n), color="white" if colour != "#e6c200" else "black", fontsize=7.5,
              fontweight="bold", ha="center", va="center", zorder=7)

  # warning: Mega pins 14-21 are not 2-5
  wx, wy = mega[("L", "16")]
  ax.annotate("NOT these: TX2 16 / RX2 17\nare not pins 2-5", xy=(wx - 1.5, wy), xytext=(-52, wy + 6),
              fontsize=8, color="#b00000", fontweight="bold", va="center",
              arrowprops=dict(arrowstyle="->", color="#b00000", lw=1.2))
  dx, dy = mega[("L", "3")]
  ax.annotate("use these: the plain\n2, 3, 4, 5 under TX0 1", xy=(dx - 12, dy - 1.3), xytext=(-52, dy - 12),
              fontsize=8, color="#0a6b0a", fontweight="bold", va="center",
              arrowprops=dict(arrowstyle="->", color="#0a6b0a", lw=1.2))

  ax.annotate("USB cable from the Jetson\nplugs in HERE (the only cable)", xy=(14, -6), xytext=(-8, -24),
              fontsize=8.5, fontweight="bold", ha="left", arrowprops=dict(arrowstyle="->", lw=1.3))
  ax.annotate("Uno: NO USB cable, nothing in\nthe barrel jack (it runs off wire 1)", xy=(92, -6), xytext=(70, -24),
              fontsize=8.5, fontweight="bold", ha="left", color="#b00000",
              arrowprops=dict(arrowstyle="->", lw=1.3, color="#b00000"))

  # legend: the six wires
  lx, ly = 140, 98
  ax.text(lx, ly + 6, "6 jumper wires (male-male)", fontsize=10.5, fontweight="bold")
  for i, (n, colour, upin, mpin, what) in enumerate(WIRES):
    y = ly - i * 7.5
    ax.add_patch(Circle((lx + 2, y), 2.2, fc=colour, ec="white", lw=1, zorder=6))
    ax.text(lx + 2, y, str(n), color="white" if colour != "#e6c200" else "black", fontsize=8, fontweight="bold",
            ha="center", va="center", zorder=7)
    ax.text(lx + 6, y + 1.2, f"Uno {upin}  →  Mega {mpin}", fontsize=9.5, va="center", fontweight="bold")
    ax.text(lx + 6, y - 2.2, what, fontsize=8, va="center", color="#444")
  ax.text(lx, ly - 6 * 7.5 - 2, "Same number = same wire, both ends.\n"
          "Wires 1, 2 (5V, GND): the POWER header,\nright edge of both boards.\n"
          "Wires 3-6 (pins 2-5): the left edge.\n\n"
          "Order: cable OUT of the Uno first,\nthen the 6 wires, then the cable\ninto the Mega.\n\n"
          "No motors, no motor power:\nnothing can move in this test.", fontsize=8.5, va="top", color="#222")

  ax.set_xlim(-55, 205)
  ax.set_ylim(-30, 108)
  ax.set_aspect("equal")
  ax.axis("off")
  ax.set_title("Rover bench step 2: the Uno pretends to be the wheel encoders (one USB cable)", fontsize=12,
               fontweight="bold")
  fig.savefig(OUT, facecolor="white", bbox_inches="tight", pad_inches=0.15)
  print(OUT)


if __name__ == "__main__":
  main()
