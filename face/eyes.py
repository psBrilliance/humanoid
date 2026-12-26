"""The robot's LED eyes: what to draw on the 64 x 32 panel, frame by frame.

Plain Python that runs on the MatrixPortal S3 (CircuitPython: code.py) and on a PC (preview.py, the tests, the CAD
picture). So: no numpy, no dataclasses, no random.Random (CircuitPython has none of them).

Pixels: x 0..63 left to right as you face the robot, y 0..31 top to bottom. An eye is drawn as horizontal runs
(y, x0, x1), both ends included: few to compute, and the MatrixPortal fills each run in one call.
"""
import math

W, H = 64, 32  # the panel's pixels
VISIBLE = (2, 2, 61, 29)  # x0, y0, x1, y1: the pixels the head's window shows (cad: head/face.py WINDOW)
EYE_W, EYE_H, EYE_R = 18.0, 20.0, 6.0  # an open, neutral eye: width, height, corner radius (pixels)
CENTRES = (18.0, 46.0)  # each eye's middle, x (as you face it: the robot's right eye is on your left)
CY = 16.0
LOOK_X, LOOK_Y = 7.0, 3.0  # how far the eyes move for a full glance (pixels)
BLINK = (0.07, 0.03, 0.08)  # closing, shut, opening (s)
COLOURS = {"cyan": (0, 200, 255), "white": (210, 210, 210), "amber": (255, 120, 0), "green": (0, 255, 70),
           "red": (255, 20, 0), "pink": (255, 60, 160)}
# mood: (width, height, corner radius, lid at the inner corner, lid at the outer corner (fractions of the height
# cut off the top), happy (cheek cut from below))
MOODS = {
  "neutral": (EYE_W, EYE_H, EYE_R, 0.0, 0.0, False),
  "happy": (EYE_W, EYE_H, EYE_R, 0.0, 0.0, True),
  "sad": (EYE_W, EYE_H, EYE_R, 0.05, 0.45, False),
  "angry": (EYE_W, EYE_H, EYE_R, 0.50, 0.08, False),
  "sleepy": (EYE_W, EYE_H, EYE_R, 0.55, 0.55, False),
  "surprised": (20.0, 22.0, 9.0, 0.0, 0.0, False),
}
HELP = ("commands: look X Y (-1..1; 'look' alone = back to wandering) | mood " + "/".join(MOODS) +
        " | colour " + "/".join(COLOURS) + " or R,G,B | blink | auto on/off | sleep | wake | help")


class Rand:
  """A small repeatable random source (an LCG): CircuitPython's random has no seeded instances."""

  def __init__(self, seed=1):
    self.s = (seed * 2654435761 + 1) & 0xFFFFFFFF

  def random(self):
    self.s = (self.s * 1664525 + 1013904223) & 0xFFFFFFFF
    return self.s / 4294967296.0

  def uniform(self, a, b):
    return a + (b - a) * self.random()


def _span(x_left, x_right):
  """The pixels whose centres lie between x_left and x_right."""
  return math.ceil(x_left - 0.5), math.floor(x_right - 0.5)


def eye_runs(cx, cy, w, h, r, lid_in, lid_out, happy, inner_right):
  """One eye's runs. inner_right: its inner corner (the nose side) is on its right as you face it."""
  runs = []
  if h < 1.0:
    h = 1.0
  rr = min(r, w / 2, h / 2)
  top, bottom = cy - h / 2, cy + h / 2
  left, right = cx - w / 2, cx + w / 2
  x_in, x_out = (right, left) if inner_right else (left, right)
  d_in, d_out = lid_in * h, lid_out * h
  m = (d_out - d_in) / (x_out - x_in)  # the lid's slope, pixels down per pixel along
  cheek_r = w * 0.62  # happy: a circle from below leaves an arch, its top band ~30% of the eye's height
  cheek_y = top + h * 0.3 + cheek_r
  for y in range(max(0, math.floor(top)), min(H, math.ceil(bottom) + 1)):
    py = y + 0.5
    if py < top or py > bottom:
      continue
    d = (top + rr - py) if py < top + rr else (py - (bottom - rr)) if py > bottom - rr else 0.0
    inset = rr - math.sqrt(max(0.0, rr * rr - d * d))
    xl, xr = left + inset, right - inset
    if lid_in or lid_out:  # keep what lies below the lid line
      if m == 0:
        if py < top + d_in:
          continue
      else:
        x_lim = x_in + (py - top - d_in) / m  # where the lid crosses this row
        if m > 0:  # the lid lies lower to the right: the row is open left of x_lim
          xr = min(xr, x_lim)
        else:  # lower to the left: open right of it
          xl = max(xl, x_lim)
    x0, x1 = _span(xl, xr)
    parts = [(x0, x1)]
    if happy and abs(py - cheek_y) < cheek_r:
      half = math.sqrt(cheek_r * cheek_r - (py - cheek_y) ** 2)
      parts = [(x0, min(x1, math.floor(cx - half - 0.5))), (max(x0, math.ceil(cx + half - 0.5)), x1)]
    for a, b in parts:
      a, b = max(a, 0), min(b, W - 1)
      cut = lid_in or lid_out or happy
      if b - a >= (2 if cut else 0):  # under a lid or cheek, a 1-2 pixel tip at a corner reads as a speck
        runs.append((y, a, b))
  return runs


class Face:
  """The eyes' state: mood, colour, where they look, blinking. update(t) with the time in seconds, then runs()."""

  def __init__(self, seed=1):
    self.rnd = Rand(seed)
    self.mood = "neutral"
    self.colour = COLOURS["cyan"]
    self.gx = self.gy = 0.0  # where the eyes are, -1..1
    self.tx = self.ty = 0.0  # where they're going
    self.auto = True  # wander by themselves
    self.asleep = False
    self.t = 0.0
    self.blink_at = 2.0  # next blink (s)
    self.blink_t0 = -10.0
    self.glance_at = 1.5
    self.hold_until = 0.0  # a commanded look holds this long before wandering again
    self.pending_mood = None  # a new mood switches mid-blink

  # --- commands (from code.py's serial line, or the robot's computer later) -------------------------------------
  def command(self, line, t=None):
    t = self.t if t is None else t
    words = line.strip().lower().replace(",", " , ").split()
    if not words:
      return ""
    cmd, args = words[0], [w for w in words[1:] if w != ","]
    try:
      if cmd == "look":
        if not args:
          self.hold_until = t
          return "ok: wandering"
        self.tx, self.ty = _clamp(float(args[0])), _clamp(float(args[1]) if len(args) > 1 else 0.0)
        self.hold_until = t + 5.0
        return "ok: look %.2f %.2f" % (self.tx, self.ty)
      if cmd == "mood":
        if args and args[0] in MOODS:
          self.pending_mood = args[0]
          self.blink(t)
          return "ok: mood " + args[0]
        return "error: moods are " + "/".join(MOODS)
      if cmd in ("colour", "color"):
        if args and args[0] in COLOURS:
          self.colour = COLOURS[args[0]]
        elif len(args) == 3:
          self.colour = tuple(max(0, min(255, int(a))) for a in args)
        else:
          return "error: colours are " + "/".join(COLOURS) + ", or R,G,B"
        return "ok: colour %d,%d,%d" % self.colour
      if cmd == "blink":
        self.blink(t)
        return "ok: blink"
      if cmd == "auto":
        self.auto = not (args and args[0] == "off")
        return "ok: auto " + ("on" if self.auto else "off")
      if cmd == "sleep":
        self.asleep = True
        return "ok: asleep"
      if cmd == "wake":
        self.asleep = False
        self.blink(t)
        return "ok: awake"
      if cmd == "help":
        return HELP
    except (ValueError, IndexError):
      return "error: " + HELP
    return "error: unknown command '" + cmd + "'; " + HELP

  def blink(self, t):
    self.blink_t0 = t

  # --- time ---------------------------------------------------------------------------------------------------
  def update(self, t):
    dt = max(0.0, min(0.1, t - self.t))
    self.t = t
    if t >= self.blink_at and t - self.blink_t0 > sum(BLINK):
      self.blink_t0 = t
      double = self.rnd.random() < 0.15
      self.blink_at = t + (0.35 if double else self.rnd.uniform(2.0, 6.0))
    if self.auto and t >= self.hold_until and t >= self.glance_at:
      if self.rnd.random() < 0.45:
        self.tx, self.ty = 0.0, 0.0
      else:
        self.tx, self.ty = self.rnd.uniform(-0.8, 0.8), self.rnd.uniform(-0.6, 0.6)
      self.glance_at = t + self.rnd.uniform(1.2, 4.0)
    k = min(1.0, dt * 14.0)  # quick, like an eye's jump
    self.gx += (self.tx - self.gx) * k
    self.gy += (self.ty - self.gy) * k
    if self.pending_mood and self.openness() < 0.2:
      self.mood, self.pending_mood = self.pending_mood, None
    elif self.pending_mood and t - self.blink_t0 > sum(BLINK):
      self.mood, self.pending_mood = self.pending_mood, None

  def openness(self):
    """1 open .. 0 shut, through a blink."""
    if self.asleep:
      return 0.08
    a = self.t - self.blink_t0
    c, s, o = BLINK
    if a < 0 or a > c + s + o:
      return 1.0
    if a < c:
      return 1.0 - a / c
    if a < c + s:
      return 0.0
    return (a - c - s) / o

  def runs(self):
    w, h, r, lid_in, lid_out, happy = MOODS[self.mood]
    h = h * self.openness()
    out = []
    for i, cx in enumerate(CENTRES):
      squeeze = 1.0 - 0.12 * abs(self.gx) * (1 if (self.gx > 0) == (i == 0) else 0)  # the far eye looks narrower
      ew = w * squeeze
      x = _within(cx + self.gx * LOOK_X, VISIBLE[0] + ew / 2, VISIBLE[2] + 1 - ew / 2)  # stay in the window
      y = _within(CY + self.gy * LOOK_Y, VISIBLE[1] + h / 2, VISIBLE[3] + 1 - h / 2)
      out += eye_runs(x, y, ew, h, r, lid_in, lid_out, happy, inner_right=(i == 0))
    return out

  def rgb(self, brightness=1.0):
    """The colour as 0xRRGGBB, scaled (the panel draws less current dimmer)."""
    r, g, b = (int(c * brightness) for c in self.colour)
    return (r << 16) | (g << 8) | b


def _clamp(v):
  return max(-1.0, min(1.0, v))


def _within(v, lo, hi):
  return max(lo, min(hi, v))


def frame(face):
  """The panel as a bytearray, W x H, 1 where an eye is lit (for the preview and the tests)."""
  buf = bytearray(W * H)
  for y, x0, x1 in face.runs():
    for x in range(x0, x1 + 1):
      buf[y * W + x] = 1
  return buf
