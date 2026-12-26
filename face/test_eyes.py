"""The eyes' logic (eyes.py), on a PC: python3 -m unittest test_eyes (from face/), or ./check face."""
import ast
import unittest
from pathlib import Path

import eyes

HERE = Path(__file__).resolve().parent
CIRCUITPY_OK = {"math", "sys", "time", "board", "displayio", "framebufferio", "rgbmatrix", "supervisor", "bitmaptools",
                "eyes"}


def lit(face):
  return sum(eyes.frame(face))


class TestShapes(unittest.TestCase):
  def test_every_mood_and_glance_stays_in_the_window(self):
    x0, y0, x1, y1 = eyes.VISIBLE
    for mood in eyes.MOODS:
      for gx in (-1.0, -0.5, 0.0, 0.5, 1.0):
        for gy in (-1.0, 0.0, 1.0):
          f = eyes.Face()
          f.mood, f.gx, f.gy = mood, gx, gy
          runs = f.runs()
          self.assertTrue(runs, (mood, gx, gy))
          for y, a, b in runs:
            self.assertTrue(y0 <= y <= y1 and x0 <= a <= b <= x1, (mood, gx, gy, y, a, b))

  def test_the_eyes_mirror_each_other(self):
    for mood in ("neutral", "happy", "sad", "angry", "sleepy", "surprised"):
      f = eyes.Face()
      f.mood = mood
      left = {(y, a, b) for y, a, b in f.runs() if b < eyes.W // 2}
      right = {(y, eyes.W - 1 - b, eyes.W - 1 - a) for y, a, b in f.runs() if a >= eyes.W // 2}
      self.assertEqual(left, right, mood)

  def test_moods_differ(self):
    frames = set()
    for mood in eyes.MOODS:
      f = eyes.Face()
      f.mood = mood
      frames.add(bytes(eyes.frame(f)))
    self.assertEqual(len(frames), len(eyes.MOODS))

  def test_blink_closes_and_reopens(self):
    f = eyes.Face()
    f.update(0.0)
    open_px = lit(f)
    f.blink(1.0)
    f.update(1.0 + eyes.BLINK[0] + eyes.BLINK[1] / 2)
    self.assertLess(lit(f), open_px * 0.15)
    f.update(1.0 + sum(eyes.BLINK) + 0.01)
    self.assertEqual(lit(f), open_px)

  def test_asleep_is_a_thin_line(self):
    f = eyes.Face()
    f.asleep = True
    self.assertLessEqual(len({y for y, _, _ in f.runs()}), 2)


class TestBehaviour(unittest.TestCase):
  def test_it_blinks_and_glances_on_its_own(self):
    f = eyes.Face(seed=3)
    blinks, changes, last, was_open = 0, 0, None, True
    for i in range(20 * 30):  # 30 s at 20 frames a second
      f.update(i / 20)
      shut = f.openness() < 0.5
      blinks += shut and was_open
      was_open = not shut
      changes += (f.tx, f.ty) != last
      last = (f.tx, f.ty)
    self.assertTrue(5 <= blinks <= 20, blinks)
    self.assertGreaterEqual(changes, 4)  # a glance every few seconds

  def test_a_commanded_look_holds_then_wanders(self):
    f = eyes.Face(seed=3)
    self.assertTrue(f.command("look -1 0.5", 0.0).startswith("ok"))
    for i in range(40):  # 2 s
      f.update(i / 20)
    self.assertAlmostEqual(f.gx, -1.0, places=2)
    self.assertAlmostEqual(f.gy, 0.5, places=2)
    moved = False
    for i in range(40, 400):
      f.update(i / 20)
      moved |= (f.tx, f.ty) != (-1.0, 0.5)
    self.assertTrue(moved)

  def test_a_mood_changes_mid_blink(self):
    f = eyes.Face()
    f.update(10.0)
    f.blink_at = 99.0
    self.assertEqual(f.command("mood angry", 10.0), "ok: mood angry")
    self.assertEqual(f.mood, "neutral")
    for i in range(1, 10):
      f.update(10.0 + i * 0.03)
    self.assertEqual(f.mood, "angry")

  def test_commands(self):
    f = eyes.Face()
    self.assertEqual(f.command("colour amber"), "ok: colour 255,120,0")
    self.assertEqual(f.command("color 10, 20, 300"), "ok: colour 10,20,255")
    self.assertEqual(f.rgb(1.0), (10 << 16) | (20 << 8) | 255)
    self.assertEqual(f.command("auto off"), "ok: auto off")
    self.assertFalse(f.auto)
    self.assertEqual(f.command("sleep"), "ok: asleep")
    self.assertEqual(f.command("wake"), "ok: awake")
    self.assertTrue(f.command("mood grumpy").startswith("error"))
    self.assertTrue(f.command("look sideways").startswith("error"))
    self.assertTrue(f.command("dance").startswith("error"))
    self.assertEqual(f.command("   "), "")
    self.assertIn("mood", f.command("help"))


class TestCircuitPython(unittest.TestCase):
  def test_only_what_circuitpython_has(self):
    """eyes.py and code.py import only modules CircuitPython 9 has on the MatrixPortal S3, and use no dataclasses,
    typing or random.Random."""
    for name in ("eyes.py", "code.py"):
      tree = ast.parse((HERE / name).read_text())
      for node in ast.walk(tree):
        if isinstance(node, ast.Import):
          mods = [a.name.split(".")[0] for a in node.names]
        elif isinstance(node, ast.ImportFrom):
          mods = [node.module.split(".")[0]]
        else:
          continue
        for m in mods:
          self.assertIn(m, CIRCUITPY_OK, (name, m))
      src = (HERE / name).read_text()
      self.assertNotIn("@dataclass", src)
      self.assertNotIn("Random(", src)


if __name__ == "__main__":
  unittest.main()
