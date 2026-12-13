"""bench/jig_check.py's arithmetic, on made-up telemetry (the bench run itself needs the two boards)."""

import importlib.util
import os
import unittest

import _paths  # noqa: F401

spec = importlib.util.spec_from_file_location(
  "jig_check", os.path.join(os.path.dirname(_paths.BRIDGE), "bench", "jig_check.py"))
jig_check = importlib.util.module_from_spec(spec)
spec.loader.exec_module(jig_check)


def fake(steps, scale_r=1.0):
  samples, ms, tl, tr = [], 0, 0.0, 0.0  # true positions in ticks; the board reports whole ticks
  for l, r, dur in steps:
    r = int(r * scale_r)
    for _ in range(dur // 50):
      ms += 50
      tl += l * 0.05
      tr += r * 0.05
      samples.append((ms, round(tl), round(tr), l, r))
  return samples


class JigCheck(unittest.TestCase):
  def test_reads_the_pattern_from_the_jig(self):
    self.assertEqual(jig_check.pattern()[0][:2], (500, -250))
    self.assertTrue(all(len(s) == 3 for s in jig_check.pattern()))

  def test_good_counts_pass(self):
    steps = jig_check.pattern()
    self.assertTrue(all(r[-1] for r in jig_check.check(fake(steps), steps)))

  def test_a_backwards_side_fails(self):
    steps = jig_check.pattern()
    res = jig_check.check(fake(steps, scale_r=-1.0), steps)
    self.assertFalse(res[0][-1])
    self.assertIsNone(res[0][2])  # the pattern step is never seen with the right signs


if __name__ == "__main__":
  unittest.main()
