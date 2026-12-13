"""robot.toml loads and is checked; the firmware's config.h is in step with it."""

import os
import tempfile
import unittest

import _paths  # noqa: F401
import gen_config
from config import DEFAULT_PATH, load


class Config(unittest.TestCase):
  def test_loads(self):
    r = load()
    self.assertIn(r.board, ("mega", "uno"))
    self.assertGreater(r.firmware_max_tps, r.mps_to_tps(r.max_speed_m_s))
    self.assertLessEqual(r.max_speed_m_s, 0.45)  # the same cap as the biped's gamepad (docs/ARCHITECTURE.md)
    self.assertLessEqual(r.watchdog_ms, 500)
    self.assertIn("drive.wheel_diameter_m", r.placeholders())  # until it is measured

  def test_config_h_matches_robot_toml(self):
    with open(gen_config.CONFIG_H) as f:
      self.assertEqual(f.read(), gen_config.render(load()),
                       "firmware/rover_drive/config.h is stale: run python3 rover/bridge/gen_config.py")

  def _bad(self, old, new):
    with open(DEFAULT_PATH) as f:
      text = f.read()
    self.assertIn(old, text)
    with tempfile.NamedTemporaryFile("w", suffix=".toml", delete=False) as f:
      f.write(text.replace(old, new, 1))
    try:
      with self.assertRaises(ValueError):
        load(f.name)
    finally:
      os.unlink(f.name)

  def test_rejects_bad_values(self):
    self._bad('type = "two_pwm"', 'type = "l293"')
    self._bad("left_sign = 1", "left_sign = 2")
    self._bad("firmware_max_wheel_m_s = 0.55", "firmware_max_wheel_m_s = 0.3")  # backstop below the cap
    self._bad("counts_per_rev = 660", "counts_per_rev = 66.5")
    self._bad("invert_left_encoder = false", "invert_left_encoder = 0")


if __name__ == "__main__":
  unittest.main()
