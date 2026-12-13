"""The Arduino sketches compile for the real boards (arduino-cli + the arduino:avr core; skipped if not installed).
rover_drive: Mega with every driver type, and Uno with robot.toml's; encoder_jig: Uno."""

import os
import re
import shutil
import subprocess
import tempfile
import unittest

import _paths  # noqa: F401
from config import DRIVERS, ROVER_DIR

FW = os.path.join(ROVER_DIR, "firmware")
CLI = shutil.which("arduino-cli")


def compile_sketch(sketch_dir, fqbn):
  with tempfile.TemporaryDirectory() as build:
    p = subprocess.run([CLI, "compile", "--fqbn", fqbn, "--warnings", "all", "--build-path", build, sketch_dir],
                       capture_output=True, text=True, timeout=300)
  return p.returncode, p.stdout + p.stderr


@unittest.skipUnless(CLI, "arduino-cli not installed (rover/firmware/README.md)")
class Build(unittest.TestCase):
  def check(self, sketch_dir, fqbn):
    code, out = compile_sketch(sketch_dir, fqbn)
    self.assertEqual(code, 0, out)
    ours = [ln for ln in out.splitlines() if "warning:" in ln and os.path.basename(sketch_dir) in ln
            or "warning:" in ln and "rover_core.h" in ln]
    self.assertEqual(ours, [], "\n".join(ours))
    m = re.search(r"Sketch uses (\d+) bytes .*?Global variables use (\d+) bytes", out, re.S)
    self.assertIsNotNone(m, out)
    return int(m.group(1)), int(m.group(2))

  def test_rover_drive_uno(self):
    flash, ram = self.check(os.path.join(FW, "rover_drive"), "arduino:avr:uno")
    self.assertLess(flash, 32256 * 0.8)
    self.assertLess(ram, 2048 * 0.6)  # leave room for the stack

  def test_rover_drive_mega_every_driver(self):
    src = os.path.join(FW, "rover_drive")
    config = open(os.path.join(src, "config.h")).read()
    for d in DRIVERS:
      with self.subTest(driver=d), tempfile.TemporaryDirectory() as tmp:
        dst = os.path.join(tmp, "rover_drive")
        shutil.copytree(src, dst)
        text = re.sub(r"#define DRIVER_TYPE \w+", f"#define DRIVER_TYPE DRIVER_{d.upper()}", config)
        text = re.sub(r'#define DRIVER_NAME "\w+"', f'#define DRIVER_NAME "{d}"', text)
        with open(os.path.join(dst, "config.h"), "w") as f:
          f.write(text)
        self.check(dst, "arduino:avr:mega")

  def test_encoder_jig_uno(self):
    self.check(os.path.join(FW, "encoder_jig"), "arduino:avr:uno")


if __name__ == "__main__":
  unittest.main()
