import json
import tempfile
from pathlib import Path
from unittest import mock

from django.test import TestCase, override_settings
from django.urls import reverse

from . import cad
from .models import Part

MANIFEST = {"target": "motor-module", "parts": [
  {"code": "A1_lever_arm", "title": "Lever arm (torque = scale x 9.81 x L)", "folder": "test-rigs/motor-module",
   "material": "PETG", "qty": 1, "size_mm": "186 x 50 x 16.5", "mass_g": 83.4, "checks": "OK",
   "notes": "Print screw-side down, 6 walls, 40% gyroid."},
  {"code": "K3_tpu_foot", "title": "Rubber foot, x12 (3 tiles x 4)", "folder": "test-rigs/motor-module",
   "material": "TPU", "qty": 12, "size_mm": "20 x 20 x 10.0", "mass_g": 2.6, "checks": "OK", "notes": ""}]}


@mock.patch("motors.runner.pi_status_cached", new=lambda: {"reachable": True, "in_sync": True})
class PrintsTests(TestCase):
  def test_sync_reads_the_manifests(self):
    with tempfile.TemporaryDirectory() as tmp:
      (Path(tmp) / "checks").mkdir()
      (Path(tmp) / "checks" / "motor-module.json").write_text(json.dumps(MANIFEST))
      Part.objects.create(code="A1_lever_arm", name="old", stage="test-pieces", qty=3, status="fitted")
      with override_settings(PRINTS=Path(tmp)):
        self.assertEqual(cad.sync(), {"created": 1, "updated": 1})
    arm, foot = Part.objects.get(code="A1_lever_arm"), Part.objects.get(code="K3_tpu_foot")
    self.assertEqual((arm.stage, arm.qty, arm.status, arm.mass_g), ("test-rigs/motor-module", 3, "fitted", 83.4))
    self.assertIn("6 walls", arm.print_notes)
    self.assertEqual((foot.qty, foot.material), (12, "TPU"))

  def test_files_come_from_the_parts_folder(self):
    with tempfile.TemporaryDirectory() as tmp:
      (Path(tmp) / "hip" / "left").mkdir(parents=True)
      (Path(tmp) / "hip" / "left" / "H1_x.stl").write_text("solid")
      p = Part.objects.create(code="H1_x", name="x", stage="hip/left")
      with override_settings(PRINTS=Path(tmp)):
        self.assertEqual((p.stl, p.png), ("hip/left/H1_x.stl", None))
        self.assertTrue(p.windows_stl.startswith("\\\\wsl.localhost\\Ubuntu\\") and p.windows_stl.endswith("\\hip\\left\\H1_x.stl"))

  def test_printed_counts_up_and_failed_logs(self):
    p = Part.objects.create(code="K3_tpu_foot", name="foot", material="TPU", qty=4)
    url = reverse("part_action", args=[p.pk])
    self.client.post(url, {"action": "printed", "qty": "3", "filament": "SUNLU TPU 95A"})
    p.refresh_from_db()
    self.assertEqual((p.qty_done, p.status), (3, "todo"))
    self.client.post(url, {"action": "failed", "qty": "1", "notes": "stringy"})
    self.client.post(url, {"action": "printed", "qty": "1"})
    p.refresh_from_db()
    self.assertEqual((p.qty_done, p.status), (4, "printed"))
    self.assertEqual(p.jobs.filter(result="failed").count(), 1)
    self.client.post(url, {"action": "fitted"})
    p.refresh_from_db()
    self.assertEqual(p.status, "fitted")

  def test_cad_file_stays_inside_prints(self):
    self.assertEqual(self.client.get("/prints/file/../../../etc/passwd").status_code, 404)
    self.assertEqual(self.client.get(reverse("cad_file", args=["bench/../../../pyproject.toml"])).status_code, 404)

  def test_pages_render(self):
    p = Part.objects.create(code="A1_lever_arm", name="arm", material="PETG", stage="test-rigs/motor-module")
    for url in (reverse("prints"), reverse("part", args=[p.pk]), reverse("prints") + "?folder=test-rigs/motor-module"):
      self.assertEqual(self.client.get(url).status_code, 200, url)


@mock.patch("motors.runner.pi_status_cached", new=lambda: {"reachable": True, "in_sync": True})
class QualityAndHardwareTests(TestCase):
  def test_print_logs_material_and_quality(self):
    from .models import PrintJob
    p = Part.objects.create(code="A3_stop_pad", name="pad", material="TPU", qty=2)
    self.client.post(reverse("part_action", args=[p.pk]), {"action": "printed", "qty": "2", "material": "TPU",
                                                           "filament": "SUNLU TPU 95A", "quality": "4", "weight_g": "9.5",
                                                           "settings": "0.2 mm, 3 walls, 15% gyroid"})
    j = PrintJob.objects.get(part=p)
    self.assertEqual((j.material, j.quality, j.weight_g, j.filament), ("TPU", 4, 9.5, "SUNLU TPU 95A"))
    self.client.post(reverse("part_action", args=[p.pk]), {"action": "failed", "qty": "1"})
    self.assertEqual(PrintJob.objects.filter(part=p, result="failed").get().quality, 1)  # a failure rates 1 by default

  def test_hardware_totals_skip_fitted_parts(self):
    from .models import Hardware, PartHardware
    m4 = Hardware.objects.create(name="M4x12 socket head")
    seat = Part.objects.create(code="S1", name="seat", status="fitted")
    post = Part.objects.create(code="A3_post", name="post", qty=2)
    PartHardware.objects.create(part=seat, item=m4, qty=4)
    PartHardware.objects.create(part=post, item=m4, qty=2)
    row = next(r for r in self.client.get(reverse("hardware")).context["rows"] if r["item"] == m4)
    self.assertEqual((row["total"], row["still"]), (8, 4))  # 4 seat + 2x2 posts; the fitted seat is done

  def test_add_and_remove_hardware_on_a_part(self):
    from .models import PartHardware
    p = Part.objects.create(code="X1", name="x")
    self.client.post(reverse("part_hardware", args=[p.pk]), {"new_name": "M5x20 socket head", "kind": "screw", "qty": "3",
                                                              "purpose": "test"})
    link = PartHardware.objects.get(part=p)
    self.assertEqual((link.item.name, link.qty), ("M5x20 socket head", 3))
    self.client.post(reverse("part_hardware", args=[p.pk]), {"remove": link.pk})
    self.assertFalse(PartHardware.objects.filter(part=p).exists())
