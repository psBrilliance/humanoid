from django.conf import settings
from django.db import models
from django.urls import reverse
from django.utils import timezone

MATERIALS = [("PLA", "PLA"), ("PETG", "PETG"), ("ABS", "ABS"), ("TPU", "TPU"), ("PA6-CF", "PA6-CF"), ("other", "other")]
# Where a part's files are: its folder under prints/ (2026-12-12; cad/src/humanoid_cad/folders.py puts each part there).
FOLDERS = [
  ("hip/left", "Hip · left"), ("hip/right", "Hip · right"),
  ("leg/left", "Leg · left (leg D)"), ("leg/right", "Leg · right"),
  ("pelvis", "Pelvis"), ("robot", "Rest of the robot"),
  ("test-pieces", "Test pieces"),
  ("test-rigs/motor-module", "Test rig · motor module"), ("test-rigs/knee-test", "Test rig · knee test"),
  ("test-rigs/hip-stand", "Test rig · hip stand"), ("test-rigs/leg-rig", "Test rig · leg rig"),
  ("electronics", "Electronics"), ("rover", "Rover (Layer 3)"),
]
STAGES = FOLDERS  # the field is still called stage


class Part(models.Model):
  """A printable part: one row per design, with how many are needed and done."""

  STATUS = [
    ("design", "Being designed"),
    ("todo", "To print"),
    ("printing", "Printing"),
    ("printed", "Printed"),
    ("fitted", "Fitted / in use"),
    ("not_needed", "Not needed"),
  ]
  DONE = ("printed", "fitted")

  code = models.CharField(max_length=60, unique=True, help_text="CAD name, e.g. A1_lever_arm")
  name = models.CharField(max_length=200)
  stage = models.CharField("folder", max_length=40, choices=FOLDERS, default="test-pieces", help_text="its folder under prints/")
  material = models.CharField(max_length=10, choices=MATERIALS, default="PLA")
  qty = models.PositiveSmallIntegerField("needed", default=1)
  qty_done = models.PositiveSmallIntegerField("printed OK", default=0)
  status = models.CharField(max_length=12, choices=STATUS, default="todo")
  priority = models.SmallIntegerField(default=50, help_text="lower prints sooner")
  size_mm = models.CharField("size on bed (mm)", max_length=40, blank=True)
  mass_g = models.FloatField("solid mass each (g)", null=True, blank=True, help_text="from the CAD report; 100% infill upper bound")
  print_notes = models.TextField("how to print", blank=True, help_text="orientation, walls, infill: from the CAD build notes")
  blocked_by = models.CharField(max_length=200, blank=True, help_text="what has to happen first")
  notes = models.TextField(blank=True)
  created = models.DateTimeField(auto_now_add=True)
  updated = models.DateTimeField(auto_now=True)

  class Meta:
    ordering = ["priority", "code"]

  def __str__(self):
    return self.code

  def get_absolute_url(self):
    return reverse("part", args=[self.pk])

  @property
  def remaining(self) -> int:
    return max(0, self.qty - self.qty_done)

  def cad_file(self, ext: str) -> str | None:
    """Relative path under prints/ if the CAD build has this file."""
    rel = f"{self.stage}/{self.code}.{ext}"
    return rel if (settings.PRINTS / rel).exists() else None

  @property
  def windows_stl(self) -> str:
    """The STL as the slicer on Windows sees it (through WSL's share)."""
    return "\\\\wsl.localhost\\Ubuntu" + str(settings.PRINTS / self.stage / f"{self.code}.stl").replace("/", "\\")

  @property
  def png(self):
    return self.cad_file("png")

  @property
  def stl(self):
    return self.cad_file("stl")

  @property
  def step(self):
    return self.cad_file("step")


class PrintJob(models.Model):
  """One print attempt: how many came off the bed, the material used, and how good they were."""

  RESULT = [("ok", "OK"), ("failed", "Failed")]
  QUALITY = [(5, "5 Perfect"), (4, "4 Good"), (3, "3 Usable"), (2, "2 Poor"), (1, "1 Unusable")]

  part = models.ForeignKey(Part, on_delete=models.CASCADE, related_name="jobs")
  at = models.DateTimeField(default=timezone.now)
  qty = models.PositiveSmallIntegerField(default=1)
  result = models.CharField(max_length=8, choices=RESULT, default="ok")
  material = models.CharField(max_length=10, choices=MATERIALS, blank=True, help_text="what was actually printed")
  filament = models.CharField("brand / colour", max_length=80, blank=True, help_text="e.g. SUNLU TPU 95A black, HatchBox ABS")
  quality = models.PositiveSmallIntegerField(choices=QUALITY, null=True, blank=True)
  settings = models.CharField("slicer settings", max_length=200, blank=True, help_text="e.g. 0.2 mm, 6 walls, 40% gyroid, 245/100 C")
  weight_g = models.FloatField("weighed (g)", null=True, blank=True)
  notes = models.TextField(blank=True)

  class Meta:
    ordering = ["-at"]

  def __str__(self):
    return f"{self.part} x{self.qty} {self.result}"


class Hardware(models.Model):
  """A screw, insert, nut, washer, bolt or bearing type, with whether it's on hand."""

  KIND = [("screw", "Screw"), ("insert", "Heat-set insert"), ("nut", "Nut"), ("washer", "Washer"), ("bolt", "Bolt"),
          ("bearing", "Bearing"), ("pin", "Pin / shoulder bolt"), ("other", "Other")]
  STOCK = [("have", "Have"), ("ordered", "Ordered"), ("to_buy", "To buy"), ("unknown", "Check")]

  name = models.CharField(max_length=80, unique=True, help_text="e.g. M4x16 socket head")
  kind = models.CharField(max_length=10, choices=KIND, default="screw")
  stock = models.CharField(max_length=10, choices=STOCK, default="unknown")
  on_hand = models.PositiveIntegerField(null=True, blank=True, help_text="count, if you know it")
  notes = models.CharField(max_length=200, blank=True)

  class Meta:
    ordering = ["kind", "name"]
    verbose_name_plural = "hardware"

  def __str__(self):
    return self.name


class PartHardware(models.Model):
  """Hardware one printed piece needs, and what it's for."""

  part = models.ForeignKey(Part, on_delete=models.CASCADE, related_name="hardware")
  item = models.ForeignKey(Hardware, on_delete=models.PROTECT, related_name="uses")
  qty = models.PositiveSmallIntegerField("per piece", default=1)
  purpose = models.CharField(max_length=160, blank=True, help_text="e.g. arm onto the motor output")

  class Meta:
    ordering = ["item__kind", "item__name"]

  def __str__(self):
    return f"{self.qty} x {self.item} ({self.part})"

  @property
  def total(self) -> int:
    return self.qty * self.part.qty
