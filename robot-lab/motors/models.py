from django.db import models
from django.urls import reverse

JOINTS = [
  (f"{side}_{j}", f"{side.upper()} {j.replace('_', ' ')}")
  for side in ("l", "r")
  for j in ("hip_yaw", "hip_roll", "hip_pitch", "knee", "ankle_pitch", "ankle_roll")
]


class Motor(models.Model):
  """One physical actuator, identified by its chip id (survives CAN id changes)."""

  STATUS = [
    ("new", "New"),
    ("testing", "Testing"),
    ("ok", "Tested OK"),
    ("installed", "Installed"),
    ("spare", "Spare"),
    ("faulty", "Faulty"),
    ("retired", "Retired"),
  ]

  label = models.CharField(max_length=20, unique=True, help_text="e.g. M01, written on the motor")
  uid = models.CharField("chip id", max_length=32, unique=True, help_text="MCU unique id from a scan (hex)")
  can_id = models.PositiveSmallIntegerField("CAN id", null=True, blank=True, unique=True)
  model = models.CharField(max_length=20, default="RS01")
  status = models.CharField(max_length=12, choices=STATUS, default="new")
  joint = models.CharField(max_length=20, choices=JOINTS, blank=True, default="")
  notes = models.TextField(blank=True)
  created = models.DateTimeField(auto_now_add=True)
  updated = models.DateTimeField(auto_now=True)

  class Meta:
    ordering = ["label"]
    constraints = [
      models.UniqueConstraint(fields=["joint"], condition=~models.Q(joint=""), name="one_motor_per_joint"),
    ]

  def __str__(self):
    return self.label

  def get_absolute_url(self):
    return reverse("motor", args=[self.pk])

  def log(self, kind: str, text: str, **data) -> "MotorEvent":
    return MotorEvent.objects.create(motor=self, kind=kind, text=text, data=data or None)


class Run(models.Model):
  """One bench command: what was asked, what the tool printed, what it reported."""

  STATUS = [
    ("queued", "Queued"),
    ("running", "Running"),
    ("done", "Done"),
    ("aborted", "Aborted"),  # the tool's safety stopped it (or the Stop button)
    ("failed", "Failed"),  # no result: SSH/tool error
    ("refused", "Refused"),  # parameters outside the tool's caps
  ]
  ACTIVE = ("queued", "running")

  motor = models.ForeignKey(Motor, null=True, blank=True, on_delete=models.SET_NULL, related_name="runs")
  kind = models.CharField(max_length=20)
  version = models.PositiveSmallIntegerField(null=True, blank=True, help_text="the test's version when it ran (TEST_INFO)")
  params = models.JSONField(default=dict, blank=True)
  command = models.TextField(blank=True, help_text="the command run on the Pi")
  status = models.CharField(max_length=10, choices=STATUS, default="queued")
  created = models.DateTimeField(auto_now_add=True)
  started = models.DateTimeField(null=True, blank=True)
  finished = models.DateTimeField(null=True, blank=True)
  exit_code = models.IntegerField(null=True, blank=True)
  output = models.TextField(blank=True)
  result = models.JSONField(null=True, blank=True)
  csv = models.CharField(max_length=200, blank=True, help_text="log file, relative to MEDIA_ROOT")
  pid = models.IntegerField(null=True, blank=True)
  imported = models.BooleanField(default=False, help_text="recreated from an older log, not run by the app")
  note = models.TextField(blank=True)

  class Meta:
    ordering = ["-created"]

  def __str__(self):
    return f"#{self.pk} {self.kind} ({self.status})"

  def get_absolute_url(self):
    return reverse("run", args=[self.pk])

  @property
  def active(self) -> bool:
    return self.status in self.ACTIVE

  @property
  def duration(self):
    if self.started and self.finished:
      return (self.finished - self.started).total_seconds()
    return None

  @property
  def abort_reason(self) -> str:
    return (self.result or {}).get("abort", "")

  @property
  def hint(self) -> str:
    """Plain-language reason for a failed run: the Pi unreachable vs the motor not answering."""
    if self.active:
      return ""
    out = self.output or ""
    if self.result is None and (self.exit_code == 255 or any(l.startswith("ssh: ") for l in out.splitlines())):
      return ("Couldn't reach the Pi over the network (Wi-Fi), so nothing was sent to the motor. "
              "This is not about motor power. Try again in a few seconds; if it keeps failing, check that the Pi is on.")
    if "invalid choice:" in out:
      return ("The Pi has an older copy of the bench tools that doesn't know this test, so nothing moved. Click "
              "Update in the status bar, then run it again.")
    res = self.result or {}
    if "canTimeout did not stick" in (res.get("abort") or ""):
      return ("The motor didn't confirm its safety timeout, so the test refused to start and nothing moved. Usually "
              "the PSU was only just switched on or the plug isn't fully in: wait a couple of seconds and run it again.")
    if res.get("ok") is False and self.kind == "status":
      return (f"The Pi and the adapter worked, but motor {res.get('id', '')} didn't answer. Check that the motor has power "
              "(PSU on, plug pushed fully in) and that DIP switch 2 (termination) on the adapter is fully ON.")
    if res.get("ok") is False and self.kind == "scan":
      return ("The Pi and the adapter worked, but no motor answered. Check that the motor has power "
              "(PSU on, plug pushed fully in) and that DIP switch 2 (termination) on the adapter is fully ON.")
    return ""


class MotorEvent(models.Model):
  """History line on a motor: registered, id changed, status/joint changed, notes."""

  motor = models.ForeignKey(Motor, on_delete=models.CASCADE, related_name="events")
  at = models.DateTimeField(auto_now_add=True)
  kind = models.CharField(max_length=20)
  text = models.CharField(max_length=300)
  data = models.JSONField(null=True, blank=True)

  class Meta:
    ordering = ["-at"]

  def __str__(self):
    return f"{self.motor} {self.kind}: {self.text}"
