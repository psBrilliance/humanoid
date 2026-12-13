from django.db import models

STATUS = [("done", "Done"), ("doing", "In progress"), ("next", "Next"), ("blocked", "Blocked"), ("later", "Later")]


class Phase(models.Model):
  """One stage of the whole project (simulation, bench, legs, walking, vision...)."""

  order = models.PositiveSmallIntegerField(default=0)
  key = models.SlugField(unique=True)
  title = models.CharField(max_length=120)
  goal = models.TextField(blank=True, help_text="what 'done' means for this phase")
  status = models.CharField(max_length=8, choices=STATUS, default="later")
  started = models.DateField(null=True, blank=True)
  finished = models.DateField(null=True, blank=True)
  notes = models.TextField(blank=True)

  class Meta:
    ordering = ["order"]

  def __str__(self):
    return self.title

  @property
  def progress(self) -> tuple[int, int]:
    steps = list(self.steps.all())
    return sum(s.status == "done" for s in steps), len(steps)


class Step(models.Model):
  """A concrete piece of work inside a phase."""

  phase = models.ForeignKey(Phase, on_delete=models.CASCADE, related_name="steps")
  order = models.PositiveSmallIntegerField(default=0)
  title = models.CharField(max_length=200)
  status = models.CharField(max_length=8, choices=STATUS, default="later")
  detail = models.TextField(blank=True)
  link = models.CharField(max_length=200, blank=True, help_text="app page (/motors/) or repo file (PLAN.md)")
  done_on = models.DateField(null=True, blank=True)

  class Meta:
    ordering = ["order", "id"]

  def __str__(self):
    return self.title


class BomItem(models.Model):
  """Something bought or to buy (not printed), tied to the phase that needs it."""

  CATEGORY = [("actuator", "Actuators"), ("compute", "Compute"), ("electronics", "Electronics & wiring"),
              ("power", "Power"), ("sensor", "Sensors"), ("mechanical", "Mechanical"), ("material", "Filament & stock"),
              ("tools", "Tools")]
  STATUS = [("have", "Have"), ("ordered", "Ordered"), ("to_buy", "To buy"), ("maybe", "Maybe / later"),
            ("not_needed", "Not needed")]
  SPENT = ("have", "ordered")

  name = models.CharField(max_length=160)
  category = models.CharField(max_length=12, choices=CATEGORY, default="electronics")
  phase = models.ForeignKey(Phase, null=True, blank=True, on_delete=models.SET_NULL, related_name="bom")
  qty = models.PositiveSmallIntegerField(default=1)
  unit_cost = models.DecimalField("unit cost ($)", max_digits=8, decimal_places=2, null=True, blank=True)
  estimate = models.BooleanField("cost is an estimate", default=False)
  status = models.CharField(max_length=10, choices=STATUS, default="to_buy")
  role = models.CharField(max_length=200, blank=True, help_text="what it's for on the robot or bench")
  vendor = models.CharField(max_length=200, blank=True, help_text="where from / link")
  ordered_on = models.DateField(null=True, blank=True)
  notes = models.TextField(blank=True)

  class Meta:
    ordering = ["phase__order", "category", "name"]
    verbose_name = "BOM item"

  def __str__(self):
    return self.name

  @property
  def total(self):
    return self.unit_cost * self.qty if self.unit_cost is not None else None


GOAL_DATE = __import__("datetime").date(2026, 12, 20)  # the builder, 2026-12-09: "a workable bluetooth controller legs robot"
GOAL_TITLE = "Two legs walking on the gamepad"


class Task(models.Model):
  """One dated piece of the schedule to GOAL_DATE: who does it, on which day, done or not. Bench runs still each need
  the builder's go on the day ('bench')."""

  WHO = [("builder", "Builder"), ("claude", "Claude"), ("bench", "Bench (on the builder's go)"), ("order", "Order")]
  STATUS = [("todo", "To do"), ("done", "Done"), ("moved", "Moved"), ("dropped", "Dropped")]

  day = models.DateField()
  order = models.PositiveSmallIntegerField(default=0)
  who = models.CharField(max_length=8, choices=WHO, default="builder")
  title = models.CharField(max_length=200)
  status = models.CharField(max_length=8, choices=STATUS, default="todo")
  milestone = models.BooleanField(default=False, help_text="a checkpoint the schedule is measured by")
  step = models.ForeignKey(Step, null=True, blank=True, on_delete=models.SET_NULL, related_name="tasks")
  notes = models.TextField(blank=True)
  done_on = models.DateField(null=True, blank=True)

  class Meta:
    ordering = ["day", "order", "id"]

  def __str__(self):
    return f"{self.day:%b %d} {self.title}"
