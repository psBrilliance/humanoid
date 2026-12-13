from collections import defaultdict
from decimal import Decimal

from django import forms
from django.contrib import messages
from django.shortcuts import get_object_or_404, redirect, render
from django.urls import reverse
from django.utils import timezone
from django.views.decorators.http import require_POST

from .models import GOAL_DATE, GOAL_TITLE, STATUS, BomItem, Phase, Step, Task



def monthly_budget() -> Decimal | None:
  """The builder's monthly budget, from private/robotlab.json (not in git); None hides "months to buy the rest"."""
  import json

  from django.conf import settings

  f = settings.REPO_DIR / "private" / "robotlab.json"
  try:
    value = json.loads(f.read_text()).get("monthly_budget")
  except (OSError, ValueError):
    return None
  return Decimal(str(value)) if value else None


class BomForm(forms.ModelForm):
  class Meta:
    model = BomItem
    fields = ["name", "category", "phase", "qty", "unit_cost", "estimate", "status", "role", "vendor", "ordered_on", "notes"]
    widgets = {"notes": forms.Textarea(attrs={"rows": 2}), "ordered_on": forms.DateInput(attrs={"type": "date"})}


def _money(items, statuses):
  return sum((i.total or Decimal(0)) for i in items if i.status in statuses)


def plan(request):
  phases = list(Phase.objects.prefetch_related("steps", "bom"))
  steps_done = sum(p.progress[0] for p in phases)
  steps_all = sum(p.progress[1] for p in phases)
  for p in phases:
    p.spent = _money(p.bom.all(), BomItem.SPENT)
    p.to_buy = _money(p.bom.all(), ("to_buy",))
  current = next((p for p in phases if p.status == "doing"), None)
  return render(request, "roadmap/plan.html", {"sched": schedule_summary(),
    "phases": phases, "statuses": STATUS, "current": current,
    "steps_done": steps_done, "steps_all": steps_all,
    "phases_done": sum(p.status == "done" for p in phases),
  })


@require_POST
def phase_update(request, pk):
  phase = get_object_or_404(Phase, pk=pk)
  status = request.POST.get("status")
  if status in dict(STATUS):
    if status == "doing" and not phase.started:
      phase.started = timezone.localdate()
    if status == "done" and not phase.finished:
      phase.finished = timezone.localdate()
    phase.status = status
  if "notes" in request.POST:
    phase.notes = request.POST["notes"]
  phase.save()
  return redirect(f"/#phase-{phase.key}")


@require_POST
def step_update(request, pk):
  step = get_object_or_404(Step, pk=pk)
  status = request.POST.get("status")
  if status in dict(STATUS):
    step.status = status
    step.done_on = timezone.localdate() if status == "done" and not step.done_on else (step.done_on if status == "done" else None)
    step.save()
    phase = step.phase
    if status in ("doing", "done") and phase.status in ("next", "later", "blocked"):
      phase.status, phase.started = "doing", phase.started or timezone.localdate()
      phase.save()
  return redirect(f"/#phase-{step.phase.key}")


@require_POST
def step_add(request, pk):
  phase = get_object_or_404(Phase, pk=pk)
  title = request.POST.get("title", "").strip()
  if title:
    last = phase.steps.order_by("-order").first()
    Step.objects.create(phase=phase, title=title, status=request.POST.get("status") or "later",
                        detail=request.POST.get("detail", "").strip(), link=request.POST.get("link", "").strip(),
                        order=(last.order + 1) if last else 1)
  return redirect(f"/#phase-{phase.key}")


def bom(request):
  budget = monthly_budget()
  items = list(BomItem.objects.select_related("phase"))
  by_status = defaultdict(Decimal)
  unpriced = defaultdict(int)
  for i in items:
    if i.total is None:
      unpriced[i.status] += 1
    else:
      by_status[i.status] += i.total
  to_buy = by_status["to_buy"]
  groups = defaultdict(list)
  for i in items:
    groups[i.phase].append(i)
  return render(request, "roadmap/bom.html", {
    "groups": [(ph, groups[ph]) for ph in [p for p in Phase.objects.all() if p in groups] + ([None] if None in groups else [])],
    "spent": by_status["have"] + by_status["ordered"], "to_buy": to_buy, "maybe": by_status["maybe"],
    "unpriced": [(dict(BomItem.STATUS)[k].lower(), n) for k, n in unpriced.items()], "budget": budget,
    "months": (to_buy / budget).quantize(Decimal("0.1")) if to_buy and budget else 0,
    "form": BomForm(),
  })


def bom_item(request, pk=None):
  item = get_object_or_404(BomItem, pk=pk) if pk else None
  if request.method == "POST":
    form = BomForm(request.POST, instance=item)
    if form.is_valid():
      form.save()
      messages.success(request, "Saved.")
      return redirect("bom")
  else:
    form = BomForm(instance=item)
  return render(request, "roadmap/bom_item.html", {"form": form, "item": item})


def schedule_summary(today=None) -> dict:
  """Where the schedule stands today: days left to the goal, today's tasks, and what's overdue (still to do on an
  earlier day). Used by the schedule page and the banner on the plan page."""
  today = today or timezone.localdate()
  tasks = list(Task.objects.select_related("step"))
  if not tasks:
    return {}
  overdue = [t for t in tasks if t.status == "todo" and t.day < today]
  todays = [t for t in tasks if t.day == today]
  live = [t for t in tasks if t.status != "dropped"]
  nxt = next((t for t in tasks if t.milestone and t.status == "todo"), None)
  return {"goal_date": GOAL_DATE, "goal_title": GOAL_TITLE, "today": today, "days_left": (GOAL_DATE - today).days,
          "overdue": overdue, "todays": todays, "next_milestone": nxt,
          "done": sum(t.status == "done" for t in live), "total": len(live), "on_track": not overdue}


def schedule(request):
  days: dict = {}
  for t in Task.objects.select_related("step"):
    days.setdefault(t.day, []).append(t)
  return render(request, "roadmap/schedule.html", {"days": sorted(days.items()), "s": schedule_summary(),
                                                   "statuses": Task.STATUS})


@require_POST
def task_update(request, pk):
  task = get_object_or_404(Task, pk=pk)
  status = request.POST.get("status")
  if status in dict(Task.STATUS):
    task.status = status
    task.done_on = (task.done_on or timezone.localdate()) if status == "done" else None
  if request.POST.get("day"):
    try:
      task.day = forms.DateField().clean(request.POST["day"])
    except forms.ValidationError:
      messages.error(request, "That date didn't read.")
  task.save()
  return redirect(f"{reverse('schedule')}#day-{task.day:%Y-%m-%d}")
