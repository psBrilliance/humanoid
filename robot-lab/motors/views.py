from django import forms
from django.contrib import messages
from django.db import IntegrityError
from django.http import JsonResponse
from django.shortcuts import get_object_or_404, redirect, render
from django.views.decorators.http import require_POST

from . import analysis, runner
from .models import JOINTS, Motor, Run


class MotorForm(forms.ModelForm):
  class Meta:
    model = Motor
    fields = ["label", "status", "joint", "notes"]
    widgets = {"notes": forms.Textarea(attrs={"rows": 3})}


def _next_label() -> str:
  used = set(Motor.objects.values_list("label", flat=True))
  return next(f"M{i:02d}" for i in range(1, 100) if f"M{i:02d}" not in used)


def _next_can_id() -> int:
  used = set(Motor.objects.exclude(can_id=None).values_list("can_id", flat=True))
  return next(i for i in range(1, 127) if i not in used)


def dashboard(request):
  return render(request, "motors/dashboard.html", {
    "motors": Motor.objects.all(),
    "recent": Run.objects.select_related("motor")[:12],
  })


def motor_detail(request, pk):
  motor = get_object_or_404(Motor, pk=pk)
  before = {"status": motor.status, "joint": motor.joint}
  if request.method == "POST":
    form = MotorForm(request.POST, instance=motor)
    if form.is_valid():
      try:
        form.save()
      except IntegrityError:
        messages.error(request, "That joint already has a motor.")
        return redirect(motor)
      for f in ("status", "joint"):
        if getattr(motor, f) != before[f]:
          motor.log(f, f"{f}: {before[f] or '-'} -> {getattr(motor, f) or '-'}")
      messages.success(request, "Saved.")
      return redirect(motor)
  else:
    form = MotorForm(instance=motor)
  return render(request, "motors/motor.html", {
    "motor": motor, "form": form,
    "numbers": analysis.key_numbers(motor), "checks": analysis.checklist(motor),
    "runs": motor.runs.all()[:50], "events": motor.events.all()[:30],
    "tests": [runner.KINDS[k] for k in runner.MOTOR_TESTS] + [runner.KINDS["set-id"]],
    "next_can_id": _next_can_id(),
  })


def run_new(request, kind, pk=None):
  if kind not in runner.KINDS:
    messages.error(request, f"unknown test {kind}")
    return redirect("dashboard")
  k = runner.KINDS[kind]
  motor = get_object_or_404(Motor, pk=pk) if pk else None
  values = {p.name: p.default for p in k.params}
  if kind == "set-id":
    values["new_id"] = _next_can_id()
  error = ""
  if request.method == "POST":
    values.update({p.name: request.POST.get(p.name, "") for p in k.params})
    try:
      run = runner.start(kind, motor, request.POST, note=request.POST.get("note", ""))
      return redirect(run)
    except (runner.ParamError, RuntimeError) as e:
      error = str(e)
  return render(request, "motors/run_form.html", {"kind": k, "motor": motor, "values": values, "error": error})


def run_detail(request, pk):
  run = get_object_or_404(Run.objects.select_related("motor"), pk=pk)
  ctx = {"run": run, "has_series": bool(run.csv),
         "shown_params": {k: v for k, v in (run.params or {}).items() if k != "file"}}
  if run.kind == "scale" and run.result:
    ctx["steps"] = analysis.torque_check(run)
    ctx["heat"] = analysis.heat_rate(run)
  if run.kind in ("soak", "knee-soak") and run.result:
    ctx["soak_level"] = (run.result.get("levels") or [None])[-1]
    ctx["cooling"] = runner.cooling_label(run)
  if run.kind == "scan" and run.result:
    known = {m.uid: m for m in Motor.objects.all()}
    ctx["found"] = [{**f, "motor": known.get(f["uid"])} for f in run.result.get("motors", [])]
    ctx["next_label"], ctx["next_can_id"] = _next_label(), _next_can_id()
    ctx["joints"] = JOINTS
  if run.kind == "friction" and run.result:
    ctx["fit"] = analysis.friction_fit(run.result.get("sweeps"))
  return render(request, "motors/run.html", ctx)


def run_poll(request, pk):
  run = get_object_or_404(Run, pk=pk)
  return JsonResponse({"status": run.status, "active": run.active, "output": run.output[-20000:]})


def run_series(request, pk):
  run = get_object_or_404(Run, pk=pk)
  return JsonResponse(analysis.series(run) or {})


@require_POST
def run_scale(request, pk):
  """Hook-scale readings typed in from the video, one per step (kg)."""
  run = get_object_or_404(Run, pk=pk, kind="scale")
  readings = {}
  for i, _ in enumerate((run.result or {}).get("levels") or []):
    v = request.POST.get(f"kg{i}", "").strip()
    if v:
      try:
        readings[str(i)] = float(v)
      except ValueError:
        messages.error(request, f"step {i + 1}: '{v}' is not a number")
        return redirect(run)
  run.result = {**(run.result or {}), "scale_kg": readings}
  run.save(update_fields=["result"])
  messages.success(request, "Scale readings saved.")
  return redirect(run)


@require_POST
def run_note(request, pk):
  run = get_object_or_404(Run, pk=pk)
  run.note = request.POST.get("note", "")
  run.save(update_fields=["note"])
  return redirect(run)


def runs_list(request):
  runs = Run.objects.select_related("motor")
  if request.GET.get("kind"):
    runs = runs.filter(kind=request.GET["kind"])
  if request.GET.get("motor"):
    runs = runs.filter(motor_id=request.GET["motor"])
  return render(request, "motors/runs.html", {"runs": runs[:200], "kinds": runner.KINDS.values(),
                                              "motors": Motor.objects.all()})


def intake(request):
  last_scan = Run.objects.filter(kind="scan").exclude(status__in=Run.ACTIVE).first()
  return render(request, "motors/intake.html", {"last_scan": last_scan})


@require_POST
def scan(request):
  try:
    run = runner.start("scan", None, {"ids": request.POST.get("ids", "1-127")})
  except (runner.ParamError, RuntimeError) as e:
    messages.error(request, str(e))
    return redirect(request.META.get("HTTP_REFERER") or "dashboard")
  return redirect(run)


@require_POST
def register(request):
  """A motor found by a scan: create it, then (if asked) give it its new CAN id."""
  uid, label = request.POST.get("uid", "").strip(), request.POST.get("label", "").strip()
  try:
    current = int(request.POST.get("current_id", ""))
    new_id = int(request.POST.get("new_id") or current)
  except ValueError:
    messages.error(request, "CAN ids must be numbers")
    return redirect("intake")
  if not uid or not label:
    messages.error(request, "chip id and label are needed")
    return redirect("intake")
  if Motor.objects.filter(uid=uid).exists():
    messages.error(request, "that motor is already registered")
    return redirect(Motor.objects.get(uid=uid))
  if Motor.objects.filter(label=label).exists():
    messages.error(request, f"label {label} is taken")
    return redirect("intake")
  Motor.objects.filter(can_id=current).update(can_id=None)  # the old holder of this id is not on the bus now
  motor = Motor.objects.create(uid=uid, label=label, can_id=current, joint=request.POST.get("joint", ""))
  motor.log("registered", f"registered from a scan at CAN id {current}")
  if new_id != current:
    try:
      run = runner.start("set-id", motor, {"new_id": new_id})
      return redirect(run)
    except (runner.ParamError, RuntimeError) as e:
      messages.error(request, f"registered, but the CAN id was not set: {e}")
  return redirect(motor)


@require_POST
def stop(request):
  try:
    run = runner.stop_all()
    n = len((run.result or {}).get("answered", []))
    messages.warning(request, f"STOP: the running tool braked the leg down and switched off; then disable sent to ids "
                              f"{run.params.get('ids')} as a final sweep; {n} motor(s) answered.")
  except Exception as e:  # noqa: BLE001 - show whatever went wrong, never hide a failed stop
    messages.error(request, f"STOP failed: {e!r}. Switch the power supply off.")
  return redirect(request.META.get("HTTP_REFERER") or "dashboard")


def pi_status(request):
  """The status bar's Pi line, for the page to refresh itself (it showed 'checking…' until a reload)."""
  st = runner.pi_status_cached()
  return JsonResponse({"reachable": st.get("reachable"), "in_sync": st.get("in_sync")})


@require_POST
def deploy(request):
  try:
    run = runner.start("deploy", None, {})
  except RuntimeError as e:
    messages.error(request, str(e))
    return redirect("dashboard")
  return redirect(run)
