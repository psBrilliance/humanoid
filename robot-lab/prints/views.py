from collections import defaultdict

from django import forms
from django.conf import settings
from django.contrib import messages
from django.http import FileResponse, Http404
from django.shortcuts import get_object_or_404, redirect, render
from django.views.decorators.http import require_POST

from . import cad
from .models import FOLDERS, MATERIALS, Hardware, Part, PartHardware, PrintJob


class PartForm(forms.ModelForm):
  class Meta:
    model = Part
    fields = ["name", "stage", "material", "qty", "qty_done", "status", "priority", "blocked_by", "notes", "print_notes"]
    widgets = {"notes": forms.Textarea(attrs={"rows": 3}), "print_notes": forms.Textarea(attrs={"rows": 3})}


class NewPartForm(forms.ModelForm):
  class Meta:
    model = Part
    fields = ["code", "name", "stage", "material", "qty", "status", "priority", "blocked_by", "notes"]
    widgets = {"notes": forms.Textarea(attrs={"rows": 2})}


def prints_list(request):
  parts = Part.objects.all()
  folder = request.GET.get("folder", "")
  if folder:
    parts = parts.filter(stage=folder)
  groups = [
    ("Up next", [p for p in parts if p.status == "todo" and not p.blocked_by]),
    ("Waiting on something", [p for p in parts if p.status == "todo" and p.blocked_by]),
    ("Printing now", [p for p in parts if p.status == "printing"]),
    ("Being designed", [p for p in parts if p.status == "design"]),
    ("Done", sorted([p for p in parts if p.status in Part.DONE], key=lambda p: p.updated, reverse=True)),
    ("Not needed", [p for p in parts if p.status == "not_needed"]),
  ]
  todo = defaultdict(lambda: {"pieces": 0, "grams": 0.0})
  for p in parts:
    if p.status in ("todo", "printing"):
      t = todo[p.material]
      t["pieces"] += p.remaining
      t["grams"] += (p.mass_g or 0) * p.remaining
  return render(request, "prints/list.html", {
    "groups": groups, "folders": FOLDERS, "folder": folder, "todo": dict(todo),
    "recent": PrintJob.objects.select_related("part")[:10], "new_form": NewPartForm(),
  })


def part_detail(request, pk):
  part = get_object_or_404(Part, pk=pk)
  if request.method == "POST":
    form = PartForm(request.POST, instance=part)
    if form.is_valid():
      form.save()
      messages.success(request, "Saved.")
      return redirect(part)
  else:
    form = PartForm(instance=part)
  return render(request, "prints/part.html", {
    "part": part, "form": form, "jobs": part.jobs.all(), "materials": MATERIALS, "qualities": PrintJob.QUALITY,
    "links": part.hardware.select_related("item"), "catalog": Hardware.objects.all(), "kinds": Hardware.KIND,
    "last_job": part.jobs.filter(result="ok").first(),
  })


@require_POST
def part_new(request):
  form = NewPartForm(request.POST)
  if form.is_valid():
    part = form.save()
    messages.success(request, f"Added {part.code}.")
    return redirect(part)
  messages.error(request, "Not added: " + "; ".join(f"{k}: {', '.join(v)}" for k, v in form.errors.items()))
  return redirect("prints")


@require_POST
def part_action(request, pk):
  """Quick buttons: printing / printed (+n) / failed / fitted."""
  part = get_object_or_404(Part, pk=pk)
  action = request.POST.get("action")
  try:
    n = max(1, int(request.POST.get("qty") or 1))
  except ValueError:
    n = 1
  filament, note = request.POST.get("filament", "").strip(), request.POST.get("notes", "").strip()
  job = {"filament": filament, "notes": note, "material": request.POST.get("material") or part.material,
         "settings": request.POST.get("settings", "").strip()}
  try:
    job["quality"] = int(request.POST["quality"]) if request.POST.get("quality") else None
    job["weight_g"] = float(request.POST["weight_g"]) if request.POST.get("weight_g") else None
  except ValueError:
    messages.error(request, "quality and weight must be numbers")
    return redirect(part)
  if action == "printing":
    part.status = "printing"
  elif action == "printed":
    PrintJob.objects.create(part=part, qty=n, result="ok", **job)
    part.qty_done += n
    part.status = "printed" if part.qty_done >= part.qty else "todo"
  elif action == "failed":
    PrintJob.objects.create(part=part, qty=n, result="failed", **{**job, "quality": job["quality"] or 1})
    part.status = "todo"
  elif action == "fitted":
    part.status = "fitted"
  else:
    messages.error(request, f"unknown action {action}")
    return redirect(request.META.get("HTTP_REFERER") or "prints")
  part.save()
  messages.success(request, f"{part.code}: {part.get_status_display()} ({part.qty_done}/{part.qty}).")
  return redirect(request.META.get("HTTP_REFERER") or "prints")


@require_POST
def sync(request):
  counts = cad.sync()
  messages.success(request, f"Synced from the CAD build: {counts['created']} new part(s), {counts['updated']} refreshed.")
  return redirect("prints")


def cad_file(request, path):
  """Serve a preview/STL/STEP from prints/ (read-only, inside that folder only)."""
  root = settings.PRINTS.resolve()
  f = (root / path).resolve()
  if root not in f.parents or f.suffix.lower() not in (".png", ".stl", ".step") or not f.is_file():
    raise Http404
  return FileResponse(open(f, "rb"), as_attachment=f.suffix.lower() != ".png", filename=f.name)


@require_POST
def part_hardware(request, pk):
  """Add (existing or new item) or remove a hardware line on a part."""
  part = get_object_or_404(Part, pk=pk)
  if request.POST.get("remove"):
    PartHardware.objects.filter(part=part, pk=request.POST["remove"]).delete()
    return redirect(part)
  name = request.POST.get("new_name", "").strip()
  if name:
    item, _ = Hardware.objects.get_or_create(name=name, defaults={"kind": request.POST.get("kind") or "screw"})
  else:
    item = Hardware.objects.filter(pk=request.POST.get("item") or 0).first()
  if item is None:
    messages.error(request, "pick an item or type a new one")
    return redirect(part)
  try:
    qty = max(1, int(request.POST.get("qty") or 1))
  except ValueError:
    qty = 1
  PartHardware.objects.create(part=part, item=item, qty=qty, purpose=request.POST.get("purpose", "").strip())
  return redirect(part)


def hardware_list(request):
  """Every hardware item: how many the parts need in total, how many are still to fit, stock."""
  if request.method == "POST":
    item = get_object_or_404(Hardware, pk=request.POST.get("pk"))
    item.stock = request.POST.get("stock", item.stock)
    v = request.POST.get("on_hand", "").strip()
    item.on_hand = int(v) if v.isdigit() else None
    item.notes = request.POST.get("notes", item.notes)
    item.save()
    messages.success(request, f"{item}: saved.")
    return redirect("hardware")
  rows = []
  for item in Hardware.objects.prefetch_related("uses__part"):
    uses = [u for u in item.uses.all() if u.part.status != "not_needed"]
    total = sum(u.total for u in uses)
    still = sum(u.total for u in uses if u.part.status != "fitted")
    rows.append({"item": item, "uses": uses, "total": total, "still": still})
  return render(request, "prints/hardware.html", {"rows": rows, "stocks": Hardware.STOCK})
