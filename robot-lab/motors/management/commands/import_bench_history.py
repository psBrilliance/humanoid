"""Seed motor M01 (the first RS01) with the bench tests run before the app existed
(2026-11-23, pi/logs/*.csv, summarised in pi/README.md). Idempotent."""

import datetime as dt
import math
import re
import shutil

import numpy as np
from django.conf import settings
from django.core.management.base import BaseCommand
from django.utils import timezone

from motors.analysis import load_csv
from motors.models import Motor, Run

UID = "576030020c323817"
DEG = 180 / math.pi

# file -> (kind, params, note, extra result keys)
HISTORY = [
  ("wiggle1.csv", "wiggle", {"amp_deg": 28.6, "period": 4.0, "kp": 5.0, "kd": 0.3}, "First motion ever.", {}),
  ("wiggle_kp20.csv", "wiggle", {"amp_deg": 28.6, "period": 4.0, "kp": 20.0, "kd": 0.5}, "Stiffness ladder.", {}),
  ("wiggle_kp50.csv", "wiggle", {"amp_deg": 28.6, "period": 4.0, "kp": 50.0, "kd": 1.0}, "Stiffness ladder.", {}),
  ("wiggle_kp100.csv", "wiggle", {"amp_deg": 28.6, "period": 4.0, "kp": 100.0, "kd": 1.5}, "Stiffness ladder.", {}),
  ("sysid_step.csv", "step", {}, "System ID.", {}),
  ("sysid_breakaway.csv", "breakaway", {}, "System ID.", {}),
  ("sysid_friction.csv", "friction", {}, "System ID.", {}),
  ("sysid_sine.csv", "sine", {}, "System ID (torque feedback is filtered: inertia came from the step fit, ~0.010).", {}),
  ("spin30.csv", "spin", {"rpm": 30.0, "seconds": 30.0}, "Unloaded 30 rpm spin.", {}),
  ("wiggle_arm.csv", "wiggle", {"amp_deg": 9.7, "period": 4.0, "kp": 20.0, "kd": 0.5, "arm_attached": True},
   "Free swing with the A1 lever arm on.", {}),
  ("scale_check1.csv", "scale", {"levels": "1", "hold": 6.0, "dir": "+1", "search": 11.5, "arm": "0.10"},
   "Line check (1 N*m); the line crept from 1.0 to 0.55 N*m before the spring-follow fix.", {}),
  ("scale_run1.csv", "scale", {"levels": "1,2,3,4,5,6", "hold": 6.0, "dir": "+1", "search": 11.5, "arm": "0.10"},
   "Hook-scale torque test: scale 'about right' on every step, ~6.1 kg at 6 N*m.", {"scale_kg": {"5": 6.1}}),
  ("scale_hold6.csv", "scale", {"levels": "2,4,6", "hold": 4.0, "last_hold": 120.0, "dir": "+1", "search": 11.5, "arm": "0.10"},
   "Heat test: 6 N*m for 2 min.", {}),
  ("scale_hold8.csv", "scale", {"levels": "2,4,6,7,8", "hold": 4.0, "last_hold": 300.0, "dir": "+1", "search": 25.0,
                                "arm": "0.10"},
   "Heat test: 8 N*m, ended by the gentle 57 C stop after 4 min. The builder measured ~145 F (63 C) on the steel output side.",
   {}),
]


def _wiggle(c, params):
  p0 = c["pos"][0]
  err = np.abs(c["pos"] - c["target"])
  return {"asked_deg": params["amp_deg"], "reached_up_deg": round(float((c["pos"] - p0).max() * DEG), 2),
          "reached_dn_deg": round(float((c["pos"] - p0).min() * DEG), 2), "worst_err_deg": round(float(err.max() * DEG), 2),
          "worst_torque": round(float(np.abs(c["torque"]).max()), 3), "frames": len(c["pos"]),
          "kp": params["kp"], "kd": params["kd"]}


def _step(c, params):
  rtt = np.sort((c["t_fb"] - c["t_cmd"]) * 1000)
  return {"rtt_median_ms": round(float(np.median(rtt)), 2), "rtt_p95_ms": round(float(np.percentile(rtt, 95)), 2),
          "rtt_max_ms": round(float(rtt.max()), 2)}


def _breakaway(c, params):
  out = []
  for tag in sorted({t for t in c["tag"] if re.fullmatch(r"ramp[+-]\d", t)}):  # not the start-up gain "ramp"
    idx = np.where(c["tag"] == tag)[0]
    moved = np.where(np.abs(c["pos"][idx] - c["pos"][idx[0]]) > 0.005)[0]
    out.append(round(float(abs(c["tff"][idx[moved[0]]])), 3) if len(moved) else None)
  return {"breakaway": out}


def _friction(c, params):
  sweeps = []
  for tag in sorted({t for t in c["tag"] if t.startswith("sweep")}):
    v = float(tag[6:]) * (1 if tag[5] == "+" else -1)
    idx = np.where((c["tag"] == tag) & (np.abs(np.abs(c["vff"]) - abs(v)) < 1e-6))[0][15:]
    if len(idx) > 5:
      sweeps.append({"v": v, "vel": round(float(c["vel"][idx].mean()), 4), "torque": round(float(c["torque"][idx].mean()), 4)})
  return {"sweeps": sweeps}


def _spin(c, params):
  t = c["t_cmd"] - c["t_cmd"][0]
  m = (t > 3.0) & (t < 2.0 + params["seconds"])
  vel, tq = c["vel"][m], c["torque"][m]
  turns = float(np.sum(c["vel"][1:] * np.diff(c["t_fb"]))) / (2 * math.pi)
  rpm = 60 / (2 * math.pi)
  return {"rpm": round(float(vel.mean() * rpm), 2), "rpm_min": round(float(vel.min() * rpm), 2),
          "rpm_max": round(float(vel.max() * rpm), 2), "torque_mean": round(float(tq.mean()), 3),
          "torque_max": round(float(np.abs(tq).max()), 3), "turns": round(turns, 2),
          "temp_start": round(float(c["temp"][0]), 1), "temp_end": round(float(c["temp"][-1]), 1)}


def _scale(c, params):
  levels = []
  for lv in params["levels"].split(","):
    T = float(lv)
    idx = np.where(c["tag"] == f"T{T:g}")[0]
    if len(idx) < 10:
      continue
    t = c["t_fb"][idx]
    held = idx[t > t[-1] - 3.0]
    levels.append({"asked": T, "motor": round(float(c["torque"][held].mean()), 3),
                   "spring": round(float((50.0 * (c["target"][held] - c["pos"][held])).mean()), 3),
                   "moved_deg": round(float((c["pos"][idx[-1]] - c["pos"][idx[0]]) * DEG), 2),
                   "hold_s": round(float(t[-1] - t[0] - 0.5), 1), "temp_start": round(float(c["temp"][idx[0]]), 1),
                   "temp_end": round(float(c["temp"][idx[-1]]), 1), "hot_stop": bool(c["temp"][idx[-1]] >= 57.0)})
  return {"direction": 1, "arm_m": float(params["arm"]), "levels": levels}


SUMMARY = {"wiggle": _wiggle, "step": _step, "breakaway": _breakaway, "friction": _friction, "spin": _spin,
           "scale": _scale, "sine": lambda c, p: {}}


class Command(BaseCommand):
  help = "Create motor M01 and its 2026-11-23 bench runs from pi/logs (idempotent)."

  def handle(self, *args, **opts):
    motor, created = Motor.objects.get_or_create(
      uid=UID,
      defaults=dict(label="M01", can_id=127, status="testing",
                    notes="First RS01. Bench-tested 2026-11-23 before the app existed (pi/README.md). "
                          "Still on the factory CAN id 127."),
    )
    if created:
      motor.log("registered", "Imported from the 2026-11-23 bench logs")
    dest_dir = settings.MEDIA_ROOT / "runs"
    dest_dir.mkdir(parents=True, exist_ok=True)
    n = 0
    for fname, kind, params, note, extra in HISTORY:
      src = settings.BENCH_LOGS / fname
      if not src.exists() or Run.objects.filter(motor=motor, imported=True, params__file=fname).exists():
        continue
      rel = f"runs/imported_{fname}"
      shutil.copy(src, settings.MEDIA_ROOT / rel)
      c = load_csv(rel)
      result = {"ok": True, "imported": True, **SUMMARY[kind](c, params), **extra}
      when = timezone.make_aware(dt.datetime.fromtimestamp(src.stat().st_mtime))
      dur = float(c["time"][-1]) if c is not None else None
      run = Run.objects.create(motor=motor, kind=kind, params={**params, "file": fname}, status="done", result=result,
                               csv=rel, imported=True, note=note, exit_code=0,
                               command=f"(imported from pi/logs/{fname})")
      Run.objects.filter(pk=run.pk).update(created=when, started=when - dt.timedelta(seconds=dur or 0), finished=when)
      n += 1
    self.stdout.write(f"motor {motor.label} ({'created' if created else 'exists'}); imported {n} run(s)")
