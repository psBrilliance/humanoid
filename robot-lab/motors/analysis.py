"""Turning run logs into chart series and per-motor key numbers."""

from __future__ import annotations

import csv
import math
from pathlib import Path

import numpy as np
from django.conf import settings

from .models import Motor, Run

# What the simulator assumes (sim/src/humanoid/v1/spec.py ROBSTRIDE_01_MEASURED + Gait4 randomisation).
SIM = {
  "friction": "0.15 N*m (randomised 0.10-0.20)",
  "armature": "0.010 kg*m^2 (randomised 0.008-0.012)",
  "torque": "17 N*m peak, 6 N*m continuous",
}


def load_csv(rel: str) -> dict[str, np.ndarray] | None:
  """Columns of a run's CSV. Two layouts: system-ID/spin/scale (tag,t_cmd,...,t_fb,pos,...)
  and swing (t,target,pos,vel,torque,temp). Adds 'time' (s from start) to both."""
  path = Path(settings.MEDIA_ROOT) / rel
  if not rel or not path.exists():
    return None
  with open(path) as f:
    rows = list(csv.DictReader(f))
  if not rows:
    return None
  cols: dict[str, np.ndarray] = {}
  for k in rows[0]:
    if k == "tag":
      cols["tag"] = np.array([r["tag"] for r in rows])
    else:
      cols[k] = np.array([float(r[k]) for r in rows])
  t = cols.get("t_fb", cols.get("t"))
  cols["time"] = t - t[0]
  return cols


def series(run: Run, max_points: int = 1500) -> dict | None:
  """Chart data: time, arm angle and target (deg, from the start), torque, temperature, speed."""
  c = load_csv(run.csv)
  if c is None:
    return None
  if run.kind in ("leg-walk", "walk-ladder", "leg-walk4", "walk4-ladder", "leg-walk6", "walk6-ladder"):
    return _walk_series(c, max_points)
  if run.kind == "foot-record":
    return _foot_series(c, max_points)
  if run.kind == "hip-record":
    return _hip_record_series(c, max_points)
  n = len(c["time"])
  step = max(1, math.ceil(n / max_points))
  idx = np.arange(0, n, step)
  p0 = c["pos"][0]
  out = {
    "time": np.round(c["time"][idx], 3).tolist(),
    "pos": np.round(np.degrees(c["pos"][idx] - p0), 3).tolist(),
    "target": np.round(np.degrees(c["target"][idx] - p0), 3).tolist() if "target" in c else None,
    "torque": np.round(c["torque"][idx], 3).tolist(),
    "temp": np.round(c["temp"][idx], 2).tolist(),
    "vel": np.round(c["vel"][idx], 3).tolist(),
  }
  if run.kind == "spin":  # position wraps; speed in rpm is the useful line
    out["rpm"] = np.round(c["vel"][idx] * 60 / (2 * math.pi), 2).tolist()
  return out


def _walk_series(c: dict, max_points: int) -> dict | None:
  """leg-walk: the walk itself, hip and knee side by side (rows walk:hip / walk:knee, one of each per tick); angles in
  deg from where each joint started the walk."""
  if "tag" not in c:
    return None
  h, k = c["tag"] == "walk:hip", c["tag"] == "walk:knee"
  n = min(int(h.sum()), int(k.sum()))
  if n == 0:
    return None
  idx = np.arange(0, n, max(1, math.ceil(n / max_points)))
  t = c["time"][h][:n]

  def col(mask, name, deg=False):
    v = c[name][mask][:n]
    if deg:
      v = np.degrees(v - c["pos"][mask][0])
    return np.round(v[idx], 3).tolist()

  return {"time": np.round(t[idx] - t[0], 3).tolist(),
          "pos": col(h, "pos", True), "target": col(h, "target", True), "torque": col(h, "torque"), "temp": col(h, "temp"),
          "vel": col(h, "vel"), "knee_pos": col(k, "pos", True), "knee_target": col(k, "target", True),
          "knee_torque": col(k, "torque"), "knee_temp": col(k, "temp")}


def _foot_series(c: dict, max_points: int) -> dict | None:
  """foot-record: both ankle motors' positions (deg, as read) over time (rows free:M04 / free:M05, one of each per reading)."""
  if "tag" not in c:
    return None
  h, l = c["tag"] == "free:M04", c["tag"] == "free:M05"
  n = min(int(h.sum()), int(l.sum()))
  if n == 0:
    return None
  idx = np.arange(0, n, max(1, math.ceil(n / max_points)))
  return {"time": np.round(c["time"][h][:n][idx], 3).tolist(),
          "m04": np.round(np.degrees(c["pos"][h][:n][idx]), 2).tolist(),
          "m05": np.round(np.degrees(c["pos"][l][:n][idx]), 2).tolist()}


def _hip_record_series(c: dict, max_points: int) -> dict | None:
  """hip-record: each motor's position (deg from its first reading) over time; rows "<step>:M<id>", one per motor per
  reading."""
  if "tag" not in c:
    return None
  ids = sorted({t.rsplit(":", 1)[1] for t in c["tag"] if ":M" in t})
  masks = {i: np.char.endswith(c["tag"].astype(str), ":" + i) for i in ids}
  n = min((int(m.sum()) for m in masks.values()), default=0)
  if n == 0:
    return None
  idx = np.arange(0, n, max(1, math.ceil(n / max_points)))
  first = masks[ids[0]]
  return {"time": np.round(c["time"][first][:n][idx], 3).tolist(),
          "motors": {i: np.round(np.degrees(c["pos"][m][:n][idx] - c["pos"][m][0]), 2).tolist() for i, m in masks.items()}}


def friction_fit(sweeps: list[dict]) -> dict | None:
  """Coulomb + viscous + offset fit of the constant-speed sweep torques."""
  if not sweeps or len(sweeps) < 4:
    return None
  v = np.array([s["vel"] for s in sweeps])
  t = np.array([s["torque"] for s in sweeps])
  a = np.c_[np.sign(v), v, np.ones_like(v)]
  (fc, bv, c0), *_ = np.linalg.lstsq(a, t, rcond=None)
  return {"coulomb": round(float(fc), 3), "viscous": round(float(bv), 3), "offset": round(float(c0), 3)}


def heat_rate(run: Run) -> dict | None:
  """Warming rate in the last (long) step of a scale run: C/min, and normalised to 6 N*m
  (heat ~ torque^2), from a straight-line fit over the second half of the hold."""
  levels = (run.result or {}).get("levels") or []
  if not levels or levels[-1].get("hold_s", 0) < 60:
    return None
  c = load_csv(run.csv)
  if c is None or "tag" not in c:
    return None
  T = levels[-1]["asked"]
  tag = f"T{T:g}"
  m = c["tag"] == tag
  if m.sum() < 100:
    return None
  t, temp = c["time"][m], c["temp"][m]
  half = t > t[0] + (t[-1] - t[0]) / 2
  slope = float(np.polyfit(t[half], temp[half], 1)[0]) * 60
  return {"torque": T, "c_per_min": round(slope, 2), "c_per_min_at_6": round(slope * (6.0 / T) ** 2, 2),
          "temp_start": levels[-1].get("temp_start"), "temp_end": levels[-1].get("temp_end"),
          "hold_s": levels[-1].get("hold_s")}


def torque_check(run: Run) -> list[dict]:
  """Per step: asked, the motor's own reading, and (if typed in) the scale reading as N*m."""
  res = run.result or {}
  arm = float(res.get("arm_m") or run.params.get("arm") or 0.10)
  readings = res.get("scale_kg") or {}
  out = []
  for i, lv in enumerate(res.get("levels") or []):
    kg = readings.get(str(i))
    scale_nm = kg * 9.81 * arm if kg not in (None, "") else None
    out.append({**lv, "step": i, "expected_kg": round(lv["asked"] / (9.81 * arm), 2), "scale_kg": kg,
                "scale_nm": round(scale_nm, 2) if scale_nm is not None else None,
                "error_pct": round(100 * (lv["motor"] - scale_nm) / scale_nm, 1) if scale_nm else None})
  return out


def key_numbers(motor: Motor) -> list[dict]:
  """The motor's latest measured numbers, each with the run it came from and the sim value."""
  rows = []

  def latest(kind):
    return motor.runs.filter(kind=kind, status="done").exclude(result=None).order_by("-created").first()

  r = latest("breakaway")
  if r and r.result.get("breakaway"):
    vals = [x for x in r.result["breakaway"] if x is not None]
    if vals:
      rows.append({"name": "Static friction (breakaway)", "value": f"{np.mean(vals):.3f} N*m",
                   "detail": f"{min(vals):.3f}-{max(vals):.3f}, n={len(vals)}", "sim": SIM["friction"], "run": r})
  r = latest("friction")
  fit = friction_fit((r.result or {}).get("sweeps")) if r else None
  if fit:
    rows.append({"name": "Running friction (sweep fit)", "value": f"{fit['coulomb']:.3f} N*m",
                 "detail": (f"rises {fit['viscous']:.3f} N*m per rad/s" if fit["viscous"] >= 0
                            else f"falls {-fit['viscous']:.3f} N*m per rad/s (lower when turning faster)"),
                 "sim": SIM["friction"], "run": r})
  r = latest("step")
  if r and r.result.get("rtt_median_ms"):
    rows.append({"name": "Reply round trip", "value": f"{r.result['rtt_median_ms']:.1f} ms",
                 "detail": f"95% {r.result['rtt_p95_ms']:.1f}, max {r.result['rtt_max_ms']:.1f}", "sim": "-", "run": r})
  r = latest("spin")
  if r and r.result.get("rpm") is not None:
    rows.append({"name": "Spin", "value": f"{r.result['rpm']:.1f} rpm",
                 "detail": f"torque to keep turning {r.result['torque_mean']:.3f} N*m (max {r.result['torque_max']:.2f})",
                 "sim": SIM["friction"], "run": r})
  for r in motor.runs.filter(kind="scale").exclude(result=None).order_by("-created"):
    checks = [c for c in torque_check(r) if c["scale_nm"]]
    if checks:
      worst = max(checks, key=lambda c: abs(c["error_pct"]))
      rows.append({"name": "Torque vs hook scale", "value": f"{worst['error_pct']:+.1f}% worst",
                   "detail": ", ".join(f"{c['asked']:g}: motor {c['motor']:.2f} / scale {c['scale_nm']:.2f}" for c in checks),
                   "sim": SIM["torque"], "run": r})
      break
  for r in motor.runs.filter(kind="soak").exclude(result=None).order_by("-created"):
    lv, sk = (r.result.get("levels") or [{}])[-1], r.result.get("soak") or {}
    if lv.get("temp_end") is not None:
      state = "levelled off" if sk.get("levelled") else ("stopped at 57 C" if lv.get("hot_stop") else "still warming")
      rows.append({"name": f"Heat soak at {lv['asked']:g} N*m", "value": f"{lv['temp_end']} C, {state}",
                   "detail": f"{lv['temp_start']} -> {lv['temp_end']} C in {lv['hold_s'] / 60:.0f} min"
                             + (f"; {sk['rate_end_c_per_min']:+.2f} C/min at the end" if "rate_end_c_per_min" in sk else ""),
                   "sim": "hottest walking motor ~3.3 N*m RMS", "run": r})
      break
  from .runner import cooling_label
  seen = set()
  for r in motor.runs.filter(kind="knee-soak").exclude(result=None).order_by("-created"):
    lv, sk = (r.result.get("levels") or [{}])[-1], r.result.get("soak") or {}
    cool = (r.params or {}).get("cooling", "")
    if lv.get("temp_end") is None or cool in seen:
      continue
    seen.add(cool)
    state = "levelled off" if sk.get("levelled") else ("stopped at 57 C" if lv.get("hot_stop") else "still warming")
    rows.append({"name": f"Knee heat soak at {lv['asked']:g} N*m, {cooling_label(r)}", "value": f"{lv['temp_end']} C, {state}",
                 "detail": f"{lv['temp_start']} -> {lv['temp_end']} C in {lv['hold_s'] / 60:.0f} min"
                           + (f"; {sk['rate_end_c_per_min']:+.2f} C/min at the end" if "rate_end_c_per_min" in sk else ""),
                 "sim": "hottest walking motor ~3.3 N*m RMS", "run": r})
  for r in motor.runs.filter(kind="scale").exclude(result=None).order_by("-created"):
    h = heat_rate(r)
    if h:
      rows.append({"name": f"Heating at {h['torque']:g} N*m", "value": f"{h['c_per_min']:.1f} C/min",
                   "detail": f"{h['temp_start']} -> {h['temp_end']} C in {h['hold_s']:.0f} s; "
                             f"~{h['c_per_min_at_6']:.1f} C/min at 6 N*m",
                   "sim": "6 N*m continuous rating", "run": r})
      break
  return rows


def checklist(motor: Motor) -> list[dict]:
  """Intake checks for a new motor: done or not, and the run that proves it."""

  def last(kind):
    return motor.runs.filter(kind=kind).exclude(status__in=Run.ACTIVE).order_by("-created").first()

  items = []
  items.append({"name": "Own CAN id (not the factory 127)", "ok": motor.can_id is not None and motor.can_id != 127,
                "run": last("set-id"), "kind": "set-id"})
  r = last("status")
  res = (r.result or {}) if r else {}
  vbus = (res.get("params") or {}).get("VBUS")
  faults = (res.get("feedback") or {}).get("faults")
  items.append({"name": "Answers: 24 V, no faults", "ok": bool(r and res.get("ok") and vbus and 20 < vbus < 50 and not faults),
                "run": r, "kind": "status"})
  r = last("wiggle")
  res = (r.result or {}) if r else {}
  items.append({"name": "Swings cleanly (error under 3 deg)",
                "ok": bool(r and r.status == "done" and res.get("worst_err_deg") is not None and res["worst_err_deg"] < 3),
                "run": r, "kind": "wiggle"})
  r = last("spin")
  res = (r.result or {}) if r else {}
  target = (r.params or {}).get("rpm") if r else None
  ok = bool(r and r.status == "done" and target and res.get("rpm") is not None
            and abs(res["rpm"] - target) <= 0.1 * abs(target) and res.get("torque_mean", 9) < 0.4)
  items.append({"name": "Spins smoothly (speed within 10%, low drag)", "ok": ok, "run": r, "kind": "spin"})
  return items
