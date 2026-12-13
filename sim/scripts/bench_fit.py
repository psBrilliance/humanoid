"""Fit the RS01 actuator model from bench system-ID logs (pi/robstride_move.py).

Usage: ./sim/run python scripts/bench_fit.py [../pi/logs]

Reads sysid_{step,breakaway,friction,sine}.csv and prints:
  - command -> reply round trip, and the step response (delay, rise, overshoot);
  - breakaway (static friction) torque;
  - Coulomb + viscous friction from constant-speed sweeps;
  - reflected inertia (armature) from the sine wiggles;
and compares them with the simulator's ROBSTRIDE_01 spec.
"""

import csv
import sys
from pathlib import Path

import numpy as np


def load(path: Path) -> dict:
  rows = list(csv.DictReader(open(path)))
  out = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != "tag"}
  out["tag"] = np.array([r["tag"] for r in rows])
  return out


def deriv(t, x, half=3):
  """Local quadratic fit over +-half samples: first and second derivative."""
  d1, d2 = np.full_like(x, np.nan), np.full_like(x, np.nan)
  for i in range(half, len(x) - half):
    tt = t[i - half : i + half + 1] - t[i]
    c = np.polyfit(tt, x[i - half : i + half + 1], 2)
    d1[i], d2[i] = c[1], 2 * c[0]
  return d1, d2


def main() -> None:
  d = Path(sys.argv[1] if len(sys.argv) > 1 else "../pi/logs")

  # --- step: latency and response --------------------------------------------
  s = load(d / "sysid_step.csv")
  rtt = (s["t_fb"] - s["t_cmd"]) * 1000
  print(f"reply round trip (send -> feedback back on the Pi): median {np.median(rtt):.1f} ms, 95% {np.percentile(rtt, 95):.1f}, max {rtt.max():.1f}")
  print("step response, 0.04 rad (2.3 deg), kp 50 kd 1:")
  for k in range(6):
    tag = f"step{k}"
    idx = np.where(s["tag"] == tag)[0]
    if len(idx) < 5:
      continue
    i0 = idx[0]
    p_before, tgt = s["pos"][i0 - 1], s["target"][i0]
    size = tgt - p_before
    if abs(size) < 0.02:
      continue
    t0 = s["t_cmd"][i0]
    frac = (s["pos"][idx] - p_before) / size
    t = (s["t_fb"][idx] - t0) * 1000

    def first(th):
      j = np.argmax(frac >= th)
      return t[j] if frac[j] >= th else float("nan")

    print(f"  {tag}: first reply torque {s['torque'][i0]:+.2f} N*m; moves 5% at {first(0.05):.0f} ms, 50% {first(0.5):.0f} ms, 90% {first(0.9):.0f} ms; "
          f"overshoot {100 * (frac.max() - 1):.0f}%; final error {np.degrees(s['pos'][idx[-1]] - tgt):+.2f} deg")

  # --- breakaway ---------------------------------------------------------------
  b = load(d / "sysid_breakaway.csv")
  brk = []
  for tag in sorted(set(t for t in b["tag"] if t.startswith("ramp"))):
    idx = np.where(b["tag"] == tag)[0]
    p0 = b["pos"][idx[0]]
    moved = np.where(np.abs(b["pos"][idx] - p0) > 0.005)[0]
    if len(moved):
      brk.append(abs(b["tff"][idx[moved[0]]]))
  print(f"breakaway (static friction), commanded torque when it starts to turn: {np.mean(brk):.3f} N*m (range {min(brk):.3f}-{max(brk):.3f}, n={len(brk)})")

  # --- friction sweeps -----------------------------------------------------------
  f = load(d / "sysid_friction.csv")
  pts = []
  for tag in sorted(set(t for t in f["tag"] if t.startswith("sweep"))):
    v = float(tag[6:]) * (1 if tag[5] == "+" else -1)
    idx = np.where((f["tag"] == tag) & (np.abs(np.abs(f["vff"]) - abs(v)) < 1e-6))[0]
    if len(idx) < 10:
      continue
    idx = idx[int(0.15 * 100) :]  # skip 0.15 s after reaching speed
    pts.append((v, f["vel"][idx].mean(), f["torque"][idx].mean(), f["torque"][idx].std()))
  pts.sort()
  print("constant-speed sweeps (torque needed to keep turning):")
  for v, vm, tq, sd in pts:
    print(f"  asked {v:+.1f} rad/s  measured {vm:+.3f}  torque {tq:+.3f} +- {sd:.3f} N*m")
  V = np.array([p[1] for p in pts])
  T = np.array([p[2] for p in pts])
  A = np.c_[np.sign(V), V, np.ones_like(V)]
  (fc, bv, c0), *_ = np.linalg.lstsq(A, T, rcond=None)
  print(f"  fit: Coulomb {fc:.3f} N*m + viscous {bv:.3f} N*m/(rad/s) x speed, offset {c0:+.3f}")

  # --- sine: inertia -------------------------------------------------------------
  w = load(d / "sysid_sine.csv")
  keep = np.array([t.startswith("sine") for t in w["tag"]])
  t, pos, tq, vel = w["t_fb"][keep], w["pos"][keep], w["torque"][keep], w["vel"][keep]
  v_fit, a_fit = deriv(t, pos)
  ok = ~np.isnan(a_fit) & (np.abs(v_fit) > 0.05)
  # torque = J*a + fc*sign(v) + b*v + c   (friction terms fitted too, then compared)
  A = np.c_[a_fit[ok], np.sign(v_fit[ok]), v_fit[ok], np.ones(ok.sum())]
  (J, fc2, b2, c2), *_ = np.linalg.lstsq(A, tq[ok], rcond=None)
  # also with friction fixed from the sweeps
  J_fixed = np.linalg.lstsq(a_fit[ok, None], tq[ok] - (fc * np.sign(v_fit[ok]) + bv * v_fit[ok] + c0), rcond=None)[0][0]
  resid = tq[ok] - A @ np.array([J, fc2, b2, c2])
  print(f"inertia from 1-4 Hz wiggles: J = {J:.4f} kg*m^2 (friction fitted: Coulomb {fc2:.3f}, viscous {b2:.3f}); "
        f"with sweep friction fixed: {J_fixed:.4f}; fit residual {resid.std():.3f} N*m")
  for fq in (1, 2, 3, 4):
    m = np.array([tg == f"sine{fq}" for tg in w["tag"][keep]]) & ok
    if m.sum() > 20:
      print(f"  {fq} Hz: peak accel {np.abs(a_fit[m]).max():5.1f} rad/s^2, inertia torque ~{J * np.abs(a_fit[m]).max():.2f} N*m, measured torque peak {np.abs(tq[m]).max():.2f}")

  print("\nsim (src/humanoid/v1/spec.py ROBSTRIDE_01): armature 0.0075 kg*m^2, frictionloss 0.15 N*m, damping kd 0.6")


if __name__ == "__main__":
  main()
