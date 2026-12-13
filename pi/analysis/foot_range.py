"""Leg D ankle: what a free hand-moved recording (foot-record, or an ankle-swing's cal-sweep rows) says about the
linkage. Envelope per pitch band, then fits of the crank offsets with and without rod-length errors (2026-12-07, run 176).
Usage: python3 foot_range.py run_176.csv"""
import csv, math, sys, types
sys.modules.setdefault("serial", types.ModuleType("serial"))
sys.path.insert(0, str(__import__("pathlib").Path(__file__).resolve().parents[1]))  # pi/
import robstride_move as rm

deg, D = math.degrees, math.radians
path = sys.argv[1]
rows = list(csv.DictReader(open(path)))
tags = {r["tag"] for r in rows}
th, tl = ("free:M04", "free:M05") if "free:M04" in tags else ("cal-sweep:hi", "cal-sweep:lo")
hi = [float(r["pos"]) for r in rows if r["tag"] == th]
lo = [float(r["pos"]) for r in rows if r["tag"] == tl]
sg = rm.ANKLE_SIGN
pts = sorted(set((round(a / sg[0], 4), round(b / sg[1], 4)) for a, b in zip(hi, lo)))
print(f"{path}: {len(hi)} readings, {len(pts)} distinct")


def geom(dr):
  return {k: dict(v, rod=v["rod"] + d) for (k, v), d in zip(rm.ANKLE_GEOM.items(), dr)}


def poses(b, g):
  out, q = [], (0.0, 0.0)
  for c in pts:
    try:
      q = rm.ankle_fk(c[0] - b[0], c[1] - b[1], guess=q, geom=g)
      out.append(q)
    except ValueError:
      out.append(None)
  return [x for x in out if x]


PB = [(-25 + 5 * i, -20 + 5 * i) for i in range(8)]  # pitch bands where the roll stops are what limits roll (CAD)
RB = [(-8 + 4 * i, -4 + 4 * i) for i in range(4)]  # roll bands where the toe-up stop limits pitch


def bands(P):
  rb = []
  for a, z in PB:
    s = [x[1] for x in P if a <= deg(x[0]) < z]
    if len(s) >= 8:
      rb.append((a, z, min(s), max(s), len(s)))
  pb = []
  for a, z in RB:
    s = [x[0] for x in P if a <= deg(x[1]) < z]
    if len(s) >= 8:
      pb.append((a, z, min(s), len(s)))
  return rb, pb


def resid(p, R=15.0):
  b, dr = p[:2], (p[2:] + [0.0, 0.0])[:2]
  P = poses(b, geom(dr))
  rb, pb = bands(P)
  r = []
  for _a, _z, mn, mx, _n in rb:
    r += [deg(mx) - R, deg(mn) + R]
  for _a, _z, mn, _n in pb:
    r.append(deg(mn) + 35.0)
  return r


def fit(p, n_iter=12):
  p = list(p)
  for _ in range(n_iter):
    r0 = resid(p)
    J = []
    for i in range(len(p)):
      q = list(p)
      h = 1e-4 if i < 2 else 0.05
      q[i] += h
      r1 = resid(q)
      m = min(len(r0), len(r1))
      J.append([(x - y) / h for x, y in zip(r1[:m], r0[:m])])
    m = min(len(c) for c in J)
    r0 = r0[:m]
    n = len(p)
    A = [[sum(J[i][k] * J[j][k] for k in range(m)) for j in range(n)] for i in range(n)]
    g = [sum(J[i][k] * r0[k] for k in range(m)) for i in range(n)]
    # solve A x = g (small, Gaussian elimination with a little damping)
    for i in range(n):
      A[i][i] += 1e-6
    M = [A[i] + [g[i]] for i in range(n)]
    for i in range(n):
      piv = max(range(i, n), key=lambda k: abs(M[k][i]))
      M[i], M[piv] = M[piv], M[i]
      for k in range(n):
        if k != i:
          f = M[k][i] / M[i][i]
          M[k] = [a - f * c for a, c in zip(M[k], M[i])]
    x = [M[i][n] / M[i][i] for i in range(n)]
    p = [a - c for a, c in zip(p, x)]
    if max(abs(v) for v in x) < 1e-6:
      break
  r = resid(p)
  return p, math.sqrt(sum(v * v for v in r) / len(r))


b0, _q, _c, rms0 = rm._ankle_fit(pts, [])
print(f"\nthe calibration's own fit (rods as CAD): b = {deg(b0[0]):+.1f}, {deg(b0[1]):+.1f} deg, rms {rms0:.2f}")
for label, p0 in (("rods as CAD, offsets fitted to every band", list(b0)), ("rod lengths fitted too", list(b0) + [0.0, 0.0])):
  p, rms = fit(p0)
  dr = (p[2:] + [0.0, 0.0])[:2]
  P = poses(p[:2], geom(dr))
  rb, pb = bands(P)
  print(f"\n{label}: offsets {deg(p[0]):+.1f}, {deg(p[1]):+.1f} deg; rod errors long {dr[0]:+.2f} mm, short {dr[1]:+.2f} mm; "
        f"band rms {rms:.2f} deg")
  print(f"  pitch range {deg(min(x[0] for x in P)):+.1f} .. {deg(max(x[0] for x in P)):+.1f}")
  for a, z, mn, mx, n in rb:
    print(f"  pitch {a:+4d}..{z:+4d}: roll {deg(mn):+6.1f} .. {deg(mx):+6.1f}  (span {deg(mx - mn):4.1f}, centre {deg(mx + mn) / 2:+5.1f}, n {n})")
  for a, z, mn, n in pb:
    print(f"  roll {a:+3d}..{z:+3d}: toe up to {deg(mn):+6.1f}  (n {n})")
  lv = rm.ankle_ik(0.0, 0.0, geom(dr))
  print(f"  level = M04 {deg(sg[0] * (lv[0] + p[0])):+.1f}, M05 {deg(sg[1] * (lv[1] + p[1])):+.1f} deg")
