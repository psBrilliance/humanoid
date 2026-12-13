"""Hip cable route study v2: anchors on lines through the joint axes; fcl objects built once, only moved per pose."""
import sys, numpy as np, fcl
from humanoid_cad.leg import hip as H, joint as J

def bundle_d(n):
  return 2 * np.sqrt(n * (2 * np.pi * 1.5**2 + 2 * np.pi * 0.75**2) / 0.6 / np.pi)

A = H.assembly()
skip = ("head", "washer", "nut", "xt30")
objs = {k: (J._bvh(s), b) for k, (s, b) in A.items() if not any(t in k for t in skip)}

def pose(yaw=0.0, roll=0.0, pitch=0.0):
  T = H.body_T(yaw, roll, pitch)
  for k, (o, b) in objs.items():
    o.setTransform(fcl.Transform(T[b][:3, :3], T[b][:3, 3]))
  return T

def w(p, T, body):
  return (T[body] @ np.append(p, 1.0))[:3]

def capsule(a, b, r, trim=0.0):
  v = b - a; L = np.linalg.norm(v); d = v / L
  a, b = a + d * trim, b - d * trim; L -= 2 * trim
  z = np.array([0, 0, 1.0]); ax = np.cross(z, d); s = np.linalg.norm(ax); c = z @ d
  R = np.eye(3) if s < 1e-9 else (lambda k: np.eye(3) + k * s + k @ k * (1 - c))(
      np.array([[0, -ax[2] / s, ax[1] / s], [ax[2] / s, 0, -ax[0] / s], [-ax[1] / s, ax[0] / s, 0]]))
  return fcl.CollisionObject(fcl.Capsule(r, max(L, 0.1)), fcl.Transform(R, (a + b) / 2))

def gap(o1, o2):
  if fcl.collide(o1, o2, fcl.CollisionRequest(), fcl.CollisionResult()):
    return 0.0
  return fcl.distance(o1, o2, fcl.DistanceRequest(), fcl.DistanceResult())

def check(label, segs, n, poses, trim=4.0, ignore=()):
  """segs: list of ((body, point), (body, point)); a free span if the bodies differ."""
  r = bundle_d(n) / 2
  worst = {}
  lens = []
  for p in poses:
    T = pose(*p)
    for (ba, pa), (bb, pb) in segs:
      a, b = w(pa, T, ba), w(pb, T, bb)
      if ba != bb:
        lens.append(np.linalg.norm(b - a))
      cap = capsule(a, b, r, trim)
      for k, (o, body) in objs.items():
        if k in ignore:
          continue
        g = gap(cap, o)
        if g < worst.get(k, (1e9,))[0]:
          worst[k] = (g, p)
  close = sorted(worst.items(), key=lambda kv: kv[1][0])[:4]
  span = f"free span {min(lens):.0f}..{max(lens):.0f} mm, " if lens else ""
  print(f"{label}: {n} cables ~{2*r:.1f} mm; {span}closest: " + ", ".join(f"{k} {g:.1f} @ {tuple(round(float(x)) for x in p)}" for k, (g, p) in close))


def check_flat(label, segs, n, poses, trim=4.0, ignore=(), t=8.0):
  """Loose wires lie flat-ish: model the bundle as two capsules of radius t/2 side by side in x (width ~ area / t)."""
  area = n * (2 * np.pi * 1.5**2 + 2 * np.pi * 0.75**2) / 0.75
  wid = max(t, area / t)
  off = np.array([(wid - t) / 2, 0, 0])
  worst, lens = {}, []
  for p in poses:
    T = pose(*p)
    for (ba, pa), (bb, pb) in segs:
      a, b = w(pa, T, ba), w(pb, T, bb)
      if ba != bb:
        lens.append(np.linalg.norm(b - a))
      for sgn in (-1, 1):
        oa = (T[ba][:3, :3] @ off) * sgn
        ob = (T[bb][:3, :3] @ off) * sgn
        cap = capsule(a + oa, b + ob, t / 2, trim)
        for k, (o, body) in objs.items():
          if k in ignore:
            continue
          g = gap(cap, o)
          if g < worst.get(k, (1e9,))[0]:
            worst[k] = (g, p)
  close = sorted(worst.items(), key=lambda kv: kv[1][0])[:4]
  span = f"free span {min(lens):.0f}..{max(lens):.0f} mm, " if lens else ""
  print(f"{label}: {n} cables, flat {t:.0f} x {wid:.1f} mm; {span}closest: " + ", ".join(f"{k} {g:.1f} @ {tuple(round(float(x)) for x in p)}" for k, (g, p) in close))

THIGH_A = np.array([2.0, 2.25, -30.0])
TONGUE_IN = np.array([2.0, 2.25, 16.0])
TONGUE_OUT = np.array([16.0, 2.25, 27.0])
YAW_A = np.array([16.0, 0.0, 53.0])
YAW_B = np.array([28.0, 0.0, 60.0])
YAW_C = np.array([50.0, 0.0, 60.0])
pitch = [(0, 0, q) for q in np.arange(H.PITCH.q_min, H.PITCH.q_max + 0.1, 5)]
roll = [(0, q, p) for q in np.arange(H.ROLL.q_min, H.ROLL.q_max + 0.1, 5) for p in (-80, -40, 0, 40)]
check_flat("pitch crossing (thigh -> tongue)", [(("thigh", THIGH_A), ("roll", TONGUE_IN))], 3, pitch)
check_flat("tongue channel (roll link)", [(("roll", TONGUE_IN), ("roll", TONGUE_OUT))], 3, pitch + roll, trim=0.0)
check_flat("roll crossing (tongue -> H7)", [(("roll", TONGUE_OUT), ("yaw", YAW_A))], 4, roll)
check_flat("yaw link run to the front", [(("yaw", YAW_A), ("yaw", YAW_B)), (("yaw", YAW_B), ("yaw", YAW_C))], 4, roll, trim=0.0, ignore=("H7", "H5"))
