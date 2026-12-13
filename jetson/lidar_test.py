"""RPLIDAR C1 bench test on the Jetson: info + health, a standard scan for N seconds (it spins), per-revolution stats,
the last revolutions saved as CSV (angle_deg, dist_mm, quality, rev). Stops the scan and the motor at the end.
python3 lidar_test.py [seconds] [port] [out.csv]"""
import math, struct, sys, time
import serial

SECS = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
PORT = sys.argv[2] if len(sys.argv) > 2 else "/dev/ttyUSB0"
OUT = sys.argv[3] if len(sys.argv) > 3 else "/tmp/lidar_scan.csv"

ser = serial.Serial(PORT, 460800, timeout=0.1)
ser.dtr = False


def cmd(c, resp_len, wait=0.3):
  ser.write(b"\xa5\x25"); time.sleep(0.05); ser.reset_input_buffer()
  ser.write(c); time.sleep(wait)
  r = ser.read(7 + resp_len)
  assert r[:2] == b"\xa5\x5a", r.hex(" ")
  return r[7:]


info = cmd(b"\xa5\x50", 20)
print(f"RPLIDAR model 0x{info[0]:02x}, firmware {info[2]}.{info[1]:02d}, hardware {info[3]}, serial {info[4:].hex()}")
h = cmd(b"\xa5\x52", 3)
print("health:", {0: "good", 1: "warning", 2: "ERROR"}.get(h[0], h[0]), "error code", h[1] | h[2] << 8)
rate = cmd(b"\xa5\x59", 4)  # sample rate (us per sample, standard / express)
print(f"sample time: standard {struct.unpack('<H', rate[:2])[0]} us, express {struct.unpack('<H', rate[2:4])[0]} us")

ser.reset_input_buffer()
ser.write(b"\xa5\x20")  # standard scan: the motor spins up
d = ser.read(7)
assert d == bytes.fromhex("a55a0500004081"), d.hex(" ")
t0 = time.time()
buf, revs, cur, starts, bad = b"", [], [], [], 0
while time.time() - t0 < SECS:
  buf += ser.read(5000)
  i = 0
  while len(buf) - i >= 5:
    b0, b1, b2, b3, b4 = buf[i:i + 5]
    s, ns = b0 & 1, (b0 >> 1) & 1
    if s == ns or not (b1 & 1):  # out of step: slide one byte
      i += 1; bad += 1
      continue
    q, ang, dist = b0 >> 2, ((b1 >> 1) | (b2 << 7)) / 64.0, (b3 | (b4 << 8)) / 4.0
    if s:
      if cur:
        revs.append(cur)
      cur = []
      starts.append(time.time())
    cur.append((ang, dist, q))
    i += 5
  buf = buf[i:]
ser.write(b"\xa5\x25"); time.sleep(0.05)
ser.dtr = True
ser.close()

revs = revs[2:]  # spin-up
if not revs:
  print("NO full revolutions"); sys.exit(1)
dt = [b - a for a, b in zip(starts[2:], starts[3:])]
pts = [len(r) for r in revs]
good = [sum(1 for a, dd, q in r if dd > 0) for r in revs]
print(f"{len(revs)} revolutions in {SECS:.0f} s: {1 / (sum(dt) / len(dt)):.1f} Hz, {min(pts)}..{max(pts)} points each "
      f"({sum(good) / sum(pts) * 100:.0f}% with a distance), {sum(pts) / sum(dt[:len(pts)]):.0f} samples/s; {bad} bytes resynced")
allp = [(a, dd, q) for r in revs for a, dd, q in r if dd > 0]
ds = sorted(dd for a, dd, q in allp)
print(f"distances: nearest {ds[0]:.0f} mm, median {ds[len(ds) // 2]:.0f} mm, farthest {ds[-1]:.0f} mm")
gaps = sorted({int(a) for a, dd, q in allp})
print(f"angles covered: {len(gaps)} of 360 whole degrees")
with open(OUT, "w") as f:
  f.write("rev,angle_deg,dist_mm,quality\n")
  for k, r in enumerate(revs[-5:]):
    for a, dd, q in r:
      f.write(f"{k},{a:.3f},{dd:.1f},{q}\n")
print("saved", OUT)
