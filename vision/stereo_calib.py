#!/usr/bin/env python3
"""Stereo camera calibration with the printed ChArUco board. Runs on the Jetson (system python3: OpenCV 4.8, numpy).

  python3 stereo_calib.py capture [--port 8090]
      Live view at http://<jetson>:8090 (PC or phone). Hold the board in front of the camera; a frame is saved each time
      the board is held still somewhere new. The page lists what's still missing and ends when coverage is good.
      Frames go to ~/calib/stereo_<date>/.
  python3 stereo_calib.py solve ~/calib/stereo_<date>
      Calibrates each lens, then the pair; writes stereo_calib.json plus check images into that folder.
  python3 stereo_calib.py color
      Hold the colour reference sheet (color_sheet_letter.pdf) in view of both lenses; averages 30 frames, then
      reports white balance, grey cast, left-vs-right colour match and a 3x3 colour correction per lens.

The stream is 2560x720: the left half is one lens and the right half the other (solve checks which is which).
"""
import argparse
import glob
import json
import math
import os
import signal
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
W2, H = 2560, 720
W = W2 // 2
GRID = (8, 5)  # coverage cells per view (columns, rows)
MIN_CORNERS = 9  # with at least 3 columns x 3 rows of the board
STILL_PX = 1.0  # median corner movement between processed frames, px
STILL_FRAMES = 2  # consecutive still frames before saving
GAP_S = 0.8  # between saves
TARGET = dict(stereo=25, total=30, cover=0.80)
MAX_FRAMES = 120
REGIONS = [("TOP-LEFT corner", (0, 2, 0, 1)), ("TOP-RIGHT corner", (6, 8, 0, 1)), ("BOTTOM-LEFT corner", (0, 2, 4, 5)),
           ("BOTTOM-RIGHT corner", (6, 8, 4, 5)), ("LEFT edge", (0, 2, 1, 4)), ("RIGHT edge", (6, 8, 1, 4)),
           ("TOP edge", (2, 6, 0, 1)), ("BOTTOM edge", (2, 6, 4, 5)), ("middle", (2, 6, 1, 4))]  # (col0, col1, row0, row1)
MAX_MIN = 25
PIPE = ("v4l2src device={dev} io-mode=2 ! image/jpeg,width=2560,height=720,framerate=60/1 ! nvv4l2decoder mjpeg=1 ! "
        "nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! "
        "appsink drop=1 max-buffers=1 sync=false")


def load_board(path):
  spec = json.load(open(path))
  pr = spec.get("printed", {})
  sq = pr.get("square_m_measured", spec["square_m"])
  mk = pr.get("marker_m_measured", spec["marker_m"])
  d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, spec["dictionary"]))
  board = cv2.aruco.CharucoBoard((spec["squares_x"], spec["squares_y"]), sq, mk, d)
  return board, spec, sq


def make_detector(board):
  """ChArUco detector tuned for small, glared or edge-of-view boards (finds ~24% more corners than the defaults on
  the 2026-12-06 frames, at ~60 ms per view instead of ~35)."""
  p = cv2.aruco.DetectorParameters()
  p.minMarkerPerimeterRate = 0.008
  p.adaptiveThreshWinSizeMin, p.adaptiveThreshWinSizeMax, p.adaptiveThreshWinSizeStep = 3, 43, 8
  p.polygonalApproxAccuracyRate = 0.05
  return cv2.aruco.CharucoDetector(board, cv2.aruco.CharucoParameters(), p)


def detect(det, gray):
  """{corner id: (x, y)} for one view."""
  cc, ci, _, _ = det.detectBoard(gray)
  if ci is None or len(ci) == 0:
    return {}
  return dict(zip(ci.ravel().tolist(), cc.reshape(-1, 2).astype(np.float64)))


def spans(board, ids):
  """True if the corners cover at least 3 columns and 3 rows of the board (not a thin strip)."""
  nx = board.getChessboardSize()[0] - 1
  return len({i % nx for i in ids}) >= 3 and len({i // nx for i in ids}) >= 3


def usable(board, d):
  return len(d) >= MIN_CORNERS and spans(board, d)


def descriptor(board, d):
  """Where the board is, how big, and how it's turned, from the corners seen (homography of the board's outline)."""
  obj = board.getChessboardCorners()[:, :2]
  ids = sorted(d)
  Hm, _ = cv2.findHomography(obj[ids].astype(np.float32), np.array([d[i] for i in ids], np.float32))
  if Hm is None:
    return None
  lo, hi = obj.min(0), obj.max(0)
  quad = np.array([[lo[0], lo[1]], [hi[0], lo[1]], [hi[0], hi[1]], [lo[0], hi[1]]], np.float32).reshape(-1, 1, 2)
  q = cv2.perspectiveTransform(quad, Hm).reshape(-1, 2).astype(np.float64)
  area = abs(cv2.contourArea(q.astype(np.float32)))
  if area < 100:
    return None

  def ln(a, b):
    return float(np.linalg.norm(q[a] - q[b])) + 1e-6

  c = q.mean(0)
  return dict(cx=float(c[0] / W), cy=float(c[1] / H), s=math.sqrt(area) / W, tx=math.log(ln(0, 3) / ln(1, 2)),
              ty=math.log(ln(0, 1) / ln(3, 2)), rot=math.atan2(q[1][1] - q[0][1], q[1][0] - q[0][0]))


def pose_dist(a, b):
  dr = (a["rot"] - b["rot"] + math.pi) % (2 * math.pi) - math.pi
  return math.sqrt(((a["cx"] - b["cx"]) / 0.12) ** 2 + ((a["cy"] - b["cy"]) / 0.12) ** 2 +
                   (math.log(a["s"] / b["s"]) / 0.2) ** 2 + ((a["tx"] - b["tx"]) / 0.12) ** 2 +
                   ((a["ty"] - b["ty"]) / 0.12) ** 2 + (dr / 0.35) ** 2)


# ---------------------------------------------------------------------------------------------------------- capture

PAGE = """<!doctype html><html><head><meta name=viewport content="width=device-width,initial-scale=1">
<title>Stereo calibration</title><style>
body{background:#111;color:#eee;font-family:system-ui,sans-serif;margin:0;padding:8px}
img{width:100%;max-width:1280px;display:block;margin:6px 0}
#bar{padding:8px 10px;border-radius:8px;background:#222;transition:background .2s}
#big{font-size:30px;font-weight:700}#small{font-size:16px;color:#bbb;margin-top:4px}
.flash{background:#1d7a2e !important}ul{padding-left:4px;list-style:none;columns:2;max-width:1280px}
li{font-size:18px;margin:3px 0}button{font-size:18px;padding:8px 16px;margin-top:8px}.muted{color:#888;font-size:14px}
</style></head><body>
<div id=bar><div id=big>starting...</div><div id=small></div></div>
<img src="/stream" alt="live view">
<ul id=todo></ul>
<p class=muted>Green tint = parts of each view already covered. YELLOW BOX = where to get the board next (move the board,
or aim the camera, so the board lands inside it). Dots = corners found (green = still, yellow = moving).
Tap anywhere once to turn on the beep for each saved frame.</p>
<button onclick="if(confirm('Finish now and keep what is saved?'))fetch('/finish',{method:'POST'})">Finish now</button>
<script>
let last=0,ctx=null;
document.body.addEventListener('click',()=>{if(!ctx)ctx=new(window.AudioContext||window.webkitAudioContext)();});
function beep(){if(!ctx)return;const o=ctx.createOscillator(),g=ctx.createGain();o.frequency.value=880;g.gain.value=.25;
o.connect(g);g.connect(ctx.destination);o.start();o.stop(ctx.currentTime+.15);}
async function poll(){try{const s=await(await fetch('/status')).json();
document.getElementById('big').textContent=s.big;document.getElementById('small').textContent=s.small;
document.getElementById('todo').innerHTML=s.todo.map(t=>'<li>'+(t[1]?'\\u2705 ':'\\u2b1c ')+t[0]+'</li>').join('');
if(s.count>last){last=s.count;beep();const b=document.getElementById('bar');b.classList.add('flash');
setTimeout(()=>b.classList.remove('flash'),450);}}
catch(e){document.getElementById('big').textContent='(capture has stopped)';}setTimeout(poll,300);}
poll();
</script></body></html>"""


class State:
  def __init__(self):
    self.lock = threading.Condition()
    self.jpg, self.seq = b"", 0
    self.status = dict(big="starting...", small="", todo=[], count=0)
    self.stop = self.finish = False


def serve(st, port):
  class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
      pass

    def _send(self, body, ctype):
      self.send_response(200)
      self.send_header("Content-Type", ctype)
      self.send_header("Cache-Control", "no-store")
      self.send_header("Content-Length", str(len(body)))
      self.end_headers()
      self.wfile.write(body)

    def do_GET(self):
      if self.path == "/":
        self._send(PAGE.encode(), "text/html; charset=utf-8")
      elif self.path == "/status":
        with st.lock:
          body = json.dumps(st.status).encode()
        self._send(body, "application/json")
      elif self.path.startswith("/stream"):
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        last = -1
        try:
          while not st.stop:
            with st.lock:
              st.lock.wait_for(lambda: st.seq != last or st.stop, timeout=1.0)
              if st.seq == last:
                continue
              last, jpg = st.seq, st.jpg
            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpg)).encode() +
                             b"\r\n\r\n" + jpg + b"\r\n")
        except (BrokenPipeError, ConnectionResetError):
          pass
      else:
        self.send_error(404)

    def do_POST(self):
      if self.path == "/finish":
        st.finish = True
        self._send(b"ok", "text/plain")
      else:
        self.send_error(404)

  srv = ThreadingHTTPServer(("0.0.0.0", port), Handler)
  srv.daemon_threads = True
  threading.Thread(target=srv.serve_forever, daemon=True).start()
  return srv


def cmd_capture(args):
  board, spec, sq = load_board(args.board)
  det = make_detector(board)
  out = os.path.expanduser(args.resume or os.path.join(args.out, time.strftime("stereo_%Y%m%d_%H%M")))
  os.makedirs(out, exist_ok=True)
  os.system(f"v4l2-ctl -d {args.dev} -c power_line_frequency=2 >/dev/null 2>&1")
  cap = cv2.VideoCapture(PIPE.format(dev=args.dev), cv2.CAP_GSTREAMER)
  if not cap.isOpened():
    print("ERROR: could not open the camera", args.dev, flush=True)
    return 1
  st = State()
  srv = serve(st, args.port)
  print(f"live view: http://<jetson>:{args.port}  frames -> {out}", flush=True)

  cov = [np.zeros((GRID[1], GRID[0]), int) for _ in (0, 1)]
  saved_desc = [[], []]
  records = []
  prev = [{}, {}]
  still, last_save, n_stereo = 0, 0.0, 0
  got_msg_until = 0.0
  fails, t_start, fps_t, fps_n, fps = 0, time.monotonic(), time.monotonic(), 0, 0.0
  done_at = None
  big = "starting..."

  def coverage(v):
    return float((cov[v] > 0).mean())

  def add_cover(v, d):
    for (x, y) in d.values():
      cov[v][min(int(y / H * GRID[1]), GRID[1] - 1), min(int(x / W * GRID[0]), GRID[0] - 1)] += 1

  def next_region():
    """The part of the picture with the most still-uncovered cells (both views), corners first."""
    best, frac = None, 0.0
    for name, (c0, c1, r0, r1) in REGIONS:
      f = float(np.mean([(cov[v][r0:r1, c0:c1] == 0).mean() for v in (0, 1)]))
      if f > frac + 1e-9:
        best, frac = (name, (c0, c1, r0, r1)), f
    return best

  if args.resume:  # keep the frames already saved in this folder and add to them
    old = {}
    if os.path.exists(os.path.join(out, "session.json")):
      old = {r["file"]: r for r in json.load(open(os.path.join(out, "session.json")))["frames"]}
    for fp in sorted(glob.glob(os.path.join(out, "[0-9][0-9][0-9].png"))):
      g = cv2.imread(fp, cv2.IMREAD_GRAYSCALE)
      ds = [detect(det, g[:, v * W:(v + 1) * W]) for v in (0, 1)]
      us = [usable(board, d) for d in ds]
      descs = [descriptor(board, ds[v]) if us[v] else None for v in (0, 1)]
      common = len(set(ds[0]) & set(ds[1]))
      stereo = us[0] and us[1] and common >= MIN_CORNERS
      n_stereo += stereo
      for v in (0, 1):
        if descs[v] is not None:
          saved_desc[v].append(descs[v])
        if us[v]:
          add_cover(v, ds[v])
      fn = os.path.basename(fp)
      records.append(old.get(fn, dict(file=fn, left=len(ds[0]), right=len(ds[1]), common=common, stereo=bool(stereo),
                                      desc=descs)))
    print(f"resumed {len(records)} frames ({n_stereo} seen by both), cover L {coverage(0):.0%} R {coverage(1):.0%}",
          flush=True)

  def variety():
    ds = [d for v in (0, 1) for d in saved_desc[v]]
    return [("Close (board big in the view)", any(d["s"] > 0.26 for d in ds)),
            ("Farther away (board small)", any(d["s"] < 0.15 for d in ds)),
            ("Turned one way (30-45 deg)", any(d["tx"] > 0.12 for d in ds)),
            ("Turned the other way", any(d["tx"] < -0.12 for d in ds)),
            ("Tipped back (top away from you)", any(d["ty"] > 0.12 for d in ds)),
            ("Tipped forward", any(d["ty"] < -0.12 for d in ds)),
            ("Rotated (on its side / diagonal)", any(abs(math.sin(d["rot"])) > 0.5 for d in ds))]

  try:
    while True:
      ok, frame = cap.read()
      if not ok or frame is None or frame.shape[:2] != (H, W2):
        fails += 1
        if fails > 100:
          print("ERROR: the camera stopped sending frames", flush=True)
          break
        continue
      fails = 0
      now = time.monotonic()
      gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
      dets = [detect(det, gray[:, v * W:(v + 1) * W]) for v in (0, 1)]
      use = [usable(board, d) for d in dets]
      moving = False
      for v in (0, 1):
        if use[v]:
          common = set(dets[v]) & set(prev[v])
          if len(common) < 6 or np.median([np.linalg.norm(dets[v][i] - prev[v][i]) for i in common]) > STILL_PX:
            moving = True
      prev = dets
      still = still + 1 if any(use) and not moving else 0

      if done_at is None:
        nr = next_region()
        nxt = f"Next: board in the {nr[0]} of the picture (yellow box)" if nr else "Next: anywhere new"
        if not any(dets):
          big = f"No board seen. {nxt}"
        elif not any(use):
          big = f"Board seen but too small to read: bring the camera closer (about 20 cm). {nxt}"
        elif still < STILL_FRAMES:
          big = "Hold still..."
        elif now - last_save >= GAP_S:
          descs = [descriptor(board, dets[v]) if use[v] else None for v in (0, 1)]
          novel = any(descs[v] is not None and all(pose_dist(descs[v], o) > 1.0 for o in saved_desc[v]) for v in (0, 1))
          novel = novel or any(use[v] and any(cov[v][min(int(y / H * GRID[1]), GRID[1] - 1),
                                                      min(int(x / W * GRID[0]), GRID[0] - 1)] == 0
                                              for (x, y) in dets[v].values()) for v in (0, 1))
          if novel:
            idx = len(records)
            fn = f"{idx:03d}.png"
            cv2.imwrite(os.path.join(out, fn), frame, [cv2.IMWRITE_PNG_COMPRESSION, 1])
            common = len(set(dets[0]) & set(dets[1]))
            stereo = use[0] and use[1] and common >= MIN_CORNERS
            n_stereo += stereo
            for v in (0, 1):
              if descs[v] is not None:
                saved_desc[v].append(descs[v])
              if use[v]:
                add_cover(v, dets[v])
            records.append(dict(file=fn, t=round(now - t_start, 2), left=len(dets[0]), right=len(dets[1]), common=common,
                                stereo=bool(stereo), desc=descs))
            last_save, got_msg_until = now, now + 1.2
            print(f"saved {fn}: left {len(dets[0])} right {len(dets[1])} shared {common}"
                  f"{' (both)' if stereo else ''}  cover L {coverage(0):.0%} R {coverage(1):.0%}", flush=True)
          elif now >= got_msg_until:
            big = f"Already have this one. {nxt}"
        if now < got_msg_until:
          big = f"Got it! ({len(records)}) {nxt}"
        var = variety()
        if (n_stereo >= TARGET["stereo"] and len(records) >= TARGET["total"] and coverage(0) >= TARGET["cover"]
                and coverage(1) >= TARGET["cover"] and sum(ok_ for _, ok_ in var) >= 5):
          done_at = now
        elif st.finish or len(records) >= MAX_FRAMES or now - t_start > MAX_MIN * 60:
          done_at = now
      if done_at is not None:
        big = "DONE: you can put the board down"
        if now - done_at > 3.0:
          break

      # preview
      small = cv2.resize(frame, (W2 // 2, H // 2), interpolation=cv2.INTER_AREA)
      tint = small.copy()
      cw, ch = W / 2 / GRID[0], H / 2 / GRID[1]
      for v in (0, 1):
        for r in range(GRID[1]):
          for c in range(GRID[0]):
            if cov[v][r, c] > 0:
              x0, y0 = int(v * W / 2 + c * cw), int(r * ch)
              cv2.rectangle(tint, (x0, y0), (int(x0 + cw), int(y0 + ch)), (0, 200, 0), -1)
      small = cv2.addWeighted(tint, 0.25, small, 0.75, 0)
      nr = next_region() if done_at is None else None
      if nr:
        c0, c1, r0, r1 = nr[1]
        for v in (0, 1):
          cv2.rectangle(small, (int(v * W / 2 + c0 * cw) + 2, int(r0 * ch) + 2),
                        (int(v * W / 2 + c1 * cw) - 2, int(r1 * ch) - 2), (0, 230, 255), 3)
      col = (0, 255, 0) if still >= STILL_FRAMES else (0, 220, 255)
      for v in (0, 1):
        for (x, y) in dets[v].values():
          cv2.circle(small, (int(v * W / 2 + x / 2), int(y / 2)), 3, col, -1)
      cv2.line(small, (W // 2, 0), (W // 2, H // 2), (255, 255, 255), 1)
      fps_n += 1
      if now - fps_t > 1.0:
        fps, fps_n, fps_t = fps_n / (now - fps_t), 0, now
      ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
      todo = [(f"Seen by both lenses: {n_stereo} / {TARGET['stereo']}", n_stereo >= TARGET["stereo"]),
              (f"Left view covered: {coverage(0):.0%} (need {TARGET['cover']:.0%})", coverage(0) >= TARGET["cover"]),
              (f"Right view covered: {coverage(1):.0%} (need {TARGET['cover']:.0%})", coverage(1) >= TARGET["cover"])]
      todo += variety()
      with st.lock:
        st.jpg, st.seq = jpg.tobytes(), st.seq + 1
        st.status = dict(big=big, small=f"{len(records)} saved, {n_stereo} seen by both  ·  {fps:.0f} fps",
                         todo=todo, count=len(records))
        st.lock.notify_all()
  except KeyboardInterrupt:
    print("stopped by Ctrl-C", flush=True)
  finally:
    st.stop = True
    with st.lock:
      st.lock.notify_all()
    cap.release()
    json.dump(dict(board=spec, square_m=sq, frames=records, coverage=[coverage(0), coverage(1)], n_stereo=n_stereo,
                   variety=variety(), finished_early=bool(st.finish), date=time.strftime("%Y-%m-%d %H:%M")),
              open(os.path.join(out, "session.json"), "w"), indent=1)
    time.sleep(0.5)
    srv.shutdown()
  print(f"RESULT saved={len(records)} stereo={n_stereo} cover_left={coverage(0):.2f} cover_right={coverage(1):.2f} "
        f"dir={out}", flush=True)
  return 0


# ------------------------------------------------------------------------------------------------------------ solve

CRIT = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 300, 1e-10)


def collect(board, det, paths):
  views, stereo = ([], []), []
  allobj = board.getChessboardCorners().astype(np.float32)
  for p in paths:
    gray = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
    if gray is None or gray.shape != (H, W2):
      continue
    ds = [detect(det, gray[:, v * W:(v + 1) * W]) for v in (0, 1)]
    for v in (0, 1):
      if usable(board, ds[v]):
        ids = sorted(ds[v])
        views[v].append((os.path.basename(p), allobj[ids].reshape(-1, 1, 3),
                         np.array([ds[v][i] for i in ids], np.float32).reshape(-1, 1, 2), ids))
    common = sorted(set(ds[0]) & set(ds[1]))
    if usable(board, {i: None for i in common}):
      stereo.append((os.path.basename(p), allobj[common].reshape(-1, 1, 3),
                     np.array([ds[0][i] for i in common], np.float32).reshape(-1, 1, 2),
                     np.array([ds[1][i] for i in common], np.float32).reshape(-1, 1, 2), common))
  return views, stereo


def calib_one(items, flags):
  rms, K, D, _, _, _, _, per = cv2.calibrateCameraExtended([o for _, o, _, _ in items], [i for _, _, i, _ in items],
                                                          (W, H), None, None, flags=flags, criteria=CRIT)
  return rms, K, D, per.ravel()


def calib_view(items, flags):
  """Calibrate, drop frames far worse than the rest once, calibrate again."""
  rms, K, D, per = calib_one(items, flags)
  lim = max(1.0, 3 * float(np.median(per)))
  keep = [it for it, e in zip(items, per) if e <= lim]
  dropped = [it[0] for it, e in zip(items, per) if e > lim]
  if dropped and len(keep) >= 10:
    rms, K, D, per = calib_one(keep, flags)
    items = keep
  return dict(rms=rms, K=K, D=D, per=per, items=items, dropped=dropped)


def cmd_solve(args):
  board, spec, sq = load_board(args.board)
  det = make_detector(board)
  d = os.path.expanduser(args.dir)
  paths = sorted(glob.glob(os.path.join(d, "[0-9][0-9][0-9].png")))
  views, stereo = collect(board, det, paths)
  print(f"{len(paths)} frames: left lens sees the board in {len(views[0])}, right in {len(views[1])}, both in "
        f"{len(stereo)}; square {sq * 1000:.3f} mm", flush=True)
  if min(len(views[0]), len(views[1])) < 10 or len(stereo) < 8:
    print("ERROR: not enough frames to calibrate", flush=True)
    return 1

  models = {"standard": 0, "rational": cv2.CALIB_RATIONAL_MODEL}
  res = {m: [calib_view(views[v], f) for v in (0, 1)] for m, f in models.items()}
  for m in models:
    print(f"{m:9s} model: reprojection rms left {res[m][0]['rms']:.3f} px, right {res[m][1]['rms']:.3f} px "
          f"(dropped {len(res[m][0]['dropped'])} / {len(res[m][1]['dropped'])})", flush=True)
  s_std = res["standard"][0]["rms"] + res["standard"][1]["rms"]
  s_rat = res["rational"][0]["rms"] + res["rational"][1]["rms"]
  model = "rational" if s_rat < 0.85 * s_std else "standard"
  flags = models[model]
  L, R_ = res[model]
  K1, D1, K2, D2 = L["K"], L["D"], R_["K"], R_["D"]

  def stereo_cal(items):
    return cv2.stereoCalibrate([o for _, o, _, _, _ in items], [a for _, _, a, _, _ in items],
                               [b for _, _, _, b, _ in items], K1, D1, K2, D2, (W, H),
                               flags=cv2.CALIB_FIX_INTRINSIC | flags, criteria=CRIT)

  def rect_err(items, R1, P1, R2, P2):
    errs = []
    for it in items:
      ul = cv2.undistortPoints(it[2], K1, D1, R=R1, P=P1).reshape(-1, 2)
      ur = cv2.undistortPoints(it[3], K2, D2, R=R2, P=P2).reshape(-1, 2)
      errs.append(np.abs(ul[:, 1] - ur[:, 1]))
    return errs

  items = stereo
  srms, _, _, _, _, R, T, E, F = stereo_cal(items)
  R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(K1, D1, K2, D2, (W, H), R, T, flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
  per = [float(np.mean(e)) for e in rect_err(items, R1, P1, R2, P2)]
  lim = max(1.0, 3 * float(np.median(per)))
  dropped_st = [it[0] for it, e in zip(items, per) if e > lim]
  if dropped_st and len(items) - len(dropped_st) >= 8:
    items = [it for it, e in zip(items, per) if e <= lim]
    srms, _, _, _, _, R, T, E, F = stereo_cal(items)
    R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(K1, D1, K2, D2, (W, H), R, T, flags=cv2.CALIB_ZERO_DISPARITY,
                                                      alpha=0)
  errs = np.concatenate(rect_err(items, R1, P1, R2, P2))
  baseline = float(np.linalg.norm(T)) * 1000
  c2 = (-R.T @ T).ravel()  # right-half lens centre in the left-half lens's frame (x to the right)
  halves_ok = bool(c2[0] > 0)

  # metric check: triangulate the shared corners and measure the squares
  nx = board.getChessboardSize()[0] - 1
  sizes, depths = [], []
  for it in items:
    ul = cv2.undistortPoints(it[2], K1, D1, R=R1, P=P1).reshape(-1, 2)
    ur = cv2.undistortPoints(it[3], K2, D2, R=R2, P=P2).reshape(-1, 2)
    X = cv2.triangulatePoints(P1, P2, ul.T, ur.T)
    X = (X[:3] / X[3]).T
    pos = {i: X[k] for k, i in enumerate(it[4])}
    depths.append(float(np.median(X[:, 2])))
    for i in it[4]:
      for j in (i + 1, i + nx):
        if j in pos and (j != i + 1 or i // nx == j // nx):
          sizes.append(float(np.linalg.norm(pos[j] - pos[i])))
  sizes = np.array(sizes) * 1000

  fx = float(K1[0, 0])
  hfov = math.degrees(2 * math.atan(W / (2 * fx)))
  vfov = math.degrees(2 * math.atan(H / (2 * float(K1[1, 1]))))
  hfov_r = math.degrees(2 * math.atan(W / (2 * float(P1[0, 0]))))
  vfov_r = math.degrees(2 * math.atan(H / (2 * float(P1[1, 1]))))
  f_r = float(P1[0, 0])
  depth_res = {f"{z:.1f}m": round(z * z / (f_r * baseline / 1000) * 0.25 * 1000, 1) for z in (0.5, 1.0, 2.0, 4.0)}

  # check images: the frame with the most shared corners, rectified, with level lines; plus a disparity map
  best = max(items, key=lambda it: len(it[4]))
  img = cv2.imread(os.path.join(d, best[0]))
  m1 = cv2.initUndistortRectifyMap(K1, D1, R1, P1, (W, H), cv2.CV_32FC1)
  m2 = cv2.initUndistortRectifyMap(K2, D2, R2, P2, (W, H), cv2.CV_32FC1)
  rl = cv2.remap(img[:, :W], *m1, cv2.INTER_LINEAR)
  rr = cv2.remap(img[:, W:], *m2, cv2.INTER_LINEAR)
  pair = np.hstack([rl, rr])
  for y in range(0, H, 40):
    cv2.line(pair, (0, y), (W2, y), (0, 255, 0), 1)
  cv2.imwrite(os.path.join(d, "check_rectified.jpg"), pair, [cv2.IMWRITE_JPEG_QUALITY, 85])
  nd = 256
  sgbm = cv2.StereoSGBM_create(minDisparity=0, numDisparities=nd, blockSize=5, P1=8 * 25, P2=32 * 25,
                               uniquenessRatio=10, speckleWindowSize=100, speckleRange=2,
                               mode=cv2.STEREO_SGBM_MODE_SGBM_3WAY)
  disp = sgbm.compute(cv2.cvtColor(rl, cv2.COLOR_BGR2GRAY), cv2.cvtColor(rr, cv2.COLOR_BGR2GRAY)).astype(np.float32) / 16
  vis = cv2.applyColorMap(np.clip(disp / nd * 255, 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
  vis[disp <= 0] = 0
  cv2.imwrite(os.path.join(d, "check_disparity.jpg"), np.hstack([rl, vis]), [cv2.IMWRITE_JPEG_QUALITY, 85])

  out = dict(
    date=time.strftime("%Y-%m-%d %H:%M"), camera="3D USB Camera 32e4:0035", stream="2560x720 MJPEG, each half 1280x720",
    image_size=[W, H], model=model, board=spec, square_m=sq,
    frames=dict(total=len(paths), left=len(L["items"]), right=len(R_["items"]), stereo=len(items),
                dropped_left=L["dropped"], dropped_right=R_["dropped"], dropped_stereo=dropped_st),
    rms_left_px=L["rms"], rms_right_px=R_["rms"], rms_stereo_px=srms,
    rectified_dy_px=dict(mean=float(errs.mean()), p95=float(np.percentile(errs, 95)), max=float(errs.max())),
    baseline_mm=baseline, baseline_measured_mm=60.0, halves_left_is_left=halves_ok,
    square_check_mm=dict(mean=float(sizes.mean()), std=float(sizes.std()), n=int(len(sizes)), true=sq * 1000),
    board_depths_m=[round(min(depths), 2), round(float(np.median(depths)), 2), round(max(depths), 2)],
    fov_deg=dict(h=hfov, v=vfov, rectified_h=hfov_r, rectified_v=vfov_r),
    depth_step_mm_at_quarter_px=depth_res,
    K1=K1.tolist(), D1=D1.ravel().tolist(), K2=K2.tolist(), D2=D2.ravel().tolist(), R=R.tolist(),
    T=T.ravel().tolist(), E=E.tolist(), F=F.tolist(), R1=R1.tolist(), R2=R2.tolist(), P1=P1.tolist(), P2=P2.tolist(),
    Q=Q.tolist(), roi1=list(roi1), roi2=list(roi2))
  json.dump(out, open(os.path.join(d, "stereo_calib.json"), "w"), indent=1)
  print(f"model {model}: rms left {L['rms']:.3f} right {R_['rms']:.3f} stereo {srms:.3f} px", flush=True)
  print(f"baseline {baseline:.2f} mm (calipers 60); halves {'OK (left half = left lens)' if halves_ok else 'SWAPPED'}",
        flush=True)
  print(f"rectified rows differ by {errs.mean():.2f} px on average (95% under {np.percentile(errs, 95):.2f}, worst "
        f"{errs.max():.2f})", flush=True)
  print(f"triangulated squares {sizes.mean():.2f} +- {sizes.std():.2f} mm (printed {sq * 1000:.2f}); board at "
        f"{min(depths):.2f}-{max(depths):.2f} m", flush=True)
  print(f"field of view {hfov:.0f} x {vfov:.0f} deg; after rectification {hfov_r:.0f} x {vfov_r:.0f} deg", flush=True)
  print(f"depth step at a quarter-pixel: {depth_res}", flush=True)
  print(f"RESULT written {os.path.join(d, 'stereo_calib.json')}", flush=True)
  return 0


# ------------------------------------------------------------------------------------------------------------ colour

def srgb_to_lin(c):
  c = np.asarray(c, float) / 255.0
  return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def lin_to_lab(rgb):
  M = np.array([[0.4124, 0.3576, 0.1805], [0.2126, 0.7152, 0.0722], [0.0193, 0.1192, 0.9505]])
  xyz = rgb @ M.T / np.array([0.9505, 1.0, 1.089])
  f = np.where(xyz > 0.008856, np.cbrt(xyz), 7.787 * xyz + 16 / 116)
  return np.stack([116 * f[:, 1] - 16, 500 * (f[:, 0] - f[:, 1]), 200 * (f[:, 1] - f[:, 2])], 1)


def sheet_homography(adet, gray, sheet):
  """Sheet mm -> image px from the 4 corner markers (needs at least 3 of them)."""
  c, ids, _ = adet.detectMarkers(gray)
  if ids is None:
    return None, 0
  src, dst = [], []
  for cc, i in zip(c, ids.ravel()):
    if str(i) in sheet["markers"]:
      src += sheet["markers"][str(i)]
      dst += cc.reshape(-1, 2).tolist()
  if len(src) < 12:
    return None, len(src) // 4
  Hm, _ = cv2.findHomography(np.array(src, np.float32), np.array(dst, np.float32))
  return Hm, len(src) // 4


def sample_patches(img, Hm, rects, frac=0.5):
  """Mean BGR inside the middle `frac` of each patch rectangle (mm on the sheet)."""
  out = []
  for x, y, w, h in rects:
    m = (1 - frac) / 2
    q = np.array([[x + w * m, y + h * m], [x + w * (1 - m), y + h * m], [x + w * (1 - m), y + h * (1 - m)],
                  [x + w * m, y + h * (1 - m)]], np.float32).reshape(-1, 1, 2)
    poly = cv2.perspectiveTransform(q, Hm).reshape(-1, 2).astype(np.int32)
    mask = np.zeros(img.shape[:2], np.uint8)
    cv2.fillConvexPoly(mask, poly, 255)
    out.append(cv2.mean(img, mask=mask)[:3])
  return np.array(out)  # BGR


def glare_problem(greys_rgb, patches_rgb):
  """Reason string if the black-ink grey steps don't read as a clean ramp (a lamp's reflection on the paper), else ''.
  The black step and the solid black colour patch (the last one) are both full black ink: they must read alike."""
  g = np.asarray(greys_rgb).mean(1)
  black_patch = float(np.asarray(patches_rgb)[-1].mean())
  if g[0] > black_patch + 30:
    return f"the black step reads {g[0]:.0f}/255, the black patch {black_patch:.0f}"
  drops = np.diff(g)
  if drops.min() < -6:
    k = int(drops.argmin())
    return f"grey step {k + 2} reads darker than step {k + 1}"
  if g[-1] - g[0] < 120:
    return "the grey steps are washed out"
  return ""


def color_analysis(sheet, meas):
  """meas: [(patches RGB, greys RGB) for the left lens, then the right]. Patches the two lenses disagree on by more
  than 40/255 (a reflection seen by one lens only) are left out of the fits."""
  nominal = np.array([p["srgb"] for p in sheet["patches"]], float)
  levels = np.array([g["level"] for g in sheet["greys"]])
  (pl, gl), (pr, gr) = [(np.asarray(a, float), np.asarray(b, float)) for a, b in meas]
  bad = np.abs(pl - pr).max(1) > 40
  ok = ~bad
  res = dict(lenses={}, glare_suspect_patches=[sheet["patches"][k]["name"] for k in np.where(bad)[0]],
             note="ccm_linear maps to the NOMINAL colours of a home-printed sheet: the print itself is off by roughly "
                  "dE 10-25, so the matrix is approximate. White balance and lens matching come from the black-ink "
                  "greys and are the reliable part.")
  for (pc, gc), name in zip(((pl, gl), (pr, gr)), ("left", "right")):
    mid = (levels >= 0.3) & (levels <= 0.8)
    g = gc[mid]
    gains = [float(g[:, 1].mean() / g[:, 0].mean()), 1.0, float(g[:, 1].mean() / g[:, 2].mean())]
    cast = float(np.abs(g - g.mean(1, keepdims=True)).mean())
    lm, ln = srgb_to_lin(pc[ok]), srgb_to_lin(nominal[ok])
    M, *_ = np.linalg.lstsq(lm, ln, rcond=None)
    de0 = np.linalg.norm(lin_to_lab(lm) - lin_to_lab(ln), axis=1)
    de1 = np.linalg.norm(lin_to_lab(np.clip(lm @ M, 0, 1)) - lin_to_lab(ln), axis=1)
    res["lenses"][name] = dict(
      greys_rgb=gc.round(1).tolist(), patches_rgb=pc.round(1).tolist(), wb_gains_rgb=gains,
      grey_cast_mean=cast, paper_white=gc[-1].round(1).tolist(), black=gc[0].round(1).tolist(),
      white_clipped=bool(gc[-1].max() > 250), ccm_linear=M.T.tolist(),
      deltaE_before=dict(mean=float(de0.mean()), max=float(de0.max())),
      deltaE_after=dict(mean=float(de1.mean()), max=float(de1.max())))
  # lens match from the greys (steps 30%..100%) and the patches both lenses agree on
  A = np.vstack([pr[ok], gr[levels >= 0.3]])
  B = np.vstack([pl[ok], gl[levels >= 0.3]])
  diff = np.abs(A - B)
  Mrl, *_ = np.linalg.lstsq(srgb_to_lin(A), srgb_to_lin(B), rcond=None)
  gm = gl[levels >= 0.3].mean(0) / gr[levels >= 0.3].mean(0)
  res["left_vs_right"] = dict(mean_abs_diff=float(diff.mean()), max_abs_diff=float(diff.max()),
                              grey_ratio_left_over_right_rgb=gm.round(4).tolist(), right_to_left_linear=Mrl.T.tolist())
  return res


def color_report(sheet, res, out):
  nominal = np.array([p["srgb"] for p in sheet["patches"]], float)
  pl, pr = np.array(res["lenses"]["left"]["patches_rgb"]), np.array(res["lenses"]["right"]["patches_rgb"])
  rows = []
  for k in range(len(nominal)):  # nominal | left | left corrected | right
    c = np.clip(srgb_to_lin(pl[k]) @ np.array(res["lenses"]["left"]["ccm_linear"]).T, 0, 1)
    c = np.where(c <= 0.0031308, c * 12.92, 1.055 * c ** (1 / 2.4) - 0.055) * 255
    rows.append(np.hstack([np.full((40, 60, 3), np.array(x, float)[::-1], np.uint8) for x in (nominal[k], pl[k], c, pr[k])]))
  cv2.imwrite(os.path.join(out, "check_colors.png"), np.vstack([np.hstack(rows[i:i + 6]) for i in range(0, 24, 6)]))
  for name in ("left", "right"):
    L = res["lenses"][name]
    print(f"{name}: paper white {L['paper_white']} {'CLIPPED' if L['white_clipped'] else 'ok'}, black {L['black']}; "
          f"grey cast {L['grey_cast_mean']:.1f}; white-balance gains R {L['wb_gains_rgb'][0]:.3f} "
          f"B {L['wb_gains_rgb'][2]:.3f}; colour error dE {L['deltaE_before']['mean']:.1f} -> "
          f"{L['deltaE_after']['mean']:.1f} after correction (approximate: home print)", flush=True)
  lr = res["left_vs_right"]
  print(f"left vs right: mean difference {lr['mean_abs_diff']:.1f} / 255 (worst {lr['max_abs_diff']:.1f}); greys "
        f"left/right {lr['grey_ratio_left_over_right_rgb']}", flush=True)
  if res["glare_suspect_patches"]:
    print(f"left out (one lens saw a reflection): {', '.join(res['glare_suspect_patches'])}", flush=True)


def cmd_color_redo(args):
  """Re-run the colour analysis on a saved color_calib.json (no camera)."""
  sheet = json.load(open(args.sheet))
  d = os.path.expanduser(args.dir)
  old = json.load(open(os.path.join(d, "color_calib.json")))
  meas = [(old["lenses"][n]["patches_rgb"], old["lenses"][n]["greys_rgb"]) for n in ("left", "right")]
  res = {k: v for k, v in old.items() if k not in ("lenses", "left_vs_right", "glare_suspect_patches", "note")}
  res.update(color_analysis(sheet, meas))
  res["reanalysed"] = time.strftime("%Y-%m-%d %H:%M")
  json.dump(res, open(os.path.join(d, "color_calib.json"), "w"), indent=1)
  color_report(sheet, res, d)
  return 0


def cmd_color(args):
  sheet = json.load(open(args.sheet))
  adet = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100))
  out = os.path.expanduser(os.path.join(args.out, time.strftime("color_%Y%m%d_%H%M")))
  os.makedirs(out, exist_ok=True)
  os.system(f"v4l2-ctl -d {args.dev} -c power_line_frequency=2 >/dev/null 2>&1")
  cap = cv2.VideoCapture(PIPE.format(dev=args.dev), cv2.CAP_GSTREAMER)
  if not cap.isOpened():
    print("ERROR: could not open the camera", args.dev, flush=True)
    return 1
  st = State()
  srv = serve(st, args.port)
  print(f"live view: http://<jetson>:{args.port}  results -> {out}", flush=True)
  samples, prevH, last_frame, n_glare = ([], []), [None, None], None, 0
  N = 30
  BLUR_PX = 6.0  # skip frames where the sheet moved more than this since the last frame (motion blur)
  big, result = "starting...", None
  try:
    t0 = time.monotonic()
    while time.monotonic() - t0 < MAX_MIN * 60 and not st.finish:
      ok, frame = cap.read()
      if not ok or frame is None or frame.shape[:2] != (H, W2):
        continue
      now = time.monotonic()
      gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
      Hs, nm = zip(*[sheet_homography(adet, gray[:, v * W:(v + 1) * W], sheet) for v in (0, 1)])
      seen = all(h is not None for h in Hs)
      blurred = False
      if seen:
        for v in (0, 1):
          if prevH[v] is not None:
            a = cv2.perspectiveTransform(np.array(sheet["markers"]["90"], np.float32).reshape(-1, 1, 2), Hs[v])
            b = cv2.perspectiveTransform(np.array(sheet["markers"]["90"], np.float32).reshape(-1, 1, 2), prevH[v])
            blurred |= bool(np.abs(a - b).max() > BLUR_PX)
      prevH = list(Hs)
      n = len(samples[0])
      if not seen:
        big = f"Show the whole colour sheet to both lenses (corner markers seen: {nm[0]} / {nm[1]} of 4)"
        if n:
          big += f". Measured {n}/{N} so far (kept)"
      elif blurred:
        big = f"Moving too fast, hold it steadier... {n}/{N}"
      else:
        # the patches are found again in every frame, so small movements don't matter: sample this frame
        f32 = frame.astype(np.float32)
        got = []
        for v in (0, 1):
          img = f32[:, v * W:(v + 1) * W]
          got.append((sample_patches(img, Hs[v], [p["rect"] for p in sheet["patches"]])[:, ::-1],
                      sample_patches(img, Hs[v], [g["rect"] for g in sheet["greys"]])[:, ::-1]))
        glare = [glare_problem(got[v][1], got[v][0]) for v in (0, 1)]
        if any(glare):
          n_glare += 1
          which = " and ".join(nm_ for nm_, g_ in zip(("LEFT", "RIGHT"), glare) if g_)
          big = (f"Glare on the sheet ({which} lens: {next(g_ for g_ in glare if g_)}). Move the light off to the "
                 f"side, or tilt the sheet/camera 15-20 deg. {len(samples[0])}/{N}")
        else:
          for v in (0, 1):
            samples[v].append(got[v])
          last_frame = frame
          big = f"Measuring... {len(samples[0])}/{N}"
          if len(samples[0]) >= N:
            result = True
            break
      small = cv2.resize(frame, (W2 // 2, H // 2), interpolation=cv2.INTER_AREA)
      for v in (0, 1):
        if Hs[v] is not None:
          for it in sheet["patches"] + sheet["greys"]:
            x, y, w, h = it["rect"]
            q = np.array([[x, y], [x + w, y], [x + w, y + h], [x, y + h]], np.float32).reshape(-1, 1, 2)
            poly = (cv2.perspectiveTransform(q, Hs[v]).reshape(-1, 2) / 2 + [v * W / 2, 0]).astype(np.int32)
            cv2.polylines(small, [poly], True, (0, 255, 0), 1)
      cv2.line(small, (W // 2, 0), (W // 2, H // 2), (255, 255, 255), 1)
      ok, jpg = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 70])
      with st.lock:
        st.jpg, st.seq = jpg.tobytes(), st.seq + 1
        st.status = dict(big=big, small="Sheet 30-50 cm away, facing the camera, evenly lit, no glare on it",
                         todo=[("All 4 corner markers seen by the left lens", nm[0] == 4),
                               ("All 4 corner markers seen by the right lens", nm[1] == 4)], count=0)
        st.lock.notify_all()
  except KeyboardInterrupt:
    print("stopped", flush=True)
  finally:
    st.stop = True
    with st.lock:
      st.lock.notify_all()
    ctrls = os.popen(f"v4l2-ctl -d {args.dev} -l 2>/dev/null").read()
    cap.release()
    time.sleep(0.5)
    srv.shutdown()
  if result is None:
    print(f"RESULT no measurement (only {len(samples[0])} of {N} frames)", flush=True)
    return 1

  cv2.imwrite(os.path.join(out, "frame_last.png"), last_frame)
  res = dict(date=time.strftime("%Y-%m-%d %H:%M"), frames_averaged=N, frames_skipped_glare=n_glare,
             camera_controls=ctrls, lenses={})
  meas = [(np.median(np.array([a for a, _ in samples[v]]), axis=0),  # RGB, median over the frames
           np.median(np.array([b for _, b in samples[v]]), axis=0)) for v in (0, 1)]
  res.update(color_analysis(sheet, meas))
  json.dump(res, open(os.path.join(out, "color_calib.json"), "w"), indent=1)
  color_report(sheet, res, out)
  print(f"RESULT written {os.path.join(out, 'color_calib.json')}", flush=True)
  return 0


def _interrupt(signum, frame):
  raise KeyboardInterrupt


def main():
  signal.signal(signal.SIGTERM, _interrupt)
  signal.signal(signal.SIGHUP, _interrupt)
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  sub = ap.add_subparsers(dest="cmd", required=True)
  c = sub.add_parser("capture")
  c.add_argument("--dev", default="/dev/stereo_cam")
  c.add_argument("--port", type=int, default=8090)
  c.add_argument("--out", default="~/calib")
  c.add_argument("--board", default=os.path.join(HERE, "charuco_board.json"))
  c.add_argument("--resume", help="a capture folder to add frames to")
  s = sub.add_parser("solve")
  s.add_argument("dir")
  s.add_argument("--board", default=os.path.join(HERE, "charuco_board.json"))
  k = sub.add_parser("color")
  k.add_argument("--dev", default="/dev/stereo_cam")
  k.add_argument("--port", type=int, default=8090)
  k.add_argument("--out", default="~/calib")
  k.add_argument("--sheet", default=os.path.join(HERE, "color_sheet.json"))
  r = sub.add_parser("color-redo")
  r.add_argument("dir")
  r.add_argument("--sheet", default=os.path.join(HERE, "color_sheet.json"))
  args = ap.parse_args()
  return {"capture": cmd_capture, "solve": cmd_solve, "color": cmd_color, "color-redo": cmd_color_redo}[args.cmd](args)


if __name__ == "__main__":
  sys.exit(main())
