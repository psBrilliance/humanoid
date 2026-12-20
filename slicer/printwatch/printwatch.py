#!/usr/bin/env python3
"""printwatch: watch a Creality K1-series print from WSL (stdlib only + ffmpeg).

Every minute it reads the printer's live status over its LAN websocket (port 9999); on a schedule it captures the
Creality Print window (Device tab = the camera view) and saves the camera crop + the full window. It prints one line
per event on stdout, so Claude can follow it with a Monitor and look at each picture:
  SHOT  <camera jpg> | <numbers>      a scheduled picture
  ALERT <what> | <numbers>            something needs a look now (a picture is taken too)
  EVENT <what>                        state changes, start, end
  END   <folder>                      the print is over (or never started); the script exits

Schedule (printing time): every 5 min for the first 30 min, every 15 min until 3 h, then every 30 min.
The printer address comes from --ip, $PRINTER_IP, or the newest Creality Print log (so none is written here).
Run:  python3 slicer/printwatch/printwatch.py            (see README.md next to this file)
      python3 slicer/printwatch/printwatch.py --pause    (the builder's rule: pause only for an obvious failure)
"""
import argparse, base64, csv, datetime as dt, glob, json, os, re, shutil, socket, struct, subprocess, sys, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
OUT_ROOT = REPO / "prints" / "watch"            # /prints/ is git-ignored
CAM_CROP = (0.008, 0.100, 0.524, 0.545)         # x, y, w, h of the camera panel as window fractions (Device tab)


# ---------- printer status (websocket on 9999, plain sockets) ----------
def ws_status(ip, secs=3.0):
    """Connect, collect the status frames the printer pushes for `secs`, return them merged into one dict."""
    s = socket.create_connection((ip, 9999), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    s.send(f"GET / HTTP/1.1\r\nHost: {ip}:9999\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode())
    buf = b""
    while b"\r\n\r\n" not in buf:
        d = s.recv(4096)
        if not d:
            raise ConnectionError("no websocket handshake")
        buf += d
    buf = buf.split(b"\r\n\r\n", 1)[1]
    merged, end = {}, time.time() + secs
    s.settimeout(0.5)
    while time.time() < end:
        try:
            d = s.recv(65536)
            if not d:
                break
            buf += d
        except socket.timeout:
            pass
        while len(buf) >= 2:
            n, off = buf[1] & 0x7F, 2
            if n == 126:
                if len(buf) < 4: break
                n, off = struct.unpack(">H", buf[2:4])[0], 4
            elif n == 127:
                if len(buf) < 10: break
                n, off = struct.unpack(">Q", buf[2:10])[0], 10
            if len(buf) < off + n:
                break
            op, data, buf = buf[0] & 0x0F, buf[off:off + n], buf[off + n:]
            if op == 1:
                try:
                    j = json.loads(data)
                    if isinstance(j, dict):
                        merged.update(j)
                except ValueError:
                    pass
    s.close()
    return merged


def ws_set(ip, params):
    """Send one {"method":"set"} command (e.g. {"pause": 1}) and return the status a few seconds later."""
    s = socket.create_connection((ip, 9999), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    s.send(f"GET / HTTP/1.1\r\nHost: {ip}:9999\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
           f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n".encode())
    while b"\r\n\r\n" not in s.recv(4096):
        pass
    payload, mask = json.dumps({"method": "set", "params": params}).encode(), os.urandom(4)
    n = len(payload)
    head = bytes([0x81, 0x80 | n]) if n < 126 else bytes([0x81, 0x80 | 126]) + struct.pack(">H", n)
    s.send(head + mask + bytes(b ^ mask[i % 4] for i, b in enumerate(payload)))
    time.sleep(1)
    s.close()
    time.sleep(3)
    return ws_status(ip)


def find_ip():
    if os.environ.get("PRINTER_IP"):
        return os.environ["PRINTER_IP"]
    try:
        appdata = subprocess.run(["cmd.exe", "/c", "echo %APPDATA%"], capture_output=True, text=True,
                                 timeout=20).stdout.strip()
        root = subprocess.run(["wslpath", appdata], capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.TimeoutExpired):
        return None
    logs = sorted(glob.glob(f"{root}/Creality/Creality Print/*/log/debug_*"), key=os.path.getmtime, reverse=True)
    for f in logs[:5]:
        hits = re.findall(rb'"ipAddress\\?"\s*:\s*\\?"(\d+\.\d+\.\d+\.\d+)', Path(f).read_bytes())
        if hits:
            return hits[-1].decode()
    return None


# ---------- window capture ----------
def capture(folder, stem):
    """Capture Creality Print -> <stem>_cam.jpg (camera crop) + <stem>_full.jpg. Returns (cam, full) or raises."""
    png = folder / f"{stem}.png"
    r = subprocess.run(["powershell.exe", "-NoProfile", "-ExecutionPolicy", "Bypass", "-File",
                        wslpath_w(HERE / "winshot.ps1"), "-Out", wslpath_w(png)],
                       capture_output=True, text=True, timeout=90)
    msg = r.stdout.strip().replace("\r", "")
    if r.returncode != 0 or not png.exists():
        raise RuntimeError(msg or r.stderr.strip() or f"winshot exit {r.returncode}")
    cam, full = folder / f"{stem}_cam.jpg", folder / f"{stem}_full.jpg"
    x, y, w, h = CAM_CROP
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(png), "-vf",
                    f"crop=iw*{w}:ih*{h}:iw*{x}:ih*{y}", "-q:v", "3", str(cam)], check=True)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", str(png), "-vf", "scale=1600:-2", "-q:v", "4",
                    str(full)], check=True)
    png.unlink()
    shutil.copyfile(cam, folder / "latest_cam.jpg")
    return cam, full


def brightness(jpg):
    """Average brightness (0-255) of a picture; the print head in front of the camera makes it much darker."""
    r = subprocess.run(["ffmpeg", "-hide_banner", "-i", str(jpg), "-vf",
                        "signalstats,metadata=print:key=lavfi.signalstats.YAVG", "-f", "null", "-"],
                       capture_output=True, text=True)
    m = re.search(r"YAVG=([0-9.]+)", r.stderr + r.stdout)
    return float(m.group(1)) if m else 0.0


def wslpath_w(p):
    return subprocess.run(["wslpath", "-w", str(p)], capture_output=True, text=True, check=True).stdout.strip()


# ---------- helpers ----------
def f(v, default=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def numbers(st):
    return (f"layer {st.get('layer', '?')}/{st.get('TotalLayer', '?')} {st.get('printProgress', '?')}% | "
            f"nozzle {f(st.get('nozzleTemp')):.0f}/{f(st.get('targetNozzleTemp')):.0f} "
            f"bed {f(st.get('bedTemp0')):.0f}/{f(st.get('targetBedTemp0')):.0f} chamber {st.get('boxTemp', '?')} | "
            f"model fan {st.get('modelFanPct', '?')}% case fan {st.get('caseFanPct', '?')}% "
            f"side fan {st.get('auxiliaryFanPct', '?')}% | t {hms(f(st.get('printJobTime')))} "
            f"left {hms(f(st.get('printLeftTime')))}")


def hms(s):
    s = int(s)
    return f"{s // 3600}:{s % 3600 // 60:02d}"


def interval_s(job_s, a):
    if job_s < a.early_min * 60:
        return a.early_every * 60
    if job_s < a.mid_until_min * 60:
        return a.mid_every * 60
    return a.late_every * 60


def say(kind, text):
    print(f"{kind} {text}", flush=True)


# ---------- main loop ----------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ip", help="printer address (default: $PRINTER_IP, else the newest Creality Print log)")
    ap.add_argument("--poll", type=int, default=60, help="seconds between status reads (60)")
    ap.add_argument("--early-min", type=int, default=30, help="minutes of the first phase (30)")
    ap.add_argument("--early-every", type=int, default=5, help="minutes between pictures in the first phase (5)")
    ap.add_argument("--mid-until-min", type=int, default=180, help="end of the middle phase, minutes (180)")
    ap.add_argument("--mid-every", type=int, default=15, help="minutes between pictures, middle phase (15)")
    ap.add_argument("--late-every", type=int, default=30, help="minutes between pictures after that (30)")
    ap.add_argument("--wait-start", type=int, default=30, help="minutes to wait for a print to start (30)")
    ap.add_argument("--stall-min", type=int, default=25, help="alert if the layer doesn't change for this long (25)")
    ap.add_argument("--case-fan-max", type=int, default=15,
                    help="ABS/ASA: alert above this case fan %% (15: the printer's own setting after its start routine)")
    ap.add_argument("--retries", type=int, default=2, help="extra tries when the print head blocks the view (2)")
    ap.add_argument("--retry-wait", type=int, default=20, help="seconds between those tries (20)")
    ap.add_argument("--once", action="store_true", help="take one picture + status now and exit")
    ap.add_argument("--pause", action="store_true", help="pause the print now (heaters stay on), then exit")
    ap.add_argument("--resume", action="store_true", help="resume a paused print, then exit")
    a = ap.parse_args()

    ip = a.ip or find_ip()
    if not ip:
        sys.exit("no printer address: pass --ip or set PRINTER_IP")
    if a.pause or a.resume:
        before = ws_status(ip)
        if a.pause and str(before.get("state")) != "1":
            sys.exit(f"not printing (state {before.get('state')}): nothing to pause")
        after = ws_set(ip, {"pause": 1 if a.pause else 0})
        say("EVENT", f"{'pause' if a.pause else 'resume'} sent: state {before.get('state')} -> {after.get('state')} | "
                     f"{numbers(after)}")
        return
    st = ws_status(ip)
    job = Path(str(st.get("printFileName") or "idle")).name.split(".stl")[0].split(".gcode")[0] or "idle"
    folder = OUT_ROOT / f"{dt.datetime.now():%Y-%m-%d}_{re.sub(r'[^A-Za-z0-9_-]+', '_', job)[:60]}"  # a restart continues here
    folder.mkdir(parents=True, exist_ok=True)
    log = open(folder / "status.csv", "a", newline="")
    cols = ["time", "state", "layer", "TotalLayer", "printProgress", "printJobTime", "nozzleTemp",
            "targetNozzleTemp", "bedTemp0", "targetBedTemp0", "boxTemp", "modelFanPct", "caseFanPct",
            "auxiliaryFanPct", "aiSw", "aiPausePrint", "errcode", "shot"]
    w = csv.DictWriter(log, fieldnames=cols, extrasaction="ignore")
    if log.tell() == 0:
        w.writeheader()
    say("EVENT", f"watching {st.get('printFileName') or '(nothing printing)'} -> {folder}")

    is_abs = bool(re.search(r"_(ABS|ASA)_", str(st.get("printFileName", "")), re.I))
    seq = max([int(x.name[:3]) for x in folder.glob("[0-9][0-9][0-9]_*_cam.jpg")] or [0])   # a restart numbers on
    shots = list(folder.glob("[0-9][0-9][0-9]_*_cam.jpg"))
    last_shot, warned = max([x.stat().st_mtime for x in shots] or [0.0]), set()   # a restart keeps the schedule
    first = seq == 0
    prev_state, last_layer, layer_since = st.get("state"), None, time.time()
    temp_bad = {"nozzle": 0, "bed": 0}
    waited_since, idle_polls, was_printing = time.time(), 0, str(st.get("state")) == "1"
    if str(st.get("aiSw")) == "0":
        say("ALERT", "the printer's AI detection is off")

    clear_levels = []   # brightness of recent clear camera pictures (the print head in front makes it dark)

    def shoot(reason):
        nonlocal seq, last_shot
        seq += 1
        stem = f"{seq:03d}_{dt.datetime.now():%H%M}_L{st.get('layer', 0)}"
        try:
            best, view = None, ""
            tries = a.retries + 1 if reason == "schedule" else 1     # after the print the bed drops and the view changes
            for attempt in range(1, tries + 1):
                cam, full = capture(folder, stem if attempt == 1 else f"{stem}_try{attempt}")
                level = brightness(cam)
                if best is None or level > best[0]:
                    best = (level, cam, full)
                base = sorted(clear_levels)[len(clear_levels) // 2] if clear_levels else 0
                blocked = level < (0.75 * base if base else 28)
                if not blocked or attempt >= tries:
                    break
                time.sleep(a.retry_wait)
            level, cam, full = best
            for extra in folder.glob(f"{stem}_try*"):           # keep only the best attempt, under the plain name
                if extra not in (cam, full):
                    extra.unlink()
            if cam.name.startswith(f"{stem}_try"):
                cam = cam.rename(folder / f"{stem}_cam.jpg"); full.rename(folder / f"{stem}_full.jpg")
            shutil.copyfile(cam, folder / "latest_cam.jpg")
            base = sorted(clear_levels)[len(clear_levels) // 2] if clear_levels else 0
            if level >= (0.75 * base if base else 28):
                clear_levels.append(level); del clear_levels[:-6]
            elif tries > 1:
                view = f" | view blocked after {a.retries + 1} tries (brightness {level:.0f})"
            last_shot = time.time()
            say("SHOT", f"{cam} | {reason}{view} | {numbers(st)}")
            return str(cam)
        except Exception as e:  # the watcher keeps going without a picture
            say("ALERT", f"no picture ({reason}): {e}")
            last_shot = time.time()
            return ""

    while True:
        now = time.time()
        state = str(st.get("state"))
        printing = state == "1"
        job_s = f(st.get("printJobTime"))
        layer = st.get("layer")
        shot = ""

        # ----- events and alerts -----
        if state != str(prev_state):
            say("EVENT", f"state {prev_state} -> {state} | {numbers(st)}")
            shot = shoot("state change")
            prev_state = state
        err = (st.get("err") or {}).get("errcode", 0) if isinstance(st.get("err"), dict) else 0
        if err and ("err", err) not in warned:
            warned.add(("err", err))
            say("ALERT", f"printer error {st.get('err')} | {numbers(st)}")
            shot = shot or shoot("error")
        if printing and f(layer) >= 1:
            for name, cur, tgt, tol in (("nozzle", "nozzleTemp", "targetNozzleTemp", 8),
                                        ("bed", "bedTemp0", "targetBedTemp0", 5)):
                off = f(st.get(tgt)) > 0 and abs(f(st.get(cur)) - f(st.get(tgt))) > tol
                temp_bad[name] = temp_bad[name] + 1 if off else 0
                if temp_bad[name] == 2:
                    say("ALERT", f"{name} temperature off target | {numbers(st)}")
            if is_abs and f(st.get("caseFanPct")) > a.case_fan_max and "casefan" not in warned:
                warned.add("casefan")
                say("ALERT", f"case fan at {st.get('caseFanPct')}% while printing ABS/ASA (pulls the warm air out) | "
                             f"{numbers(st)}")
            if layer != last_layer:
                last_layer, layer_since = layer, now
            elif now - layer_since > a.stall_min * 60 and ("stall", layer) not in warned:
                warned.add(("stall", layer))
                say("ALERT", f"layer {layer} unchanged for {a.stall_min} min | {numbers(st)}")
                shot = shot or shoot("stall")

        # ----- scheduled picture -----
        if not shot and (a.once or now - last_shot >= interval_s(job_s, a)) and (printing or a.once or first):
            shot = shoot("schedule")
            first = False
        row = dict(st, time=dt.datetime.now().isoformat(timespec="seconds"), errcode=err, shot=Path(shot).name if shot else "")
        w.writerow(row)
        log.flush()

        # ----- end conditions -----
        if a.once:
            break
        was_printing = was_printing or printing
        idle_polls = 0 if printing or state == "5" else idle_polls + 1   # 5 is taken as "paused" (unverified)
        if was_printing and idle_polls >= 3:
            shoot("end")
            say("END", f"{folder} | state {state} | {numbers(st)}")
            break
        if not was_printing and now - waited_since > a.wait_start * 60:
            say("END", f"{folder} | no print started within {a.wait_start} min")
            break

        time.sleep(a.poll)
        try:
            st = ws_status(ip)
        except OSError as e:
            say("ALERT", f"printer not answering: {e}")
            time.sleep(a.poll)
            try:
                st = ws_status(ip)
            except OSError:
                continue
    log.close()


if __name__ == "__main__":
    main()
