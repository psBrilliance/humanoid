# printwatch: camera + numbers during a print

Watches a print on the K1 Max from WSL. Every minute it reads the printer's numbers (layer, temperatures, fans,
state, errors). On a schedule it also takes a picture of the Creality Print window and saves the camera part.
Claude follows its output and looks at each picture. The first layers are where prints fail (the first P1 attempt
blobbed at layer 7-8, 2026-12-18), so it looks often early and backs off later.

**Needs:** Creality Print open on the **Device** tab (that's where the camera shows). The window may be covered by
other windows but not minimized. Python 3 and ffmpeg in WSL; nothing to install.

## Run it

```
python3 slicer/printwatch/printwatch.py            # watch the current print until it ends
python3 slicer/printwatch/printwatch.py --once     # one picture + the numbers now
python3 slicer/printwatch/printwatch.py --pause    # pause the print (heaters stay on); --resume to carry on
```

The printer's address comes from `--ip`, `$PRINTER_IP`, or the newest Creality Print log. None is written in the repo.

**Schedule (printing time):** a picture every 5 min for the first 30 min, every 15 min until 3 h, then every 30 min. It
also takes one at any state change (pause, stop, finish), error or stall. Change it with `--early-every`,
`--early-min`, `--mid-every`, `--mid-until-min` and `--late-every`.

**Print head in the way:** a picture much darker than the recent clear ones (below 75% of their median brightness)
means the head is in front of the camera. On 2026-12-19 a clear picture measured 37-40 and a blocked one 25. The
watcher then tries again 20 s later, up to 2 more times (`--retries`, `--retry-wait`), and keeps the best one. If
every try was blocked, the SHOT line says "view blocked".

**Output:** `prints/watch/<date>_<job>/` (git-ignored; a restart continues in the same folder), which holds:
- `NNN_HHMM_L<layer>_cam.jpg`: the camera view;
- `..._full.jpg`: the whole window;
- `latest_cam.jpg`;
- `status.csv`: one row a minute.

On stdout, one line per event:

| Line | Meaning |
|---|---|
| `SHOT <cam.jpg> \| <reason> \| <numbers>` | a picture was taken |
| `ALERT <what> \| <numbers>` | look now |
| `EVENT <what>` | start, state change |
| `END <folder>` | done; the script exits |

**Automatic alerts:**
- a printer error;
- nozzle more than 8 °C or bed more than 5 °C off target, two readings in a row;
- the layer unchanged for 25 min;
- case fan above 15% during an ABS/ASA print (it pulls the warm air out). The printer starts every print with it at 100%
  (the slicer sends no case-fan command; it is the printer's own start routine) and the builder turns it down to 15% by hand,
  so this alert is a real reminder, not noise (2026-12-19). From 2026-12-20 the PolyLite ABS profile sets it to 15 % at the start (`M106 P1 S38`); if the alert still fires on an ABS print, that line did not take. Change the limit with `--case-fan-max`;
- AI detection off;
- the printer not answering;
- no picture (Creality Print minimized or closed).

## For Claude: how to watch

1. Start it in the background (`run_in_background`), then put a Monitor on its output for `SHOT|ALERT|EVENT|END`
   lines.
2. On each `SHOT`, Read the `_cam.jpg` and check, in this order:
   - **Corners and brim:** any lift, shadow or gap under the brim or part edge, or a corner rising. Warping starts
     at the corners.
   - **Nozzle:** plastic gathering on the nozzle or heater (the start of a blob).
   - **Part:** still in place and not shifted. Tree supports standing.
   - **Spaghetti:** loose strands, or extrusion in the air.
   - **First layer** (first picture): lines touching, no bare patches, brim all the way round.
   - **Numbers:** temperatures at target, case fan at 15% or less for ABS, layer moving on.
3. Tell the builder only when something looks wrong, or say "all good" briefly at the backoff points (30 min, 3 h).
   Keep replies short: the builder watches the token budget (2026-12-19), which is why it backs off after 30 min.
   Say what was seen, and point at the picture (SendUserFile when they're away).
4. **Pause rule (the builder, 2026-12-19):** pause on your own (`--pause`) only when a picture shows an **obvious**
   failure:
   - the part is loose or shifted;
   - spaghetti (plastic in the air);
   - a blob growing on the nozzle;
   - a corner lifted so far the nozzle hits it.

   Then tell the builder at once and send the picture. **Never stop a print**: stopping is the builder's call, and so
   is resuming. Anything only suspicious gets a message, not a pause. No other printer changes without their OK.
5. On `ALERT`, look at the latest picture and tell the builder right away.
6. On `END`, sum up: the result, the last picture, and anything seen along the way. Log the print in Robot Lab.

The camera view is low and from the front, so the back edge of a part is hard to see, and the print head hides
part of it. Say so when a check can't be done from the picture.

## How it works

- **Numbers:** a plain websocket to the printer, port 9999. Connecting alone streams the status. See
  `printwatch.py` `ws_status`.
- **Picture:** `winshot.ps1` runs Windows' PrintWindow on the Creality Print window. If that comes out black it
  falls back to a screen copy. ffmpeg crops the camera panel (`CAM_CROP`, as fractions of the window; adjust it if
  Creality Print's layout changes).
- **Tried and dropped (2026-12-19):**
  - Reading the camera directly over its WebRTC endpoint (`:8000/call/webrtc_local`, the go2rtc "creality" format).
    Signalling and ICE worked, but the printer never answered the DTLS handshake.
  - The old `:8080/?action=stream` address is off on this firmware.
