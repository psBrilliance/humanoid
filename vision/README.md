# vision/ — the robot's eyes (stereo camera)

What's here: the camera's settings and udev rule, the printable calibration board and colour sheet (and the scripts
that draw them), and the calibration script that runs on the Jetson. Results are saved in `calib/`; generated board
files from `make_charuco.py` go to `out/` (not in git).

| File | What |
|---|---|
| `stereo_calib.py` | stereo calibration with the printed board; runs on the Jetson (copy this folder to `~/vision` there) |
| `make_board_pdf.py`, `charuco_board.json`, `charuco_11x8_22mm_letter.pdf`, `board_rects.json` | the calibration board to print (US letter, exact size) |
| `make_color_sheet.py`, `color_sheet*.json`, `color_sheet_letter.pdf` | the colour reference sheet |
| `make_charuco.py` | an earlier 10 x 7 board generator (the board in use is `make_board_pdf.py`'s 11 x 8) |
| `90-humanoid-stereo-cam.rules` | udev rule installed on the Jetson (60 Hz flicker filter, `/dev/stereo_cam`) |
| `calib/` | calibration results |

**Connects to:** `jetson/` (the computer it runs on).

# Stereo camera (head)

MMlove "3D USB Camera" (USB id 32e4:0035): two lenses side by side in one MJPEG frame, so both views are always
captured at the same instant. Tested on the Jetson 2026-12-06 (JetPack 7.2.2); the full results are in Robot Lab
(BOM item 31).

- **Sizes:** 3840x1080, 2560x720, 1600x600, 1280x480 and 640x240, all at 60 fps. Use **2560x720** (two 1280x720
  views) for depth.
- **Decode on the Jetson's hardware**, or OpenCV only manages 20 fps:
  `v4l2src device=/dev/stereo_cam io-mode=2 ! image/jpeg,width=2560,height=720,framerate=60/1 ! nvv4l2decoder mjpeg=1
  ! nvvidconv ! video/x-raw,format=BGRx ! videoconvert ! video/x-raw,format=BGR ! appsink drop=1 max-buffers=1
  sync=false` (60 fps measured; 40 fps at 3840x1080).
- **60 Hz flicker filter + stable name:** `90-humanoid-stereo-cam.rules` is installed on the Jetson in
  `/etc/udev/rules.d/`. Whenever the camera is plugged in (or at boot) it sets `power_line_frequency=2` (60 Hz, US
  mains; the camera defaults to 50 Hz and forgets the setting when unplugged) and links the capture node to
  `/dev/stereo_cam`. To reinstall: copy the file there, then `sudo udevadm control --reload-rules`.

## Calibration board

`charuco_11x8_22mm_letter.pdf` (spec in `charuco_board.json`): a ChArUco board, 11 x 8 squares of 22 mm with 16 mm
markers (OpenCV `DICT_5X5_100`), on US letter landscape. OpenCV finds all 44 markers and 70 corners on the page
(checked at 150 dpi, scale within 0.01%).

The board is drawn as plain filled rectangles, with no embedded picture: the first version embedded it as one large
black-and-white image, and the builder's printer printed the text but not the board (2026-12-06). `board_rects.json` is
the board from the Jetson's OpenCV 4.8 on an exact 1/7 mm grid, merged into 557 rectangles (checked to repaint
pixel for pixel); `python3 make_board_pdf.py board_rects.json charuco_11x8_22mm_letter.pdf` rebuilds the PDF.

1. Print at **100% / Actual size**, never "Fit to page", on a laser printer if possible (inkjet ink can make paper
   ripple).
2. Measure the 100 mm bar at the bottom with the calipers: it must read 100.0 mm (99.5 to 100.5 is fine; tell
   Claude the actual number either way, it goes into the calibration).
3. Mount it **dead flat** on something stiff: foam board, a clipboard, a cabinet door or a piece of glass. Spray
   adhesive or a glue stick over the whole back; tape at the corners alone lets it bow.
4. Keep it clean and uncreased. Matte paper works best (no shine off the lights).

Unlike a plain checkerboard, the board still works when part of it is out of view, which matters for the wide
115-degree lens: the edges of the picture need corners too.

## Lens spacing (baseline)

The calibration measures the spacing between the two lenses itself; a caliper reading is a cross-check. Measure
**centre to centre**: the easiest way is from the **left edge of the left lens to the left edge of the right lens**
(the same edge on both), since the lens sizes cancel out. Or: (inside gap + outside span) / 2.

**Measured 2026-12-06: 60 mm** centre to centre (calipers). The calibration's own baseline should come out within
about 1 mm of this; if not, the calibration is suspect.

## Calibrating (stereo_calib.py, runs on the Jetson from ~/vision)

1. `python3 stereo_calib.py capture` (or `--resume ~/calib/stereo_<date>` to add to a session): live page at
   http://<jetson>:8090. Saves a frame each time the board is still somewhere new. Green = covered, the yellow
   box = where to get the board next (corners and edges matter most on this wide lens). Ends at 25+ frames seen by
   both lenses, 80% coverage of each view and 5 of the 7 board angles.
   - 2026-12-06 first try: 30 frames, all with the board near the middle of the picture (30% coverage). The
     guidance box was added after that.
2. `python3 stereo_calib.py solve ~/calib/stereo_<date>`: each lens (standard or rational distortion model,
   whichever fits clearly better), then the pair; drops frames far worse than the rest. Writes `stereo_calib.json`,
   `check_rectified.jpg` (rows must line up across the two halves) and `check_disparity.jpg`. Checks: baseline vs
   the calipers' 60 mm, which half is which lens, squares re-measured by triangulation.
   - Tested on 40 synthetic frames from known cameras: focal length within 0.5 px, baseline 60.04 mm (true 60.00).
3. `python3 stereo_calib.py color`: hold `color_sheet_letter.pdf` (printed in colour, 100%) 30-50 cm away in even
   light, seen by both lenses. It averages 30 frames and writes `color_calib.json`: white-balance gains from the
   black-ink grey steps, grey cast, whether paper white clips, a 3x3 colour correction per lens, and how closely the
   two lenses match. A home-printed sheet is only approximately the nominal colours, so treat the correction as
   "consistent", not "exact".
   - The colour step skips frames with glare (the black-ink grey steps must form a clean ramp and the black step must
     match the solid black patch), and the analysis leaves out patches the two lenses disagree on by more than 40/255
     (a reflection only one lens sees). `python3 stereo_calib.py color-redo <dir>` re-runs the analysis without the
     camera.

**Results 2026-12-06** (both in `calib/`): stereo as above. Colour (`color_calib_20261206.json`, sheet taped to the
wall, room light; 546 glare frames skipped, 4 patches left out): greys almost neutral (slight blue tint in the
highlights: gains R 1.01-1.04, B 0.95-0.97); the right lens reads 1-4.5% brighter and a touch bluer than the left;
the right lens's blacks read hazier (29 vs 11/255: residual glare or a smudge on that lens). Colour error against the
nominal values about dE 20 after correction, mostly the home printer: treat the 3x3 matrix as approximate.
