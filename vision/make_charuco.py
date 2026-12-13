# /// script
# requires-python = ">=3.10"
# dependencies = ["opencv-python-headless>=4.8", "pillow"]
# ///
"""Print-ready ChArUco calibration board for the stereo camera (Letter, landscape, exact scale).

  uv run vision/make_charuco.py [out.pdf]        (default vision/out/charuco_letter_10x7_1in.pdf)

10 x 7 squares of exactly 1 inch (600 px at 600 dpi, so no rounding), 0.75 in markers, DICT_4X4_50 (big cells: still
readable when the board is small in a 115 deg view). Print at 100 % / "Actual size", check the 4 in scale bar with
calipers, glue or tape it dead flat to something stiff (foam board, a clipboard, a cabinet door).
The same numbers must go into the calibration script: squares 10x7, square 25.4 mm, marker 19.05 mm, DICT_4X4_50.
"""
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

DPI, SQ_PX, MK_PX, NX, NY = 600, 600, 450, 10, 7
PAGE_W, PAGE_H = 11 * DPI, int(8.5 * DPI)
out = Path(sys.argv[1] if len(sys.argv) > 1 else str(Path(__file__).resolve().parent / "out" / "charuco_letter_10x7_1in.pdf"))

dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
board = cv2.aruco.CharucoBoard((NX, NY), 0.0254, 0.01905, dic)
img = board.generateImage((NX * SQ_PX, NY * SQ_PX), marginSize=0, borderBits=1)
assert img.shape == (NY * SQ_PX, NX * SQ_PX)

page = np.full((PAGE_H, PAGE_W), 255, np.uint8)
x0, y0 = (PAGE_W - img.shape[1]) // 2, 180
page[y0:y0 + img.shape[0], x0:x0 + img.shape[1]] = img
# 4 in scale bar with 1 in ticks
by = y0 + img.shape[0] + 260
cv2.rectangle(page, (x0, by), (x0 + 4 * DPI, by + 40), 0, -1)
for i in range(5):
  cv2.rectangle(page, (x0 + i * DPI - (6 if i else 0), by - 60), (x0 + i * DPI + (6 if i < 4 else 0), by + 40), 0, -1)
txt = "ChArUco 10x7  square 25.4 mm (1 in)  marker 19.05 mm  DICT_4X4_50   |   scale bar 4 in = 101.6 mm: check before use"
cv2.putText(page, txt, (x0 + 4 * DPI + 120, by + 30), cv2.FONT_HERSHEY_SIMPLEX, 1.55, 0, 4, cv2.LINE_AA)
cv2.putText(page, "Print at 100% (Actual size). Mount dead flat.", (x0 + 4 * DPI + 120, by + 120),
            cv2.FONT_HERSHEY_SIMPLEX, 1.55, 0, 4, cv2.LINE_AA)

# self-check: every inner corner must be found on the rendered board
det = cv2.aruco.CharucoDetector(board)
small = cv2.resize(page, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
corners, ids, _, _ = det.detectBoard(small)
n = 0 if ids is None else len(ids)
need = (NX - 1) * (NY - 1)
print(f"self-check: {n}/{need} ChArUco corners detected")
assert n == need

out.parent.mkdir(parents=True, exist_ok=True)
Image.fromarray(page).save(out, resolution=DPI)
Image.fromarray(small).save(out.with_suffix(".preview.png"))
print(f"wrote {out} ({PAGE_W / DPI:.1f} x {PAGE_H / DPI:.1f} in at {DPI} dpi)")
