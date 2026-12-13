"""Save a grid of frames from a video, to check a render (camera angle, gait
phase) without watching it.

Usage:
  ./sim/run python scripts/contact_sheet.py <video.mp4> <out.png> [start_s=4.0] [step_s=0.1] [n=6]
"""

import sys

import imageio.v2 as imageio
import numpy as np

src, out = sys.argv[1], sys.argv[2]
start_s = float(sys.argv[3]) if len(sys.argv) > 3 else 4.0
step_s = float(sys.argv[4]) if len(sys.argv) > 4 else 0.1
n = int(sys.argv[5]) if len(sys.argv) > 5 else 6

r = imageio.get_reader(src)
fps = r.get_meta_data()["fps"]
frames = [r.get_data(int(round((start_s + i * step_s) * fps))) for i in range(n)]
h, w, _ = frames[0].shape
frames = [f[:, w // 6 : w - w // 6] for f in frames]  # crop the empty sides
cols = 3
rows = (n + cols - 1) // cols
fh, fw, _ = frames[0].shape
sheet = np.full((rows * fh, cols * fw, 3), 255, np.uint8)
for i, f in enumerate(frames):
  sheet[(i // cols) * fh : (i // cols + 1) * fh, (i % cols) * fw : (i % cols + 1) * fw] = f
imageio.imwrite(out, sheet)
print("wrote", out, sheet.shape)
