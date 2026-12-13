"""Stitch two equal-length videos side by side with a caption bar on each.

Usage:
  ./sim/run python scripts/side_by_side.py <left.mp4> <right.mp4> <out.mp4> ["left label"] ["right label"]
"""

import sys

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

a, b, out = sys.argv[1], sys.argv[2], sys.argv[3]
la = sys.argv[4] if len(sys.argv) > 4 else a
lb = sys.argv[5] if len(sys.argv) > 5 else b
ra, rb = imageio.get_reader(a), imageio.get_reader(b)
fps = ra.get_meta_data()["fps"]
try:
  font = ImageFont.truetype("DejaVuSans-Bold.ttf", 28)
except OSError:
  font = ImageFont.load_default()


def label(frame: np.ndarray, text: str) -> np.ndarray:
  im = Image.fromarray(frame)
  d = ImageDraw.Draw(im)
  d.rectangle([0, 0, im.width, 44], fill=(0, 0, 0))
  d.text((14, 8), text, fill=(255, 255, 255), font=font)
  return np.asarray(im)


frames = [np.concatenate([label(fa, la), label(fb, lb)], axis=1) for fa, fb in zip(ra, rb)]
imageio.mimsave(out, frames, fps=fps, macro_block_size=1)
print("wrote", out, len(frames), "frames", frames[0].shape)
