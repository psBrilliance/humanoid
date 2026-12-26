"""See the eyes without the hardware: a picture of every mood, and an animated GIF of them idling.

  ./cad/run python face/preview.py            -> prints/head/N_face_moods.png, prints/head/N_face_eyes.gif
  ./cad/run python face/preview.py OUT_DIR

Each lit pixel is drawn as a round LED, the way the panel looks up close (the visor softens it).
"""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import eyes  # noqa: E402

SCALE = 9  # screen pixels per LED


def panel_image(face, scale=SCALE, background=(14, 16, 20)):
  from PIL import Image, ImageDraw

  img = Image.new("RGB", (eyes.W * scale, eyes.H * scale), background)
  d = ImageDraw.Draw(img)
  x0, y0, x1, y1 = eyes.VISIBLE
  d.rectangle([x0 * scale - 2, y0 * scale - 2, (x1 + 1) * scale + 1, (y1 + 1) * scale + 1], outline=(60, 64, 72))
  lit = eyes.frame(face)
  colour = tuple(face.colour)
  off = (26, 28, 34)
  r = scale * 0.38
  for y in range(eyes.H):
    for x in range(eyes.W):
      cx, cy = (x + 0.5) * scale, (y + 0.5) * scale
      d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=colour if lit[y * eyes.W + x] else off)
  return img


def moods_sheet(out_png):
  """Every mood, eyes ahead, plus a glance and a blink."""
  from PIL import Image, ImageDraw

  shots = []
  for m in eyes.MOODS:
    f = eyes.Face()
    f.mood = m
    shots.append((m, f))
  f = eyes.Face()
  f.gx, f.gy = -1.0, 0.0
  shots.append(("glancing (look -1 0)", f))
  f = eyes.Face()
  f.blink(0.0)
  f.t = 0.05
  shots.append(("mid-blink", f))
  f = eyes.Face()
  f.asleep = True
  shots.append(("asleep", f))
  cols = 3
  tiles = [panel_image(f, scale=6) for _, f in shots]
  tw, th = tiles[0].size
  pad, label = 14, 24
  rows = (len(tiles) + cols - 1) // cols
  sheet = Image.new("RGB", (cols * (tw + pad) + pad, rows * (th + pad + label) + pad), (245, 245, 245))
  d = ImageDraw.Draw(sheet)
  for i, ((name, _), tile) in enumerate(zip(shots, tiles)):
    x, y = pad + (i % cols) * (tw + pad), pad + (i // cols) * (th + pad + label)
    d.text((x, y), name, fill=(20, 20, 20))
    sheet.paste(tile, (x, y + label))
  sheet.save(out_png)


def idle_gif(out_gif, seconds=12.0, fps=20):
  """The eyes left alone: blinking, glancing; a mood change halfway."""
  face = eyes.Face(seed=7)
  frames = []
  for i in range(int(seconds * fps)):
    t = i / fps
    if i == int(seconds * fps * 0.5):
      face.command("mood happy", t)
    if i == int(seconds * fps * 0.75):
      face.command("mood neutral", t)
    face.update(t)
    frames.append(panel_image(face, scale=6).convert("P", palette=1, colors=32))
  frames[0].save(out_gif, save_all=True, append_images=frames[1:], duration=int(1000 / fps), loop=0)


if __name__ == "__main__":
  out = Path(sys.argv[1]) if len(sys.argv) > 1 else HERE.parent / "prints" / "head"
  out.mkdir(parents=True, exist_ok=True)
  moods_sheet(out / "N_face_moods.png")
  idle_gif(out / "N_face_eyes.gif")
  print("wrote", out / "N_face_moods.png", "and", out / "N_face_eyes.gif")
