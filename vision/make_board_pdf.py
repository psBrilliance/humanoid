"""Write the ChArUco board as a plain vector PDF (filled rectangles only, no images), US letter landscape, exact scale."""
import json, sys

src, out = sys.argv[1], sys.argv[2]
B = json.load(open(src))
PT = 72 / 25.4  # points per mm
PW, PH = 792, 612  # letter landscape, pt
px = B["px_mm"]
bw, bh = B["W"] * px, B["H"] * px  # 242 x 176 mm
x0 = (PW / PT - bw) / 2
top = PH / PT - 12.0


def f(v):
  return f"{v * PT:.3f}"


def esc(s):
  return s.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")


ops = ["0 g"]
# the whole board as ONE path, filled once: abutting rectangles then print without hairline seams
for x, y, w, h in B["rects"]:
  ops.append(f"{f(x0 + x * px)} {f(top - (y + h) * px)} {f(w * px)} {f(h * px)} re")
ops.append("f")
# 100 mm check bar with ticks
yb = top - bh - 9.0
ops += ["0.6 w 0 G", f"{f(x0)} {f(yb)} m {f(x0 + 100)} {f(yb)} l S"]
for x in (x0, x0 + 50, x0 + 100):
  ops.append(f"{f(x)} {f(yb - 2)} m {f(x)} {f(yb + 2)} l S")


def text(x, y, size, s, right=False, centre=False):
  wpt = len(s) * size * 0.5  # rough Helvetica width, only for alignment
  xx = x * PT - (wpt if right else wpt / 2 if centre else 0)
  ops.append(f"BT /F1 {size} Tf {xx:.2f} {y * PT:.2f} Td ({esc(s)}) Tj ET")


text(x0 + 50, yb - 6.0, 7, "this bar must measure 100.0 mm (each square 22.0 mm)", centre=True)
text(x0 + bw, yb + 1.2, 6.5, "Humanoid stereo camera calibration: ChArUco 11 x 8 squares, 22 mm squares, 16 mm markers, DICT_5X5_100",
     right=True)
text(x0 + bw, yb - 2.6, 6.5, "Print at 100% / Actual size (no 'fit to page'). Glue it dead flat over the whole back on something stiff.",
     right=True)
content = "\n".join(ops).encode()

objs = [b"<< /Type /Catalog /Pages 2 0 R >>",
        b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 {PW} {PH}] /Resources << /Font << /F1 5 0 R >> >> "
        f"/Contents 4 0 R >>".encode(),
        b"<< /Length " + str(len(content)).encode() + b" >>\nstream\n" + content + b"\nendstream",
        b"<< /Type /Font /Subtype /Type1 /BaseFont /Helvetica >>"]
pdf = bytearray(b"%PDF-1.4\n%\xe2\xe3\xcf\xd3\n")
offs = []
for i, o in enumerate(objs, 1):
  offs.append(len(pdf))
  pdf += f"{i} 0 obj\n".encode() + o + b"\nendobj\n"
xref = len(pdf)
pdf += f"xref\n0 {len(objs) + 1}\n0000000000 65535 f \n".encode()
for o in offs:
  pdf += f"{o:010d} 00000 n \n".encode()
pdf += f"trailer\n<< /Size {len(objs) + 1} /Root 1 0 R >>\nstartxref\n{xref}\n%%EOF\n".encode()
open(out, "wb").write(pdf)
print(len(B["rects"]), "rectangles,", len(pdf), "bytes")
