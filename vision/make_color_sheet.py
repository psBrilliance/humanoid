"""Colour reference sheet for the stereo camera: US letter landscape, plain vector PDF (no embedded images).

Four ArUco markers (DICT_5X5_100 ids 90-93, not used by the ChArUco board) let the software find the sheet; then
24 colour patches (the usual 24-patch reference colours, nominal sRGB) and an 11-step grey wedge printed as pure grey
(DeviceGray, so a printer can use black ink only). Writes color_sheet_letter.pdf + color_sheet.json (layout in mm, y down
from the top-left corner of the page, plus the nominal colours).

  python3 make_color_sheet.py color_sheet_markers.json
"""
import json, sys

PT = 72 / 25.4
PW, PH = 279.4, 215.9  # mm
MK, INSET = 28.0, 12.0  # marker side, distance from page edges
COLOURS = [  # name, nominal sRGB 0-255 (widely published approximations for the 24-patch reference chart)
  ("dark skin", (115, 82, 68)), ("light skin", (194, 150, 130)), ("blue sky", (98, 122, 157)),
  ("foliage", (87, 108, 67)), ("blue flower", (133, 128, 177)), ("bluish green", (103, 189, 170)),
  ("orange", (214, 126, 44)), ("purplish blue", (80, 91, 166)), ("moderate red", (193, 90, 99)),
  ("purple", (94, 60, 108)), ("yellow green", (157, 188, 64)), ("orange yellow", (224, 163, 46)),
  ("blue", (56, 61, 150)), ("green", (70, 148, 73)), ("red", (175, 54, 60)),
  ("yellow", (231, 199, 31)), ("magenta", (187, 86, 149)), ("cyan", (8, 133, 161)),
  ("white", (243, 243, 242)), ("neutral 8", (200, 200, 200)), ("neutral 6.5", (160, 160, 160)),
  ("neutral 5", (122, 122, 121)), ("neutral 3.5", (85, 85, 85)), ("black", (52, 52, 52))]
GREYS = [i / 10 for i in range(11)]  # DeviceGray level: 0 = black ... 1 = paper white

marks = json.load(open(sys.argv[1]))
ops, layout = [], dict(page_mm=[PW, PH], markers={}, patches=[], greys=[])


def rect_mm(x, y, w, h):  # y down from the top
  return f"{x * PT:.3f} {(PH - y - h) * PT:.3f} {w * PT:.3f} {h * PT:.3f} re"


# markers: TL 90, TR 91, BR 92, BL 93
pos = {"90": (INSET, INSET), "91": (PW - INSET - MK, INSET), "92": (PW - INSET - MK, PH - INSET - MK),
       "93": (INSET, PH - INSET - MK)}
ops.append("0 g")
for mid, (mx, my) in pos.items():
  bits, cell = marks[mid], MK / 7
  for r in range(7):
    c = 0
    while c < 7:
      if bits[r][c]:
        c0 = c
        while c < 7 and bits[r][c]:
          c += 1
        ops.append(rect_mm(mx + c0 * cell, my + r * cell, (c - c0) * cell, cell))
      else:
        c += 1
  layout["markers"][mid] = [[mx, my], [mx + MK, my], [mx + MK, my + MK], [mx, my + MK]]
ops.append("f")

# colour grid 6 x 4
P, G = 24.0, 4.0
gw = 6 * P + 5 * G
x0, y0 = (PW - gw) / 2, 32.0
for k, (name, rgb) in enumerate(COLOURS):
  r, c = divmod(k, 6)
  x, y = x0 + c * (P + G), y0 + r * (P + G)
  ops.append(f"{rgb[0] / 255:.4f} {rgb[1] / 255:.4f} {rgb[2] / 255:.4f} rg {rect_mm(x, y, P, P)} f")
  layout["patches"].append(dict(name=name, srgb=list(rgb), rect=[x, y, P, P]))

# grey wedge, pure DeviceGray
GW, GG = 14.0, 2.0
ww = len(GREYS) * GW + (len(GREYS) - 1) * GG
gx0, gy0 = (PW - ww) / 2, y0 + 4 * P + 3 * G + 12.0
for k, lev in enumerate(GREYS):
  x = gx0 + k * (GW + GG)
  ops.append(f"{lev:.2f} g {rect_mm(x, gy0, GW, 18.0)} f")
  layout["greys"].append(dict(level=lev, rect=[x, gy0, GW, 18.0]))
# thin outline round the white step so it shows on the page
ops.append(f"0.3 G 0.3 w {rect_mm(gx0 + 10 * (GW + GG), gy0, GW, 18.0)} S")


def text(x, y, size, s):
  s = s.replace("\\", "\\\\").replace("(", "\\(").replace(")", "\\)")
  ops.append(f"0 g BT /F1 {size} Tf {x * PT:.2f} {(PH - y) * PT:.2f} Td ({s}) Tj ET")


text(gx0, gy0 - 2.5, 6.5, "grey steps, black ink only: 0% ... 100% white")
text(x0, y0 - 3.0, 6.5, "Humanoid camera colour reference. Print in COLOUR at 100% / Actual size on plain white paper; "
                        "turn off any 'photo enhance' / 'vivid' options.")
text(gx0, gy0 + 18.0 + 6.0, 6.5, "Keep it flat, clean and out of direct glare. Printed colours are only approximate: "
                                  "this sheet sets white balance and matches the two lenses, not exact colour.")
content = "\n".join(ops).encode()
objs = [b"<< /Type /Catalog /Pages 2 0 R >>", b"<< /Type /Pages /Kids [3 0 R] /Count 1 >>",
        f"<< /Type /Page /Parent 2 0 R /MediaBox [0 0 792 612] /Resources << /Font << /F1 5 0 R >> >> "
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
open("color_sheet_letter.pdf", "wb").write(pdf)
json.dump(layout, open("color_sheet.json", "w"), indent=1)
print("ok", len(pdf), "bytes")
