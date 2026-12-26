# The robot's LED eyes on an Adafruit MatrixPortal S3 + a 64 x 32 RGB panel (2.5 mm pixels), CircuitPython 9.
# Copy this file and eyes.py onto the CIRCUITPY drive. No extra libraries: rgbmatrix, framebufferio, displayio and
# bitmaptools are built in. Type commands on the USB serial console (115200), e.g. "mood happy", "look -1 0", "help".
import sys
import time

import bitmaptools
import board
import displayio
import framebufferio
import rgbmatrix
import supervisor

from eyes import HELP, H, W, Face

BRIGHTNESS = 0.6  # 0..1: the colour's scale. Dimmer draws less current (the whole panel lit white: ~4 A)
SWAP_GB = True  # Adafruit's 2.5 mm 64 x 32 panel (5036) has green and blue swapped. Another panel: if "colour green"
# shows blue, set this the other way
ROTATION = 0  # 180 if the eyes show upside down (the panel went in the other way up)

displayio.release_displays()
g1, b1, g2, b2 = board.MTX_G1, board.MTX_B1, board.MTX_G2, board.MTX_B2
if SWAP_GB:
  g1, b1, g2, b2 = b1, g1, b2, g2
matrix = rgbmatrix.RGBMatrix(
  width=W, height=H, bit_depth=4,
  rgb_pins=[board.MTX_R1, g1, b1, board.MTX_R2, g2, b2],
  addr_pins=[board.MTX_ADDRA, board.MTX_ADDRB, board.MTX_ADDRC, board.MTX_ADDRD],
  clock_pin=board.MTX_CLK, latch_pin=board.MTX_LAT, output_enable_pin=board.MTX_OE)
display = framebufferio.FramebufferDisplay(matrix, rotation=ROTATION, auto_refresh=False)

bitmap = displayio.Bitmap(W, H, 2)
palette = displayio.Palette(2)
palette[0] = 0x000000
group = displayio.Group()
group.append(displayio.TileGrid(bitmap, pixel_shader=palette))
display.root_group = group

face = Face(seed=int(time.monotonic() * 1000) & 0xFFFF)
print("eyes ready;", HELP)
last = None
while True:
  now = time.monotonic()
  if supervisor.runtime.serial_bytes_available:
    reply = face.command(sys.stdin.readline(), now)
    if reply:
      print(reply)
  face.update(now)
  runs = face.runs()
  colour = face.rgb(BRIGHTNESS)
  if (runs, colour) != last:
    bitmap.fill(0)
    for y, x0, x1 in runs:
      bitmaptools.fill_region(bitmap, x0, y, x1 + 1, y + 1, 1)
    palette[1] = colour
    display.refresh()
    last = (runs, colour)
  time.sleep(0.01)
