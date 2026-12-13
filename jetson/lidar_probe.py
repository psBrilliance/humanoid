"""Identify the 2D lidar on the Jetson's serial port (read + Slamtec/YDLIDAR info requests; stops the motor at the end).
Run on the Jetson: python3 lidar_probe.py [/dev/ttyUSB0]"""
import sys, time
import serial

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"


def listen(ser, secs):
  ser.reset_input_buffer()
  t0, buf = time.time(), b""
  while time.time() - t0 < secs:
    buf += ser.read(4096)
  return buf


for baud in (230400, 115200, 128000, 256000, 460800, 1000000):
  try:
    ser = serial.Serial(PORT, baud, timeout=0.05)
  except Exception as e:
    print("open failed:", e); sys.exit(1)
  ser.dtr = False  # Slamtec A1/A2 adapters: DTR low = motor on
  time.sleep(0.05)
  raw = listen(ser, 0.6)
  head = raw[:24].hex(" ")
  ld = raw.count(b"\x54\x2c")  # LDROBOT LD06/LD19 packet start
  yd = raw.count(b"\xaa\x55")  # YDLIDAR scan packet start
  print(f"{baud:>7}: streaming {len(raw)} bytes in 0.6 s (LD06-style 54 2C x{ld}, YDLIDAR AA 55 x{yd}) {head}")
  # Slamtec GET_INFO / GET_HEALTH
  for name, cmd in (("slamtec info", b"\xa5\x50"), ("slamtec health", b"\xa5\x52"), ("ydlidar info", b"\xa5\x90")):
    ser.write(b"\xa5\x25")  # STOP first (harmless if it isn't Slamtec)
    time.sleep(0.05)
    ser.reset_input_buffer()
    ser.write(cmd)
    time.sleep(0.25)
    r = ser.read(512)
    i = r.find(b"\xa5\x5a")
    if i >= 0:
      print(f"         {name}: {r[i:i + 40].hex(' ')}")
  ser.write(b"\xa5\x25")
  ser.dtr = True  # motor off (A1/A2)
  ser.close()
