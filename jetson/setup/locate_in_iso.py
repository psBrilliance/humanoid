"""Find where a file's bytes and its md5sum.txt entry sit inside an ISO (for build_custom_iso.sh).

  python3 jetson/setup/locate_in_iso.py <iso> <extracted file>

Prints SQ_OFFSET (start of the file's bytes, must be 2048-aligned and unique) and MD5_OFFSET (start of the
file's 32-char md5 in md5sum.txt). Reads the ISO in 64 MiB chunks with overlap, so it works over /mnt/f.
"""
import hashlib
import sys

iso, path = sys.argv[1], sys.argv[2]
data = open(path, "rb").read()
head = data[:65536]
md5 = hashlib.md5(data).hexdigest().encode()
CH, OV = 64 << 20, 65536
hits, md5_hits = [], []
with open(iso, "rb") as f:
  pos, prev = 0, b""
  while True:
    buf = f.read(CH)
    if not buf:
      break
    win = prev + buf
    base = pos - len(prev)
    for needle, out in ((head, hits), (md5, md5_hits)):
      i = win.find(needle)
      while i != -1:
        if base + i not in out:
          out.append(base + i)
        i = win.find(needle, i + 1)
    prev = win[-OV:]
    pos += len(buf)
  for o in hits:
    f.seek(o)
    print(f"candidate {o}: aligned={o % 2048 == 0} full_match={f.read(len(data)) == data}")
print(f"md5 {md5.decode()} at {md5_hits}")
if len(hits) == 1 and len(md5_hits) == 1:
  print(f"SQ_OFFSET={hits[0]} MD5_OFFSET={md5_hits[0]}")
