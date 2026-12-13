# /// script
# requires-python = ">=3.10"
# dependencies = ["dissect.hypervisor"]
# ///
"""Turn a Rufus "save drive" VHDX into a raw .img that Rufus can write back in DD mode, then show its partitions.

  uv run jetson/setup/vhdx2raw.py /mnt/f/Jetson_64GB.vhdx /mnt/f/jetson-64gb-2026-12-04.img

(uv builds a throwaway env from the header above; nothing is added to the repo's environments.)
Reads the VHDX as one stream (dissect.hypervisor), writes every byte in 8 MiB chunks, prints progress,
then reads back the GPT (or MBR) of the new image: partition list + whether the backup GPT header is where
it should be. Copying to a BIGGER card leaves the backup header mid-card; fix that on the device afterwards.
"""
import struct
import sys
import time
import zlib

from dissect.hypervisor import vhdx

CHUNK = 8 << 20


def convert(src, dst):
  with open(src, "rb") as fh:
    disk = vhdx.VHDX(fh)
    size = disk.size
    print(f"virtual disk: {size} bytes ({size / 2**30:.2f} GiB)")
    disk.seek(0)
    t0 = last = time.time()
    done = 0
    with open(dst, "wb") as out:
      while done < size:
        buf = disk.read(min(CHUNK, size - done))
        if not buf:
          raise SystemExit(f"short read at {done}")
        out.write(buf)
        done += len(buf)
        if time.time() - last > 30 or done == size:
          last = time.time()
          rate = done / (last - t0) / 2**20
          print(f"  {done / 2**30:6.2f} / {size / 2**30:.2f} GiB  {rate:5.0f} MiB/s", flush=True)
  return size


def show(img, size):
  with open(img, "rb") as f:
    f.seek(0)
    mbr = f.read(512)
    f.seek(512)
    hdr = f.read(512)
    if hdr[:8] != b"EFI PART":
      print("no GPT: MBR partitions")
      for i in range(4):
        e = mbr[446 + 16 * i:462 + 16 * i]
        ptype, start, count = e[4], *struct.unpack("<II", e[8:16])
        if ptype:
          print(f"  p{i + 1} type 0x{ptype:02x} start {start} sectors {count} ({count * 512 / 2**30:.2f} GiB)")
      return
    hsize, = struct.unpack("<I", hdr[12:16])
    crc_stored, = struct.unpack("<I", hdr[16:20])
    crc_ok = zlib.crc32(hdr[:16] + b"\0\0\0\0" + hdr[20:hsize]) == crc_stored
    cur, backup, first, last = struct.unpack("<QQQQ", hdr[24:56])
    ent_lba, n_ent, ent_sz = struct.unpack("<QII", hdr[72:88])
    print(f"GPT header crc {'ok' if crc_ok else 'BAD'}; usable sectors {first}..{last}; backup header at LBA {backup}"
          f" (image ends at LBA {size // 512 - 1})")
    f.seek(ent_lba * 512)
    ents = f.read(n_ent * ent_sz)
    rows = []
    for i in range(n_ent):
      e = ents[i * ent_sz:(i + 1) * ent_sz]
      if e[:16] == b"\0" * 16:
        continue
      s, l = struct.unpack("<QQ", e[32:48])
      name = e[56:128].decode("utf-16-le").rstrip("\0")
      rows.append((s, i + 1, name, l - s + 1))
    for s, n, name, cnt in sorted(rows):
      print(f"  p{n:<3} {name:<20} start {s:>10}  {cnt * 512 / 2**20:10.1f} MiB")
    end = max(s + c for s, _, _, c in rows)
    print(f"last partition ends at LBA {end - 1}; free after it: {(last + 1 - end) * 512 / 2**20:.1f} MiB")
    f.seek(backup * 512)
    b = f.read(512)
    print(f"backup GPT header present at LBA {backup}: {b[:8] == b'EFI PART'}")


if __name__ == "__main__":
  if len(sys.argv) == 3:
    show(sys.argv[2], convert(sys.argv[1], sys.argv[2]))
  elif len(sys.argv) == 2 and sys.argv[1].endswith(".img"):
    import os
    show(sys.argv[1], os.path.getsize(sys.argv[1]))
  else:
    raise SystemExit(__doc__)
