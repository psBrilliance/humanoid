"""Download RobStride's official RS01 STEP model into cad/vendor/robstride/.

Usage:  ./cad/run python -m humanoid_cad.fetch

The file is third-party data: it lives in its own directory (gitignored) and is
only ever parsed as geometry. Its SHA-256 is pinned below so a silently changed
upstream file is caught instead of quietly shifting every part.
"""

import hashlib
import sys
import urllib.request
from pathlib import Path

CAD_DIR = Path(__file__).resolve().parents[2]  # cad
VENDOR = CAD_DIR / "vendor" / "robstride"
STEP_NAME = "RS01-20261030.stp"
STEP_PATH = VENDOR / STEP_NAME
URL = (
  "https://raw.githubusercontent.com/RobStride/Product_Information/main/"
  "Product%20Literature/CAN2.0/RS01/RS01-20261030.stp"
)
EXPECTED_BYTES = 1_410_942
# Pinned 2026-11-20 from the first download (size matched the published 1,410,942 bytes).
EXPECTED_SHA256 = "9b3f3f2a70a231f55297a55672acf713aaaa3f15d7c7d436af8989b9a0f6cb05"


def sha256(path: Path) -> str:
  h = hashlib.sha256()
  with open(path, "rb") as f:
    for chunk in iter(lambda: f.read(1 << 20), b""):
      h.update(chunk)
  return h.hexdigest()


def ensure_step() -> Path:
  """Return the local STEP path, downloading it first if needed."""
  if not STEP_PATH.exists():
    VENDOR.mkdir(parents=True, exist_ok=True)
    tmp = STEP_PATH.with_suffix(".part")
    req = urllib.request.Request(URL, headers={"User-Agent": "humanoid-cad/0.1"})
    with urllib.request.urlopen(req, timeout=60) as r, open(tmp, "wb") as out:
      out.write(r.read())
    tmp.rename(STEP_PATH)
  size = STEP_PATH.stat().st_size
  if size != EXPECTED_BYTES:
    raise RuntimeError(f"{STEP_PATH} is {size} bytes, expected {EXPECTED_BYTES}; delete it and re-fetch")
  digest = sha256(STEP_PATH)
  if EXPECTED_SHA256 is not None and digest != EXPECTED_SHA256:
    raise RuntimeError(f"{STEP_PATH} sha256 {digest} != pinned {EXPECTED_SHA256}")
  return STEP_PATH


def main() -> int:
  path = ensure_step()
  print(f"{path}  {path.stat().st_size} bytes  sha256 {sha256(path)}")
  if EXPECTED_SHA256 is None:
    print("NOTE: pin this sha256 in fetch.py (EXPECTED_SHA256)")
  return 0


if __name__ == "__main__":
  sys.exit(main())
