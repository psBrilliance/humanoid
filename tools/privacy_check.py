#!/usr/bin/env python3
"""Fail if personal info would be published: scans every file git would push (tracked + new, not ignored).

Two lists:
  - built in (safe to publish): e-mail addresses, private keys, password assignments, MAC addresses, home-LAN IPs;
  - yours, in private/patterns.txt (never committed): names, network names, anything else personal. One regex per
    line, case-insensitive, # for comments.
It also checks the e-mail git would stamp on new commits. Exit 0 = clean. Run: python3 tools/privacy_check.py
(./check runs it too).

  --push <rev-list args>   check commits about to be pushed instead: every added line, each author/committer e-mail
                           and message (tools/git-hooks/pre-push runs this). History counts: a line removed later is
                           still published if an earlier commit added it.
"""

import re
import subprocess
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
BUILT_IN = {
  "e-mail address": r"[\w.+-]+@[\w-]+\.[\w.-]*[a-z]{2,}",
  "private key": r"-----BEGIN [A-Z ]*PRIVATE KEY-----",
  "password": r"(password|passwd|psk|secret)\s*[:=]\s*['\"]?[^\s'\"$]{4,}",
  "MAC address": r"\b[0-9a-f]{2}(:[0-9a-f]{2}){5}\b",
  "home-LAN IP": r"\b(192\.168|10\.\d{1,3})\.\d{1,3}\.\d{1,3}\b",
}
ALLOWED = [  # (file glob, pattern of the allowed text)
  ("*", r"noreply@anthropic\.com|[\w.+-]+@users\.noreply\.github\.com|@example\.(com|org)"),
  ("*", r"git@github\.com"),
  ("*", r"192\.168\.55\.1\b"),  # the Jetson's USB device-mode address (NVIDIA's default, not ours)
  ("jetson/setup/ch341/ch341.c", r".*"),  # the Linux driver's own copyright lines
  ("*.lock", r".*"),
  ("robot-lab/prints/tests.py", r"passwd"),
]
SKIP_SUFFIX = {".png", ".jpg", ".jpeg", ".pdf", ".stl", ".step", ".stp", ".onnx", ".pt", ".npz", ".3mf", ".sqlite3"}


def files() -> list[Path]:
  out = subprocess.run(["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"], cwd=REPO,
                       capture_output=True, text=True, check=True).stdout
  return [REPO / f for f in out.split("\0") if f and (REPO / f).is_file() and (REPO / f).suffix.lower() not in SKIP_SUFFIX]


def private_patterns() -> dict[str, str]:
  f = REPO / "private" / "patterns.txt"
  if not f.exists():
    print("note: no private/patterns.txt, checking the built-in list only")
    return {}
  lines = [l.strip() for l in f.read_text().splitlines()]
  return {f"private pattern {i + 1}": l for i, l in enumerate(lines) if l and not l.startswith("#")}


def allowed(rel: str, text: str) -> bool:
  from fnmatch import fnmatch

  return any(fnmatch(rel, g) and re.fullmatch(p, text, re.I) for g, p in ALLOWED)


def scan(rel: str, n, line: str, checks: dict, hits: list, where: str = "") -> None:
  """rel: the file's path (what ALLOWED matches); where: how to name it in the report (default: rel)."""
  for name, rx in checks.items():
    for m in rx.finditer(line):
      if not allowed(rel, m.group(0)):
        hits.append(f"{where or rel}:{n}: {name}: ...{line[max(0, m.start() - 30):m.end() + 30].strip()}...")


def check_push(revs: list[str], checks: dict) -> int:
  """Scan the commits `git rev-list <revs>` names: their messages, e-mails and every line they add."""
  shas = subprocess.run(["git", "rev-list", *revs], cwd=REPO, capture_output=True, text=True, check=True).stdout.split()
  hits: list[str] = []
  for sha in shas:
    meta = subprocess.run(["git", "show", "-s", "--format=%ae%n%ce%n%B", sha], cwd=REPO, capture_output=True,
                          text=True, check=True).stdout
    author, committer, *message = meta.split("\n")
    for who, email in (("author", author), ("committer", committer)):
      if not re.search(r"users\.noreply\.github\.com$|noreply@anthropic\.com$", email):
        hits.append(f"{sha[:8]}: {who} e-mail {email!r} would be published")
    for n, line in enumerate(message, 1):
      scan(f"{sha[:8]} message", n, line, checks, hits)
    diff = subprocess.run(["git", "show", "--format=", "--no-color", "--unified=0", "--root", sha], cwd=REPO,
                          capture_output=True, text=True, errors="replace", check=True).stdout
    rel = "?"
    for line in diff.splitlines():
      if line.startswith("+++ "):
        rel = line[6:] if line.startswith("+++ b/") else line[4:]
      elif line.startswith("+") and not rel.startswith("private/") and Path(rel).suffix.lower() not in SKIP_SUFFIX:
        scan(rel, "+", line[1:], checks, hits, where=f"{sha[:8]} {rel}")
  print("\n".join(hits) if hits else f"privacy check: clean ({len(shas)} commits to push)")
  return 1 if hits else 0


def main() -> int:
  checks = {k: re.compile(v, re.I) for k, v in {**BUILT_IN, **private_patterns()}.items()}
  if sys.argv[1:2] == ["--push"]:
    return check_push(sys.argv[2:], checks)
  hits = []
  for f in files():
    rel = f.relative_to(REPO).as_posix()
    if rel.startswith("private/"):
      continue
    try:
      text = f.read_text()
    except (UnicodeDecodeError, OSError):
      continue
    for n, line in enumerate(text.splitlines(), 1):
      scan(rel, n, line, checks, hits)
  email = subprocess.run(["git", "config", "user.email"], cwd=REPO, capture_output=True, text=True).stdout.strip()
  if email and not re.search(r"users\.noreply\.github\.com$", email):
    hits.append(f"git config user.email is {email!r}: new commits would publish it (use your GitHub no-reply address)")
  print("\n".join(hits) if hits else f"privacy check: clean ({len(files())} files)")
  return 1 if hits else 0


if __name__ == "__main__":
  sys.exit(main())
