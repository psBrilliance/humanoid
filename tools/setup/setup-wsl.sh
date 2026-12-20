#!/usr/bin/env bash
# The Linux half of the setup (tools/setup/README.md): run inside Ubuntu (WSL or a real Linux PC), from the cloned repo.
# setup-windows.ps1 calls it after installing WSL + Ubuntu and cloning; it is safe to run again at any time.
#
#   bash tools/setup/setup-wsl.sh              CAD environment + motor model + a test part + Claude Code
#   bash tools/setup/setup-wsl.sh --no-claude  the same without Claude Code
#
# What it touches: the system packages below (apt, with sudo), uv in ~/.local/bin, cad/.venv inside the repo,
# cad/vendor/ (RobStride's RS01 model, downloaded and checked against its pinned SHA-256), prints/showcase/,
# and Claude Code in ~/.local/bin. Nothing outside your home folder except the apt packages.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
CLAUDE=1
for a in "$@"; do
  case "$a" in
    --no-claude) CLAUDE=0 ;;
    -h|--help) sed -n 2,11p "${BASH_SOURCE[0]}"; exit 0 ;;
    *) echo "unknown option: $a" >&2; exit 2 ;;
  esac
done
step() { printf '\n\033[1;36m==> %s\033[0m\n' "$*"; }
export PATH="$HOME/.local/bin:$PATH"

# 1. System packages: git + curl, and the few libraries the CAD engine (OpenCASCADE, via CadQuery) links against.
PKGS=(git curl ca-certificates libgl1 libxrender1 libx11-6)
missing=()
for p in "${PKGS[@]}"; do dpkg -s "$p" >/dev/null 2>&1 || missing+=("$p"); done
if ((${#missing[@]})); then
  step "Installing system packages: ${missing[*]} (asks for your Linux password)"
  sudo apt-get update -q
  sudo DEBIAN_FRONTEND=noninteractive apt-get install -y -q "${missing[@]}"
else
  step "System packages: already there"
fi

# 2. uv: installs Python 3.12 and every Python package the CAD needs, into cad/.venv only.
if ! command -v uv >/dev/null; then
  step "Installing uv (Python manager) into ~/.local/bin"
  curl -LsSf https://astral.sh/uv/install.sh | sh
fi
step "uv $(uv --version | awk '{print $2}')"

# 3. The CAD environment (its own, on purpose: the simulator's environment pins torch/CUDA and is not set up here).
step "Setting up the CAD environment (cad/.venv: Python 3.12, CadQuery; the first time downloads a few hundred MB)"
(cd "$REPO/cad" && uv sync --frozen)

# 4. The motor's official 3D model: every motor-mounted part is checked against it.
step "Downloading RobStride's RS01 model (checked against its pinned SHA-256)"
"$REPO/cad/run" python -m humanoid_cad.fetch

# 5. A test part, built and checked end to end.
step "Test: building the showcase spacer (text -> part)"
"$REPO/cad/run" python -m humanoid_cad.showcase spacer

# 6. Claude Code, for making new parts from a description (optional).
if ((CLAUDE)); then
  if command -v claude >/dev/null; then
    step "Claude Code: already installed ($(claude --version 2>/dev/null | head -1))"
  else
    step "Installing Claude Code"
    curl -fsSL https://claude.ai/install.sh | bash
  fi
fi

win_path=""
if grep -qi microsoft /proc/version 2>/dev/null && [[ -n "${WSL_DISTRO_NAME:-}" ]]; then
  win_path="\\\\wsl.localhost\\${WSL_DISTRO_NAME}${REPO//\//\\}\\prints"
fi
cat <<EOF

Done. The repo is in $REPO.

  cd $REPO
  ./cad/run python -m humanoid_cad.showcase      the text -> part examples (cad/SHOWCASE.md)
  ./cad/run build leg                            the legs, left + right -> prints/leg/ (STL, STEP, pictures)
  ./cad/run build --list                         every target
EOF
((CLAUDE)) && echo "  claude                                         Claude Code (the first time it asks you to log in)"
[[ -n "$win_path" ]] && printf '\nThe parts, from Windows (paste into File Explorer): %s\n' "$win_path"
exit 0
