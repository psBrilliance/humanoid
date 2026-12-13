"""Where things live in the repo (2026-12-12 layout: one folder per component, see the root README)."""

from pathlib import Path

REPO = Path(__file__).resolve().parents[3]  # cad/src/humanoid_cad/paths.py -> the repo
CAD = REPO / "cad"
PRINTS = REPO / "prints"  # generated: STL / STEP / PNG + parts lists, by body part (folders.py)
SIM_DATA = REPO / "sim" / "data"  # recorded sim data (ankle loads)
