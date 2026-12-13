# License

This project is free for **personal, hobby, educational and research use. No commercial use.**
It uses two licenses, one for code and one for designs and content:

| What | License |
|---|---|
| **Code**: every program and script (`*.py`, `*.sh`, `*.ino`, `*.h`, `*.cpp`, the `run` and `check` launchers, Robot Lab's code and templates) | [PolyForm Noncommercial 1.0.0](LICENSES/PolyForm-Noncommercial-1.0.0.md) |
| **Designs and content**: the parts the CAD code makes (STL, STEP, preview pictures in `prints/`), the guides and docs (`*.md`), pictures and photos, calibration sheets, slicer presets, trained walking policies | [CC BY-NC-SA 4.0](LICENSES/CC-BY-NC-SA-4.0.txt) (Attribution-NonCommercial-ShareAlike) |

Required Notice: Copyright 2026 psBrilliance (https://github.com/psBrilliance)

In short: build it, learn from it, remix it and share your remixes, as long as you credit this project, don't
use it for anything commercial, and share remixed designs under CC BY-NC-SA 4.0 too. For commercial use, ask.

## Exceptions (other people's work, under their own licenses)

| What | License |
|---|---|
| `jetson/setup/ch341/` — the Linux CH341 USB-serial driver | GPL-2.0 (see the file's header) |
| `cad/src/humanoid_cad/bench/jetson_case.py` and the case it makes (`prints/electronics/X1_*`, `X2_*`): re-exports the open-source *Jetson Orin Nano Super Case* v3.1a (github.com/crussella0129/Jetson-Orin-Nano-Super-Case), which you download into `cad/vendor/jetson_case/` | GPL-3.0 (that design's license) |

**Not included, downloaded on your machine:** RobStride's RS01 3D model (`./cad/run python -m humanoid_cad.fetch`,
RobStride's terms) and the Jetson case model above. Libraries this project uses (mjlab, MuJoCo, PyTorch, CadQuery,
Django, ...) keep their own licenses.

## No warranty

Everything here is provided as is, without warranty of any kind (see both licenses). This is a hobby prototype
with strong motors: you build and run it at your own risk.
