# assembly/ — how to put it together

Step-by-step guides for each assembly, with pictures. Follow the guide with its parts' folder in `prints/` open: that
folder's README says what to print, and its pictures show each part on its own.

| Guide | Builds | Parts in |
|---|---|---|
| `HIP_ASSEMBLY.md` | the hip (yaw + roll + pitch motors) on its bench stand in the vise | `prints/hip/left`, `prints/test-rigs/hip-stand` |
| `LEGD_ASSEMBLY.md` | leg D: thigh, shin, push-rod ankle, foot, and how the wires run | `prints/leg/left` |
| `RIG2_ASSEMBLY.md` | the first thigh on the vise rig (two joints) | `prints/test-rigs/leg-rig`, `prints/test-rigs/knee-test` |
| `JETSON_CASE_ASSEMBLY.md` | the Jetson case | `prints/electronics` |
| `ROVER_ASSEMBLY.md` | the Layer 3 rover, first round on wall power: the decks, one wheel motor on the bench, the V1 fit check | `prints/rover`, `prints/electronics` |

| Folder | What |
|---|---|
| `pictures/` | hand-made pictures for the guides (a `.png` with the `.py` that draws it beside it). Redraw one with `./cad/run python assembly/pictures/<name>.py`. The build's own pictures (whole-hip and whole-leg views) are in `prints/hip/` and `prints/leg/` |
| `photos/` | The builder's photos of the real build, named `<date>_<what>_<n>.jpg` |

**How a guide is made:** the steps are written from the CAD (screw lengths, which face goes where, the order that
works) and checked against the builder's photos; when a step is unclear mid-build, a CAD picture turned to match the photo is
added here.

**Connects to:** the pictures are drawn from `cad/` (the same parts as the build); the parts lists are in `prints/`.
