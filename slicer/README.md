# slicer/ — printing (Creality Print 7.3, K1 Max)

What to print comes from `prints/`: each folder's README lists its parts with the material, the walls / infill /
supports for each, and the weight. Open the STL straight from the PC: `\\wsl.localhost\Ubuntu\home\<you>\humanoid\prints\...`
(Robot Lab's part page shows the exact path).

**Rules for every part:**
- **Size plates by grams** (the parts lists give each part's solid mass, an upper bound); don't chase slicer times.
- **Import as is: no scaling.** ABS parts are already 0.5% oversize to cancel ABS shrink, so keep the slicer's
  shrinkage at 100% (shrink compensation off). PLA, PETG, TPU and PA6-CF are written at true size.
- **Anything touching a motor is ABS** (lid closed); PETG elsewhere; TPU for pads and feet; PA6-CF for the cranks,
  yokes and heel posts (rules below).
- Each part's orientation, walls, infill and supports are in its line of the folder README (from the CAD's notes).

| Folder | What |
|---|---|
| `creality_print_7.3/` | backup of the custom presets (below) |
| `plates/` | The builder's saved plates (`.3mf`), e.g. `hips abs.3mf`; not in git, backed up |

# Slicer presets (Creality Print 7.3, K1 Max, Windows)

Copy of `%APPDATA%\Creality\Creality Print\7.3\user\default\` (filament + process), so an update can't lose them.
To restore: close Creality Print, copy `filament/` and `process/` back into that folder, start it again.
User presets only store what differs from the system preset they inherit; the system preset must be visible
(filament dropdown -> add/remove filaments: tick it) for its children to show up.

| Preset | Based on | Changes | Used for |
|---|---|---|---|
| Fibernon PA6-CF | Generic PA6-CF @Creality K1 Max 0.4 nozzle (290 C, Smooth PEI 50 C, flow 0.926) | max volumetric speed 12 -> 8, model fan min/max 30/80 -> 10/20 % | C4/C5 PA6-CF test pieces, cranks D15/D16, yokes D11, heel posts D10 |
| Poly PETG | Hyper PETG @Creality K1 Max 0.4 nozzle (250 C, bed 70 C, flow 0.97, retraction 1.5 mm) | max volumetric speed 23 -> 15 (18 until 2026-12-16, 12 for the two Jetson case halves, 15 from 2026-12-18), case fan on (60 % printing, 80 % after), model fan min/max 40/80 -> 20/60 % at layer time 30/10 s (Polymaker's numbers), price 15 | Polymaker PETG, SKU PB05001 (the high-speed one, 2026-12): the Layer 3 rover's parts. Dry at 60 C for 6 h if it strings or pops; glue stick on smooth PEI, let the plate cool before removing |
| Hot PETG | Generic PETG @Creality K1 Max 0.4 nozzle | nozzle 253 C, first-layer bed 80 C | the humanoid's PETG parts |
| PolyLite ABS | Generic ABS @Creality K1 Max 0.4 nozzle (260 C, bed 100 C, flow 0.95, 16 mm3/s) | model fan off (min/max 10/60 -> 0/0 %, overhang fan off); nozzle 260 C and bed 100/100 C written out so a Creality update can't move them; vendor Polymaker; data-sheet notes; filament start G-code adds `M106 P1 S38` (case fan to 15 %: the printer's start routine leaves it at 100 %, which the builder had been turning down by hand; P1 = the case/chamber fan, as the printer's web page sends it; 2026-12-20) | Polymaker PolyLite ABS grey, SKU PE01028 (from 2026-12-19): the humanoid's motor-touching ABS parts. Polymaker TDS V5.6: 245-265 C, bed 90-100 C, fan off, enclosure, PC or textured PEI (glue when needed), dry 70 C for 6 h. Before 2026-12-19 this spool ran on the HatchBox ABS preset at 230 C, 15 C under Polymaker's minimum (the hip plate and the first pelvis P1/P1R attempt) |

PA6-CF rules (2026-12-05): hardened 0.4 nozzle, glue stick on the plate, lid closed, spool dried, shrinkage left at 100 %
(the CAD files already carry the PA6-CF shrink). Walls / infill per part: C4, D15, D16, D11 = 5 walls, 100 %;
C5, D10 = 6 walls, 60 % gyroid. Measure test pieces the same day they print.

Filament snapping (2026-12-05, two failed PA6-CF starts): the filament breaks when the head is at the BACK-LEFT of the
plate, where the cable chain folds back on itself and drags the PTFE tube into a tight curl. Until the tube path is fixed:
place PA6-CF parts toward the FRONT-RIGHT of the plate, don't clip the tube to the cable chain, and snip off the stretch of
filament that sat in the tube before each print.
What worked (attempt 3, 2026-12-05): both snaps happened during the printer's pre-print calibration at the back-left. Start lid OFF, tube unclipped from the chain, parts at the front-right, fresh filament end,
and "Print Calibration" switched OFF in the Send-to-printer window (skips the full bed-leveling tour and the flow test lines;
the printer still cools the nozzle and taps the bed to set its height, then uses the saved bed map). Use the same for every
PA6-CF part so the test pieces match the real ones.
Lid back ON once the first layer was down, case fan (rear, carbon filter) at 30 %. Repeat exactly for the real parts.
