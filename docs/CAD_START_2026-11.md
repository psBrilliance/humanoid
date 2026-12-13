# The first CAD notes (2026-11-20 to 11-23): test pieces, buy list, measurements, the motor module

> Kept as history. The current CAD guide is `cad/README.md`; what to print now is in `prints/`.


Parts are written as code (CadQuery, on the OpenCASCADE geometry engine), generated from RobStride's official RS01 3D model plus caliper measurements, and **automatically checked against the real motor**. Each part must:
- be a single valid solid;
- fit the 300 mm bed;
- not overlap the motor;
- keep its designed clearance;
- use bolt patterns that match RobStride's model to within 0.05 mm.

You slice the STL files as usual (Orca or Creality Print); nothing here makes G-code.

```
./cad/run python -m humanoid_cad.fetch                    # download + verify RobStride's RS01 model (once)
./cad/run build test-pieces    # build test pieces -> prints/test-pieces/ (STL, STEP, preview PNG, report.md)
./cad/run build knee-test        # L4 knee fit test -> prints/test-rigs/knee-test/ (+ L4_knee_assembly.png)
./cad/run test -q                                       # all checks as tests
```
`./cad/run` runs in its own environment (`cad/`), separate from the simulator's.

## Print now: test pieces (`prints/test-pieces/`)
Cheap prints that check the motor fit and your printer's real hole sizes before any big part. About 100 g of PLA in total. Record the results in `FITLOG.md`.

| File | What it checks | Material | What "good" looks like |
|---|---|---|---|
| `C1_tolerance_coupon.stl` | Your printer's hole sizes: screw clearance holes, heat-set insert holes, 608 bearing bore, centring posts. Its outside edges check the printer's overall scale. | PLA | Note the best size in each row. The board should measure about **120.0 × 92.0 mm**. Measured 2026-11-20: 119.55 × 91.75 (0.3% small, normal PLA shrink, no correction). |
| `C2_rear_ring_PLA.stl` | The motor's back face: 6 M3 holes, 3 screw-head pockets, connector notch | PLA | Lies flat on the back face with the big notch at the connector and the heads in their pockets. The holes line up; once you have screws, they start by hand. |
| `C2_rear_ring_ABS.stl` | Same ring in ABS, built 0.5% oversize to cancel ABS shrink | ABS (lid closed) | Fits as well as the PLA ring. If it doesn't, the ABS shrink setting needs adjusting before the ABS motor stand is printed. |
| `C3_front_ring_43.2/43.4/43.6.stl` | The motor's front face: centring spigot fit + 9 M3 holes | PLA | Pick the **tightest ring that seats flat without rocking**. It sets the spigot size for all future brackets. |
| `C4_output_disc.stl` | The spinning output flange: 6 M4 holes, 3 dowel holes, centring bump | PLA | The bump drops into the output's centre hole with no play, and the 6 holes line up. |

Suggested settings: 0.2 mm layers, 3–4 walls, 30–40% infill. Use the same settings you'll use for real parts.

## Buy (core ~$50–80)
- **Socket-head screw assortment, M2.5 / M3 / M4.** Must include **M3 × 10, 12, 14** (motor stand), **M4 × 16 ×8** (lever arm), M4 × 10/12 (inserts, joining strips), M2.5 × 6 (Pi). Plus washers, nuts and nylocs.
- **Brass heat-set insert kit** with soldering-iron tips: M2.5, M3, M4 (roughly 8 / 10 / 40 for the rig).
- **For the hook scale:** 3 × M6 × 30–40 bolts with nuts and washers, 1 × M6 hook-and-eye turnbuckle, a small carabiner or D-shackle.
- **Kitchen scale (0.1 g):** weigh printed parts so the simulator gets real masses.
- **Safety:** inline blade fuse holder + 10 A fuse for the 24 V lead, a switched power strip, wire ferrules for the PSU screw terminals.
- *Optional:* 3 × Ø4 × 10 dowel pins. *Later (leg test):* 608-2RS bearings ×10, 6808-2RS ×2.

## Measure (calipers) → enter in `src/humanoid_cad/measured.py`
- **Motor:**
  - overall length (40.5 or 41.5?);
  - **how far an M3 screw turns in by hand from the back face** (once you have screws);
  - M4 depth in the output;
  - the XT30 plug: body width and how far the plug + cable stick out.
- **Power supply:**
  - L × W × H;
  - which faces have vents and the fan, and the fan airflow direction;
  - terminal block position;
  - mounting holes (face, distances from edges, thread);
  - how deep a screw can go without touching the insides.
- **USB-CAN adapter:** outline; mounting holes; USB and terminal positions.
- **Pi:** bare board or in a case?
- **Hook scale:** length hook-to-hook under light tension.
- **Mains cord:** outer diameter.
- **Printer:** confirm the nozzle is hardened (only needed later, for PA6-CF).

## Ready: motor module (`./cad/run build motor-module` → `prints/test-rigs/motor-module/`)
| File | Part | Material | Print |
|---|---|---|---|
| `S1_motor_seat` | Motor seat. The motor lies flat, output up. 5 × M3 × 12 from below into the motor's rear holes (the 6th, beside the connector, is skipped). 4 × M4 to the tile. | **ABS** | Flange down, lid closed. The STL is pre-scaled +0.5%: **turn off slicer shrink compensation**. |
| `A1_lever_arm` | Lever arm. 6 × M4 × 16 + washers into the output. Hook holes at 50/100/150 mm. | PETG | Screw side down, 6 walls, 40% gyroid |
| `A2_scale_anchor` | Scale anchor with the hook hole at arm height. 2 × M4 through the ±10 mm slots. | PETG | On its side (as exported) |
| `A3_stop_post` ×2 + `A3_stop_pad` ×2 | Safety stops plus TPU sleeves | PETG + TPU | Upright |
| `T1_motor_tile` | 286 mm base. M4 inserts: 4 for the seat, 2 per stop, 2 per anchor position (install only the pair you use). | PLA | **Deck face down**, brim |
| `K3_joining_strip` ×4, `K3_tpu_foot` ×12, `K3_cable_clip` ×10 | Tile joints, rubber feet, cable clips | PETG / TPU | — |

**Assembly check** (all parts placed on the tile, arm swept through its range): no collisions. The arm swings freely from −8° to +29°. A stop catches it at −9° (the direction it would fly if the scale line broke under load) and at +30°.

**Torque test on this tile:** hook the scale to the arm's **150 mm hole**. **Torque (N·m) = reading (kg) × 9.81 × 0.150**, so 17 N·m reads about 11.6 kg. The anchor fits a hook-to-hook chain (hook scale + shackle + turnbuckle) of about **94–174 mm**. Measure your scale first; if it's longer, the anchor positions need moving.

**For first power-up you only need** the motor seat (clamp it to the bench), plus the power-module guard and strain relief below.

## Still to design (needs your caliper numbers)
- **Power module:** PSU corner clamps (confirm the PSU's L × W × H), the **mains terminal guard** and **cord strain relief** (need the terminal block position and the cord diameter).
- **Control module:** Pi standoffs (dimensions known) and the USB-CAN adapter cradle (needs the adapter's outline).
