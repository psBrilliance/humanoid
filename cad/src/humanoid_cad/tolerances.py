"""FDM fit allowances for the K1 Max (mm).

Starting values only. Print the C1 tolerance coupon, record which sizes fit in
FITLOG.md, and update these numbers -- every part is rebuilt from them.
"""

# Clearance holes for screws (a free fit; FDM holes print ~0.1-0.2 undersize).
CLEAR = {"M2.5": 2.9, "M3": 3.4, "M4": 4.5, "M5": 5.5, "M6": 6.4}
# Socket-head cap screws (ISO 4762): head dia / height, and counterbore dia.
HEAD = {"M2.5": (4.5, 2.5), "M3": (5.5, 3.0), "M4": (7.0, 4.0)}
COUNTERBORE = {"M2.5": 5.2, "M3": 6.3, "M4": 7.8}
# Brass heat-set inserts: hole dia and insert length (typical "short" knurled
# inserts, e.g. Ruthex / CNC Kitchen standard). M4 5.6 confirmed on C1 2026-11-24
# (5.5 also holds, 5.7 too big); M2.5/M3 still unconfirmed.
INSERT_HOLE = {"M2.5": 3.6, "M3": 4.0, "M4": 5.6, "M5": 6.4}
INSERT_LEN = {"M2.5": 4.0, "M3": 5.7, "M4": 8.1, "M5": 10.0}
# M5 (2026-12-05): the builder has 10 and 12 mm long M5 inserts; hole 6.4 is the usual size, NOT yet tested on his inserts.
# Bearing pockets (press fit), for ABS parts (pre-scaled +0.5%). 608: the knee's L4d printed at 22.0
# takes a 608 with a firm two-thumb press and holds it (the builder 2026-11-29): the fit we want.
# PLA is tighter: C1's 22.1 had to be tapped in, so a PLA pocket needs ~22.2+ (untested).
BEARING_BORE = {"608": 22.0}
# PETG (2026-12-01: leg D's ankle + foot cheeks D4/D6/D7 stay PETG, the ABS is nearly used up). No PETG press-fit
# data yet; PETG holes come out small like PLA's (22.1 had to be tapped in), so 22.25 is the estimate for a firm
# thumb press. D20 (a strip with 22.15 / 22.25 / 22.35 pockets) checks it; put the winner here and rebuild.
# D20 result (the builder, 2026-12-03): 22.15 snaps in snug, 22.25 holds but not snug, 22.35 falls out. D4/D6/D7 were already
# printed at 22.25: check a 608 in them before reprinting.
BEARING_BORE_PETG = {"608": 22.15}

SLIDE = 0.3  # added to a diameter for a sliding fit (part over a post / spigot)
CENTRE = 0.2  # added to a diameter for a snug centring fit (bore over the RS01 spigot)
PIN_LOCATE = 0.1  # dowel / centring-boss radial play
BED_CHAMFER = 0.4  # chamfer on bed-side mating edges (fights elephant's foot)

DENSITY = {"PLA": 1.24, "PETG": 1.27, "ABS": 1.04, "TPU": 1.21, "PA6-CF": 1.17}  # g/cm^3
# Printed parts come out smaller than drawn; to_print scales each part up by
# (1 + SHRINK) so it cools to size. Keep the slicer's own shrinkage at 100%.
# PLA: measured 2026-11-20 on the C1 board (drawn 120.0 x 92.0, printed
# 119.55 x 91.75, about 0.3% small). Left uncorrected: normal PLA shrink, and
# the motor-fit coupons were printed at this scale, so their fit results
# already include it. ABS: 0.5%, confirmed 2026-11-22 on the S1 seat's
# solid flange (file 110.55, printed 110.0).
# PA6-CF (Fibernon, C5 plate 2026-12-05): file 90.27 x 70.21 (pre-scaled 0.3%), printed 90.2 x 70.3, wall 14.1:
# no measurable shrink (the carbon fibre holds it), so no correction. Its holes / nuts / inserts fit at the
# sizes above: CLEAR M4 4.5 and M5 5.5, M5 nut pocket 8.3 AF, M4 insert 5.6 (FITLOG.md).
SHRINK = {"PLA": 0.0, "PETG": 0.0, "ABS": 0.005, "TPU": 0.0, "PA6-CF": 0.0}
