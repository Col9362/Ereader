# Synced 360° hinge (Surface Duo style, resin printed)

The two 7 mm halves close (screens together), open flat like a book, and fold all the way around for one-screen mode.
Both halves always move evenly, and nothing sticks out past the 6.6 mm spine.

![end views](preview_endview.png)

Each end of the spine has a gearbox the same shape as the spine, holding a 4-gear train like the Surface Duo's hinge:
**shaft gear A → idler → idler → shaft gear B**. The gearbox is also the link that keeps the two pivots 7 mm apart, which is what lets both folds lie flat.
The two halves stop against each other exactly at closed and at folded back. Everything is printed: no pins, screws or metal.

## STEP files for Onshape (`step/`)
| File | What it is |
|---|---|
| `leaf_x4.step` | leaf with shaft gear, one solid |
| `idler_x4.step` | idler with axles |
| `gearbox_top_x2.step` / `gearbox_bottom_x2.step` | the two gearbox shells |
| `assembly_flat.step` | one complete gearbox cartridge in the flat position, 6 named, colored parts |

All in millimeters. In Onshape, use **Import** (or drag the file into a document). Import `assembly_flat.step` as an Assembly, and the single parts into a Part Studio.
These are real solids, not meshes, so you can sketch on faces and add features, e.g. merge the leaf into your case Part Studio.
The gear teeth are made of many small flat faces that follow the involute profile.

Coordinates: the pivot of half A is the X axis, half B's pivot is at Y = 7, screens face +Z, and the gearbox is at the outer end (X = 0 to 4.6).

## Regenerate after changing parameters
```
pip install manifold3d trimesh numpy cadquery
python hinge.py        # checks clearances over the full fold range, writes STLs
python hinge_step.py   # writes the STEP files
```
Edit the parameters at the top of `hinge.py`. Both scripts use them. Every `hinge.py` run sweeps the full fold range in 0.5° steps and warns if any parts collide.
If you change `T`, keep `MODULE * (N_SHAFT + 2 * N_IDLER) = T`. The script works out the module for you.

## Parts per device (two gearboxes, one at each end of the spine)
| File | Qty | Notes |
|---|---|---|
| `stl/leaf_x4.stl` | 4 | the same part for both halves; turn it over for half B. Has the shaft gear printed on. |
| `stl/idler_x4.stl` | 4 | 9-tooth idler with printed axles |
| `stl/gearbox_top_x2.stl` | 2 | |
| `stl/gearbox_bottom_x2.stl` | 2 | |

`assembly_*.stl` files are for checking fit only. Don't print them.

## Gear specs
Module 0.25, 25° pressure angle, shaft gear 10T (2.95 mm OD), idler 9T (2.70 mm OD), 2 mm face width, 0.04 mm backlash.

## Printing (resin)
- Use a tough/ABS-like resin rather than standard resin. Standard resin is brittle, and these teeth are about 0.4 mm.
- Print the gears and leaves with the gear axis vertical, so the tooth profile is in the XY plane where the printer is most accurate.
- Print a tolerance test first. If the gears bind, raise `BACKLASH` (try 0.06–0.08) and `FIT`. If they're sloppy, lower them.

## Assembly
1. Lay both leaves flat, side by side, with half B turned over. Lay them in the bottom gearbox shell so the leaf shafts sit in the half-bores.
2. Drop in the two idlers. Turn them until the teeth mesh with both halves flat. If one tooth is off, the halves won't both reach flat together.
3. Glue on the top shell with a thin line of resin, then UV cure it, or use CA glue. Keep glue away from the bores and teeth.

## Integrating into the case
The leaf's 15 mm tab stands in for the edge of each device half. Glue it into the case, or merge the leaf shape into the case CAD so the rounded knuckle *is* the case edge. The spine edge must stay a radius-3.3 mm round centered on the pivot.

## Notes
- There's no built-in friction yet, so the halves may not hold an angle. Tighter `FIT` on the leaf shafts adds some drag.
- The two 24-pin FPCs and the Hall sensor wires cross between the halves in the middle of the spine, between the two gearboxes. Leave a gap there and give the flex a loose loop.
