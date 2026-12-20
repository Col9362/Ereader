"""
Fully 3D-printed (resin) synchronized 360-degree hinge for the foldable e-reader,
laid out like the Microsoft Surface Duo hinge.

Each end of the spine has a small gearbox the same shape as the spine
(flush, nothing sticks out). Inside it is a 4-gear train:

    shaft gear A -> idler 1 -> idler 2 -> shaft gear B

Three meshes make the two halves turn in opposite directions by the same
amount, so they always fold evenly: closed (screens together) -> flat
(wide mode) -> folded back (one-screen mode). The gearbox is also the link
that holds the two pivot axes exactly T apart, so both folds lie flat.

Parts per gearbox (2 gearboxes per device):
    leaf x2 (identical; the second one is turned over), idler x2 (identical),
    gearbox shell top + bottom (glue together around the gears).
No pins, screws or metal: every axle is printed.

Coordinates: pivot A on the X axis, pivot B at y = T. Leaf A's body goes
toward -Y; screen side is +Z. The gearbox is at x = 0..GB_LEN (outer end of the spine).
FOLD: +90 = closed, 0 = flat, -90 = folded back.

Run:  python hinge.py     -> checks clearances, writes STLs to ./stl
Needs: pip install manifold3d trimesh numpy
"""
import math
import os

import numpy as np
import trimesh
from manifold3d import CrossSection, Manifold

# ---------------------------------------------------------------- parameters
T = 7.0              # thickness of ONE device half (mm) = pivot spacing
CLEAR = 0.4          # gap between the two halves (mm)
KNUCKLE_LEN = 20.0   # rounded spine edge per leaf, beyond the gearbox (mm)
TAB_LEN = 15.0       # how far the leaf reaches into the device half (mm)

# gear train: MODULE * (N_SHAFT + 2 * N_IDLER) must equal T
N_SHAFT = 10
N_IDLER = 9
PRESSURE_ANGLE = 25.0   # 25 deg tolerates low tooth counts better than 20
ADDENDUM = 0.9          # x module (slightly stubbed teeth)
DEDENDUM = 1.25         # x module
BACKLASH = 0.04         # total per mesh at the pitch circle (mm)
GEAR_W = 2.0            # gear face width (mm)

# gearbox
W_END = 1.0          # outer end wall (hides the axle ends)
W_IN = 1.2           # inner wall the leaf shafts pass through
W_SIDE = 0.5         # side wall around the gear cavity
AX_GAP = 0.2         # axial running gap
FIT = 0.06           # radial running clearance for printed axles in bores
R_SHAFT = 0.85       # leaf shaft through the inner wall
R_STUB = 0.5         # short axles into the end wall
R_IDLE_AXLE = 0.42   # idler axles
STUB_DEPTH = 0.6     # how deep axles sit in the end wall
SEG = 96

# ------------------------------------------------------------------- derived
MODULE = T / (N_SHAFT + 2 * N_IDLER)
R_S = MODULE * N_SHAFT / 2            # shaft gear pitch radius
R_I = MODULE * N_IDLER / 2            # idler pitch radius
Y_IDLERS = (R_S + R_I, T - R_S - R_I)
R_K = (T - CLEAR) / 2                 # spine radius (knuckles and gearbox)
BODY_T = T - CLEAR

CAV0 = W_END
CAV1 = CAV0 + GEAR_W + 2 * AX_GAP
GB_LEN = CAV1 + W_IN
G0, G1 = CAV0 + AX_GAP, CAV0 + AX_GAP + GEAR_W   # gear faces
K0 = GB_LEN + AX_GAP                              # knuckle starts
K1 = K0 + KNUCKLE_LEN

# Gear timing. With leaf B being leaf A turned over, the train meshes at every
# fold angle when the shaft gear has a tooth at a quarter pitch.
PHASE_SHAFT = 90.0 / N_SHAFT
P_S, P_I = 360.0 / N_SHAFT, 360.0 / N_IDLER
PHASE_I1 = ((0.25 + N_IDLER / 2) * P_I) % P_I
PHASE_I2 = 0.25 * P_I
RATIO = N_SHAFT / N_IDLER


def prism_x(cs: CrossSection, x0: float, length: float) -> Manifold:
    """Extrude a 2D section along +X. 2D coords are (u, v) = (-z, y)."""
    return cs.extrude(length).rotate((0, 90, 0)).translate((x0, 0, 0))


def yz(y, z):
    return (-z, y)


def cyl_x(r, x0, x1, y=0.0):
    return Manifold.cylinder(x1 - x0, r, circular_segments=SEG) \
        .rotate((0, 90, 0)).translate((x0, y, 0))


def spine_outline(r):
    c = CrossSection.circle(r, SEG)
    return (c + c.translate(yz(T, 0))).hull()


def gear_section(n_teeth: int, phase_deg: float) -> CrossSection:
    """Involute spur gear; a tooth is centred at phase_deg (from +Y toward +Z)."""
    return CrossSection([[yz(y, z) for y, z in gear_points(n_teeth, phase_deg)]])


def gear_points(n_teeth: int, phase_deg: float):
    """Closed gear outline as (y, z) points, counter-clockwise."""
    m = MODULE
    rp = m * n_teeth / 2
    rb = rp * math.cos(math.radians(PRESSURE_ANGLE))
    ra, rr = rp + ADDENDUM * m, rp - DEDENDUM * m

    def inv(r):
        a = math.acos(min(1.0, rb / r))
        return math.tan(a) - a

    psi = math.pi / (2 * n_teeth) - (BACKLASH / 2) / (2 * rp)
    half = lambda r: psi + inv(rp) - inv(max(r, rb))
    if half(ra) <= 0:
        raise ValueError("teeth come to a point: lower ADDENDUM or BACKLASH")
    r0 = max(rb, rr)
    flank = np.linspace(r0, ra, 10)
    pts = []
    for k in range(n_teeth):
        c = math.radians(phase_deg) + k * 2 * math.pi / n_teeth
        ring = [(rr, c - half(r0))] + [(r, c - half(r)) for r in flank]
        ring += [(ra, a) for a in np.linspace(c - half(ra), c + half(ra), 4)[1:-1]]
        ring += [(r, c + half(r)) for r in flank[::-1]] + [(rr, c + half(r0))]
        pts += [(r * math.cos(a), r * math.sin(a)) for r, a in ring]
    return pts


def leaf() -> Manifold:
    part = cyl_x(R_K, K0, K1)
    part += Manifold.cube((K1, TAB_LEN, BODY_T)).translate((0, -TAB_LEN, -BODY_T / 2))
    # the gearbox swings through everything with y > -R_K next to it
    relief = R_K + AX_GAP + CLEAR / 2
    part -= Manifold.cube((K0 + 1, relief + R_K + 1, BODY_T + 2)) \
        .translate((-1, -relief, -BODY_T / 2 - 1))
    part += cyl_x(R_SHAFT, G1 - 0.01, K0 + 0.01)                  # shaft through inner wall
    part += prism_x(gear_section(N_SHAFT, PHASE_SHAFT), G0, GEAR_W)
    part += cyl_x(R_STUB, CAV0 - STUB_DEPTH + 0.1, G0 + 0.01)    # stub into end wall
    return part


def idler() -> Manifold:
    """Idler gear with its axles, centred on the X axis, tooth at 0 deg."""
    part = prism_x(gear_section(N_IDLER, 0.0), G0, GEAR_W)
    part += cyl_x(R_IDLE_AXLE, CAV0 - STUB_DEPTH + 0.1, G0 + 0.01)
    part += cyl_x(R_IDLE_AXLE, G1 - 0.01, CAV1 + STUB_DEPTH - 0.1)
    return part


def gearbox() -> Manifold:
    box = prism_x(spine_outline(R_K), 0, GB_LEN)
    box -= prism_x(spine_outline(R_K - W_SIDE), CAV0, CAV1 - CAV0)
    for y in (0.0, T):
        box -= cyl_x(R_SHAFT + FIT, CAV1 - 0.01, GB_LEN + 0.01, y)
        box -= cyl_x(R_STUB + FIT, CAV0 - STUB_DEPTH, CAV0 + 0.01, y)
    for y in Y_IDLERS:
        box -= cyl_x(R_IDLE_AXLE + FIT, CAV0 - STUB_DEPTH, CAV0 + 0.01, y)
        box -= cyl_x(R_IDLE_AXLE + FIT, CAV1 - 0.01, CAV1 + STUB_DEPTH, y)
    return box


LEAF = leaf()
IDLER = idler()
GEARBOX = gearbox()
_half = Manifold.cube((GB_LEN + 2, T + 2 * R_K + 2, R_K + 1)).translate((-1, -R_K - 1, 0))
SHELL_TOP = GEARBOX ^ _half
SHELL_BOTTOM = GEARBOX ^ _half.mirror((0, 0, 1))


def parts_at(fold):
    """Every moving part placed for a given fold angle (the gearbox stays put)."""
    return {
        "leaf A": LEAF.rotate((-fold, 0, 0)),
        "leaf B": LEAF.rotate((180, 0, 0)).rotate((fold, 0, 0)).translate((0, T, 0)),
        "idler 1": IDLER.rotate((PHASE_I1 + fold * RATIO, 0, 0)).translate((0, Y_IDLERS[0], 0)),
        "idler 2": IDLER.rotate((PHASE_I2 - fold * RATIO, 0, 0)).translate((0, Y_IDLERS[1], 0)),
        "gearbox": GEARBOX,
    }


def assembly(fold):
    out = Manifold()
    for p in parts_at(fold).values():
        out += p
    return out


def check_clearance(step=0.5):
    worst = (0.0, None)
    for fold in np.arange(-90.0, 90.0 + 1e-9, step):
        p = parts_at(fold)
        names = list(p)
        for i in range(len(names)):
            for j in range(i + 1, len(names)):
                v = (p[names[i]] ^ p[names[j]]).volume()
                if v > worst[0]:
                    worst = (v, f"{names[i]} vs {names[j]} at {fold:.1f} deg")
    return worst


def save_stl(m: Manifold, path):
    mesh = m.to_mesh()
    trimesh.Trimesh(mesh.vert_properties[:, :3], mesh.tri_verts).export(path)


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "stl")
    os.makedirs(out, exist_ok=True)

    print(f"module {MODULE:.3f} mm | shaft gear {N_SHAFT}T, OD {2 * R_S + 2 * ADDENDUM * MODULE:.2f} mm"
          f" | idler {N_IDLER}T, OD {2 * R_I + 2 * ADDENDUM * MODULE:.2f} mm | gearbox {GB_LEN:.1f} mm long")
    vol, where = check_clearance()
    if vol < 1e-3:
        print("clearance OK: no collisions from closed to folded back")
    else:
        print(f"WARNING: parts overlap by {vol:.4f} mm^3 ({where})")

    save_stl(LEAF, os.path.join(out, "leaf_x4.stl"))
    save_stl(IDLER, os.path.join(out, "idler_x4.stl"))
    save_stl(SHELL_TOP, os.path.join(out, "gearbox_top_x2.stl"))
    save_stl(SHELL_BOTTOM, os.path.join(out, "gearbox_bottom_x2.stl"))
    for f, name in [(90, "closed"), (0, "flat"), (-90, "folded_back")]:
        save_stl(assembly(f), os.path.join(out, f"assembly_{name}.stl"))
    print(f"STLs written to {out}")
