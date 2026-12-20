"""
Export the hinge as STEP files (true B-rep solids) for Onshape.

Uses the same parameters and gear profiles as hinge.py, so run hinge.py
first to check clearances, then this to export.

Run:  python hinge_step.py   -> writes ./step/*.step
Needs: pip install cadquery manifold3d trimesh numpy
"""
import os

import cadquery as cq

import hinge as h

X_AXIS = ((0, 0, 0), (1, 0, 0))


def yz_plane(x0):
    # local x = global Y, local y = global Z, extrudes toward +X
    return cq.Workplane("YZ", origin=(x0, 0, 0))


def cyl(r, x0, x1, y=0.0):
    return yz_plane(x0).center(y, 0).circle(r).extrude(x1 - x0)


def stadium(r, x0, x1):
    return yz_plane(x0).center(h.T / 2, 0).slot2D(h.T + 2 * r, 2 * r).extrude(x1 - x0)


def gear(n_teeth, phase_deg, x0, width):
    return yz_plane(x0).polyline(h.gear_points(n_teeth, phase_deg)).close().extrude(width)


def box(x0, y0, z0, dx, dy, dz):
    return cq.Workplane("XY").box(dx, dy, dz, centered=False).translate((x0, y0, z0))


def leaf():
    part = cyl(h.R_K, h.K0, h.K1)
    part = part.union(box(0, -h.TAB_LEN, -h.BODY_T / 2, h.K1, h.TAB_LEN, h.BODY_T))
    relief = h.R_K + h.AX_GAP + h.CLEAR / 2
    part = part.cut(box(-1, -relief, -h.BODY_T / 2 - 1, h.K0 + 1, relief + h.R_K + 1, h.BODY_T + 2))
    part = part.union(cyl(h.R_SHAFT, h.G1 - 0.01, h.K0 + 0.01))
    part = part.union(gear(h.N_SHAFT, h.PHASE_SHAFT, h.G0, h.GEAR_W))
    part = part.union(cyl(h.R_STUB, h.CAV0 - h.STUB_DEPTH + 0.1, h.G0 + 0.01))
    return part


def idler():
    part = gear(h.N_IDLER, 0.0, h.G0, h.GEAR_W)
    part = part.union(cyl(h.R_IDLE_AXLE, h.CAV0 - h.STUB_DEPTH + 0.1, h.G0 + 0.01))
    part = part.union(cyl(h.R_IDLE_AXLE, h.G1 - 0.01, h.CAV1 + h.STUB_DEPTH - 0.1))
    return part


def gearbox():
    b = stadium(h.R_K, 0, h.GB_LEN).cut(stadium(h.R_K - h.W_SIDE, h.CAV0, h.CAV1))
    for y in (0.0, h.T):
        b = b.cut(cyl(h.R_SHAFT + h.FIT, h.CAV1 - 0.01, h.GB_LEN + 0.01, y))
        b = b.cut(cyl(h.R_STUB + h.FIT, h.CAV0 - h.STUB_DEPTH, h.CAV0 + 0.01, y))
    for y in h.Y_IDLERS:
        b = b.cut(cyl(h.R_IDLE_AXLE + h.FIT, h.CAV0 - h.STUB_DEPTH, h.CAV0 + 0.01, y))
        b = b.cut(cyl(h.R_IDLE_AXLE + h.FIT, h.CAV1 - 0.01, h.CAV1 + h.STUB_DEPTH, y))
    return b


def build():
    lf, idl, gb = leaf(), idler(), gearbox()
    span = h.T + 2 * h.R_K + 2
    top = gb.intersect(box(-1, -h.R_K - 1, 0, h.GB_LEN + 2, span, h.R_K + 1))
    bottom = gb.intersect(box(-1, -h.R_K - 1, -h.R_K - 1, h.GB_LEN + 2, span, h.R_K + 1))
    return {"leaf": lf, "idler": idl, "gearbox_top": top, "gearbox_bottom": bottom}


def assembly(parts, fold=0.0):
    """One gearbox cartridge, posed at the given fold angle (0 = flat)."""
    s = lambda name: parts[name].val()
    asm = cq.Assembly(name="hinge_cartridge")
    asm.add(s("leaf").rotate(*X_AXIS, -fold), name="leaf_A", color=cq.Color(0.30, 0.47, 0.66))
    asm.add(s("leaf").rotate(*X_AXIS, 180).rotate(*X_AXIS, fold).translate((0, h.T, 0)),
            name="leaf_B", color=cq.Color(0.96, 0.52, 0.09))
    asm.add(s("idler").rotate(*X_AXIS, h.PHASE_I1 + fold * h.RATIO).translate((0, h.Y_IDLERS[0], 0)),
            name="idler_1", color=cq.Color(0.33, 0.64, 0.29))
    asm.add(s("idler").rotate(*X_AXIS, h.PHASE_I2 - fold * h.RATIO).translate((0, h.Y_IDLERS[1], 0)),
            name="idler_2", color=cq.Color(0.33, 0.64, 0.29))
    asm.add(s("gearbox_top"), name="gearbox_top", color=cq.Color(0.33, 0.33, 0.33))
    asm.add(s("gearbox_bottom"), name="gearbox_bottom", color=cq.Color(0.45, 0.45, 0.45))
    return asm


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    out = os.path.join(here, "step")
    os.makedirs(out, exist_ok=True)

    parts = build()
    names = {"leaf": "leaf_x4", "idler": "idler_x4",
             "gearbox_top": "gearbox_top_x2", "gearbox_bottom": "gearbox_bottom_x2"}
    for key, fname in names.items():
        cq.exporters.export(parts[key], os.path.join(out, f"{fname}.step"))
    assembly(parts, 0.0).export(os.path.join(out, "assembly_flat.step"))
    print(f"STEP files written to {out}")
