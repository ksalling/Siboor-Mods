"""Parametric CAD Generator for the Siboor Lineux Mod (Iteration 3 — Option A Flyover Architecture).

Implements the flyover architecture (dZ = +8.0 mm) with full 4-standoff fastener accounting:
1. `Variant_A_Separate_Carriage_Base_14mm` (dY = -14.0 mm, dZ = +8.0 mm):
   - Dedicated ABS-printable `carriage_base` with 100% flat front build-plate face (Y=146.10 mm).
   - Flat-backed `carriage` (Y=146.10 mm) with front counterbores and clearance holes for upper standoffs.
   - 100% flat-top `[a]_duct` (Z=52.82 mm) with hermetically sealed internal cylindrical sleeves
     at the lower standoffs (X=110.45, 142.95, Z=29.72 mm, Y=155.00 mm), front counterbores,
     straight-in hex driver access, and full preserved internal airflow area.
   - `duct_extension` fastener sleeves (screw axis Z=89.57 mm, bottom Z=86.82 mm) pass 100% ABOVE
     siboorCNC's top ears (Zmax=86.57 mm) with +0.25 mm air clearance, eliminating fastener collisions.
   - Stock 37.76 mm `5015_standoff_x2` preserved (exact 18 mm gap behind Nema 14 Stepper).
   - `siboor_cartographer_mount` calibrated for shifted nozzle height (Z=+7.12 mm).

2. `Variant_B_Integrated_Carriage_UltraCompact_8.5mm` (dY = -8.5 mm, dZ = +8.0 mm):
   - Ultra-compact depth tucking vertical airflow channel into siboorCNC's central pocket.
   - Integrated `carriage` with front counterbores and clearance holes for upper standoffs.
   - Flat-top `[a]_duct` (Z=52.82 mm) with standoff relief, sealed rear cap, and lower standoff through-bores.
   - `duct_extension` fastener sleeves pass 100% ABOVE siboorCNC's top ears at Z=89.57 mm.
   - Stock 37.76 mm `5015_standoff_x2` preserved (exact 18 mm gap behind Nema 14 Stepper).
   - `siboor_cartographer_mount` calibrated for shifted nozzle height.
"""

import json
import math
import os
import shutil
import time
from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common, BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeEdge,
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_MakeWire,
    BRepBuilderAPI_Transform,
)
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepOffsetAPI import BRepOffsetAPI_ThruSections
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCone,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
)
from OCP.BRepTools import BRepTools
from OCP.GC import GC_MakeArcOfCircle
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Compound, TopoDS_Shape, TopoDS_Wire
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_DocumentTool
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
import trimesh

CACHE_DIR = "cache/siboor_lineux"
OUTPUT_ROOT = "Siboor Lineux Mod"

# Coordinate alignment of siboorCNC.step into LineuxCarriage.step world frame:
SIBOOR_TO_LINEUX_VEC = (126.70, 169.26, -301.681)

# Coordinate alignment of Voron Chariot (chariot_assembly.step) into LineuxCarriage.step MGN12H frame:
CHARIOT_TO_LINEUX_VEC = (126.70, 222.01, 19.96)

# Variant offsets:
# Option A (Siboor CNC): dZ = +8.0 mm flyover cleanly elevates duct_extension above siboorCNC top ears (Zmax=86.57 mm).
VARIANT_A_DY = -14.0
VARIANT_A_DZ = 8.0

# Option B (Voron Chariot front_plate replacement): pulls toolhead 2.5 mm closer to MGN12H (dY=-11.5 mm)
# while stepping duct_extension over Chariot's Zmax=85.02 mm top block (dZ=+13.5 mm -> duct_extension Zmin=85.88 mm).
CHARIOT_DY = -11.5
CHARIOT_DZ = 13.5

# Option C (Universal 9 mm Voron Chariot front_plate + bolt-on Lineux carriage_base):
# Stays behind front_plate_lineux_9mm (Y=155.01..163.89), puts Cartographer coil 2.30 mm above Rapido HF nozzle.
CHARIOT_9MM_DY = -14.5
CHARIOT_9MM_DZ = 13.0

# Dedicated 9 mm Voron Chariot front plate coordinates for Lineux Hotswap (`front_plate_lineux_9mm`, Chariot world frame)
CHARIOT_FRONT_MATE_Y = -58.12
LINEUX_FP_Y_FRONT = -67.00
CHARIOT_MGN_CENTER_Z = 38.36
CHARIOT_BELT_CLIP_Z1 = 24.36
CHARIOT_BELT_CLIP_Z2 = 52.36
CHARIOT_BELT_CLIP_CLAMP_X = 22.05
CHARIOT_UPPER_FP_X = 6.50
CHARIOT_UPPER_FP_Z = 38.36
CHARIOT_LOWER_FP_X = 15.70
CHARIOT_LOWER_FP_Z = 15.06
LINEUX_FP_UPPER_X = 12.50
LINEUX_FP_UPPER_Z = 44.30
LINEUX_FP_LOWER_X = 5.25
LINEUX_FP_LOWER_Z = 24.09

VARIANT_B_DY = -8.5
VARIANT_B_DZ = 8.0

# Original STEP colors:
COLOR_PRIMARY = [0.251, 0.278, 0.329]  # Dark grey/slate (`carriage`, `carriage_base`, `duct_extension`, etc.)
COLOR_ACCENT = [0.996, 0.722, 0.0]     # Lineux amber/yellow (`[a]_duct`, `[a]_latch`, etc.)
COLOR_SIBOOR = [0.247, 0.247, 0.247]   # Siboor anodized CNC aluminum


def load_brep(path: str) -> TopoDS_Shape:
    sh = TopoDS_Shape()
    builder = BRep_Builder()
    BRepTools.Read_s(sh, path, builder)
    return sh


def save_brep(sh: TopoDS_Shape, path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    BRepTools.Write_s(sh, path)


def translate_shape(sh: TopoDS_Shape, dx: float, dy: float, dz: float) -> TopoDS_Shape:
    if abs(dx) < 1e-6 and abs(dy) < 1e-6 and abs(dz) < 1e-6:
        return sh
    trsf = gp_Trsf()
    trsf.SetTranslation(gp_Vec(dx, dy, dz))
    return BRepBuilderAPI_Transform(sh, trsf, True).Shape()


def make_box(x1: float, y1: float, z1: float, x2: float, y2: float, z2: float) -> TopoDS_Shape:
    return BRepPrimAPI_MakeBox(
        gp_Pnt(min(x1, x2), min(y1, y2), min(z1, z2)),
        gp_Pnt(max(x1, x2), max(y1, y2), max(z1, z2)),
    ).Shape()


def make_cyl_x(x1: float, x2: float, y: float, z: float, r: float) -> TopoDS_Shape:
    xmin, xmax = min(x1, x2), max(x1, x2)
    ax = gp_Ax2(gp_Pnt(xmin, y, z), gp_Dir(1, 0, 0))
    return BRepPrimAPI_MakeCylinder(ax, r, xmax - xmin).Shape()


def make_cyl_y(x: float, z: float, y1: float, y2: float, r: float) -> TopoDS_Shape:
    ymin, ymax = min(y1, y2), max(y1, y2)
    ax = gp_Ax2(gp_Pnt(x, ymin, z), gp_Dir(0, 1, 0))
    return BRepPrimAPI_MakeCylinder(ax, r, ymax - ymin).Shape()


def make_cyl_z(x: float, y: float, z1: float, z2: float, r: float) -> TopoDS_Shape:
    zmin, zmax = min(z1, z2), max(z1, z2)
    ax = gp_Ax2(gp_Pnt(x, y, zmin), gp_Dir(0, 0, 1))
    return BRepPrimAPI_MakeCylinder(ax, r, zmax - zmin).Shape()


def fuse_shapes(shapes: list[TopoDS_Shape]) -> TopoDS_Shape:
    res = shapes[0]
    for s in shapes[1:]:
        f = BRepAlgoAPI_Fuse(res, s)
        f.SetFuzzyValue(1e-3)
        f.Build()
        res = f.Shape()
    return res


def cut_shapes(base: TopoDS_Shape, cutters: list[TopoDS_Shape]) -> TopoDS_Shape:
    res = base
    for c in cutters:
        op = BRepAlgoAPI_Cut(res, c)
        op.SetFuzzyValue(1e-3)
        op.Build()
        res = op.Shape()
    return res


def count_solids(sh: TopoDS_Shape) -> int:
    exp = TopExp_Explorer(sh, TopAbs_SOLID)
    n = 0
    while exp.More():
        n += 1
        exp.Next()
    return n


def get_bbox(sh: TopoDS_Shape) -> list[float]:
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    b = Bnd_Box()
    BRepBndLib.Add_s(sh, b)
    xmin, ymin, zmin, xmax, ymax, zmax = b.Get()
    return [round(v, 3) for v in (xmin, ymin, zmin, xmax, ymax, zmax)]


def build_siboor_cartographer_mount(dz: float = 8.0) -> TopoDS_Shape:
    """Builds the direct Siboor CNC bottom-leg Cartographer mount calibrated for shifted nozzle height."""
    # Stock nozzle tip is at Z=-0.88 mm; shifted by dz=+8.0 mm -> Z=+7.12 mm.
    # Cartographer bottom face at Z = 1.524 + dz = 9.524 mm (~2.40 mm above shifted nozzle tip).
    # Mount bolts directly to siboorCNC's bottom M3 vertical holes at Z=14.52 mm (X=110.90, 142.50, Y=167.30).
    z_bot = 1.524 + dz
    z_top = 14.52
    body = make_box(107.40, 163.80, z_bot, 146.00, 170.80, z_top)

    pcb_relief = make_box(115.00, 163.00, z_bot - 0.5, 138.40, 171.50, z_bot + 2.00)
    hole_l = make_cyl_z(110.90, 167.30, z_bot - 1.0, z_top + 1.0, 1.65)
    hole_r = make_cyl_z(142.50, 167.30, z_bot - 1.0, z_top + 1.0, 1.65)
    cb_l   = make_cyl_z(110.90, 167.30, z_bot - 1.0, z_bot + 2.50, 3.10)
    cb_r   = make_cyl_z(142.50, 167.30, z_bot - 1.0, z_bot + 2.50, 3.10)
    return cut_shapes(body, [pcb_relief, hole_l, hole_r, cb_l, cb_r])


def _tilted_trsf_led(theta_deg: float = -40.0) -> gp_Trsf:
    """Returns rotation mapping local (x, u, v) pocket coordinates into shifted led_mount world coordinates."""
    trsf = gp_Trsf()
    trsf.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), math.radians(theta_deg))
    return trsf


def _make_prism_xv_u(pts_xv: list[tuple[float, float]], u1: float, u2: float) -> TopoDS_Shape:
    """Extrudes a closed (x, v) polygon in local +u over [u1, u2] inside the tilted LED pocket frame."""
    poly = BRepBuilderAPI_MakePolygon()
    for x, v in pts_xv:
        poly.Add(gp_Pnt(x, u1, v))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, u2 - u1, 0.0)).Shape()


def _make_prism_xy_z(pts_xy: list[tuple[float, float]], z1: float, z2: float) -> TopoDS_Shape:
    """Extrudes a closed (x, y) polygon along +Z over [z1, z2]."""
    poly = BRepBuilderAPI_MakePolygon()
    for x, y in pts_xy:
        poly.Add(gp_Pnt(x, y, z1))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, 0.0, z2 - z1)).Shape()


def _make_prism_xz_y(pts_xz: list[tuple[float, float]], y1: float, y2: float) -> TopoDS_Shape:
    """Extrudes a closed (x, z) polygon along +Y over [y1, y2]."""
    poly = BRepBuilderAPI_MakePolygon()
    for x, z in pts_xz:
        poly.Add(gp_Pnt(x, y1, z))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, y2 - y1, 0.0)).Shape()


def _make_prism_yz_x(pts_yz: list[tuple[float, float]], x1: float, x2: float) -> TopoDS_Shape:
    """Extrudes a closed (y, z) polygon along +X over [x1, x2]."""
    poly = BRepBuilderAPI_MakePolygon()
    for y, z in pts_yz:
        poly.Add(gp_Pnt(x1, y, z))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(x2 - x1, 0.0, 0.0)).Shape()


def _make_hex_y(x: float, z: float, y1: float, y2: float, across_flats: float = 5.80) -> TopoDS_Shape:
    """Builds a regular captive-hex prism along +Y with flat faces oriented at 30/90/150 deg."""
    r_c = (0.5 * across_flats) / math.cos(math.radians(30.0))
    pts = [
        (x + r_c * math.cos(math.radians(a)), z + r_c * math.sin(math.radians(a)))
        for a in (0, 60, 120, 180, 240, 300)
    ]
    return _make_prism_xz_y(pts, y1, y2)


def _make_stadium_y(x: float, z1: float, z2: float, y1: float, y2: float, r: float) -> TopoDS_Shape:
    """Builds a vertically elongated stadium solid along +Y centered at X with arc centers (z1, z2)."""
    zmin, zmax = min(z1, z2), max(z1, z2)
    c1 = make_cyl_y(x, zmin, y1, y2, r)
    c2 = make_cyl_y(x, zmax, y1, y2, r)
    if zmax - zmin < 1e-4:
        return fuse_shapes([c1, c2])
    mid = make_box(x - r, y1, zmin, x + r, y2, zmax)
    return fuse_shapes([c1, c2, mid])


def _make_right_wire_raceway(
    x_attach: float,
    x_chan_in: float,
    x_chan_out: float,
    x_outer: float,
    y_front: float,
    y_rear: float,
    z_bot: float,
    z_top: float,
    tie_zs: tuple[float, ...],
    tab_zs: tuple[float, ...],
    y_floor_thick: float = 1.60,
    tie_h: float = 1.80,
    tie_bar_h: float = 1.10,
    tie_w: float = 3.40,
    tab_len: float = 4.50,
    tab_lip: float = 0.85,
) -> tuple[TopoDS_Shape, list[TopoDS_Shape], list[TopoDS_Shape]]:
    """Builds a support-free external +Y-facing right-side wire raceway with zip-tie loops and 45-deg snap tabs.

    Returns `(body_solid, cut_solids, post_cut_tab_solids)` so the raceway body fuses into `cbase_solid`,
    `cut_solids` (trough + zip-tie pass-throughs) cut cleanly in `cbase_cuts`, and `post_cut_tab_solids`
    fuse after cutting so the snap-in retention lips remain intact.
    """
    body = make_box(x_attach, y_front, z_bot, x_outer, y_rear, z_top)
    y_trough_bot = y_front + y_floor_thick + tie_h + tie_bar_h
    cuts: list[TopoDS_Shape] = [
        make_box(x_chan_in, y_trough_bot, z_bot - 0.50, x_chan_out, y_rear + 0.50, z_top + 0.50),
    ]
    for zt in tie_zs:
        z1 = zt - 0.5 * tie_w
        z2 = zt + 0.5 * tie_w
        cuts.append(
            make_box(
                x_chan_in,
                y_front + y_floor_thick,
                z1,
                x_outer + 0.50,
                y_front + y_floor_thick + tie_h,
                z2,
            )
        )
        cuts.append(
            make_box(
                x_chan_in,
                y_front + y_floor_thick,
                z1,
                x_chan_in + 1.40,
                y_trough_bot + 0.50,
                z2,
            )
        )
    tabs: list[TopoDS_Shape] = []
    for zt in tab_zs:
        z1 = zt - 0.5 * tab_len
        z2 = zt + 0.5 * tab_len
        y_ramp_bot = y_rear - 0.90 - tab_lip - 0.20
        tabs.append(
            _make_prism_xy_z(
                [
                    (x_outer, y_rear),
                    (x_chan_out - tab_lip, y_rear),
                    (x_chan_out - tab_lip, y_rear - 0.90),
                    (x_chan_out + 0.20, y_ramp_bot),
                    (x_outer, y_ramp_bot),
                ],
                z1,
                z2,
            )
        )
    return body, cuts, tabs


def build_led_mount(raw_ledm: TopoDS_Shape, dy: float, dz: float) -> TopoDS_Shape:
    """Modifies stock led_mount:
    - Shifts by (dy, dz) = (-14.0 mm, +8.0 mm).
    - Plugs old mounting holes at X=119.55, 133.85, Z=38.47 strictly within [148.05, 152.15].
    - Adds full-depth cylindrical standoff bosses at X=121.45, 131.95 mm, Z=39.05 mm (Y=148.10..155.50 mm)
      and cuts concentric M3 clearance holes (dia 3.4 mm).
    - Replaces fragile slotted flex fingers with a solid 360-deg reinforced hoop (R_out=7.30 mm, 2.15 mm
      wall) shaved flush to the flat Y=148.10 mm build-plate face, calibrated dia 10.30 mm seat for a
      10 mm round ~1.6 mm NeoPixel PCB, continuous 0.30 mm chamfered rear snap-retention lip (dia 9.70 mm
      throat), and rear-only 4.80 mm wire exit notch (v >= 120.80 mm).
    """
    ledm_sh = translate_shape(raw_ledm, 0, dy, dz)

    # Plug old holes strictly within the stock hole depth (Y=148.05..152.15, r=1.75 mm)
    plug_l = make_cyl_y(119.55, 30.469 + dz, 148.05, 152.15, 1.75)
    plug_r = make_cyl_y(133.85, 30.469 + dz, 148.05, 152.15, 1.75)
    ledm_plugged = fuse_shapes([ledm_sh, plug_l, plug_r])

    # Concentric full-depth standoff bosses (R=3.25 mm, Y=148.10..155.50 mm)
    standoff_l = make_cyl_y(121.45, 39.05, 148.10, 155.50, 3.25)
    standoff_r = make_cyl_y(131.95, 39.05, 148.10, 155.50, 3.25)

    # Outer solid 2.15 mm reinforcement hoop around NeoPixel cup in local -40 deg frame
    # Pre-trim to Y >= 148.15 mm before fusing so it avoids any coplanar pinch at the stock Y=148.10 face
    tr_to_world = _tilted_trsf_led(-40.0)
    collar_loc = make_cyl_z(126.70, 99.88, 117.93, 123.60, 7.30)
    collar_world = cut_shapes(
        BRepBuilderAPI_Transform(collar_loc, tr_to_world, True).Shape(),
        [make_box(110.0, 130.0, 10.0, 145.0, 148.15, 50.0)],
    )
    ledm_bossed = fuse_shapes([ledm_plugged, standoff_l, standoff_r, collar_world])

    # Relocated M3 mounting clearance holes at (121.45, 39.05) and (131.95, 39.05)
    cut_hl = make_cyl_y(121.45, 39.05, 145.0, 156.0, 1.70)
    cut_hr = make_cyl_y(131.95, 39.05, 145.0, 156.0, 1.70)

    # Calibrated dia 10.30 mm PCB seat + continuous 0.30 mm chamfered rear snap-retention lip + rear wire notch
    pocket_cuts_loc = [
        make_cyl_z(126.70, 99.88, 119.10, 120.85, 5.15),
        BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(126.70, 99.88, 120.85), gp_Dir(0, 0, 1)), 5.15, 4.85, 0.30
        ).Shape(),
        make_cyl_z(126.70, 99.88, 121.15, 121.55, 4.85),
        BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(126.70, 99.88, 121.55), gp_Dir(0, 0, 1)), 4.85, 5.75, 0.90
        ).Shape(),
        make_cyl_z(126.70, 99.88, 122.45, 125.50, 5.75),
        # Rear-top wire-exit relief notch ONLY (4.80 mm wide, v >= 120.80 mm, zero side slits)
        make_box(124.30, 91.50, 120.80, 129.10, 95.50, 125.50),
    ]
    pocket_cuts_world = [BRepBuilderAPI_Transform(c, tr_to_world, True).Shape() for c in pocket_cuts_loc]

    return cut_shapes(ledm_bossed, [cut_hl, cut_hr, *pocket_cuts_world])


def build_shifted_duct_extension(
    raw_dext: TopoDS_Shape,
    dy: float,
    dz: float,
    include_ear_notches: bool = True,
) -> TopoDS_Shape:
    """Shifts v37 stock duct_extension by (dy, dz).
    In Lineux v37, duct_extension is natively Z-aligned to Z=81.569 mm (matching 5015_adapter,
    carriage_base, and carriage):
    - Aligns fastener sleeve holes cleanly at Z=81.569+dz (100% concentric with 5015_adapter, carriage_base, carriage).
    - Aligns outer mold line of sleeve (R=3.50 mm) flush with 5015_adapter.
    - Preserves full 360-deg 0.80 mm printable sleeve wall at (111.98, 81.569+dz) while clearing motor rotation.
    - Adds a 1.70 mm forward sealing spigot lip (and Siboor CNC top-ear relief notches when include_ear_notches=True)."""
    front_y = 169.50 + dy
    dz_dext = dz  # v37 natively aligned
    dext_sh = translate_shape(raw_dext, 0, dy, dz_dext)

    # Forward sealing spigot lip (telescoping 1.70 mm forward into carriage_base receiving socket)
    spigot_outer = make_box(119.75, front_y - 1.70, 73.85 + dz, 133.65, front_y + 0.50, 79.55 + dz)
    spigot_inner = make_box(120.65, front_y - 2.50, 74.65 + dz, 132.75, front_y + 1.00, 78.75 + dz)
    spigot_ring = cut_shapes(spigot_outer, [spigot_inner])
    dext_fused = fuse_shapes([dext_sh, spigot_ring])

    # Standard M3 clearance through-holes (R=1.70 mm, dia 3.40 mm) for smooth print fit
    r_hole = 1.70
    r_sleeve = 2.50
    screw_l = make_cyl_y(111.98, 81.569 + dz, front_y - 5.0, front_y + 35.0, r_hole)
    screw_r = make_cyl_y(141.42, 81.569 + dz, front_y - 5.0, front_y + 35.0, r_hole)

    # Rotated NEMA 14 pancake motor body relief cut for backlash adjustment rotation (R=18.80 mm at rotated center)
    cut_dext_raw = make_cyl_y(122.760, 99.190 + dz, front_y - 3.0, front_y + 15.0, 18.80)
    box_dext_cradle = make_box(114.40, front_y - 4.0, 62.0 + dz, 150.0, front_y + 16.0, 122.0 + dz)
    cut_dext_cradle = BRepAlgoAPI_Common(cut_dext_raw, box_dext_cradle).Shape()

    box_dext_left = make_box(95.0, front_y - 4.0, 62.0 + dz, 114.40, front_y + 16.0, 122.0 + dz)
    cut_dext_left_raw = BRepAlgoAPI_Common(cut_dext_raw, box_dext_left).Shape()
    protect_dext_sleeve = make_cyl_y(111.98, 81.569 + dz, front_y - 5.0, front_y + 20.0, r_sleeve)
    cut_dext_left = cut_shapes(cut_dext_left_raw, [protect_dext_sleeve])

    cuts = [screw_l, screw_r, cut_dext_cradle, cut_dext_left]
    if include_ear_notches:
        # Relief notches on underside of fastener sleeves for Siboor CNC top ears (Zmax=86.57 mm)
        notch_l = make_box(103.00, 162.00, 85.00, 116.00, 170.50, 86.90)
        notch_r = make_box(137.00, 162.00, 85.00, 150.00, 170.50, 86.90)
        cuts.extend([notch_l, notch_r])

    return cut_shapes(dext_fused, cuts)


def build_modified_latch(raw_latch: TopoDS_Shape, dy: float, dz: float, r_hole: float = 1.65) -> TopoDS_Shape:
    """Modifies v37 [a]_latch to enlarge M3 dowel pin holes for smooth push-fit without cracking:
    - Top Axial Dowel Holes (Photo 1 & 2): Z in [114.16, 142.16] enlarged to R=1.65 mm (dia 3.30 mm)
      with a 0.45 mm x 45 deg lead-in chamfer cone at the top mouth (Z=142.16 mm).
    - Transverse Dowel / Pivot Holes (Photo 3): Y in [135.0, 156.0] at (135.98, 93.67) and (141.82, 117.03)
      enlarged to R=1.65 mm (dia 3.30 mm) matching v37's +0.152 mm HGX idler gear shift.
    - Bottom Axial Dowel Holes: Z in [78.19, 97.19] enlarged to R=1.65 mm (dia 3.30 mm)
      with a 0.45 mm x 45 deg lead-in chamfer cone at the bottom mouth (Z=78.19 mm).
    - Shifts by (dy, dz) = (-14.0 mm, +8.0 mm) into carriage assembly coordinates.
    """
    # 1. Top Axial Dowel Holes (Photo 1 & 2, len 28.0 mm):
    cyl_z1 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(137.723946, 139.049506, 114.158783), gp_Dir(0, 0, 1)), r_hole, 28.5).Shape()
    cyl_z2 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(137.723946, 151.949508, 114.158783), gp_Dir(0, 0, 1)), r_hole, 28.5).Shape()
    cone_z1 = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(137.723946, 139.049506, 141.658783), gp_Dir(0, 0, 1)), r_hole, r_hole + 0.45, 0.5).Shape()
    cone_z2 = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(137.723946, 151.949508, 141.658783), gp_Dir(0, 0, 1)), r_hole, r_hole + 0.45, 0.5).Shape()

    # 2. Transverse Holes (Photo 3, through Y — lower idler hole shifted to X=135.975946 in v37):
    cyl_y1 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(135.975946, 135.0, 93.671252), gp_Dir(0, 1, 0)), r_hole, 21.0).Shape()
    cyl_y2 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(141.823946, 135.0, 117.028693), gp_Dir(0, 1, 0)), r_hole, 21.0).Shape()

    # 3. Bottom Axial Dowel Holes (len 19.0 mm):
    cyl_z3 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(139.333566, 136.949506, 77.0), gp_Dir(0, 0, 1)), r_hole, 20.191612).Shape()
    cyl_z4 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(139.333566, 151.949508, 77.0), gp_Dir(0, 0, 1)), r_hole, 20.191612).Shape()
    cone_z3 = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(139.333566, 136.949506, 78.691612), gp_Dir(0, 0, -1)), r_hole, r_hole + 0.45, 0.5).Shape()
    cone_z4 = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(139.333566, 151.949508, 78.691612), gp_Dir(0, 0, -1)), r_hole, r_hole + 0.45, 0.5).Shape()

    cuts = [cyl_z1, cyl_z2, cone_z1, cone_z2, cyl_y1, cyl_y2, cyl_z3, cyl_z4, cone_z3, cone_z4]

    curr = raw_latch
    for c in cuts:
        curr = cut_shapes(curr, [c])

    trsf = gp_Trsf()
    trsf.SetTranslation(gp_Vec(0, dy, dz))
    return BRepBuilderAPI_Transform(curr, trsf, True).Shape()


def build_5015_standoff(
    raw_standoff: TopoDS_Shape,
    x_center: float,
    z_center: float,
    dy: float,
    dz: float,
    r_insert: float,
    depth_insert: float,
    r_screw: float = 1.70,
    depth_screw: float = 3.0,
) -> TopoDS_Shape:
    """Rebuilds 5015 fan standoff with calibrated heat-set insert pockets and pilot holes:
    - Plugs existing oversized voids (dia 4.75 mm) at front (Y=160.10) and rear (Y=197.856).
    - Shaves plug faces flush to Y=160.10 and Y=197.856.
    - Cuts new insert pocket (radius r_insert, depth depth_insert).
    - Cuts pilot / screw clearance bore (radius r_screw=1.70 mm, depth depth_screw=3.0 mm).
    - Cuts lead-in chamfer cone (0.4 mm x 45 deg) at entry face for easy insert alignment.
    - Translates by (dy, dz) into assembly coordinates.
    """
    # Plugs extend slightly past ends to ensure clean union
    plug_f = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x_center, 159.00, z_center), gp_Dir(0, 1, 0)), 2.60, 9.0).Shape()
    plug_r = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x_center, 189.50, z_center), gp_Dir(0, 1, 0)), 2.60, 9.5).Shape()
    plugged = BRepAlgoAPI_Fuse(raw_standoff, plug_f).Shape()
    plugged = BRepAlgoAPI_Fuse(plugged, plug_r).Shape()

    # Shave flush with original end planes Y=160.10 and Y=197.856
    shave_f = BRepPrimAPI_MakeBox(gp_Pnt(x_center - 10.0, 150.0, z_center - 10.0), gp_Pnt(x_center + 10.0, 160.10, z_center + 10.0)).Shape()
    shave_r = BRepPrimAPI_MakeBox(gp_Pnt(x_center - 10.0, 197.856, z_center - 10.0), gp_Pnt(x_center + 10.0, 205.0, z_center + 10.0)).Shape()
    solid_bar = BRepAlgoAPI_Cut(plugged, shave_f).Shape()
    solid_bar = BRepAlgoAPI_Cut(solid_bar, shave_r).Shape()

    # Front cuts (entry at Y=160.10 extending in +Y direction)
    cut_f_insert = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x_center, 159.90, z_center), gp_Dir(0, 1, 0)), r_insert, depth_insert + 0.20).Shape()
    cut_f_screw = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x_center, 160.10 + depth_insert - 0.05, z_center), gp_Dir(0, 1, 0)), r_screw, depth_screw + 0.05).Shape()
    cut_f_chamf = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x_center, 159.90, z_center), gp_Dir(0, 1, 0)), r_insert + 0.40, r_insert, 0.40).Shape()

    # Rear cuts (entry at Y=197.856 extending in -Y direction)
    cut_r_insert = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x_center, 198.056, z_center), gp_Dir(0, -1, 0)), r_insert, depth_insert + 0.20).Shape()
    cut_r_screw = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x_center, 197.856 - depth_insert + 0.05, z_center), gp_Dir(0, -1, 0)), r_screw, depth_screw + 0.05).Shape()
    cut_r_chamf = BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x_center, 198.056, z_center), gp_Dir(0, -1, 0)), r_insert + 0.40, r_insert, 0.40).Shape()

    cuts = [cut_f_insert, cut_f_screw, cut_f_chamf, cut_r_insert, cut_r_screw, cut_r_chamf]
    curr = solid_bar
    for c in cuts:
        curr = BRepAlgoAPI_Cut(curr, c).Shape()

    trsf = gp_Trsf()
    trsf.SetTranslation(gp_Vec(0, dy, dz))
    return BRepBuilderAPI_Transform(curr, trsf, True).Shape()


def make_rounded_rect_wire_plane(
    origin: gp_Pnt,
    u_dir: gp_Dir,
    v_dir: gp_Dir,
    half_u: float,
    half_v: float,
    r: float,
) -> TopoDS_Wire:
    """Builds a planar closed rounded-rectangle wire in local (origin, u_dir, v_dir) frame.

    Uses an invariant 8-edge CCW topology (4 lines + 4 quarter-circle arcs) so
    `BRepOffsetAPI_ThruSections` produces zero twist across all horizontal and tilted stations.
    """
    r_eff = min(r, half_u - 1e-3, half_v - 1e-3)
    au = half_u - r_eff
    av = half_v - r_eff
    ux, uy, uz = u_dir.X(), u_dir.Y(), u_dir.Z()
    vx, vy, vz = v_dir.X(), v_dir.Y(), v_dir.Z()
    ox, oy, oz = origin.X(), origin.Y(), origin.Z()

    def pt(u: float, v: float) -> gp_Pnt:
        return gp_Pnt(ox + u * ux + v * vx, oy + u * uy + v * vy, oz + u * uz + v * vz)

    s2 = math.sqrt(0.5) * r_eff
    p0 = pt(-au, -half_v)
    p1 = pt(+au, -half_v)
    m1 = pt(+au + s2, -av - s2)
    p2 = pt(+half_u, -av)
    p3 = pt(+half_u, +av)
    m2 = pt(+au + s2, +av + s2)
    p4 = pt(+au, +half_v)
    p5 = pt(-au, +half_v)
    m3 = pt(-au - s2, +av + s2)
    p6 = pt(-half_u, +av)
    p7 = pt(-half_u, -av)
    m4 = pt(-au - s2, -av - s2)

    edges = [
        BRepBuilderAPI_MakeEdge(p0, p1).Edge(),
        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p1, m1, p2).Value()).Edge(),
        BRepBuilderAPI_MakeEdge(p2, p3).Edge(),
        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p3, m2, p4).Value()).Edge(),
        BRepBuilderAPI_MakeEdge(p4, p5).Edge(),
        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p5, m3, p6).Value()).Edge(),
        BRepBuilderAPI_MakeEdge(p6, p7).Edge(),
        BRepBuilderAPI_MakeEdge(GC_MakeArcOfCircle(p7, m4, p0).Value()).Edge(),
    ]
    mw = BRepBuilderAPI_MakeWire()
    for e in edges:
        mw.Add(e)
    return mw.Wire()


def make_rounded_rect_wire_z(
    x1: float, x2: float, y1: float, y2: float, z: float, r: float
) -> TopoDS_Wire:
    """Horizontal Z-plane rounded-rectangle wire aligned with +X (u) and +Y (v)."""
    return make_rounded_rect_wire_plane(
        gp_Pnt(0.5 * (x1 + x2), 0.5 * (y1 + y2), z),
        gp_Dir(1, 0, 0),
        gp_Dir(0, 1, 0),
        0.5 * (x2 - x1),
        0.5 * (y2 - y1),
        r,
    )


def _loft_arm_side(
    is_right: bool,
    outer_z_stations: list[tuple[float, float, float, float, float, float]],
    inner_z_stations: list[tuple[float, float, float, float, float, float]],
    x_mid: float = 126.70,
) -> tuple[TopoDS_Shape, TopoDS_Shape]:
    """Lofts the outer arm solid and inner airflow channel for the left or right extended arm."""

    def xp(x1: float, x2: float) -> tuple[float, float]:
        if not is_right:
            return x1, x2
        return (2.0 * x_mid - x2, 2.0 * x_mid - x1)

    def tilt_dirs(deg_from_vert: float) -> tuple[gp_Dir, gp_Dir]:
        a = math.radians(deg_from_vert)
        sa, ca = math.sin(a), math.cos(a)
        if not is_right:
            return gp_Dir(sa, 0.0, ca), gp_Dir(ca, 0.0, -sa)
        # Keep -u as nozzle-side roof and u x v = -n_out (upstream) symmetrically on right arm
        return gp_Dir(sa, 0.0, -ca), gp_Dir(-ca, 0.0, -sa)

    v_dir = gp_Dir(0.0, 1.0, 0.0)

    outer_loft = BRepOffsetAPI_ThruSections(True, True, 1e-4)
    outer_loft.CheckCompatibility(True)
    for x1, x2, y1, y2, z, r in outer_z_stations:
        sx1, sx2 = xp(x1, x2)
        outer_loft.AddWire(make_rounded_rect_wire_z(sx1, sx2, y1, y2, z, r))

    inner_loft = BRepOffsetAPI_ThruSections(True, True, 1e-4)
    inner_loft.CheckCompatibility(True)
    for x1, x2, y1, y2, z, r in inner_z_stations:
        sx1, sx2 = xp(x1, x2)
        inner_loft.AddWire(make_rounded_rect_wire_z(sx1, sx2, y1, y2, z, r))

    # Intermediate 52-deg elbow turning station (keeps true 3D walls >= 1.20 mm, zero lip hook)
    u_mid, _ = tilt_dirs(52.0)
    omx = 111.55 if not is_right else 2.0 * x_mid - 111.55
    p_mid = gp_Pnt(omx, 128.75, 10.25)
    outer_loft.AddWire(make_rounded_rect_wire_plane(p_mid, u_mid, v_dir, 3.00, 4.95, 1.15))
    inner_loft.AddWire(make_rounded_rect_wire_plane(p_mid, u_mid, v_dir, 1.50, 3.25, 0.55))

    # Final 22.5-deg nozzle exit station centered cleanly on nozzle axis (X=126.70, Y=127.80 mm)
    u_ex, n_ex = tilt_dirs(22.5)
    oex = 112.90 if not is_right else 2.0 * x_mid - 112.90
    oz_ex = 9.05
    p_ex = gp_Pnt(oex, 127.80, oz_ex)
    p_ex_ext = gp_Pnt(
        oex + 3.0 * n_ex.X(),
        127.80 + 3.0 * n_ex.Y(),
        oz_ex + 3.0 * n_ex.Z(),
    )
    outer_loft.AddWire(make_rounded_rect_wire_plane(p_ex, u_ex, v_dir, 2.75, 4.80, 1.40))
    inner_loft.AddWire(make_rounded_rect_wire_plane(p_ex, u_ex, v_dir, 1.45, 3.50, 0.55))
    inner_loft.AddWire(make_rounded_rect_wire_plane(p_ex_ext, u_ex, v_dir, 1.45, 3.50, 0.55))

    outer_loft.Build()
    inner_loft.Build()
    return outer_loft.Shape(), inner_loft.Shape()


def build_extended_duct_variant_a(raw_aduct: TopoDS_Shape, dy: float, dz: float) -> TopoDS_Shape:
    """Rebuilds `[a]_duct` for Variant A with nozzle-aligned extended cooling arms.

    - Upper manifold (flat Z=52.82 mm top face, female spigot throat, side M3 tabs, and lower
      mounting tab with relocated holes at X=121.45/131.95, Z=39.05 mm) is 100% preserved
      above Z=35.00 mm so all upstream parts (`carriage_base`, `carriage`, `led_mount`) stay untouched.
    - Lower arms sweep forward at <= 44.5 deg slope to center both nozzle outlets on the toolhead nozzle
      axis (X=126.70, Y=127.80 mm; jet centerline intersects Z=3.49 mm below 4.86 mm nozzle tip),
      extending ~5.55 mm further forward than stock `[a]_duct`.
    - Maintains 100% support-free upside-down ABS printability, >= 1.20 mm true 3D wall thickness,
      and >= 3.0 mm clearance to the Rapido silicone sock / heater block.
    """
    aduct_sh = translate_shape(raw_aduct, 0, dy, dz)
    plug_al = make_cyl_y(119.55, 30.469 + dz, 146.10, 148.10, 1.75)
    plug_ar = make_cyl_y(133.85, 30.469 + dz, 146.10, 148.10, 1.75)
    aduct_plugged = fuse_shapes([aduct_sh, plug_al, plug_ar])

    cut_al = make_cyl_y(121.45, 39.05, 145.0, 149.0, 1.85)
    cut_ar = make_cyl_y(131.95, 39.05, 145.0, 149.0, 1.85)
    aduct_tabs = cut_shapes(aduct_plugged, [cut_al, cut_ar])

    # Remove stock cooling arms below Z=35.00 mm while keeping center mounting tab (Zmin=35.62 mm)
    cut_old_arms = make_box(95.0, 100.0, -20.0, 160.0, 170.0, 35.00)
    aduct_upper = cut_shapes(aduct_tabs, [cut_old_arms])

    def y1_fn(z: float) -> float:
        if z >= 35.0:
            return 145.92
        t = 35.0 - z
        s = 0.960  # 43.83 deg front overhang slope
        return 145.92 - s * (t * t / 2.0) if t < 1.0 else 145.92 - s * (t - 0.5)

    def y2_fn(z: float) -> float:
        if z >= 35.0:
            return 154.48
        t = 35.0 - z
        s = 0.900  # 41.99 deg rear trajectory
        return 154.48 - s * (t * t / 2.0) if t < 1.0 else 154.48 - s * (t - 0.5)

    z_pts = [34.0, 32.0, 29.0, 26.0, 23.0, 20.0, 16.5]
    outer_hw = {
        34.0: (103.90, 115.85),
        32.0: (103.85, 115.25),
        29.0: (103.80, 114.55),
        26.0: (103.80, 113.95),
        23.0: (103.85, 113.50),
        20.0: (103.95, 113.30),
        16.5: (104.85, 113.55),
    }
    inner_hw = {
        34.0: (105.18, 114.48),
        32.0: (105.15, 113.95),
        29.0: (105.10, 113.25),
        26.0: (105.10, 112.65),
        23.0: (105.15, 112.20),
        20.0: (105.30, 111.95),
        16.5: (106.45, 112.10),
    }

    # Inset top station at Z=35.80 tapering smoothly across Z=35.00 to Z=34.80 to eliminate coplanar seam slivers
    outer_z_stations = [
        (104.25, 115.87, 146.22, 154.23, 35.80, 1.50),
        (103.98, 116.08, 145.86, 154.42, 34.80, 1.75),
    ]
    for z in z_pts:
        ox1, ox2 = outer_hw[z]
        r_out = 1.75 if z >= 34.0 else (1.50 if z >= 29.0 else (1.15 if z >= 23.0 else (0.90 if z >= 20.0 else 0.45)))
        outer_z_stations.append((ox1, ox2, y1_fn(z), y2_fn(z), z, r_out))

    # Inner bore penetrates 1.20 mm into upper stock duct to open cleanly with zero internal membrane
    inner_z_stations = [
        (105.23, 114.84, 147.15, 153.25, 36.20, 0.50),
        (105.23, 114.84, 147.15, 153.25, 35.00, 0.50),
    ]
    for z in z_pts:
        ix1, ix2 = inner_hw[z]
        w_fr, w_rr = (1.68, 1.65) if z == 34.0 else (1.88, 1.80)
        inner_z_stations.append((ix1, ix2, y1_fn(z) + w_fr, y2_fn(z) - w_rr, z, 0.55))

    outer_l, inner_l = _loft_arm_side(False, outer_z_stations, inner_z_stations)
    outer_r, inner_r = _loft_arm_side(True, outer_z_stations, inner_z_stations)

    aduct_fused = fuse_shapes([aduct_upper, outer_l, outer_r])
    return cut_shapes(aduct_fused, [inner_l, inner_r])


def extend_carriage_front_bosses(
    carr_base: TopoDS_Shape,
    ext_lower: float = 0.038,
    ext_upper: float = 0.600,
    ext_guide: float = 0.0,
) -> TopoDS_Shape:
    """Calibrates carriage front mating bosses so `[a]_toolhead` sits parallel & centered on HGX gears.

    - Lower oval boss: extends Y=139.100 -> 139.062 mm (ext_lower=0.038 mm), plugs stock rear bores
      flush to Y=146.100 mm, cuts 5.10 mm deep front-loaded open magnet pockets (Y=139.062..144.162 mm,
      0.00 mm front wall, 1.938 mm solid backing wall), and adds centered dia 2.20 mm rear knockouts.
    - Upper circular boss: extends Y=136.600 -> 136.000 mm (ext_upper=0.600 mm, matching `[a]_toolhead`'s
      exact 3.062 mm step) with 0.40 mm x 45-deg front chamfer, advances its 5.10 mm deep front pocket
      to Y=136.000..141.100 mm, and restores the stock dia 2.00 mm rear knockout at (127.796, 116.893).
    - Upper M5 bushing guide boss: kept at stock Y=138.595 mm when ext_guide=0.0, or extended cleanly
      with its 3.10 mm deep dia 7.00 mm pocket and coaxial dia 5.00 mm rear through-bore when > 0.
    """
    y_lo_front = 139.100 - ext_lower
    lo_cyl_b = make_cyl_y(126.700, 70.685, y_lo_front, 139.600, 5.650)
    lo_cyl_t = make_cyl_y(126.700, 80.235, y_lo_front, 139.600, 5.650)
    lo_mid = make_box(121.050, y_lo_front, 70.685, 132.350, 139.600, 80.235)
    lo_plug_b = make_cyl_y(126.700, 70.685, 139.500, 146.100, 4.100)
    lo_plug_t = make_cyl_y(126.700, 80.235, 139.500, 146.100, 4.100)

    y_hi_front = 136.600 - ext_upper
    hi_body = make_cyl_y(126.700, 115.160, y_hi_front + 0.40, 138.000, 5.000)
    hi_chamf = BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(126.700, y_hi_front, 115.160), gp_Dir(0, 1, 0)),
        4.600,
        5.000,
        0.40,
    ).Shape()
    hi_plug = make_cyl_y(126.700, 115.160, 140.500, 141.800, 4.100)

    fuse_list = [carr_base, lo_cyl_b, lo_cyl_t, lo_mid, lo_plug_b, lo_plug_t, hi_body, hi_chamf, hi_plug]
    if ext_guide > 1e-6:
        y_gd_front = 138.595 - ext_guide
        gd_body = make_cyl_y(126.700, 123.710, y_gd_front + 0.40, 141.750, 5.000)
        gd_chamf = BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(126.700, y_gd_front, 123.710), gp_Dir(0, 1, 0)),
            4.600,
            5.000,
            0.40,
        ).Shape()
        fuse_list.extend([gd_body, gd_chamf])

    extended = fuse_shapes(fuse_list)

    cuts = [
        # Lower front-loaded 8x5 mm magnet pockets (5.10 mm deep: 139.062..144.162, 0.00 mm front wall)
        make_cyl_y(126.700, 70.685, 137.000, y_lo_front + 5.100, 4.050),
        make_cyl_y(126.700, 80.235, 137.000, y_lo_front + 5.100, 4.050),
        # Lower dia 2.20 mm rear knockout holes through solid backing wall
        make_cyl_y(126.700, 70.685, 143.500, 146.600, 1.100),
        make_cyl_y(126.700, 80.235, 143.500, 146.600, 1.100),
        # Lower oval boss top kinematic cap-nut relief
        make_cyl_y(126.700, 89.260, 136.500, 141.000, 3.500),
        # Upper front 8x5 mm magnet pocket shifted forward by ext_upper (5.10 mm deep: 136.00..141.10)
        make_cyl_y(126.700, 115.160, 134.500, 141.700 - ext_upper, 4.050),
        # Restored stock dia 2.00 mm rear knockout hole on upper circular magnet boss
        make_cyl_y(127.796, 116.893, 140.500, 146.600, 1.000),
        # Adjacent stock reliefs around upper boss
        make_cyl_y(134.574, 116.534, 134.500, 138.650, 3.200),
        make_cyl_y(122.371, 108.069, 134.500, 138.650, 3.500),
    ]
    if ext_guide > 1e-6:
        cuts.extend([
            make_cyl_y(126.700, 123.710, 136.500, 141.695 - ext_guide, 3.500),
            make_cyl_y(126.700, 123.710, 140.500, 146.600, 2.500),
        ])
    return cut_shapes(extended, cuts)


def refine_carriage_hardware_interfaces(
    carr: TopoDS_Shape,
    front_y: float,
    standoff_xs: tuple[float, float] = (111.200, 142.200),
    standoff_z: float = 73.019,
) -> TopoDS_Shape:
    """Refines all hardware seating, insert, bearing, and gear dowel interfaces on `carriage`.

    1. Plugs the 4 obsolete MGN12H rail holes, the 3 oversized acorn-nut insert bores, the stock
       upper guide bore (Z=123.71), and all 7 oversized dia 4.75 mm heat-set insert pockets cleanly
       flush to front_y (146.100 mm) or their stock pocket exit face.
    2. Converts the 3 lower acorn nut mounts ((117.095, 70.160), (136.305, 70.160), (126.700, 89.260))
       to 1.60 mm deep captive M3 hex sockets (5.80 mm across flats, Y=141.00..142.60 mm) backed by a
       1.70 mm solid clamp web (Y=142.60..144.30 mm, dia 3.30 mm bore) and 1.80 mm deep dia 6.20 mm
       rear counterbores (Y=144.30..146.10 mm) for sub-flush rear M3x8 BHCS/FHCS screws. Drops the
       ~3.0 mm acorn nut hex shoulder 0.54 mm below the Y=139.062 mm mating face so `[a]_toolhead`
       seats flat on `carriage`.
    3. Replaces the stock upper M5 bushing bore with a recessed dia 7.40 mm hex-shoulder relief
       (Y=138.595..140.200 mm) leading via a 0.45 mm x 45-deg funnel chamfer into a direct vertical
       Z-slotted dome guide (6.00 x 6.90 mm stadium, Z=123.260..124.160 mm) for zero Z-binding.
    4. Tightens all 7 non-acorn heat-set insert bores to dia 4.50 mm (R=2.250 mm, for 5.0 mm OD inserts)
       with 0.45 mm x 45-deg entry chamfers.
    5. Enlarges the HGX gear dowel bore to dia 3.18 mm (R=1.590 mm) + chamfer and both MR63/623
       bearing bores to dia 6.20 mm (R=3.100 mm).
    """
    plugs = [
        # 4 obsolete MGN12H rail holes
        make_cyl_y(116.700, 56.319, 141.000, front_y, 3.200),
        make_cyl_y(136.700, 56.319, 141.000, front_y, 3.200),
        make_cyl_y(116.700, 76.319, 141.000, front_y, 3.200),
        make_cyl_y(136.700, 76.319, 141.000, front_y, 3.200),
        # 3 lower acorn-nut insert bores
        make_cyl_y(117.095, 70.160, 141.000, front_y, 2.450),
        make_cyl_y(136.305, 70.160, 141.000, front_y, 2.450),
        make_cyl_y(126.700, 89.260, 141.000, front_y, 2.450),
        # Upper guide bore at (126.700, 123.710)
        make_cyl_y(126.700, 123.710, 138.595, front_y, 3.600),
        # 7 oversized non-acorn heat-set insert pockets
        make_cyl_y(107.189, 92.476, 141.500, front_y, 2.450),
        make_cyl_y(108.836, 128.246, 141.500, front_y, 2.450),
        make_cyl_y(134.574, 116.534, 139.500, 143.600, 2.450),
        make_cyl_y(141.420, 89.569, 140.500, front_y, 2.450),
        make_cyl_y(147.374, 131.758, 141.500, front_y, 2.450),
        make_cyl_y(147.374, 142.347, 141.500, front_y, 2.450),
        make_cyl_y(150.093, 116.534, 141.500, front_y, 2.450),
    ]
    carr_plugged = fuse_shapes([carr, *plugs])

    cuts = []
    # 1. Recessed captive-hex lower acorn nut seats + rear M3x8 BHCS/FHCS counterbores
    for ax, az in [(117.095, 70.160), (136.305, 70.160), (126.700, 89.260)]:
        cuts.append(_make_hex_y(ax, az, 140.500, 142.600, across_flats=5.80))
        cuts.append(make_cyl_y(ax, az, 142.000, front_y + 0.50, 1.650))
        cuts.append(make_cyl_y(ax, az, 144.300, front_y + 0.50, 3.100))

    # Preserve clean upper standoff counterbores & clearance holes
    for sx in standoff_xs:
        cuts.append(make_cyl_y(sx, standoff_z, 125.000, front_y + 2.000, 1.700))
        cuts.append(make_cyl_y(sx, standoff_z, 125.000, front_y - 3.000, 3.100))

    # 2. Recessed upper dome guide: dia 7.40 mm hex-shoulder relief + 0.45 mm funnel + Z-slotted stadium
    cuts.append(make_cyl_y(126.700, 123.710, 138.000, 140.200, 3.700))
    funnel_loft = BRepOffsetAPI_ThruSections(True, True, 1e-4)
    funnel_loft.CheckCompatibility(True)
    funnel_loft.AddWire(
        make_rounded_rect_wire_plane(
            gp_Pnt(126.700, 140.150, 123.710), gp_Dir(1, 0, 0), gp_Dir(0, 0, 1), 3.450, 3.900, 3.445
        )
    )
    funnel_loft.AddWire(
        make_rounded_rect_wire_plane(
            gp_Pnt(126.700, 140.650, 123.710), gp_Dir(1, 0, 0), gp_Dir(0, 0, 1), 3.000, 3.450, 2.995
        )
    )
    funnel_loft.Build()
    cuts.append(funnel_loft.Shape())
    cuts.append(_make_stadium_y(126.700, 123.260, 124.160, 140.150, front_y + 0.500, 3.000))

    # 3. Tightened dia 4.50 mm (R=2.250 mm) heat-set insert pockets + 0.45 mm entry chamfers
    insert_specs = [
        (107.189, 92.476, 142.275, front_y, True),
        (108.836, 128.246, 142.275, front_y, True),
        (134.574, 116.534, 140.275, 143.600, True),
        (141.420, 89.569, 140.600, front_y, False),
        (147.374, 131.758, 142.275, front_y, True),
        (147.374, 142.347, 142.275, front_y, True),
        (150.093, 116.534, 142.275, front_y, True),
    ]
    for ix, iz, y_start, y_end, has_front_bore in insert_specs:
        cuts.append(make_cyl_y(ix, iz, y_start, y_end + 0.400, 2.250))
        cuts.append(
            BRepPrimAPI_MakeCone(
                gp_Ax2(gp_Pnt(ix, y_end + 0.100, iz), gp_Dir(0, -1, 0)),
                2.250 + 0.450,
                2.250,
                0.450,
            ).Shape()
        )
        if has_front_bore:
            cuts.append(make_cyl_y(ix, iz, y_start - 1.200, y_start + 0.200, 1.700))

    # 4. Calibrated HGX gear dowel bore (dia 3.18 mm + chamfer) and MR63/623 bearing bores (dia 6.20 mm)
    cuts.append(make_cyl_y(117.428, 101.673, 134.800, 138.600, 1.590))
    cuts.append(
        BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(117.428, 135.100, 101.673), gp_Dir(0, 1, 0)),
            1.940,
            1.590,
            0.450,
        ).Shape()
    )
    cuts.append(make_cyl_y(109.852, 112.871, 143.000, 145.700, 3.100))
    cuts.append(make_cyl_y(141.824, 125.029, 140.800, 143.200, 3.100))

    return cut_shapes(carr_plugged, cuts)


def build_carriage_side_grip(
    carr_mod: TopoDS_Shape,
    front_y: float,
    standoff_xs: tuple[float, float] = (111.200, 142.200),
    standoff_z: float = 73.019,
) -> TopoDS_Shape:
    """Builds the optional `carriage_side_grip` variant embracing `[a]_toolhead`'s lower side shoulders.

    - Grips flat side shoulders (toolhead X=[112.495, 140.905]) across Z=[65.35, 79.80], Y=[126.50, 141.50]
      with inner faces calibrated to X=112.425 and X=140.975 (28.550 mm total span, +0.140 mm over nominal
      CAD toolhead width for a clean ABS slip fit), 1.50 mm x 45-deg front lead-in chamfers, and
      2.00 mm x 45-deg top-inner guide funnel chamfers to guide the toolhead smoothly into position.
    - Stops at Z >= 65.35 mm (strictly above `[a]_rapidohf_mount` / `[a]_v6chp_mount` at Z <= 65.16 mm)
      and Y >= 126.50 mm (5.45 mm clear behind toolhead side screw counterbore at Y=117.95, R=3.10),
      leaving >= 4.97 mm vertical clearance below `gear_plate` / `[a]_latch`.
    - Coaxial dia 6.20 mm Siboor CNC standoff counterbores at (111.20 / 142.20, 73.019) retain
      >= 1.15 mm solid ABS above and outboard of the bore under the top guide bevel.
    """
    cheek_l = make_box(105.00, 126.50, 65.35, 112.425, 141.50, 79.80)
    cheek_r = make_box(140.975, 126.50, 65.35, 148.40, 141.50, 79.80)
    gripped = fuse_shapes([carr_mod, cheek_l, cheek_r])

    lead_l_in = _make_prism_xy_z([(112.575, 126.30), (110.925, 126.30), (112.575, 128.00)], 64.50, 80.20)
    lead_r_in = _make_prism_xy_z([(140.825, 126.30), (142.475, 126.30), (140.825, 128.00)], 64.50, 80.20)
    lead_l_out = _make_prism_xy_z([(104.80, 126.30), (106.50, 126.30), (104.80, 128.00)], 64.50, 80.20)
    lead_r_out = _make_prism_xy_z([(148.60, 126.30), (146.90, 126.30), (148.60, 128.00)], 64.50, 80.20)

    top_l_in = _make_prism_xz_y(
        [(110.225, 80.00), (112.625, 80.00), (112.625, 77.600), (112.425, 77.800)], 126.00, 141.60
    )
    top_r_in = _make_prism_xz_y(
        [(143.175, 80.00), (140.775, 80.00), (140.775, 77.600), (140.975, 77.800)], 126.00, 141.60
    )
    top_l_out = _make_prism_xz_y([(104.80, 80.00), (106.70, 80.00), (104.80, 78.10)], 126.00, 141.60)
    top_r_out = _make_prism_xz_y([(148.60, 80.00), (146.70, 80.00), (148.60, 78.10)], 126.00, 141.60)
    top_front_l = _make_prism_yz_x([(126.30, 80.00), (128.20, 80.00), (126.30, 78.10)], 104.50, 113.20)
    top_front_r = _make_prism_yz_x([(126.30, 80.00), (128.20, 80.00), (126.30, 78.10)], 140.20, 148.90)

    standoff_access = []
    for sx in standoff_xs:
        standoff_access.append(make_cyl_y(sx, standoff_z, 120.0, front_y + 2.0, 1.70))
        standoff_access.append(make_cyl_y(sx, standoff_z, 120.0, front_y - 3.0, 3.10))
    return cut_shapes(
        gripped,
        [
            lead_l_in, lead_r_in, lead_l_out, lead_r_out,
            top_l_in, top_r_in, top_l_out, top_r_out, top_front_l, top_front_r,
            *standoff_access,
        ],
    )


def build_lineux_carriage_pair(
    raw_carr: TopoDS_Shape,
    standoff_xs: tuple[float, float] = (111.200, 142.200),
    standoff_z_va: float = 73.019,
) -> tuple[TopoDS_Shape, TopoDS_Shape]:
    """Builds `(carriage, carriage_side_grip)` in Variant A frame (`dy=-14, dz=+8`) with custom standoff bores."""
    dy, dz = VARIANT_A_DY, VARIANT_A_DZ
    front_y = 160.10 + dy  # 146.10 mm
    carr_sh = translate_shape(raw_carr, 0, dy, dz)

    # Plug old stock holes at X=119.55, 133.85, Z=38.47
    plug_cl = make_cyl_y(119.55, 30.469 + dz, 139.0, 147.0, 3.0)
    plug_cr = make_cyl_y(133.85, 30.469 + dz, 139.0, 147.0, 3.0)
    carr_plugged = fuse_shapes([carr_sh, plug_cl, plug_cr])

    carr_cuts = [
        # Upper standoff front driver access counterbores and clearance holes:
        make_cyl_y(standoff_xs[0], standoff_z_va, 125.0, front_y + 2.0, 1.70),
        make_cyl_y(standoff_xs[0], standoff_z_va, 125.0, front_y - 3.0, 3.10),
        make_cyl_y(standoff_xs[1], standoff_z_va, 125.0, front_y + 2.0, 1.70),
        make_cyl_y(standoff_xs[1], standoff_z_va, 125.0, front_y - 3.0, 3.10),
        # Lower plate mounting holes at X=121.45, 131.95, Z=39.05 mm (M3 SHCS counterbores, R=1.85 mm through-hole):
        make_cyl_y(121.45, 39.05, 130.0, front_y + 2.0, 1.85),
        make_cyl_y(121.45, 39.05, 130.0, front_y - 2.5, 3.10),
        make_cyl_y(131.95, 39.05, 130.0, front_y + 2.0, 1.85),
        make_cyl_y(131.95, 39.05, 130.0, front_y - 2.5, 3.10),
        # Shave raised boss pads on lower tongue to mate 100% planar flush at Y=146.10 mm:
        make_box(114.00, 146.10, 34.00, 139.00, 148.00, 43.00),
        # Loosen tongue sides: 0.35 mm clearance on each side inside [a]_duct pocket:
        make_box(114.50, 141.00, 34.50, 115.80, 146.20, 43.00),
        make_box(137.70, 141.00, 34.50, 139.00, 146.20, 43.00),
    ]
    carr_base_cuts = cut_shapes(carr_plugged, carr_cuts)
    carr_bosses = extend_carriage_front_bosses(
        carr_base_cuts, ext_lower=0.038, ext_upper=0.600, ext_guide=0.0
    )
    carr_mod = refine_carriage_hardware_interfaces(carr_bosses, front_y, standoff_xs, standoff_z_va)
    carr_sg = build_carriage_side_grip(carr_mod, front_y, standoff_xs, standoff_z_va)
    return carr_mod, carr_sg


def build_variant_a_parts(carriage_meta: dict) -> dict[str, TopoDS_Shape]:
    """Builds Variant_A_Separate_Carriage_Base_14mm (dY = -14.0 mm, dZ = +8.0 mm) on Lineux v37 baseline.
    Iteration 6.0 (v37 Port) Features:
    - Rebuilt from native Lineux v37 `carriage`, `carriage_base`, `duct_extension`, and `[a]_latch`.
    - Supports v37's redesigned `gear_plate` (built-in filament sensor `micro switch (1)`, +0.15 mm shifted
      HGX gear axes, widened 4.07-deg motor slot, and 3rd lower mounting bolt at X=114.93, Z=87.77 mm).
    - Right-side X-endstop `micro switch` pocket & clean rectangular wiring tunnel in `carriage_base`
      (X=134.60..147.80, Z=79.80..86.30); removed conflicting upper-right insert at (140.50, 84.57).
    - Split left-side heat-set inserts on `carriage_base` with support-free 45-deg stepped protective bosses:
      rear `duct_extension` insert at (111.98, 89.57, Y=151.0..155.5) and front `gear_plate` 3rd screw insert
      at (114.93, 87.77, Y=146.1..150.6); `carriage` keeps only the top-right `duct_extension` insert.
    - 100% hermetically sealed vertical airflow channel, planar flush lower mating faces, blind MGN12H bolt pockets,
      outer rear wing belt reliefs, and direct `siboor_cartographer_mount`.
    """
    dy, dz = VARIANT_A_DY, VARIANT_A_DZ
    raw_cbase = load_brep(carriage_meta["carriage_base"]["brep"])
    raw_carr = load_brep(carriage_meta["carriage"]["brep"])
    raw_aduct = load_brep(carriage_meta["[a]_duct"]["brep"])
    raw_dext = load_brep(carriage_meta["duct_extension"]["brep"])
    raw_ledm = load_brep(carriage_meta["led_mount"]["brep"])
    raw_latch = load_brep(carriage_meta["[a]_latch"]["brep"])
    raw_so_l = load_brep(carriage_meta["5015_standoff_x2"]["brep"])
    raw_so_r = load_brep(carriage_meta["5015_standoff_x2 (1)"]["brep"])

    front_y = 160.10 + dy       # 146.10 mm (100% flat front face of carriage_base)
    base_rear_y = 169.50 + dy   # 155.50 mm (main rear face of carriage_base)
    aduct_top_z = 44.82 + dz    # 52.82 mm (100% flat top face of [a]_duct)
    leg_bot_z = 38.32 + dz      # 46.32 mm (bottom of side mounting tabs; 3.25 mm margin below side M3 screw at Z=49.57 mm)

    # --- 1. Dedicated ABS-Printable `carriage_base` ---
    # Prints FLAT on its Y=146.10 mm front face on the build plate with ZERO internal supports!
    # Upper section (Z in [70.0, 95.0], Y in [146.10, 155.50]) extracted directly from v37 cbase_sh
    # to guarantee 100% identical outer mold line, fastener sleeves, and smooth motor saddle with duct_extension!
    cbase_sh = translate_shape(raw_cbase, 0, dy, dz)
    box_upper = make_box(103.00, front_y, 70.00, 150.00, base_rear_y + 0.10, 95.00)
    upper_cbase = BRepAlgoAPI_Common(cbase_sh, box_upper).Shape()

    # Plugs to eliminate obsolete stock Lineux belt clamp cavities and stock wire tunnel
    # so that the wings are 100% solid ABS and Cut F is a single clean rectangular pass-through:
    plug_l = make_box(103.70, front_y, 70.00, 119.00, base_rear_y, 86.00)
    plug_r = make_box(134.00, front_y, 70.00, 149.70, base_rear_y, 87.00)

    # Support-free 45-deg stepped protective boss for rear duct_extension insert (111.98, 89.569)
    # and build-plate-grounded protective boss for front gear_plate 3rd screw insert (114.93, 87.770):
    boss_l_fr = make_cyl_y(111.98, 81.569 + dz, front_y, 150.10, 2.50)
    boss_l_ramp = BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(111.98, 150.05, 81.569 + dz), gp_Dir(0, 1, 0)), 2.50, 3.05, 0.55
    ).Shape()
    boss_l_rear = make_cyl_y(111.98, 81.569 + dz, 150.55, base_rear_y, 3.05)
    boss_gp_fr = make_cyl_y(114.93, 79.770 + dz, front_y, 150.80, 2.80)

    lower_core = make_box(103.70, front_y, leg_bot_z, 149.70, base_rear_y, 70.00)

    # Rear columns and backing web mating to siboorCNC (Y=165.10 mm):
    col_l = make_box(114.20, front_y, 47.00, 121.80, 165.10, 70.00)
    col_r = make_box(131.60, front_y, 47.00, 139.20, 165.10, 70.00)
    low_rib_l = make_box(105.00, front_y, leg_bot_z, 114.50, 165.10, 47.32 + dz)
    low_rib_r = make_box(138.90, front_y, leg_bot_z, 148.40, 165.10, 47.32 + dz)

    # Lower mounting bosses meeting led_mount standoffs flush at Y=155.50 mm:
    rear_web_low = make_box(114.20, 156.40, 36.00, 139.20, 165.10, 47.00)
    low_boss_l = make_box(118.00, 155.50, 35.50, 124.90, 165.10, 42.60)
    low_boss_r = make_box(128.50, 155.50, 35.50, 135.40, 165.10, 42.60)

    # Right-side external +Y-facing wire raceway (Z=53.00..88.50, X=149.40..154.80) for LED + X-endstop wires:
    race_va_body, race_va_cuts, race_va_tabs = _make_right_wire_raceway(
        x_attach=149.40,
        x_chan_in=150.60,
        x_chan_out=153.60,
        x_outer=154.80,
        y_front=front_y,
        y_rear=base_rear_y,
        z_bot=53.00,
        z_top=88.50,
        tie_zs=(56.50, 71.00, 84.50),
        tab_zs=(63.75, 77.75),
    )

    cbase_solid = fuse_shapes([
        upper_cbase, plug_l, plug_r, boss_l_fr, boss_l_ramp, boss_l_rear, boss_gp_fr,
        lower_core, col_l, col_r, low_rib_l, low_rib_r,
        rear_web_low, low_boss_l, low_boss_r, race_va_body,
    ])

    r_ins = 2.25     # Calibrated snug M3x5mm OD heat-set insert bore (dia 4.50 mm)
    r_hole_r = 1.70  # Top-right M3 straight-through clearance hole (dia 3.40 mm)
    r_cut = 18.80
    cut_mot_raw = make_cyl_y(122.760, 107.190, front_y - 1.0, base_rear_y + 1.0, r_cut)
    protect_l_fr = make_cyl_y(111.98, 81.569 + dz, front_y - 2.0, 150.10, 2.50)
    protect_l_ramp = BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(111.98, 150.05, 81.569 + dz), gp_Dir(0, 1, 0)), 2.50, 3.05, 0.55
    ).Shape()
    protect_l_rear = make_cyl_y(111.98, 81.569 + dz, 150.55, base_rear_y + 2.0, 3.05)
    protect_gp_fr = make_cyl_y(114.93, 79.770 + dz, front_y - 2.0, 150.80, 2.80)
    cut_mot = cut_shapes(cut_mot_raw, [protect_l_fr, protect_l_ramp, protect_l_rear, protect_gp_fr])

    cbase_cuts = [
        # A. Relief at Y=155.00..156.00 for siboorCNC's upper forward standoffs (X=104.2..115.2 and 138.2..150.4, Z=69.5..76.2)
        make_box(103.00, 155.00, 69.50, 115.20, 156.00, 76.20),
        make_box(138.20, 155.00, 69.50, 150.40, 156.00, 76.20),
        # B. Loosened bottom arch cutout: widened to X=105.90..147.50 (+0.4 mm clearance on left/right sides)
        make_box(105.90, front_y - 0.5, 35.00, 147.50, 156.00, aduct_top_z),
        # C. Loosened relief for aduct lower mounting tab (X=115.00..138.50, Z=34.50..42.50, Y to 148.30):
        make_box(115.00, front_y - 0.5, 34.50, 138.50, 148.30, 42.50),
        # D. Straight-through vertical internal airflow channel (100% HERMETICALLY SEALED - ZERO LEAKS!)
        # Carried up through Z=70.10 mm to meet the upper duct smoothly:
        make_box(119.68, 147.30, 44.00, 133.72, 154.30, 70.10),
        # E. Receiving socket for duct_extension male spigot (X in [119.50, 133.90], Z in [81.60, 87.80], depth to base_rear_y - 2.0 mm):
        make_box(119.50, base_rear_y - 2.00, 81.60, 133.90, base_rear_y + 1.00, 87.80),
        # F. RIGHT-SIDE v37 microswitch clearance + wiring passthrough tunnel through carriage_base
        # (clears v37 right switch X=134.7..147.5, Z=80.16..86.11 and upper-right CNC standoff Zmax=76.2 with 3.83 mm margin):
        make_box(134.60, front_y - 1.0, 79.80, 147.80, 166.00, 86.30),
        # G. Lower carriage-to-carriage_base M3 heat-set insert holes (shifted by dz=+8.0):
        # NOTE: Upper-right hole at X=140.50 was removed in v37 because the microswitch moved to the right side!
        make_cyl_y(106.20, 49.319 + dz, front_y - 1.0, front_y + 6.5, 2.35),
        make_cyl_y(147.20, 49.319 + dz, front_y - 1.0, front_y + 6.5, 2.35),
        # H1. Top-LEFT duct_extension REAR M3 heat-set insert pocket (v37: Y=151.00..155.50, M3x35 from rear):
        make_cyl_y(111.98, 81.569 + dz, 151.00, base_rear_y + 1.0, r_ins),
        # H2. NEW v37 gear_plate 3rd bolt FRONT M3 heat-set insert pocket (X=114.93, Z=87.77, Y=146.10..150.60, M3x30 from front):
        make_cyl_y(114.93, 79.770 + dz, front_y - 1.0, 150.60, r_ins),
        # H3. Top-RIGHT duct_extension M3 straight-through clearance hole (M3x45 through to carriage):
        make_cyl_y(141.42, 81.569 + dz, front_y - 1.0, base_rear_y + 1.0, r_hole_r),
        # I. Side M3 holes for [a]_duct upper side tabs (Z=41.569+8=49.569, Y=150.8)
        make_cyl_x(103.00, 111.00, 150.80, 41.569 + dz, 1.70),
        make_cyl_x(142.40, 150.40, 150.80, 41.569 + dz, 1.70),
        # J. Siboor CNC Upper Forward Standoff M3 clearance holes (X=111.20, 142.20, Z=73.019)
        make_cyl_y(111.20, 73.019, front_y - 1.0, 156.00, 1.70),
        make_cyl_y(142.20, 73.019, front_y - 1.0, 156.00, 1.70),
        # K. Siboor CNC Lower Plate M3 clearance holes (X=121.45, 131.95, Z=39.05 mm, expanded to R=1.85 mm for print shrinkage):
        make_cyl_y(121.45, 39.05, 154.50, 166.00, 1.85),
        make_cyl_y(131.95, 39.05, 154.50, 166.00, 1.85),
        # L. MGN12H block bolt head rear pockets at (116.70, 68.32), (136.70, 68.32), (116.70, 48.32), (136.70, 48.32):
        make_cyl_y(116.70, 68.319, 162.00, 166.00, 3.80),
        make_cyl_y(136.70, 68.319, 162.00, 166.00, 3.80),
        make_cyl_y(116.70, 48.319, 162.00, 166.00, 3.80),
        make_cyl_y(136.70, 48.319, 162.00, 166.00, 3.80),
        # M. Belt clamp plates, screws, and B Belt path rear reliefs on left and right wings:
        make_box(103.00, 160.50, 40.00, 112.50, 166.00, 72.00),
        make_box(138.50, 160.50, 40.00, 150.50, 166.00, 72.00),
        # N. Pocket for led_mount central bridge clearance (X in [122.5, 130.9], Y in [155.0, 156.4]):
        make_box(122.50, 145.00, 35.00, 130.90, 156.40, 42.50),
        # N2. Lower horizontal LED crossover channel behind air duct (1.70 mm behind Y=154.30) + lower-right zip-tie slot:
        make_box(123.50, 156.00, 42.70, 150.50, 159.50, 46.30),
        make_box(142.00, 155.50, 47.30, 145.60, 161.00, 49.10),
        # N3. Right-side wire raceway trough & zip-tie loops:
        *race_va_cuts,
        # O. NEMA 14 pancake motor cuts protecting both split left-side v37 inserts:
        cut_mot,
        # P. NEMA 14 pancake motor lower-left ear relief cut (expanded for rotation clearance):
        make_box(98.00, front_y - 1.0, 88.00, 108.50, base_rear_y + 1.0, 103.00),
    ]
    cbase_body = cut_shapes(cbase_solid, cbase_cuts)

    # Pre-hollowed downward male sealing spigot lip (Z=50.82..54.32) telescoping into [a]_duct's throat
    spig_outer_a = make_box(118.90, 146.50, aduct_top_z - 2.00, 134.50, 155.10, aduct_top_z + 1.50)
    spig_step_a = cut_shapes(
        spig_outer_a,
        [
            make_box(118.00, 146.00, aduct_top_z - 2.50, 120.05, 155.50, aduct_top_z), # left relief (0.37 mm clearance)
            make_box(133.35, 146.00, aduct_top_z - 2.50, 135.50, 155.50, aduct_top_z), # right relief (0.37 mm clearance)
            make_box(119.75, 146.00, aduct_top_z - 2.50, 133.65, 147.65, aduct_top_z), # front relief (0.35 mm clearance)
            make_box(119.75, 153.95, aduct_top_z - 2.50, 133.65, 155.50, aduct_top_z), # rear relief (0.35 mm clearance)
            make_box(121.25, 148.85, aduct_top_z - 3.00, 132.15, 152.75, aduct_top_z + 2.50),
        ],
    )
    cbase_mod = cbase_body
    for feat in [spig_step_a, *race_va_tabs]:
        f_cbase = BRepAlgoAPI_Fuse(cbase_mod, feat)
        f_cbase.SetFuzzyValue(1e-3)
        f_cbase.Build()
        cbase_mod = f_cbase.Shape()

    # --- 2. Flat-Backed ABS-Printable `carriage` & `carriage_side_grip` (v37 baseline) ---
    carr_mod, carr_side_grip = build_lineux_carriage_pair(
        raw_carr, standoff_xs=(111.200, 142.200), standoff_z_va=73.019
    )

    # --- 3. 100% Flat-Top ABS-Printable `[a]_duct` (Nozzle-Aligned & Unpierced Arms!) ---
    # Top face stays 100% flat at Z = 52.82 mm for upside-down support-free ABS printing!
    aduct_mod = build_extended_duct_variant_a(raw_aduct, dy, dz)

    # --- 4. Shifted `duct_extension` (stock length, matching stock 37.76 mm standoffs) ---
    dext_mod = build_shifted_duct_extension(raw_dext, dy, dz)

    # --- 5. Direct Siboor CNC Cartographer Mount ---
    siboor_carto = build_siboor_cartographer_mount(dz=dz)

    # --- 6. Modified LED Mount (trimmed lower legs, aligned upper mounting holes) ---
    ledm_mod = build_led_mount(raw_ledm, dy, dz)

    # --- 7. Modified [a]_latch (enlarged M3 dowel pin holes) ---
    latch_mod = build_modified_latch(raw_latch, dy, dz, r_hole=1.65)

    # --- 8. Modified 5015 Standoffs (OD 5mm and OD 4mm Heat-Set Insert Options) ---
    # Left standoff centered at (98.91, 117.21); Right standoff centered at (154.47, 131.55)
    # OD 5mm insert: r=2.25 mm (dia 4.50 mm), depth 5.50 mm (for standard Voron/M3x5mm inserts)
    # OD 4mm insert: r=1.80 mm (dia 3.60 mm), depth 5.80 mm (for 5mm depth M3x4mm inserts)
    so_l_od5 = build_5015_standoff(raw_so_l, 98.91, 117.21, dy, dz, r_insert=2.25, depth_insert=5.50, r_screw=1.70, depth_screw=3.0)
    so_r_od5 = build_5015_standoff(raw_so_r, 154.47, 131.55, dy, dz, r_insert=2.25, depth_insert=5.50, r_screw=1.70, depth_screw=3.0)
    so_l_od4 = build_5015_standoff(raw_so_l, 98.91, 117.21, dy, dz, r_insert=1.80, depth_insert=5.80, r_screw=1.70, depth_screw=3.0)

    return {
        "carriage_base": cbase_mod,
        "carriage": carr_mod,
        "carriage_side_grip": carr_side_grip,
        "[a]_duct": aduct_mod,
        "duct_extension": dext_mod,
        "led_mount": ledm_mod,
        "siboor_cartographer_mount": siboor_carto,
        "[a]_latch": latch_mod,
        "5015_standoff_x2": so_l_od5,
        "5015_standoff_x2 (1)": so_r_od5,
        "5015_standoff_x2_OD5_insert": so_l_od5,
        "5015_standoff_x2_OD4_insert": so_l_od4,
    }


def build_variant_b_parts(carriage_meta: dict) -> dict[str, TopoDS_Shape]:
    """Builds Variant_B_Integrated_Carriage_UltraCompact_8.5mm (dY = -8.5 mm, dZ = +8.0 mm).
    Iteration 4 Features:
    - 100% hermetically sealed vertical airflow channel in integrated `carriage` (all MGN12H, belt, and inner plate cuts removed).
    - Lower mounting holes in `carriage` moved to X=121.45, 131.95, Z=39.05 mm with front M3 SHCS counterbores.
    - `[a]_duct`'s cooling arms relieved around lower standoffs and sealed with solid forward cap (ZERO leaks, NO bolts through arms).
    """
    dy, dz = VARIANT_B_DY, VARIANT_B_DZ
    raw_carr = load_brep(carriage_meta["carriage"]["brep"])
    raw_aduct = load_brep(carriage_meta["[a]_duct"]["brep"])
    raw_dext = load_brep(carriage_meta["duct_extension"]["brep"])

    front_y = 160.10 + dy       # 151.60 mm
    base_rear_y = 169.50 + dy   # 161.00 mm
    aduct_top_z = 44.82 + dz    # 52.82 mm

    # --- 1. Ultra-Compact Integrated `carriage` ---
    carr_sh = translate_shape(raw_carr, 0, dy, dz)

    # Plug old stock carriage holes at 119.55, 133.85, Z=38.47
    plug_cl = make_cyl_y(119.55, 30.469 + dz, 139.0, 153.0, 3.0)
    plug_cr = make_cyl_y(133.85, 30.469 + dz, 139.0, 153.0, 3.0)
    carr_plugged = fuse_shapes([carr_sh, plug_cl, plug_cr])

    manifold_center = make_box(116.50, front_y - 0.60, 40.74, 136.90, base_rear_y, 84.43 + dz)
    wing_l = make_box(103.70, front_y - 0.60, 40.74, 117.00, 155.00, 84.43 + dz)
    wing_r = make_box(136.40, front_y - 0.60, 40.74, 149.70, 155.00, 84.43 + dz)
    top_ear_l = make_box(108.48, front_y - 0.60, 86.00, 115.50, base_rear_y, 95.00)
    top_ear_r = make_box(137.90, front_y - 0.60, 86.00, 144.92, base_rear_y, 95.00)

    col_l = make_box(115.80, front_y - 0.60, 47.00, 121.80, 165.10, 70.00)
    col_r = make_box(131.60, front_y - 0.60, 47.00, 137.60, 165.10, 70.00)
    low_rib_l = make_box(105.00, front_y - 0.60, 40.74, 114.50, 165.10, 47.32 + dz)
    low_rib_r = make_box(138.90, front_y - 0.60, 40.74, 148.40, 165.10, 47.32 + dz)
    rear_web_low = make_box(115.80, 155.00, 36.00, 137.60, 165.10, 47.00)
    low_boss_l = make_box(118.50, 153.60, 36.00, 124.40, 165.10, 42.10)
    low_boss_r = make_box(129.00, 153.60, 36.00, 134.90, 165.10, 42.10)

    rear_solid = fuse_shapes([
        manifold_center, wing_l, wing_r, top_ear_l, top_ear_r,
        col_l, col_r, low_rib_l, low_rib_r, rear_web_low, low_boss_l, low_boss_r
    ])

    rear_cuts = [
        # Top ears clearance
        make_box(103.00, 162.30, 75.50, 116.10, 166.00, 89.00),
        make_box(137.30, 162.30, 75.50, 150.40, 166.00, 89.00),
        # Bottom arch
        make_box(109.50, front_y - 1.0, 39.00, 143.90, 155.50, aduct_top_z),
        # Relief for aduct tab at Z=36..42
        make_box(118.00, front_y - 1.0, 36.00, 135.00, 153.60, 42.10),
        # Vertical airflow channel (100% SEALED - no leaks!)
        make_box(119.68, 152.80, 44.00, 133.72, 159.80, 82.12 + dz),
        # Top inlet port
        make_box(119.68, 158.00, 76.30 + dz, 133.72, 162.00, 82.12 + dz),
        # Micro switch clearance
        make_box(105.50, 140.00, 74.30 + dz, 118.90, 154.50, 80.90 + dz),
        # Top duct_extension through-holes
        make_cyl_y(111.98, 81.569 + dz, front_y - 5.5, base_rear_y + 1.0, 2.35),
        make_cyl_y(141.42, 81.569 + dz, front_y - 5.5, base_rear_y + 1.0, 2.35),
        # Side M3 holes for [a]_duct upper side tabs
        make_cyl_x(103.00, 111.00, 156.30, 41.569 + dz, 1.70),
        make_cyl_x(142.40, 150.40, 156.30, 41.569 + dz, 1.70),
        # Siboor CNC Upper Forward Standoff clearance holes & counterbores
        make_cyl_y(111.20, 73.019, 130.00, 156.00, 1.70),
        make_cyl_y(111.20, 73.019, 130.00, 151.00, 3.10),
        make_cyl_y(142.20, 73.019, 130.00, 156.00, 1.70),
        make_cyl_y(142.20, 73.019, 130.00, 151.00, 3.10),
        # Lower mounting holes into SiboorCNC tapped holes at (121.45, 39.05) and (131.95, 39.05):
        make_cyl_y(121.45, 39.05, 130.0, 166.0, 1.70),
        make_cyl_y(121.45, 39.05, 130.0, front_y - 2.5, 3.10),
        make_cyl_y(131.95, 39.05, 130.0, 166.0, 1.70),
        make_cyl_y(131.95, 39.05, 130.0, front_y - 2.5, 3.10),
    ]

    rear_hollow = cut_shapes(rear_solid, rear_cuts)
    f_carr = BRepAlgoAPI_Fuse(carr_plugged, rear_hollow)
    f_carr.SetFuzzyValue(1e-3)
    f_carr.Build()
    carr_body_b = cut_shapes(f_carr.Shape(), rear_cuts)

    # Pre-hollowed downward male sealing spigot lip (Z=50.82..54.32) into [a]_duct's throat
    spig_outer_b = make_box(118.90, 152.00, aduct_top_z - 2.00, 134.50, 160.60, aduct_top_z + 1.50)
    spig_step_b = cut_shapes(
        spig_outer_b,
        [
            make_box(118.00, 151.50, aduct_top_z - 2.50, 119.75, 161.00, aduct_top_z),
            make_box(133.65, 151.50, aduct_top_z - 2.50, 135.50, 161.00, aduct_top_z),
            make_box(119.75, 151.50, aduct_top_z - 2.50, 133.65, 152.85, aduct_top_z),
            make_box(119.75, 159.75, aduct_top_z - 2.50, 133.65, 161.00, aduct_top_z),
            make_box(120.55, 153.65, aduct_top_z - 3.00, 132.85, 158.95, aduct_top_z + 2.50),
        ],
    )
    f_carr_spig = BRepAlgoAPI_Fuse(carr_body_b, spig_step_b)
    f_carr_spig.SetFuzzyValue(1e-3)
    f_carr_spig.Build()
    carr_mod_b = f_carr_spig.Shape()

    # --- 2. 100% Flat-Top, Lower-Standoff-Contoured `[a]_duct` ---
    aduct_sh = translate_shape(raw_aduct, 0, dy, dz)

    # Plug old stock holes at 119.55, 133.85, Z=38.47
    plug_al = make_cyl_y(119.55, 30.469 + dz, 150.0, 155.0, 2.2)
    plug_ar = make_cyl_y(133.85, 30.469 + dz, 150.0, 155.0, 2.2)
    aduct_plugged = fuse_shapes([aduct_sh, plug_al, plug_ar])

    cut_l = make_box(102.0, 155.00, 25.80, 117.0, 162.0, 33.70)
    cut_r = make_box(136.4, 155.00, 25.80, 151.4, 162.0, 33.70)
    aduct_cut = cut_shapes(aduct_plugged, [cut_l, cut_r])

    cap_l = make_box(105.00, 153.80, 25.80, 115.00, 155.00, 33.70)
    cap_r = make_box(138.00, 153.80, 25.80, 148.00, 155.00, 33.70)
    aduct_sealed = fuse_shapes([aduct_cut, cap_l, cap_r])

    # Cut new holes at (121.45, 39.05) and (131.95, 39.05) - NO holes through cooling arms!
    cut_al = make_cyl_y(121.45, 39.05, 150.0, 155.0, 1.70)
    cut_ar = make_cyl_y(131.95, 39.05, 150.0, 155.0, 1.70)
    aduct_mod_b = cut_shapes(aduct_sealed, [cut_al, cut_ar])

    # --- 3. Shifted `duct_extension` (stock length, matching stock 37.76 mm standoffs) ---
    dext_mod_b = build_shifted_duct_extension(raw_dext, dy, dz)

    # --- 4. Direct Siboor CNC Cartographer Mount ---
    siboor_carto = build_siboor_cartographer_mount(dz=dz)

    return {
        "carriage": carr_mod_b,
        "[a]_duct": aduct_mod_b,
        "duct_extension": dext_mod_b,
        "siboor_cartographer_mount": siboor_carto,
    }


def build_chariot_probe_mount(chariot_meta: dict, dz_probe: float = 5.50) -> TopoDS_Shape:
    """Raises Voron Chariot's `[a]_probe_mount_eddy_current` flange by `dz_probe` (+5.50 mm).

    - Keeps both 45-deg M3x6-BHCS mounting ears (X < 107.2 or X > 146.2) at stock coordinates
      so they bolt directly into unmodified `main_carriage_mount`.
    - Shifts the bottom Beacon/Cartographer mounting flange up +5.50 mm (bottom Z = 11.46 -> 16.96 mm),
      putting Beacon/Cartographer bottom at Z = 12.66 mm (+2.30 mm above Rapido HF nozzle tip at Z = 10.36 mm).
    - Trims leg overlap under `main_carriage_mount` (`Z <= 21.38 mm` across X in [107.2..116.0] and [137.4..146.2])
      and re-cuts calibrated dia 4.50 mm (R=2.25 mm) M3x5x4 heat-set insert pockets with 0.40 mm chamfers.
    """
    raw_pm = load_brep(chariot_meta["[a]_probe_mount_eddy_current"]["brep"])

    # 1. Keep unmodified upper 45-deg ears strictly behind carriage_base (Y >= 163.92, Z >= 18.00)
    ears_stock = BRepAlgoAPI_Common(raw_pm, make_box(94.0, 163.92, 18.00, 166.0, 185.0, 31.0)).Shape()

    # 2. Shift bottom Beacon/Cartographer flange up +5.50 mm, strictly below main_carriage_mount (Z <= 21.38)
    pm_up = translate_shape(raw_pm, 0.0, 0.0, dz_probe)
    pm_flange = BRepAlgoAPI_Common(pm_up, make_box(94.0, 134.0, 16.96, 166.0, 185.0, 21.38)).Shape()

    # 3. Plug shifted insert pockets solid and fuse with stock 45-deg mounting ears
    plug_l = make_cyl_z(110.92, 168.10, 16.96, 21.38, 2.50)
    plug_r = make_cyl_z(142.53, 168.10, 16.96, 21.38, 2.50)
    pm_clean = fuse_shapes([pm_flange, ears_stock, plug_l, plug_r])

    # 4. Calibrated dia 4.50 mm (R=2.25 mm) M3x5x4 brass insert pockets + 0.40 mm bottom chamfers
    cuts = []
    for px in (110.92, 142.53):
        cuts.append(make_cyl_z(px, 168.10, 16.80, 21.25, 2.25))
        cuts.append(
            BRepPrimAPI_MakeCone(
                gp_Ax2(gp_Pnt(px, 168.10, 16.90), gp_Dir(0, 0, 1)), 2.71, 2.25, 0.46
            ).Shape()
        )
    return cut_shapes(pm_clean, cuts)


def build_variant_chariot_parts(carriage_meta: dict, chariot_meta: dict) -> dict[str, TopoDS_Shape]:
    """Builds `Variant_B_Voron_Chariot_11.5mm` (Option B: Integrated `front_plate` replacement, dY=-11.5 mm, dZ=+13.5 mm).

    - Keeps Voron Chariot `main_carriage_mount`, `carriage_clamp_00i`, `[a]_belt_clip`s, and MGN12H mount 100% stock.
    - Replaces Chariot's `front_plate` with a single ABS-printable `carriage_base` integrating:
      * Exact Chariot belt-clip tensioner pockets, MakerBeam/washer/BHCS/M3x30-SHCS seats & M3x16-SHCS lower mounts.
      * Upper CW2 mounting pads (X=110.50/142.90, Z=78.33 mm) + blind MGN12H bolt head pockets.
      * Lower LED clamp bridge (X=121.45/131.95, Z=44.55 mm) with dia 4.50 mm M3x5x4 inserts.
      * Hermetically sealed vertical air duct + Lineux v37 upper body (with split left inserts & right switch tunnel).
    - Rigidly shifts already-verified Iteration 6.4 `[a]_duct`, `led_mount`, `[a]_latch`, and `5015_standoff_x2` by
      (0, +2.50, +5.50) from Variant A so existing Iteration 6.4 prints can be reused without reprinting.
    """
    dy, dz = CHARIOT_DY, CHARIOT_DZ
    raw_cbase = load_brep(carriage_meta["carriage_base"]["brep"])
    raw_carr = load_brep(carriage_meta["carriage"]["brep"])
    raw_aduct = load_brep(carriage_meta["[a]_duct"]["brep"])
    raw_dext = load_brep(carriage_meta["duct_extension"]["brep"])
    raw_ledm = load_brep(carriage_meta["led_mount"]["brep"])
    raw_latch = load_brep(carriage_meta["[a]_latch"]["brep"])
    raw_so_l = load_brep(carriage_meta["5015_standoff_x2"]["brep"])
    raw_so_r = load_brep(carriage_meta["5015_standoff_x2 (1)"]["brep"])
    raw_fp = load_brep(chariot_meta["front_plate"]["brep"])

    front_y = 160.10 + dy       # 148.60 mm (100% flat front face mating carriage)
    base_rear_y = 169.50 + dy   # 158.00 mm (rear face of Lineux upper body / LED bridge)
    chariot_y = 163.89          # 100% flat rear face mating Chariot main_carriage_mount
    aduct_top_z = 44.82 + dz    # 58.32 mm (100% flat top face of [a]_duct)
    leg_bot_z = 38.32 + dz      # 51.82 mm

    # --- 1. Integrated Chariot `carriage_base` (replaces Chariot `front_plate`) ---
    # 1a. Trimmed Chariot front_plate rear belt-clip & lower mounting housing (leaves outer wings >149.9/<103.5 uncut)
    fp_trimmed = cut_shapes(raw_fp, [make_box(103.50, 154.0, 20.0, 149.90, 158.00, 58.35)])
    # Plug obsolete front_plate center holes (118.34 / 135.00, Z=62.32) & fill center wall behind air channel
    fp_ctr_fill = make_box(116.00, 156.50, 48.00, 137.40, chariot_y, 73.50)

    # 1b. Upper CW2 mounting pads (Z=71.0..84.8 mm, strictly below Chariot Zmax=85.02 & dext Zmin=85.88)
    cw2_pad_l = make_box(103.70, 157.50, 71.00, 118.00, chariot_y, 84.80)
    cw2_pad_r = make_box(135.40, 157.50, 71.00, 149.70, chariot_y, 84.80)
    cw2_bridge = make_box(116.00, 156.80, 69.00, 137.40, chariot_y, 84.80)

    # 1c. Lower LED mounting bridge joining trimmed Chariot legs flush to led_mount standoffs at Y=158.00 mm
    led_bridge = make_box(114.50, base_rear_y, 40.50, 138.90, chariot_y, 52.50)

    # 1d. Lineux v37 upper body & lower manifold core translated by (dy=-11.5, dz=+13.5)
    cbase_sh = translate_shape(raw_cbase, 0, dy, dz)
    box_upper = make_box(103.00, front_y, 75.50, 150.00, base_rear_y + 0.10, 100.50)
    upper_cbase = BRepAlgoAPI_Common(cbase_sh, box_upper).Shape()

    plug_l = make_box(103.70, front_y, 75.50, 119.00, base_rear_y, 91.50)
    plug_r = make_box(134.00, front_y, 75.50, 149.70, base_rear_y, 92.50)

    boss_l_fr = make_cyl_y(111.98, 81.569 + dz, front_y, base_rear_y - 5.40, 2.50)
    boss_l_ramp = BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(111.98, base_rear_y - 5.45, 81.569 + dz), gp_Dir(0, 1, 0)), 2.50, 3.05, 0.55
    ).Shape()
    boss_l_rear = make_cyl_y(111.98, 81.569 + dz, base_rear_y - 4.95, base_rear_y, 3.05)
    boss_gp_fr = make_cyl_y(114.93, 79.770 + dz, front_y, base_rear_y - 4.70, 2.80)
    lower_core = make_box(103.70, front_y, leg_bot_z, 149.70, base_rear_y, 75.50)
    skirt_l = make_box(101.80, front_y, leg_bot_z, 105.90, base_rear_y, 58.60)
    skirt_r = make_box(147.50, front_y, leg_bot_z, 151.60, base_rear_y, 58.60)

    # Right-side wire management for LED + Chariot Omron D2F X-endstop:
    # 1) Upper raceway (grounded on Y=front_y build plate, Z=58.60..93.50, in front of [a]_belt_clip)
    race_vb_up_body, race_vb_up_cuts, race_vb_up_tabs = _make_right_wire_raceway(
        x_attach=149.40,
        x_chan_in=151.00,
        x_chan_out=154.20,
        x_outer=155.40,
        y_front=front_y,
        y_rear=base_rear_y,
        z_bot=58.60,
        z_top=93.50,
        tie_zs=(67.00, 82.00),
        tab_zs=(74.50, 89.00),
    )
    # 2) Lower-right Omron D2F X-endstop + LED junction anchor (below [a]_belt_clip Zmin=48.12)
    race_vb_low_body, race_vb_low_cuts, _ = _make_right_wire_raceway(
        x_attach=149.20,
        x_chan_in=151.00,
        x_chan_out=154.20,
        x_outer=155.40,
        y_front=base_rear_y,
        y_rear=chariot_y,
        z_bot=41.00,
        z_top=47.80,
        tie_zs=(44.40,),
        tab_zs=(),
        y_floor_thick=1.20,
        tie_h=1.50,
        tie_bar_h=0.90,
        tie_w=3.40,
    )
    # 3) Mid-height belt-safe wire guide bridge (X >= 152.30 clears M3-Washer__1 & belt_clip; Y=157.6..160.2 clears belts & a_duct BHCS)
    bridge_vb_body = make_box(152.30, 157.60, 47.60, 155.80, 160.20, 58.80)

    cbase_solid = fuse_shapes([
        fp_trimmed, fp_ctr_fill,
        cw2_pad_l, cw2_pad_r, cw2_bridge, led_bridge,
        upper_cbase, plug_l, plug_r, boss_l_fr, boss_l_ramp, boss_l_rear, boss_gp_fr,
        lower_core, skirt_l, skirt_r,
        race_vb_up_body, race_vb_low_body, bridge_vb_body,
    ])

    r_ins = 2.25
    r_hole = 1.70
    cut_mot_raw = make_cyl_y(122.760, 99.190 + dz, front_y - 1.0, chariot_y + 1.0, 18.80)
    protect_l_fr = make_cyl_y(111.98, 81.569 + dz, front_y - 2.0, base_rear_y - 5.40, 2.50)
    protect_l_ramp = BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(111.98, base_rear_y - 5.45, 81.569 + dz), gp_Dir(0, 1, 0)), 2.50, 3.05, 0.55
    ).Shape()
    protect_l_rear = make_cyl_y(111.98, 81.569 + dz, base_rear_y - 4.95, chariot_y + 2.0, 3.05)
    protect_gp_fr = make_cyl_y(114.93, 79.770 + dz, front_y - 2.0, base_rear_y - 4.70, 2.80)
    cut_mot = cut_shapes(cut_mot_raw, [protect_l_fr, protect_l_ramp, protect_l_rear, protect_gp_fr])

    cbase_cuts = [
        # Bottom arch clearance for [a]_duct (top Z=58.32 mm)
        make_box(105.90, front_y - 0.5, 40.50, 147.50, 158.20, aduct_top_z),
        # Lower tab relief for [a]_duct center tab
        make_box(115.00, front_y - 0.5, 40.00, 138.50, front_y + 2.20, 48.00),
        # Sealed vertical internal airflow channel (7.00 x 14.04 mm, >= 7.09 mm rear wall to chariot_y=163.89)
        make_box(119.68, front_y + 1.20, 49.50, 133.72, front_y + 8.20, 75.60),
        # Top receiving socket for duct_extension male spigot
        make_box(119.50, base_rear_y - 2.00, 73.60 + dz, 133.90, base_rear_y + 1.00, 79.80 + dz),
        # Right-side v37 X-endstop switch & wiring tunnel (flies completely above Chariot Zmax=85.02 mm)
        make_box(134.60, front_y - 1.0, 85.30, 147.80, chariot_y + 1.0, 91.80),
        # Lower carriage wing M3x5x4 heat-set insert pockets (G)
        make_cyl_y(106.20, 49.319 + dz, front_y - 1.0, front_y + 5.00, r_ins),
        make_cyl_y(147.20, 49.319 + dz, front_y - 1.0, front_y + 5.00, r_ins),
        # Belt-clip M3x8-BHCS hex driver front access holes (before carriage/duct install)
        make_cyl_y(105.14, 58.32, front_y - 1.0, 158.50, 1.75),
        make_cyl_y(148.26, 58.32, front_y - 1.0, 158.50, 1.75),
        # Split left-side v37 inserts (H1 rear duct_extension, H2 front gear_plate) + right H3 bore
        make_cyl_y(111.98, 81.569 + dz, base_rear_y - 4.50, base_rear_y + 1.00, r_ins),
        make_cyl_y(114.93, 79.770 + dz, front_y - 1.0, front_y + 4.50, r_ins),
        make_cyl_y(141.42, 81.569 + dz, front_y - 1.0, base_rear_y + 1.00, r_hole),
        # Side M3 holes for [a]_duct upper side tabs (Z=55.069, Y=153.30)
        make_cyl_x(101.00, 111.00, 150.80 + (dy - VARIANT_A_DY), 41.569 + dz, r_hole),
        make_cyl_x(142.40, 152.40, 150.80 + (dy - VARIANT_A_DY), 41.569 + dz, r_hole),
        # Upper Chariot CW2 M3 through-holes (X=110.50 / 142.90, Z=78.33 mm)
        make_cyl_y(110.50, 78.33, front_y - 1.0, chariot_y + 1.0, r_hole),
        make_cyl_y(142.90, 78.33, front_y - 1.0, chariot_y + 1.0, r_hole),
        # Blind MGN12H M3x8-SHCS bolt head pockets (Y=162.20..chariot_y, >= 5.40 mm behind air duct!)
        make_cyl_y(116.70, 68.32, 162.20, chariot_y + 1.0, 3.60),
        make_cyl_y(136.70, 68.32, 162.20, chariot_y + 1.0, 3.60),
        make_cyl_y(116.70, 48.32, 162.20, chariot_y + 1.0, 3.60),
        make_cyl_y(136.70, 48.32, 162.20, chariot_y + 1.0, 3.60),
        # Lower Chariot M3x16-SHCS clearance holes & counterbores (110.97 / 142.37, Z=36.02 mm)
        make_cyl_y(110.97, 36.02, 157.50, chariot_y + 1.0, r_hole),
        make_cyl_y(110.97, 36.02, 157.50, 160.30, 3.10),
        make_cyl_y(142.37, 36.02, 157.50, chariot_y + 1.0, r_hole),
        make_cyl_y(142.37, 36.02, 157.50, 160.30, 3.10),
        # Lower LED clamp M3x5x4 heat-set insert pockets (Z=44.55 mm, Y=158.00..162.80 mm) + 0.40 mm chamfer
        make_cyl_y(121.45, 39.05 + (dz - VARIANT_A_DZ), base_rear_y - 0.5, base_rear_y + 4.80, r_ins),
        make_cyl_y(131.95, 39.05 + (dz - VARIANT_A_DZ), base_rear_y - 0.5, base_rear_y + 4.80, r_ins),
        BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(121.45, base_rear_y - 0.05, 39.05 + (dz - VARIANT_A_DZ)), gp_Dir(0, 1, 0)),
            r_ins + 0.45, r_ins, 0.45,
        ).Shape(),
        BRepPrimAPI_MakeCone(
            gp_Ax2(gp_Pnt(131.95, base_rear_y - 0.05, 39.05 + (dz - VARIANT_A_DZ)), gp_Dir(0, 1, 0)),
            r_ins + 0.45, r_ins, 0.45,
        ).Shape(),
        # Relief pocket for led_mount central bridge (0.90 mm deep)
        make_box(122.50, base_rear_y - 0.50, 40.50, 130.90, base_rear_y + 0.90, 48.00),
        # Lower horizontal LED crossover channel (Z=40.30..43.50, keeps 1.18 mm above Z=36.02 M3x16 CB)
        make_box(136.50, base_rear_y, 40.30, 151.50, 161.20, 43.50),
        # Mid-height belt-safe wire guide channel (recessed +Y facing, 1.00 mm outer lip at X=154.8..155.8)
        make_box(152.30, 158.60, 47.60, 154.80, 160.60, 58.80),
        # Upper and lower-right raceway troughs & zip-tie loops
        *race_vb_up_cuts,
        *race_vb_low_cuts,
        # NEMA 14 motor rotation relief + lower-left ear cut
        cut_mot,
        make_box(98.00, front_y - 1.0, 88.00 + (dz - VARIANT_A_DZ), 108.50, base_rear_y + 1.0, 103.00 + (dz - VARIANT_A_DZ)),
    ]
    cbase_body = cut_shapes(cbase_solid, cbase_cuts)

    # Pre-hollowed downward male sealing spigot lip (telescoping into [a]_duct throat)
    spig_outer = make_box(118.90, front_y + 0.40, aduct_top_z - 2.00, 134.50, front_y + 9.00, aduct_top_z + 1.50)
    spig_step = cut_shapes(
        spig_outer,
        [
            make_box(118.00, front_y, aduct_top_z - 2.50, 120.05, front_y + 9.50, aduct_top_z),
            make_box(133.35, front_y, aduct_top_z - 2.50, 135.50, front_y + 9.50, aduct_top_z),
            make_box(119.75, front_y, aduct_top_z - 2.50, 133.65, front_y + 1.55, aduct_top_z),
            make_box(119.75, front_y + 7.85, aduct_top_z - 2.50, 133.65, front_y + 9.50, aduct_top_z),
            make_box(121.25, front_y + 2.75, aduct_top_z - 3.00, 132.15, front_y + 6.65, aduct_top_z + 2.50),
        ],
    )
    cbase_mod = cbase_body
    for feat in [spig_step, *race_vb_up_tabs]:
        f_cbase = BRepAlgoAPI_Fuse(cbase_mod, feat)
        f_cbase.SetFuzzyValue(1e-3)
        f_cbase.Build()
        cbase_mod = f_cbase.Shape()

    # --- 2. Chariot-aligned `carriage` & `carriage_side_grip` ---
    d_y_va = dy - VARIANT_A_DY  # +2.50 mm
    d_z_va = dz - VARIANT_A_DZ  # +5.50 mm
    carr_va, carr_sg_va = build_lineux_carriage_pair(
        raw_carr, standoff_xs=(110.500, 142.900), standoff_z_va=78.330 - d_z_va
    )
    carr_mod = translate_shape(carr_va, 0.0, d_y_va, d_z_va)
    carr_sg = translate_shape(carr_sg_va, 0.0, d_y_va, d_z_va)

    # --- 3. Reusable Iteration 6.4 Parts (rigidly shifted to Chariot frame) ---
    aduct_mod = translate_shape(build_extended_duct_variant_a(raw_aduct, VARIANT_A_DY, VARIANT_A_DZ), 0.0, d_y_va, d_z_va)
    dext_mod = build_shifted_duct_extension(raw_dext, dy, dz, include_ear_notches=False)
    ledm_mod = translate_shape(build_led_mount(raw_ledm, VARIANT_A_DY, VARIANT_A_DZ), 0.0, d_y_va, d_z_va)
    latch_mod = build_modified_latch(raw_latch, dy, dz, r_hole=1.65)
    so_l_od5 = build_5015_standoff(raw_so_l, 98.91, 117.21, dy, dz, r_insert=2.25, depth_insert=5.50, r_screw=1.70, depth_screw=3.0)
    so_r_od5 = build_5015_standoff(raw_so_r, 154.47, 131.55, dy, dz, r_insert=2.25, depth_insert=5.50, r_screw=1.70, depth_screw=3.0)
    so_l_od4 = build_5015_standoff(raw_so_l, 98.91, 117.21, dy, dz, r_insert=1.80, depth_insert=5.80, r_screw=1.70, depth_screw=3.0)

    # --- 4. Raised Voron Chariot Eddy/Cartographer/Beacon Probe Mount (+5.50 mm) ---
    probe_mod = build_chariot_probe_mount(chariot_meta, dz_probe=dz - VARIANT_A_DZ)

    return {
        "carriage_base": cbase_mod,
        "carriage": carr_mod,
        "carriage_side_grip": carr_sg,
        "[a]_duct": aduct_mod,
        "duct_extension": dext_mod,
        "led_mount": ledm_mod,
        "[a]_probe_mount_eddy_current": probe_mod,
        "[a]_latch": latch_mod,
        "5015_standoff_x2": so_l_od5,
        "5015_standoff_x2 (1)": so_r_od5,
        "5015_standoff_x2_OD5_insert": so_l_od5,
        "5015_standoff_x2_OD4_insert": so_l_od4,
    }


def make_embossed_text_lx(
    y_embed: float = -65.80,
    y_face: float = -66.90,
    z_bot: float = 46.30,
    height: float = 6.00,
    stroke: float = 1.25,
) -> list[TopoDS_Shape]:
    """Builds bold raised geometric strokes for `LX` inside the recessed front nameplate pocket.

    Uses single clean closed polygons for 'L' (6 vertices) and 'X' (12 vertices) with zero
    internal overlapping-box seam lines. Reads left-to-right ('L' at X=[-5.80, -1.20],
    'X' at X=[+0.60, +5.80]) and right-side-up (+Z) on the -Y front face, protruding 0.90 mm
    from the Y=-66.00 pocket floor (0.10 mm sub-flush behind Y_FRONT=-67.00).
    """
    z_top = z_bot + height
    z_mid = z_bot + 0.5 * height

    # Single-polygon 'L' at X=[-5.80, -1.20]
    l_pts = [
        (-5.80, z_bot),
        (-1.20, z_bot),
        (-1.20, z_bot + stroke),
        (-5.80 + stroke, z_bot + stroke),
        (-5.80 + stroke, z_top),
        (-5.80, z_top),
    ]

    # Single-polygon symmetric 'X' at X=[+0.60, +5.80] (~1.23 mm perpendicular stroke width)
    x1, x2 = 0.60, 5.80
    xc = 0.5 * (x1 + x2)  # 3.20
    dx_bar = 1.45
    # Slope dz/dx = height / (x2 - x1 - dx_bar) = 6.00 / 3.75 = 1.60
    slope = height / ((x2 - x1) - dx_bar)
    half_dx_mid = 0.5 * dx_bar          # horizontal half-width at center crossing
    half_dz_mid = 0.5 * dx_bar * slope  # vertical half-height at center crossing
    x_pts = [
        (x1, z_bot),
        (x1 + dx_bar, z_bot),
        (xc, z_mid - half_dz_mid),
        (x2 - dx_bar, z_bot),
        (x2, z_bot),
        (xc + half_dx_mid, z_mid),
        (x2, z_top),
        (x2 - dx_bar, z_top),
        (xc, z_mid + half_dz_mid),
        (x1 + dx_bar, z_top),
        (x1, z_top),
        (xc - half_dx_mid, z_mid),
    ]
    return [
        _make_prism_xz_y(l_pts, y_face, y_embed),
        _make_prism_xz_y(x_pts, y_face, y_embed),
    ]


def build_front_plate_lineux_9mm() -> TopoDS_Shape:
    """Builds dedicated standalone 9 mm Chariot front plate (`front_plate_lineux_9mm`) for Lineux Hotswap.

    - Flat rear build-plate face at `Y=-58.12 mm` (`CHARIOT_FRONT_MATE_Y`) mating `main_carriage_mount_9mm_db`.
    - Flat front Lineux face at `Y=-67.00 mm` (`LINEUX_FP_Y_FRONT`) mating Variant C `carriage_base` & `led_mount`.
    - Keeps 100% compatibility with `main_carriage_mount_9mm_db`:
      * Upper carriage bolts `X=+-6.50, Z=38.36` (M3x10 SHCS, `5.08 mm` clamp flange)
      * Lower carriage bolts `X=+-15.70, Z=15.06` (M3x16 SHCS, `5.08 mm` clamp flange)
      * 9 mm belt-clip pockets `|X|=13.95..25.80, Z=24.00..52.80, Y=-63.60..-58.12`
      * Belt-clip hex driver access holes `X=+-22.05, Z=38.36` (`D=6.40 mm`)
      * MGN12H screw head pockets `X=+-10.00, Z=28.36 & 48.36` (`Y=-59.80..-58.12`)
    - Lineux Hotswap interface:
      * 2x upper M3x5x4 heat-set insert pockets at `X=+-12.50, Z=44.30` for bolt-on `carriage_base`
      * 2x lower M3x5x4 heat-set insert pockets at `X=+-5.25, Z=24.09` for `carriage` + `[a]_duct` + `led_mount`
      * Bottom-center `led_mount` NeoPixel arch recess (`X=[-8.10, +8.10], Y=[-67.50, -60.50], Z=[10.00, 19.80]`)
        plus shallow central bridge relief (`X=[-4.15, +4.15], Y=[-67.50, -66.10], Z=[23.95, 27.10]`)
      * Framed top-center recessed badge pocket (`X=[-8.20, +8.20], Z=[44.20, 54.40]`) with bold embossed `"LX"`
    - Zero Dragon Burner features (no lower duct tabs at `X=+-20.92, Z=-1.75`, no `M3x12` drop-in U-slot or
      `Orbiter2_Mount` step at `Z=54.40`).
    """
    upper = make_box(-27.50, LINEUX_FP_Y_FRONT, 12.00, 27.50, CHARIOT_FRONT_MATE_Y, 58.00)
    leg_r = make_box(12.20, LINEUX_FP_Y_FRONT, 10.00, 25.50, CHARIOT_FRONT_MATE_Y, 16.00)
    leg_l = make_box(-25.50, LINEUX_FP_Y_FRONT, 10.00, -12.20, CHARIOT_FRONT_MATE_Y, 16.00)
    body = fuse_shapes([upper, leg_r, leg_l])

    # Chamfered octagonal badge pocket at top center (X=[-8.20, +8.20], Z=[44.20, 54.40], floor Y=-66.00)
    c_badge = 1.60
    badge_pts = [
        (-8.20 + c_badge, 44.20),
        (8.20 - c_badge, 44.20),
        (8.20, 44.20 + c_badge),
        (8.20, 54.40 - c_badge),
        (8.20 - c_badge, 54.40),
        (-8.20 + c_badge, 54.40),
        (-8.20, 54.40 - c_badge),
        (-8.20, 44.20 + c_badge),
    ]
    cuts: list[TopoDS_Shape] = [
        # 1. Bottom-center led_mount NeoPixel arch recess
        make_box(-8.10, -67.50, 10.00, 8.10, -60.50, 19.80),
        # 2. Shallow led_mount central bridge relief (clears rear locating ridge at Y=-66.41)
        make_box(-4.15, -67.50, 23.95, 4.15, -66.10, 27.10),
        # 3. Recessed top-center nameplate pocket for bold embossed "LX"
        _make_prism_xz_y(badge_pts, -67.50, -66.00),
    ]

    for sx in (-1.0, 1.0):
        # 4. Left/Right 9 mm belt clip clearance pockets (Y=-63.60..-58.12, >=0.35 mm clearance to belt_clip_9mm
        #    while preserving solid 0.38+ mm wall around upper Lineux M3x5x4 bores at X=+-12.50, Z=44.30)
        pocket_pts = [
            (sx * 14.00, CHARIOT_FRONT_MATE_Y + 0.50),
            (sx * 25.80, CHARIOT_FRONT_MATE_Y + 0.50),
            (sx * 25.80, -63.60),
            (sx * 16.70, -63.60),
            (sx * 16.70, -62.20),
            (sx * 14.00, -59.50),
        ]
        if sx < 0:
            pocket_pts = list(reversed(pocket_pts))
        cuts.append(_make_prism_xy_z(pocket_pts, CHARIOT_BELT_CLIP_Z1 - 0.36, CHARIOT_BELT_CLIP_Z2 + 0.44))

        # Belt clip hex-driver access hole through front skin at X=+-22.05, Z=38.36 (D=6.40 mm)
        cuts.append(make_cyl_y(sx * CHARIOT_BELT_CLIP_CLAMP_X, CHARIOT_MGN_CENTER_Z, LINEUX_FP_Y_FRONT - 0.50, -63.00, 3.20))

        # 5. MGN12H M3x8 SHCS head clearance pockets at X=+-10.00, Z=28.36 & 48.36 (Y=-59.80..-58.12)
        cuts.append(make_cyl_y(sx * 10.00, 28.36, -59.80, CHARIOT_FRONT_MATE_Y + 0.50, 3.20))
        cuts.append(make_cyl_y(sx * 10.00, 48.36, -59.80, CHARIOT_FRONT_MATE_Y + 0.50, 3.20))

        # 6. Carriage mounting bolts to main_carriage_mount_9mm_db (5.08 mm flange at Y=-63.20..-58.12):
        #    Upper pair: X=+-6.50, Z=38.36 (M3x10 SHCS)
        cuts.append(make_cyl_y(sx * CHARIOT_UPPER_FP_X, CHARIOT_UPPER_FP_Z, LINEUX_FP_Y_FRONT - 0.50, CHARIOT_FRONT_MATE_Y + 0.50, 1.70))
        cuts.append(make_cyl_y(sx * CHARIOT_UPPER_FP_X, CHARIOT_UPPER_FP_Z, LINEUX_FP_Y_FRONT - 0.50, -63.20, 3.00))
        #    Lower pair: X=+-15.70, Z=15.06 (M3x16 SHCS)
        cuts.append(make_cyl_y(sx * CHARIOT_LOWER_FP_X, CHARIOT_LOWER_FP_Z, LINEUX_FP_Y_FRONT - 0.50, CHARIOT_FRONT_MATE_Y + 0.50, 1.70))
        cuts.append(make_cyl_y(sx * CHARIOT_LOWER_FP_X, CHARIOT_LOWER_FP_Z, LINEUX_FP_Y_FRONT - 0.50, -63.20, 3.00))

        # 7. Upper Lineux carriage_base M3x5x4 brass heat-set inserts at X=+-12.50, Z=44.30:
        #    D=4.50 mm snug bore (4.90 mm deep to Y=-62.10) + D=3.20 mm M3x10 tip clearance to -60.80 + 0.45 mm chamfer
        cuts.append(make_cyl_y(sx * LINEUX_FP_UPPER_X, LINEUX_FP_UPPER_Z, LINEUX_FP_Y_FRONT - 0.50, -62.10, 2.25))
        cuts.append(make_cyl_y(sx * LINEUX_FP_UPPER_X, LINEUX_FP_UPPER_Z, -62.20, -60.80, 1.60))
        cuts.append(
            BRepPrimAPI_MakeCone(
                gp_Ax2(gp_Pnt(sx * LINEUX_FP_UPPER_X, LINEUX_FP_Y_FRONT - 0.05, LINEUX_FP_UPPER_Z), gp_Dir(0, 1, 0)),
                2.70,
                2.25,
                0.45,
            ).Shape()
        )

        # 8. Lower Lineux carriage+[a]_duct+led_mount M3x5x4 brass heat-set inserts at X=+-5.25, Z=24.09:
        #    D=4.50 mm snug bore (6.00 mm deep to Y=-61.00; 5.10 mm solid 360-deg wall behind Y=-66.10 bridge relief)
        #    + D=3.40 mm screw tip clearance to -59.50 + 0.45 mm chamfer at Y=-67.00
        cuts.append(make_cyl_y(sx * LINEUX_FP_LOWER_X, LINEUX_FP_LOWER_Z, LINEUX_FP_Y_FRONT - 0.50, -61.00, 2.25))
        cuts.append(make_cyl_y(sx * LINEUX_FP_LOWER_X, LINEUX_FP_LOWER_Z, -61.10, -59.50, 1.70))
        cuts.append(
            BRepPrimAPI_MakeCone(
                gp_Ax2(gp_Pnt(sx * LINEUX_FP_LOWER_X, LINEUX_FP_Y_FRONT - 0.05, LINEUX_FP_LOWER_Z), gp_Dir(0, 1, 0)),
                2.70,
                2.25,
                0.45,
            ).Shape()
        )

    cut_plate = cut_shapes(body, cuts)
    return fuse_shapes([cut_plate, *make_embossed_text_lx()])


def build_front_plate_lineux_9mm_inserts() -> list[tuple[str, TopoDS_Shape]]:
    """Returns the 4 brass M3x5x4 heat-set insert reference bodies for `front_plate_lineux_9mm` in Chariot frame."""
    ins_path = "cache/chariot_dragon_burner/chariot_M3_Threaded_Insert001.brep"
    raw_ins = load_brep(ins_path) if os.path.exists(ins_path) else None
    specs = [
        ("M3x5x4_Insert_Upper_Left_Lineux", -LINEUX_FP_UPPER_X, LINEUX_FP_Y_FRONT, LINEUX_FP_UPPER_Z),
        ("M3x5x4_Insert_Upper_Right_Lineux", LINEUX_FP_UPPER_X, LINEUX_FP_Y_FRONT, LINEUX_FP_UPPER_Z),
        # Lower inserts seat 0.90 mm sub-flush (Y=-66.10) behind the led_mount upper bridge relief
        ("M3x5x4_Insert_Lower_Left_Lineux", -LINEUX_FP_LOWER_X, -66.10, LINEUX_FP_LOWER_Z),
        ("M3x5x4_Insert_Lower_Right_Lineux", LINEUX_FP_LOWER_X, -66.10, LINEUX_FP_LOWER_Z),
    ]
    out: list[tuple[str, TopoDS_Shape]] = []
    for name, tx, ty, tz in specs:
        if raw_ins is not None:
            # Source insert flat face sits at -Y = -58.122, centered at (6.500, -56.122, 58.563)
            sh = translate_shape(raw_ins, tx - 6.500, ty - (-58.122), tz - 58.563)
        else:
            sh = cut_shapes(
                make_cyl_y(tx, tz, ty, ty + 4.000, 2.50),
                [make_cyl_y(tx, tz, ty - 0.100, ty + 4.100, 1.50)],
            )
        out.append((name, sh))
    return out


def build_variant_chariot_9mm_universal_parts(carriage_meta: dict) -> dict[str, TopoDS_Shape]:
    """Builds `Variant_C_Chariot_9mm_Universal_14.5mm` (bolt-on Lineux adapter on `front_plate_lineux_9mm`).

    - Offset `(dY=-14.5 mm, dZ=+13.0 mm)` seats `carriage_base`'s rear face flush (`Y=155.00 mm`) against
      `front_plate_lineux_9mm` (`Y=155.01..163.89 mm`), elevates `duct_extension` cleanly above
      `main_carriage_mount_9mm_db` (`Zmax=85.02 mm`), and places Rapido HF nozzle `2.30 mm` below
      `[a]_probe_mount_cartographer_db`'s Cartographer V3 coil (`Z=12.16 mm`).
    - Bolts to `front_plate_lineux_9mm`'s upper M3x5x4 inserts at `(114.20/139.20, Z=64.26)` using
      2x `M3x10` SHCS in front counterbores (`4.00 mm` clamp flange), and `carriage` + `[a]_duct` +
      `led_mount` bolt into the lower M3x5x4 inserts at `(121.45/131.95, Z=44.05)`.
    - Reuses all Iteration 6.4/7.1 Variant A printed Lineux parts rigidly shifted by `(0, -0.50, +5.00)`.
    """
    dy, dz = CHARIOT_9MM_DY, CHARIOT_9MM_DZ
    raw_cbase = load_brep(carriage_meta["carriage_base"]["brep"])
    raw_carr = load_brep(carriage_meta["carriage"]["brep"])
    raw_aduct = load_brep(carriage_meta["[a]_duct"]["brep"])
    raw_dext = load_brep(carriage_meta["duct_extension"]["brep"])
    raw_ledm = load_brep(carriage_meta["led_mount"]["brep"])
    raw_latch = load_brep(carriage_meta["[a]_latch"]["brep"])
    raw_so_l = load_brep(carriage_meta["5015_standoff_x2"]["brep"])
    raw_so_r = load_brep(carriage_meta["5015_standoff_x2 (1)"]["brep"])

    front_y = 160.10 + dy       # 145.60 mm (100% flat front face mating carriage)
    base_rear_y = 169.50 + dy   # 155.00 mm (flat rear face mating front_plate_universal_9mm)
    aduct_top_z = 44.82 + dz    # 57.82 mm (100% flat top face of [a]_duct)
    leg_bot_z = 38.32 + dz      # 51.32 mm

    # --- 1. Thin 9.40 mm Bolt-On `carriage_base` ---
    cbase_sh = translate_shape(raw_cbase, 0, dy, dz)
    box_upper = make_box(103.00, front_y, 75.00, 150.00, base_rear_y + 0.10, 100.00)
    upper_cbase = BRepAlgoAPI_Common(cbase_sh, box_upper).Shape()

    plug_l = make_box(103.70, front_y, 75.00, 119.00, base_rear_y, 91.00)
    plug_r = make_box(134.00, front_y, 75.00, 149.70, base_rear_y, 92.00)

    boss_l_fr = make_cyl_y(111.98, 81.569 + dz, front_y, base_rear_y - 5.40, 2.50)
    boss_l_ramp = BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(111.98, base_rear_y - 5.45, 81.569 + dz), gp_Dir(0, 1, 0)), 2.50, 3.05, 0.55
    ).Shape()
    boss_l_rear = make_cyl_y(111.98, 81.569 + dz, base_rear_y - 4.95, base_rear_y, 3.05)
    boss_gp_fr = make_cyl_y(114.93, 79.770 + dz, front_y, base_rear_y - 4.70, 2.80)
    lower_core = make_box(103.70, front_y, leg_bot_z, 149.70, base_rear_y, 75.00)

    # Right-side Iteration 7.1 external wire raceway (Z=58.00..93.00)
    race_vc_body, race_vc_cuts, race_vc_tabs = _make_right_wire_raceway(
        x_attach=149.40,
        x_chan_in=150.60,
        x_chan_out=153.60,
        x_outer=154.80,
        y_front=front_y,
        y_rear=base_rear_y,
        z_bot=58.00,
        z_top=93.00,
        tie_zs=(61.50, 75.50, 89.00),
        tab_zs=(68.50, 82.25),
    )

    cbase_solid = fuse_shapes([
        upper_cbase, plug_l, plug_r, boss_l_fr, boss_l_ramp, boss_l_rear, boss_gp_fr,
        lower_core, race_vc_body,
    ])

    r_ins = 2.25
    r_hole = 1.70
    cut_mot_raw = make_cyl_y(122.760, 99.190 + dz, front_y - 1.0, base_rear_y + 1.0, 18.80)
    protect_l_fr = make_cyl_y(111.98, 81.569 + dz, front_y - 2.0, base_rear_y - 5.40, 2.50)
    protect_l_ramp = BRepPrimAPI_MakeCone(
        gp_Ax2(gp_Pnt(111.98, base_rear_y - 5.45, 81.569 + dz), gp_Dir(0, 1, 0)), 2.50, 3.05, 0.55
    ).Shape()
    protect_l_rear = make_cyl_y(111.98, 81.569 + dz, base_rear_y - 4.95, base_rear_y + 2.0, 3.05)
    protect_gp_fr = make_cyl_y(114.93, 79.770 + dz, front_y - 2.0, base_rear_y - 4.70, 2.80)
    cut_mot = cut_shapes(cut_mot_raw, [protect_l_fr, protect_l_ramp, protect_l_rear, protect_gp_fr])

    cbase_cuts = [
        # Bottom arch clearance for [a]_duct (top Z=57.82 mm)
        make_box(105.90, front_y - 0.5, 40.00, 147.50, base_rear_y + 0.50, aduct_top_z),
        # Sealed vertical internal air duct (7.00 x 14.04 mm)
        make_box(119.68, front_y + 1.20, 49.00, 133.72, front_y + 8.20, 75.10),
        # Top receiving socket for duct_extension male spigot
        make_box(119.50, base_rear_y - 2.00, 73.60 + dz, 133.90, base_rear_y + 1.00, 79.80 + dz),
        # Right-side v37 X-endstop switch & wiring tunnel (above fp_univ Zmax=77.96)
        make_box(134.60, front_y - 1.0, 84.80, 147.80, base_rear_y + 1.0, 91.30),
        # 2x Front-counterbored M3x10 SHCS bores into front_plate_universal_9mm DB inserts (114.20/139.20, Z=64.26)
        make_cyl_y(114.20, 64.26, front_y - 1.0, base_rear_y + 1.0, r_hole),
        make_cyl_y(114.20, 64.26, front_y - 1.0, front_y + 5.40, 3.10),
        make_cyl_y(139.20, 64.26, front_y - 1.0, base_rear_y + 1.0, r_hole),
        make_cyl_y(139.20, 64.26, front_y - 1.0, front_y + 5.40, 3.10),
        # 2x Upper carriage/carriage_side_grip M3x5x4 inserts at (111.20/142.20, Z=78.02) + 0.45 mm chamfers
        make_cyl_y(111.20, 78.02, front_y - 1.0, front_y + 5.50, r_ins),
        make_cyl_y(142.20, 78.02, front_y - 1.0, front_y + 5.50, r_ins),
        BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(111.20, front_y - 0.05, 78.02), gp_Dir(0, 1, 0)), r_ins + 0.45, r_ins, 0.45).Shape(),
        BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(142.20, front_y - 0.05, 78.02), gp_Dir(0, 1, 0)), r_ins + 0.45, r_ins, 0.45).Shape(),
        # 2x Lower wing carriage M3x5x4 inserts (G) at (106.20/147.20, Z=49.319+dz=62.319) + 0.45 mm chamfers
        make_cyl_y(106.20, 49.319 + dz, front_y - 1.0, front_y + 5.50, r_ins),
        make_cyl_y(147.20, 49.319 + dz, front_y - 1.0, front_y + 5.50, r_ins),
        BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(106.20, front_y - 0.05, 49.319 + dz), gp_Dir(0, 1, 0)), r_ins + 0.45, r_ins, 0.45).Shape(),
        BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(147.20, front_y - 0.05, 49.319 + dz), gp_Dir(0, 1, 0)), r_ins + 0.45, r_ins, 0.45).Shape(),
        # Split left v37 inserts (H1/H2) + right bore (H3)
        make_cyl_y(111.98, 81.569 + dz, base_rear_y - 4.50, base_rear_y + 1.00, r_ins),
        make_cyl_y(114.93, 79.770 + dz, front_y - 1.0, front_y + 4.50, r_ins),
        make_cyl_y(141.42, 81.569 + dz, front_y - 1.0, base_rear_y + 1.00, r_hole),
        # Side [a]_duct M3 clearance holes (Z=54.569, Y=150.30)
        make_cyl_x(101.00, 111.00, 150.30, 41.569 + dz, r_hole),
        make_cyl_x(142.40, 152.40, 150.30, 41.569 + dz, r_hole),
        # NEMA 14 motor rotation cut + lower-left ear cut + raceway trough/zip-ties
        cut_mot,
        make_box(98.00, front_y - 1.0, 93.00, 108.50, base_rear_y + 1.0, 108.00),
        *race_vc_cuts,
    ]
    cbase_body = cut_shapes(cbase_solid, cbase_cuts)

    # Pre-hollowed downward male sealing spigot lip (telescoping into [a]_duct throat)
    spig_outer = make_box(118.90, front_y + 0.40, aduct_top_z - 2.00, 134.50, front_y + 9.00, aduct_top_z + 1.50)
    spig_step = cut_shapes(
        spig_outer,
        [
            make_box(118.00, front_y, aduct_top_z - 2.50, 120.05, front_y + 9.50, aduct_top_z),
            make_box(133.35, front_y, aduct_top_z - 2.50, 135.50, front_y + 9.50, aduct_top_z),
            make_box(119.75, front_y, aduct_top_z - 2.50, 133.65, front_y + 1.55, aduct_top_z),
            make_box(119.75, front_y + 7.85, aduct_top_z - 2.50, 133.65, front_y + 9.50, aduct_top_z),
            make_box(121.25, front_y + 2.75, aduct_top_z - 3.00, 132.15, front_y + 6.65, aduct_top_z + 2.50),
        ],
    )
    cbase_mod = cbase_body
    for feat in [spig_step, *race_vc_tabs]:
        f_cbase = BRepAlgoAPI_Fuse(cbase_mod, feat)
        f_cbase.SetFuzzyValue(1e-3)
        f_cbase.Build()
        cbase_mod = f_cbase.Shape()

    # --- 2. Reusable Shifted Iteration 6.4 / 7.1 Lineux Parts (d_y_va=-0.50, d_z_va=+5.00) ---
    d_y_va = dy - VARIANT_A_DY  # -0.50 mm
    d_z_va = dz - VARIANT_A_DZ  # +5.00 mm
    carr_va, carr_sg_va = build_lineux_carriage_pair(
        raw_carr, standoff_xs=(111.200, 142.200), standoff_z_va=73.019
    )
    carr_mod = translate_shape(carr_va, 0.0, d_y_va, d_z_va)
    carr_sg = translate_shape(carr_sg_va, 0.0, d_y_va, d_z_va)
    aduct_mod = translate_shape(build_extended_duct_variant_a(raw_aduct, VARIANT_A_DY, VARIANT_A_DZ), 0.0, d_y_va, d_z_va)
    dext_mod = build_shifted_duct_extension(raw_dext, dy, dz, include_ear_notches=False)
    ledm_mod = translate_shape(build_led_mount(raw_ledm, VARIANT_A_DY, VARIANT_A_DZ), 0.0, d_y_va, d_z_va)
    latch_mod = build_modified_latch(raw_latch, dy, dz, r_hole=1.65)
    so_l_od5 = build_5015_standoff(raw_so_l, 98.91, 117.21, dy, dz, r_insert=2.25, depth_insert=5.50, r_screw=1.70, depth_screw=3.0)
    so_r_od5 = build_5015_standoff(raw_so_r, 154.47, 131.55, dy, dz, r_insert=2.25, depth_insert=5.50, r_screw=1.70, depth_screw=3.0)
    so_l_od4 = build_5015_standoff(raw_so_l, 98.91, 117.21, dy, dz, r_insert=1.80, depth_insert=5.80, r_screw=1.70, depth_screw=3.0)
    fp_lineux_mod = translate_shape(build_front_plate_lineux_9mm(), *CHARIOT_TO_LINEUX_VEC)

    return {
        "front_plate_lineux_9mm": fp_lineux_mod,
        "carriage_base": cbase_mod,
        "carriage": carr_mod,
        "carriage_side_grip": carr_sg,
        "[a]_duct": aduct_mod,
        "duct_extension": dext_mod,
        "led_mount": ledm_mod,
        "[a]_latch": latch_mod,
        "5015_standoff_x2": so_l_od5,
        "5015_standoff_x2 (1)": so_r_od5,
        "5015_standoff_x2_OD5_insert": so_l_od5,
        "5015_standoff_x2_OD4_insert": so_l_od4,
    }


def export_stl(shape: TopoDS_Shape, path: str) -> None:
    from src.chariot_dragon_burner.generator import _stitch_paired_boundary_loops

    os.makedirs(os.path.dirname(path), exist_ok=True)
    BRepTools.Clean_s(shape)
    BRepMesh_IncrementalMesh(shape, 0.015, False, 0.10, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    writer.Write(shape, path)
    m = trimesh.load(path)
    if isinstance(m, trimesh.Trimesh):
        parts = m.split(only_watertight=False)
        if len(parts) > 1:
            main_part = max(parts, key=lambda p: len(p.faces))
            main_part.export(path)
            m = main_part
        if not m.is_watertight:
            trimesh.repair.fill_holes(m)
            if not m.is_watertight:
                _stitch_paired_boundary_loops(m)
            if m.is_watertight:
                m.export(path)


def create_xde_doc():
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.InitDocument(doc)
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    return doc, shape_tool, color_tool


def add_colored_part(shape_tool, color_tool, shape: TopoDS_Shape, name: str, rgb: list[float] | None):
    lbl = shape_tool.AddShape(shape, False)
    TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(name))
    c = rgb if rgb is not None else [0.55, 0.58, 0.62]
    col = Quantity_Color(c[0], c[1], c[2], Quantity_TOC_RGB)
    color_tool.SetColor(lbl, col, XCAFDoc_ColorGen)
    color_tool.SetColor(lbl, col, XCAFDoc_ColorSurf)
    return lbl


def write_xde_step(doc: TDocStd_Document, path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    writer = STEPCAFControl_Writer()
    writer.SetColorMode(True)
    writer.SetNameMode(True)
    writer.Transfer(doc)
    status = writer.Write(path)
    if status != IFSelect_RetDone:
        raise RuntimeError(f"Failed to write STEP file: {path}")


def export_single_part_step(shape: TopoDS_Shape, name: str, rgb: list[float], path: str) -> None:
    doc, shape_tool, color_tool = create_xde_doc()
    add_colored_part(shape_tool, color_tool, shape, name, rgb)
    write_xde_step(doc, path)


def export_assembly_step(
    variant_name: str,
    mod_parts: dict[str, TopoDS_Shape],
    dy: float,
    dz: float,
    carriage_meta: dict,
    siboor_meta: dict,
    tool_meta: dict,
    include_tool: bool,
    out_path: str,
    use_side_grip: bool = False,
    chariot_meta: dict | None = None,
    chariot_9mm: bool = False,
) -> None:
    doc, shape_tool, color_tool = create_xde_doc()

    # 1. Fixed Rail & Extrusion Hardware (world coordinates):
    stationary_parts = ["mgn 12h", "mgn 12h rails 250mm", "2020 Extrusion", "A Belt", "B Belt"]
    for pname in stationary_parts:
        if pname in carriage_meta:
            sh = load_brep(carriage_meta[pname]["brep"])
            add_colored_part(shape_tool, color_tool, sh, pname, carriage_meta[pname]["color"])

    # 2. Fixed Carrier Hardware: Voron Chariot 9mm (Option C), Stock Voron Chariot (Option B), or Siboor CNC (Option A)
    if chariot_meta is not None:
        if chariot_9mm:
            db_gen_dir = "cache/chariot_dragon_burner/generated"
            chariot_9mm_specs = [
                ("main_carriage_mount_9mm_db", COLOR_PRIMARY),
                ("carriage_clamp_04i_db", COLOR_PRIMARY),
                ("belt_clip_9mm_r", COLOR_ACCENT),
                ("belt_clip_9mm_l", COLOR_ACCENT),
                ("belt_clip_insert_9mm_r", COLOR_PRIMARY),
                ("belt_clip_insert_9mm_l", COLOR_PRIMARY),
                ("probe_mount_cartographer_db", COLOR_ACCENT),
            ]
            for bname, bcol in chariot_9mm_specs:
                sh = translate_shape(load_brep(f"{db_gen_dir}/{bname}.brep"), *CHARIOT_TO_LINEUX_VEC)
                lbl_name = "[a]_probe_mount_cartographer_db" if bname == "probe_mount_cartographer_db" else bname
                add_colored_part(shape_tool, color_tool, sh, lbl_name, bcol)
            for iname, ish in build_front_plate_lineux_9mm_inserts():
                add_colored_part(
                    shape_tool,
                    color_tool,
                    translate_shape(ish, *CHARIOT_TO_LINEUX_VEC),
                    iname,
                    [0.85, 0.65, 0.18],
                )
            chariot_keep_prefixes = (
                "MakerBeam_XL_T_Slot_Nut",
                "M3-Washer",
                "M3x8-BHCS",
                "M3x16-SHCS",
                "M3x6-BHCS",
                "M3x8-SHCS",
                "Omron_D2F_Microswitch",
            )
            beacon_dz = 5.00
        else:
            chariot_keep_prefixes = (
                "main_carriage_mount",
                "carriage_clamp_00i",
                "[a]_belt_clip",
                "MakerBeam_XL_T_Slot_Nut",
                "M3-Washer",
                "M3x8-BHCS",
                "M3x30-SHCS",
                "M3x16-SHCS",
                "M3x6-BHCS",
                "M3x8-SHCS",
                "Omron_D2F_Microswitch",
            )
            beacon_dz = dz - VARIANT_A_DZ
        # Skip replaced/mid/obsolete hardware: front_plate, mid M3x8-SHCS__4..7, top CW2 M3x16__2..3, beacon screws__2..3
        chariot_skip_exact = {
            "M3x8-SHCS__4",
            "M3x8-SHCS__5",
            "M3x8-SHCS__6",
            "M3x8-SHCS__7",
            "M3x16-SHCS__2",
            "M3x16-SHCS__3",
            "M3x8-BHCS__2",
            "M3x8-BHCS__3",
        }
        for cname, cinfo in chariot_meta.items():
            if cname in chariot_skip_exact:
                continue
            if cname.startswith(("BeaconG_LP",)):
                sh = translate_shape(load_brep(cinfo["brep"]), 0.0, 0.0, beacon_dz)
                add_colored_part(shape_tool, color_tool, sh, f"chariot_{cname}", cinfo["color"])
            elif cname.startswith(chariot_keep_prefixes):
                sh = load_brep(cinfo["brep"])
                add_colored_part(shape_tool, color_tool, sh, f"chariot_{cname}", cinfo["color"])
    else:
        for sname, sinfo in siboor_meta.items():
            sh = translate_shape(load_brep(sinfo["brep"]), *SIBOOR_TO_LINEUX_VEC)
            part_label = "siboorCNC" if sname == "Component414" else f"siboor_{sname}"
            add_colored_part(shape_tool, color_tool, sh, part_label, sinfo["color"])

    # 3. Modified Parts for this Variant:
    for mname, mshape in mod_parts.items():
        if mname.endswith("_insert"):
            continue
        if mname == "carriage_side_grip" and not use_side_grip:
            continue
        if mname == "carriage" and use_side_grip:
            continue
        col = COLOR_ACCENT if mname.startswith("[a]_") else COLOR_PRIMARY
        add_colored_part(shape_tool, color_tool, mshape, mname, col)

    # 4. All Unmodified Lineux Carriage Parts (including 5015_standoff_x2 and 5015_adapter!)
    # Shift together by (dy, dz) so 5015_standoff_x2 stays 100% stock length (37.76 mm = 18 mm behind stepper)!
    skip_parts = set(stationary_parts) | set(mod_parts.keys()) | {
        "carriage_base",
        "klicky_mount",
        "btt_eddy_mount",
        "cartographer_mount",
        "led_mount",
        "5015_standoff_x2",
        "5015_standoff_x2 (1)",
        "5015_adapter_12mm_ziptie",
    }
    for cname, cinfo in carriage_meta.items():
        if cname in skip_parts:
            continue
        sh = translate_shape(load_brep(cinfo["brep"]), 0, dy, dz)
        add_colored_part(shape_tool, color_tool, sh, cname, cinfo["color"])

    # 5. Optional LineuxTool Assembly (shifted by the same dy, dz):
    if include_tool:
        for tname, tinfo in tool_meta.items():
            sh = translate_shape(load_brep(tinfo["brep"]), 0, dy, dz)
            add_colored_part(shape_tool, color_tool, sh, tname, tinfo["color"])

    write_xde_step(doc, out_path)


def export_all_variants():
    t0 = time.time()
    with open(f"{CACHE_DIR}/siboor_meta.json", "r", encoding="utf-8") as f:
        siboor_meta = json.load(f)
    with open(f"{CACHE_DIR}/carriage_meta.json", "r", encoding="utf-8") as f:
        carriage_meta = json.load(f)
    with open(f"{CACHE_DIR}/tool_meta.json", "r", encoding="utf-8") as f:
        tool_meta = json.load(f)
    with open(f"{CACHE_DIR}/chariot_meta.json", "r", encoding="utf-8") as f:
        chariot_meta = json.load(f)

    # Clean old variant directories if present (ignore handle locks if user has folder open in Explorer)
    if os.path.exists(OUTPUT_ROOT):
        for entry in os.listdir(OUTPUT_ROOT):
            full_p = os.path.join(OUTPUT_ROOT, entry)
            if os.path.isdir(full_p) and entry.startswith("Variant_"):
                try:
                    shutil.rmtree(full_p)
                except PermissionError:
                    pass

    variants = [
        (
            "Variant_A_Separate_Carriage_Base_14mm",
            build_variant_a_parts(carriage_meta),
            VARIANT_A_DY,
            VARIANT_A_DZ,
            None,
            "Siboor_Lineux",
            False,
        ),
        (
            "Variant_B_Voron_Chariot_11.5mm",
            build_variant_chariot_parts(carriage_meta, chariot_meta),
            CHARIOT_DY,
            CHARIOT_DZ,
            chariot_meta,
            "Chariot_Lineux",
            False,
        ),
        (
            "Variant_C_Chariot_9mm_Universal_14.5mm",
            build_variant_chariot_9mm_universal_parts(carriage_meta),
            CHARIOT_9MM_DY,
            CHARIOT_9MM_DZ,
            chariot_meta,
            "Chariot_9mm_Universal_Lineux",
            True,
        ),
    ]

    from src.chariot_dragon_burner.generator import place_flat_on_bed

    fp_lineux_inserts_lineux = [
        (iname, translate_shape(ish, *CHARIOT_TO_LINEUX_VEC))
        for iname, ish in build_front_plate_lineux_9mm_inserts()
    ]

    gen_cache_dir = f"{CACHE_DIR}/generated"
    os.makedirs(gen_cache_dir, exist_ok=True)

    for vname, vparts, dy, dz, v_chariot_meta, asm_prefix, v_chariot_9mm in variants:
        print(f"\n=== Exporting {vname} (dY={dy} mm, dZ=+{dz} mm) ===")
        cad_dir = os.path.join(OUTPUT_ROOT, vname, "CAD")
        stl_dir = os.path.join(OUTPUT_ROOT, vname, "STL")
        os.makedirs(cad_dir, exist_ok=True)
        os.makedirs(stl_dir, exist_ok=True)

        for pname, pshape in vparts.items():
            if pname == "5015_standoff_x2 (1)":
                continue
            nsolids = count_solids(pshape)
            bb = get_bbox(pshape)
            print(f"  {pname:28s} | solids={nsolids} | bbox={bb}")

            safe_name = pname.replace("[a]_", "a_").replace(" ", "_")
            save_brep(pshape, f"{gen_cache_dir}/{vname}_{safe_name}.brep")

            col = COLOR_ACCENT if pname.startswith("[a]_") else COLOR_PRIMARY
            step_path = os.path.join(cad_dir, f"{pname}.step")
            if pname == "front_plate_lineux_9mm":
                doc_fp, st_fp, ct_fp = create_xde_doc()
                add_colored_part(st_fp, ct_fp, pshape, pname, col)
                for iname, ish in fp_lineux_inserts_lineux:
                    add_colored_part(st_fp, ct_fp, ish, iname, [0.85, 0.65, 0.18])
                write_xde_step(doc_fp, step_path)
            else:
                export_single_part_step(pshape, pname, col, step_path)
            stl_shape = (
                place_flat_on_bed(pshape, (0, 0, 0), (1, 0, 0), -90.0)
                if pname == "front_plate_lineux_9mm"
                else pshape
            )
            export_stl(stl_shape, os.path.join(stl_dir, f"{pname}.stl"))

        asm_no_tool = os.path.join(cad_dir, f"{asm_prefix}_Carriage_Assembly.step")
        export_assembly_step(
            vname, vparts, dy, dz, carriage_meta, siboor_meta, tool_meta, False, asm_no_tool,
            chariot_meta=v_chariot_meta, chariot_9mm=v_chariot_9mm,
        )

        asm_with_tool = os.path.join(cad_dir, f"{asm_prefix}_Carriage_With_Tool_Assembly.step")
        export_assembly_step(
            vname, vparts, dy, dz, carriage_meta, siboor_meta, tool_meta, True, asm_with_tool,
            chariot_meta=v_chariot_meta, chariot_9mm=v_chariot_9mm,
        )

        if "carriage_side_grip" in vparts:
            asm_sg_tool = os.path.join(cad_dir, f"{asm_prefix}_Carriage_SideGrip_With_Tool_Assembly.step")
            export_assembly_step(
                vname,
                vparts,
                dy,
                dz,
                carriage_meta,
                siboor_meta,
                tool_meta,
                True,
                asm_sg_tool,
                use_side_grip=True,
                chariot_meta=v_chariot_meta,
                chariot_9mm=v_chariot_9mm,
            )

    print(f"\nAll variants generated and exported in {time.time() - t0:.2f}s")


if __name__ == "__main__":
    export_all_variants()
