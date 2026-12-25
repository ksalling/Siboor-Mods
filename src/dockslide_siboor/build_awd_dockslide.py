"""Pure Parametric OCCT CAD Generator for Lineux-Hotswap Belt-Driven DockSlide v3
remixed for Siboor Voron Trident June 350 AWD with a 300 mm Hat.

All remixed brackets are constructed 100% parametrically in OpenCASCADE from exact
measured functional coordinates (zero dirty Fusion-360 B-Rep booleans), guaranteeing
single-manifold watertight solids (`solids=1, watertight=True, is_volume=True`).

Canonical Trident 350 Coordinate Frame:
  X = 0 : frame X-centerline (Left -X, Right +X)
  Y = 0 : front outer face of MAIN Trident 2020 frame (+Y toward rear)
  Z = 0 : top outer face of MAIN Trident upper 2020 extrusions (+Z into 300 mm hat)

Outputs:
  Siboor Lineux Mod/DockSlide_Trident_350_AWD_300mmHat/CAD/*.step
  Siboor Lineux Mod/DockSlide_Trident_350_AWD_300mmHat/STL/*.stl
"""

from __future__ import annotations

import json
import math
import os

import trimesh
from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Builder
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepBuilderAPI import (
    BRepBuilderAPI_MakeFace,
    BRepBuilderAPI_MakePolygon,
    BRepBuilderAPI_Transform,
)
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
)
from OCP.BRepTools import BRepTools
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.GProp import GProp_GProps
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

# ---------------------------------------------------------------------------
# Parametric Design Constants (Siboor Trident 350 AWD + 300 mm Hat)
# ---------------------------------------------------------------------------
HAT_HEIGHT = 300.0
POST_Z_BOT = -65.0        # +7.0 mm clear above Siboor AWD motor top Z=-72.0
POST_Z_TOP = HAT_HEIGHT   # +300.0 (flush with top of hat)
POST_Y_FRONT = 22.0       # +2.0 mm behind main front_top_2020 (Y=0..20)
POST_Y_BACK = 42.0
POST_X_OUTER = 235.0      # flush against left/right_top_2020 inner face
POST_X_INNER = 215.0

# Standard off-the-shelf 250 mm MGN9C rails on inner faces of rail posts
RAIL_Z_BOT = -15.0
RAIL_Z_TOP = 235.0
RAIL_Y_CENTER = 32.0

# Belt & pulley centerline (matches stock DockSlide v3 offset +22.74 mm from post inner face)
BELT_X_CENTER = -192.26
IDLER_Z_CENTER = -46.0
MOTOR_Z_CENTER = 259.0
MGN9C_DOCK_Z_CENTER = -0.5

# Narrowed 2020 crossbar (345 mm, X = -172.5 .. +172.5)
CROSSBAR_HALF_LEN = 172.5
CROSSBAR_Z_DOCK_BOT = -150.0
CROSSBAR_Z_DOCK_TOP = -130.0
CROSSBAR_Z_STOW_BOT = 71.0
CROSSBAR_Z_STOW_TOP = 91.0

# Dock placement (8x Voron Dock v14, Standard hotend, 39.0 mm pitch)
NUM_TOOLS = 8
TOOL_PITCH = 39.0

# Output directories
OUT_BASE = os.path.join("Siboor Lineux Mod", "DockSlide_Trident_350_AWD_300mmHat")
OUT_CAD = os.path.join(OUT_BASE, "CAD")
OUT_STL = os.path.join(OUT_BASE, "STL")
os.makedirs(OUT_CAD, exist_ok=True)
os.makedirs(OUT_STL, exist_ok=True)

# Colors (RGB 0..1)
COL_PRIMARY = (0.14, 0.14, 0.15)
COL_ACCENT = (0.78, 0.10, 0.10)
COL_ALU = (0.72, 0.74, 0.76)
COL_RAIL = (0.48, 0.50, 0.54)
COL_AWD_CNC = (0.62, 0.12, 0.12)
COL_MOTOR = (0.20, 0.22, 0.24)
COL_DOCK = (0.22, 0.24, 0.27)
COL_HAT_ALU = (0.60, 0.68, 0.78)
COL_BED = (0.85, 0.74, 0.32)
COL_BELT = (0.10, 0.10, 0.10)


# ---------------------------------------------------------------------------
# OCCT Helpers
# ---------------------------------------------------------------------------
def load_brep(path: str) -> TopoDS_Shape:
    sh = TopoDS_Shape()
    if not BRepTools.Read_s(sh, path, BRep_Builder()):
        raise RuntimeError(f"Failed to read BREP: {path}")
    return sh


def translate(sh: TopoDS_Shape, dx: float, dy: float, dz: float) -> TopoDS_Shape:
    tr = gp_Trsf()
    tr.SetTranslation(gp_Vec(dx, dy, dz))
    return BRepBuilderAPI_Transform(sh, tr, True).Shape()


def mirror_x(sh: TopoDS_Shape) -> TopoDS_Shape:
    tr = gp_Trsf()
    tr.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)))
    return BRepBuilderAPI_Transform(sh, tr, True).Shape()


def rotate_axis(sh: TopoDS_Shape, pnt: tuple[float, float, float], axis: tuple[float, float, float], deg: float) -> TopoDS_Shape:
    tr = gp_Trsf()
    tr.SetRotation(gp_Ax1(gp_Pnt(*pnt), gp_Dir(*axis)), math.radians(deg))
    return BRepBuilderAPI_Transform(sh, tr, True).Shape()


def box(x0: float, y0: float, z0: float, x1: float, y1: float, z1: float) -> TopoDS_Shape:
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def cyl(px: float, py: float, pz: float, dx: float, dy: float, dz: float, radius: float, length: float) -> TopoDS_Shape:
    ax = gp_Ax2(gp_Pnt(px, py, pz), gp_Dir(dx, dy, dz))
    return BRepPrimAPI_MakeCylinder(ax, radius, length).Shape()


def prism_xz(pts_xz: list[tuple[float, float]], y0: float, y1: float) -> TopoDS_Shape:
    poly = BRepBuilderAPI_MakePolygon()
    for x, z in pts_xz:
        poly.Add(gp_Pnt(x, y0, z))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire(), True).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, y1 - y0, 0.0)).Shape()


def fuse(a: TopoDS_Shape, b: TopoDS_Shape) -> TopoDS_Shape:
    op = BRepAlgoAPI_Fuse(a, b)
    op.Build()
    if not op.IsDone():
        raise RuntimeError("Fuse failed")
    return op.Shape()


def cut(a: TopoDS_Shape, b: TopoDS_Shape) -> TopoDS_Shape:
    op = BRepAlgoAPI_Cut(a, b)
    op.Build()
    if not op.IsDone():
        raise RuntimeError("Cut failed")
    return op.Shape()


def unify(sh: TopoDS_Shape) -> TopoDS_Shape:
    u = ShapeUpgrade_UnifySameDomain(sh, True, True, False)
    u.Build()
    return u.Shape()


def shape_stats(sh: TopoDS_Shape) -> tuple[int, float, list[float]]:
    exp = TopExp_Explorer(sh, TopAbs_SOLID)
    n = 0
    while exp.More():
        n += 1
        exp.Next()
    gp_props = GProp_GProps()
    BRepGProp.VolumeProperties_s(sh, gp_props)
    bb = Bnd_Box()
    BRepBndLib.AddOptimal_s(sh, bb)
    b = [round(v, 3) for v in bb.Get()] if not bb.IsVoid() else []
    return n, round(gp_props.Mass(), 2), b


def export_step(sh: TopoDS_Shape, path: str) -> None:
    w = STEPControl_Writer()
    w.Transfer(sh, STEPControl_AsIs)
    w.Write(path)


def export_stl_print_ready(sh: TopoDS_Shape, path: str, rot_fn=None) -> dict:
    ps = rot_fn(sh) if rot_fn else sh
    bb = Bnd_Box()
    BRepBndLib.AddOptimal_s(ps, bb)
    x0, y0, z0, x1, y1, z1 = bb.Get()
    ps = translate(ps, -0.5 * (x0 + x1), -0.5 * (y0 + y1), -z0)

    BRepMesh_IncrementalMesh(ps, 0.04, False, 0.25, True)
    sw = StlAPI_Writer()
    sw.ASCIIMode = False
    sw.Write(ps, path)

    m = trimesh.load(path, force="mesh")
    m.merge_vertices()
    if m.volume < 0:
        m.invert()
    m.export(path)
    return {
        "stl": path,
        "watertight": bool(m.is_watertight),
        "is_volume": bool(m.is_volume),
        "bodies": int(len(m.split(only_watertight=False))),
        "volume_mm3": round(float(m.volume), 1),
        "extents": [round(float(v), 2) for v in m.extents],
        "z_bounds": [round(float(m.bounds[0, 2]), 3), round(float(m.bounds[1, 2]), 3)],
        "faces": int(len(m.faces)),
    }


def save_part(name: str, sh: TopoDS_Shape, print_rot=None, color=COL_PRIMARY) -> dict:
    sh = unify(sh)
    n_sol, vol, bb = shape_stats(sh)
    step_path = os.path.join(OUT_CAD, f"{name}.step")
    stl_path = os.path.join(OUT_STL, f"{name}.stl")
    export_step(sh, step_path)
    stl_info = export_stl_print_ready(sh, stl_path, rot_fn=print_rot)
    print(
        f"  [{name}] solids={n_sol} vol={vol:.1f} mm3 canon={bb} | "
        f"STL wt={stl_info['watertight']} bodies={stl_info['bodies']} ext={stl_info['extents']} z={stl_info['z_bounds']}",
        flush=True,
    )
    assert n_sol == 1, f"{name}: expected 1 solid, got {n_sol}"
    assert stl_info["watertight"], f"{name}: STL not watertight!"
    assert stl_info["is_volume"], f"{name}: STL not valid volume!"
    assert stl_info["bodies"] == 1, f"{name}: expected 1 STL body, got {stl_info['bodies']}"
    return {
        "name": name,
        "solids": n_sol,
        "volume_mm3": vol,
        "canonical_bbox": bb,
        "step": step_path,
        "color": list(color),
        **stl_info,
    }


def lay_y_front_down(sh: TopoDS_Shape) -> TopoDS_Shape:
    return rotate_axis(sh, (0, 0, 0), (1, 0, 0), 90.0)


def lay_y_rear_down(sh: TopoDS_Shape) -> TopoDS_Shape:
    return rotate_axis(sh, (0, 0, 0), (1, 0, 0), -90.0)


# ---------------------------------------------------------------------------
# 1. dockslide_mount_awd_left (100% pure parametric OCCT)
# ---------------------------------------------------------------------------
def build_dockslide_mount_awd_left() -> TopoDS_Shape:
    """MGN9C carriage mount + stock [a]_belt_tensioner_x2 pocket + GT2 9mm belt clamp
    + AWD-clearing cantilevered drop-arm + 350mm 2020 crossbar clamp socket.
    """
    # A) MGN9C carriage head block (X=[-205.0, -179.5], Y=[22.0, 42.0], Z=[-20.45, +19.45])
    #    Mates directly onto MGN9C linear block outer face at X = -205.0 (block center Z = -0.50).
    #    Leaves X > -179.5 completely open above Z = -14.0 for hex-driver access to M3x25 screws!
    head = box(-205.0, POST_Y_FRONT, -20.45, -179.5, POST_Y_BACK, 19.45)

    # B) Single clean monolithic vertical drop-arm (10.0 x 20.0 mm) at X = [-182.5, -172.5], Z = [-155.0, -13.5]
    #    Clearances:
    #      +2.50 mm to dockslide_idler_awd_left (X_max = -185.0) across the ENTIRE stroke!
    #      +3.02 mm to GT2 9mm belt right run (X = -185.52)
    #      +7.16 mm to Siboor AWD CNC bracket (X = -189.66)
    #      +9.20 mm to Siboor AWD NEMA 17 motor (X = -191.70)
    drop_arm = box(-182.5, POST_Y_FRONT, -155.0, -172.5, POST_Y_BACK, -13.5)

    # C) Lower tie bridge connecting head (X=[-205.0, -179.5]) solidly into drop_arm
    #    Stays clear of belt return slot (X=[-188.0, -184.5]) & keeps X > -179.5 open above Z=-13.5 for M3x25 driver!
    tie_bridge = box(-184.5, POST_Y_FRONT, -20.45, -172.5, POST_Y_BACK, -13.5)

    # D) Crossbar wrap-around socket (clamps 345 mm 2020 extrusion: X=[-172.5, +172.5], Y=[22, 42], Z=[-150, -130])
    top_flange = box(-173.0, POST_Y_FRONT, -130.0, -159.5, POST_Y_BACK, -125.0)
    bot_flange = box(-173.0, POST_Y_FRONT, -155.0, -159.5, POST_Y_BACK, -150.0)
    # Corner stiffening gussets (end at X=-164.5 / -166.5 -> clear of T0 dock left edge X=-154.5 by >= 10 mm!)
    top_gusset = prism_xz([(-172.5, -125.0), (-172.5, -116.0), (-164.5, -125.0)], POST_Y_FRONT, POST_Y_BACK)
    bot_gusset = prism_xz([(-172.5, -155.0), (-172.5, -162.0), (-166.5, -155.0)], POST_Y_FRONT, POST_Y_BACK)

    sh = fuse(head, drop_arm)
    sh = fuse(sh, tie_bridge)
    sh = fuse(sh, top_flange)
    sh = fuse(sh, bot_flange)
    sh = fuse(sh, top_gusset)
    sh = fuse(sh, bot_gusset)

    # --- Functional Holes & Slots ---
    # 1) 4x M3x25 SHCS MGN9C mounting holes (Y = 24.5, 39.5; Z = -5.5, +4.5 — exact MGN9C 15x10 pattern!)
    for hy in (24.5, 39.5):
        for hz in (-5.5, 4.5):
            sh = cut(sh, cyl(-206.0, hy, hz, 1, 0, 0, 1.70, 28.0))     # M3 clearance
            sh = cut(sh, cyl(-183.0, hy, hz, 1, 0, 0, 3.25, 6.0))      # SHCS head counterbore to X=-183.0

    # 2) Stock [a]_belt_tensioner_x2 pocket (6.95 x 9.0 x 16.0 mm) + vertical M3x40 tensioner bolt
    #    Centered at X = -194.60, Y = [27.35, 36.65], Z = [-20.5, -2.5] (18 mm travel slot!)
    sh = cut(sh, box(-198.25, 27.35, -21.0, -190.95, 36.65, -2.0))
    # Vertical M3x40 SHCS hole from bottom tensioner pocket straight through top (Z = -2.0 .. +19.5)
    sh = cut(sh, cyl(-194.60, 32.0, -21.0, 0, 0, 1, 1.75, 42.0))
    # Top SHCS head counterbore (M3x40 head sits recessed at top Z = +16.0 .. +20.0)
    sh = cut(sh, cyl(-194.60, 32.0, 15.8, 0, 0, 1, 3.25, 5.0))

    # 3) Upper GT2 9mm fixed belt clamp slot (Z = +9.0 .. +19.5, X = [-198.25, -190.95], Y = [27.35, 36.65])
    #    + horizontal M3x20 BHCS clamping screw across Y at (X = -201.82, Z = +14.5)
    sh = cut(sh, box(-198.25, 27.35, 9.0, -190.95, 36.65, 20.0))
    sh = cut(sh, cyl(-201.82, 21.0, 14.5, 0, 1, 0, 1.70, 22.0))
    sh = cut(sh, cyl(-201.82, 37.5, 14.5, 0, 1, 0, 2.05, 5.0))  # M3x5x4 heat-set insert bore

    # 4) Vertical pass-through slot for return (right) leg of GT2 9mm belt (X = -185.52, Y = [27.5, 36.5])
    #    Slot spans X = [-188.0, -184.5], Y = [27.2, 36.8], Z = [-21.0 .. +20.0] (3.5 mm wide!)
    #    Keeps >= 0.50 mm inner wall to MGN9C holes? Wait: check MGN9C holes at Y=24.5, 39.5!
    #    27.2 - 24.5 = 2.7 mm; 39.5 - 36.8 = 2.7 mm -> completely clear of MGN9C screw holes!
    sh = cut(sh, box(-188.0, 27.2, -21.0, -184.5, 36.8, 20.5))

    # 5) 1x M6x16 or M6x20 BHCS / DIN 7984 low-profile SHCS end-bolt into M6-tapped end of 345 mm 2020 crossbar
    #    (axis X, Y=32, Z=-140; Ø6.5 mm clearance, Ø11.3 mm counterbore 5.0 mm deep leaving 5.0 mm solid bearing flange
    #    at X=-177.5..-172.5 and 4.35 mm front/rear walls; 11-15 mm thread engagement, head recessed inside X=-182.5)
    sh = cut(sh, cyl(-183.5, RAIL_Y_CENTER, -140.0, 1, 0, 0, 3.25, 16.0))
    sh = cut(sh, cyl(-183.5, RAIL_Y_CENTER, -140.0, 1, 0, 0, 5.65, 6.0))  # head recess to X=-177.5 (5.0 mm solid flange)

    # 6) 2x M5x10 BHCS T-slot bolts through top & bottom crossbar flanges (axis Z, X=-166.0, Y=32)
    sh = cut(sh, cyl(-166.0, RAIL_Y_CENTER, -131.0, 0, 0, 1, 2.75, 8.0))
    sh = cut(sh, cyl(-166.0, RAIL_Y_CENTER, -156.0, 0, 0, 1, 2.75, 8.0))

    # 7) Light top front-edge chamfer prism for clean look & easy wiring
    sh = cut(sh, prism_xz([(-205.5, 19.5), (-205.5, 14.5), (-200.5, 19.5)], POST_Y_FRONT - 1.0, POST_Y_BACK + 1.0))

    return sh


# ---------------------------------------------------------------------------
# 2. dockslide_idler_awd_left (100% pure parametric OCCT)
# ---------------------------------------------------------------------------
def build_dockslide_idler_awd_left() -> TopoDS_Shape:
    """Shortened 50 mm tall belt idler bracket mounted on 365 mm vertical post at Z=[-65, -15].
    Clears Siboor AWD NEMA 17 motor top (Z=-72.0) by +7.0 mm!
    Holds GT2 20T toothed idler (9mm belt) at (X=-192.26, Y=32.0, Z=-46.0) + endstop microswitch.
    """
    # Main body: X=[-215.0, -185.0], Y=[22.0, 42.0], Z=[-65.0, -25.0] (40 mm idler block; +2.5 mm clear of drop-arm!)
    body = box(-215.0, POST_Y_FRONT, -65.0, -185.0, POST_Y_BACK, -25.0)
    # Upper microswitch cap / post spine: X=[-215.0, -203.0], Y=[22.0, 42.0], Z=[-25.0, -15.0]
    switch_cap = box(-215.0, POST_Y_FRONT, -25.0, -203.0, POST_Y_BACK, -15.0)
    # Rear wrap-around C-clamp ear against back face of 365 mm rail post (X=[-235..-215], Y=[42..47])
    rear_ear = box(-235.0, POST_Y_BACK, -65.0, -209.0, POST_Y_BACK + 5.0, -25.0)

    sh = fuse(body, switch_cap)
    sh = fuse(sh, rear_ear)

    # Pulley & belt fork cutout: X=[-202.5, -184.0], Y=[25.0, 39.0], Z=[-56.5, -24.0]
    # Keeps solid 3.0 mm front wall (Y=22..25) and 3.0 mm rear wall (Y=39..42) around 13.0 mm GT2 idler,
    # with 4.61 mm radial wall around the R=2.65 mm M5 axle at X=-192.26!
    sh = cut(sh, box(-202.5, 25.0, -56.5, -184.0, 39.0, -24.0))

    # GT2 20T Idler M5x20 BHCS axle bore (Y axis at X=-192.26, Z=-46.0)
    sh = cut(sh, cyl(BELT_X_CENTER, POST_Y_FRONT - 1.0, IDLER_Z_CENTER, 0, 1, 0, 2.65, 22.0))
    # Small recessed head seat on front face Y=22.0..23.5? No, leave full 3.0 mm wall for strength!

    # 2x Rear wrap-around M5x10 BHCS holes into 365 mm post rear T-slot (Y axis, X=-225.0, Z=-55, -35)
    sh = cut(sh, cyl(-225.0, POST_Y_BACK - 1.0, -55.0, 0, 1, 0, 2.75, 8.0))
    sh = cut(sh, cyl(-225.0, POST_Y_BACK - 1.0, -35.0, 0, 1, 0, 2.75, 8.0))

    # 1x Inner post M5x10 BHCS hole into 365 mm post inner T-slot (X axis, Y=32.0, Z=-33.5)
    sh = cut(sh, cyl(-216.0, RAIL_Y_CENTER, -33.5, 1, 0, 0, 2.75, 15.0))
    sh = cut(sh, cyl(-209.0, RAIL_Y_CENTER, -33.5, 1, 0, 0, 5.00, 8.0))  # driver access into pulley bay

    # Endstop microswitch mounting holes (KW11/D2F 6.5 mm hole spacing) on upper cap (Y axis, X=-208.5)
    # Places lever just below MGN9C rail bottom Z=-15.0 to trigger against carriage underside!
    sh = cut(sh, cyl(-209.0, POST_Y_FRONT - 1.0, -21.0, 0, 1, 0, 1.25, 22.0))
    sh = cut(sh, cyl(-209.0, POST_Y_FRONT - 1.0, -17.5, 0, 1, 0, 1.25, 22.0))
    # Also pocket on +X side of upper cap (Z=-24..-15) so switch lever peeks into rail axis cleanly?
    # Note: switch mounts on outer side Y=22..28 or top Z=-15; keep pilot holes clean through X=-209!
    return sh


# ---------------------------------------------------------------------------
# 3. dockslide_motor_mount_awd_left (100% pure parametric OCCT)
# ---------------------------------------------------------------------------
def build_dockslide_motor_mount_awd_left() -> TopoDS_Shape:
    """Top NEMA 17 42-40 motor mount on 365 mm post (Z=[237, 300]) with forward
    flange tying into hat_front_top_2020 rear T-slot (Y=20.0).
    """
    # Main body: X=[-215.0, -170.0], Y=[22.0, 47.0], Z=[237.0, 300.0] (exact stock 45 x 25 x 63 mm)
    main = box(-215.0, POST_Y_FRONT, 237.0, -170.0, POST_Y_BACK + 5.0, 300.0)
    # Forward hat-tie flange spanning 2 mm gap to hat_front_top_2020 rear face Y=20.0 (Z=[280, 300])
    hat_tie = box(-215.0, 20.0, 280.0, -170.0, 26.0, 300.0)
    sh = fuse(main, hat_tie)

    # Pulley & belt chamber (open downward & forward Y=22..41, leaving solid 6 mm motor plate Y=41..47!)
    sh = cut(sh, box(-202.5, POST_Y_FRONT - 1.0, 236.0, -181.5, 41.0, 273.0))

    # NEMA 17 center pilot bore (R=11.5 mm) at (X=-192.26, Z=259.0) through motor plate Y=41..47
    sh = cut(sh, cyl(BELT_X_CENTER, 39.0, MOTOR_Z_CENTER, 0, 1, 0, 11.50, 10.0))

    # 4x NEMA 17 M3x8 BHCS mounting holes (31 mm bolt square around (-192.26, 259.0))
    for dx in (-15.5, 15.5):
        for dz in (-15.5, 15.5):
            hx = BELT_X_CENTER + dx
            hz = MOTOR_Z_CENTER + dz
            sh = cut(sh, cyl(hx, 39.0, hz, 0, 1, 0, 1.70, 10.0))  # M3 through motor plate
            # Driver clearance hole from front face Y=22..41 (except lower right/left inside pulley bay)
            sh = cut(sh, cyl(hx, POST_Y_FRONT - 1.0, hz, 0, 1, 0, 3.25, 21.0))

    # 2x Hat top front 2020 M5x10 BHCS bolts (Y axis at X=-203.75, -181.25, Z=290.0)
    for hx in (-203.75, -181.25):
        sh = cut(sh, cyl(hx, 19.0, 290.0, 0, 1, 0, 2.75, 30.0))
        sh = cut(sh, cyl(hx, 26.0, 290.0, 0, 1, 0, 5.00, 23.0))

    # 2x Rail post inner T-slot M5x10 BHCS bolts (X axis, Y=32.0, Z=256.0 & 290.0)
    for hz in (256.0, 290.0):
        sh = cut(sh, cyl(-216.0, RAIL_Y_CENTER, hz, 1, 0, 0, 2.75, 15.0))
        sh = cut(sh, cyl(-209.0, RAIL_Y_CENTER, hz, 1, 0, 0, 5.00, 9.0))

    return sh


# ---------------------------------------------------------------------------
# 4. rail_post_frame_clamp_left (ties 365 mm post to main Trident frame)
# ---------------------------------------------------------------------------
def build_rail_post_frame_clamp_left() -> TopoDS_Shape:
    top_wing = box(-255.0, 20.0, 0.0, -215.0, 48.0, 6.0)
    rear_tab = box(-235.0, 42.0, -20.0, -215.0, 48.0, 32.0)
    front_shim = box(-235.0, 20.0, -20.0, -215.0, 22.0, 6.0)
    sh = fuse(top_wing, rear_tab)
    sh = fuse(sh, front_shim)
    # Subtract exact post envelope
    sh = cut(sh, box(-235.0, 22.0, -25.0, -215.0, 42.0, 35.0))

    # 2x M5 down-bolts into left_top_2020 top T-slot
    sh = cut(sh, cyl(-245.0, 28.0, -1.0, 0, 0, 1, 2.75, 10.0))
    sh = cut(sh, cyl(-245.0, 40.0, -1.0, 0, 0, 1, 2.75, 10.0))
    # 3x M5 forward-bolts into rail post rear T-slot
    for hz in (-10.0, 10.0, 24.0):
        sh = cut(sh, cyl(-225.0, 41.0, hz, 0, 1, 0, 2.75, 10.0))
    return sh


# ---------------------------------------------------------------------------
# 5. hat_corner_joiner (bolt-on 300 mm hat external 2020 alignment strap)
# ---------------------------------------------------------------------------
def build_hat_corner_joiner() -> TopoDS_Shape:
    sh = box(-10.0, 0.0, -30.0, 10.0, 5.5, 30.0)
    for hz in (-20.0, -10.0, 10.0, 20.0):
        sh = cut(sh, cyl(0.0, -1.0, hz, 0, 1, 0, 2.75, 8.0))
    return sh


# ---------------------------------------------------------------------------
# Colored Assembly STEP Writer
# ---------------------------------------------------------------------------
def write_colored_assembly(items: list[tuple[str, TopoDS_Shape, tuple[float, float, float]]], out_path: str) -> None:
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    for name, sh, rgb in items:
        lbl = shape_tool.AddShape(sh, False)
        TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(name))
        col = Quantity_Color(rgb[0], rgb[1], rgb[2], Quantity_TOC_RGB)
        color_tool.SetColor(lbl, col, XCAFDoc_ColorType.XCAFDoc_ColorSurf)
        color_tool.SetColor(lbl, col, XCAFDoc_ColorType.XCAFDoc_ColorGen)

    w = STEPCAFControl_Writer()
    w.SetColorMode(True)
    w.SetNameMode(True)
    w.Transfer(doc)
    w.Write(out_path)
    print(f"Saved colored assembly -> {out_path} ({os.path.getsize(out_path)/1e6:.2f} MB)", flush=True)


def main():
    print("Building pure parametric AWD DockSlide v3 parts...", flush=True)
    manifest = {}

    mount_l = build_dockslide_mount_awd_left()
    mount_r = mirror_x(mount_l)
    manifest["dockslide_mount_awd_left"] = save_part("dockslide_mount_awd_left", mount_l, lay_y_front_down)
    manifest["dockslide_mount_awd_right"] = save_part("dockslide_mount_awd_right", mount_r, lay_y_front_down)

    idler_l = build_dockslide_idler_awd_left()
    idler_r = mirror_x(idler_l)
    manifest["dockslide_idler_awd_left"] = save_part("dockslide_idler_awd_left", idler_l, lay_y_front_down)
    manifest["dockslide_idler_awd_right"] = save_part("dockslide_idler_awd_right", idler_r, lay_y_front_down)

    mm_l = build_dockslide_motor_mount_awd_left()
    mm_r = mirror_x(mm_l)
    manifest["dockslide_motor_mount_awd_left"] = save_part("dockslide_motor_mount_awd_left", mm_l, lay_y_rear_down)
    manifest["dockslide_motor_mount_awd_right"] = save_part("dockslide_motor_mount_awd_right", mm_r, lay_y_rear_down)

    cl_l = build_rail_post_frame_clamp_left()
    cl_r = mirror_x(cl_l)
    manifest["rail_post_frame_clamp_left"] = save_part("rail_post_frame_clamp_left", cl_l, lay_y_rear_down)
    manifest["rail_post_frame_clamp_right"] = save_part("rail_post_frame_clamp_right", cl_r, lay_y_rear_down)

    joiner = build_hat_corner_joiner()
    manifest["hat_corner_joiner"] = save_part("hat_corner_joiner", joiner, lay_y_front_down)

    # Full colored reference assembly
    asm_items = [
        ("dockslide_mount_awd_left", mount_l, COL_PRIMARY),
        ("dockslide_mount_awd_right", mount_r, COL_PRIMARY),
        ("dockslide_idler_awd_left", idler_l, COL_PRIMARY),
        ("dockslide_idler_awd_right", idler_r, COL_PRIMARY),
        ("dockslide_motor_mount_awd_left", mm_l, COL_PRIMARY),
        ("dockslide_motor_mount_awd_right", mm_r, COL_PRIMARY),
        ("rail_post_frame_clamp_left", cl_l, COL_PRIMARY),
        ("rail_post_frame_clamp_right", cl_r, COL_PRIMARY),
        # Internal rail posts (2020 x 365 mm)
        ("2020_rail_post_left_365mm", box(-POST_X_OUTER, POST_Y_FRONT, POST_Z_BOT, -POST_X_INNER, POST_Y_BACK, POST_Z_TOP), COL_ALU),
        ("2020_rail_post_right_365mm", box(POST_X_INNER, POST_Y_FRONT, POST_Z_BOT, POST_X_OUTER, POST_Y_BACK, POST_Z_TOP), COL_ALU),
        # Standard 250 mm MGN9 rails
        ("mgn9_rail_left_250mm", box(-POST_X_INNER, 27.5, RAIL_Z_BOT, -POST_X_INNER + 6.5, 36.5, RAIL_Z_TOP), COL_RAIL),
        ("mgn9_rail_right_250mm", box(POST_X_INNER - 6.5, 27.5, RAIL_Z_BOT, POST_X_INNER, 36.5, RAIL_Z_TOP), COL_RAIL),
        # GT2 9mm belts (modeled loop envelopes)
        ("gt2_9mm_belt_left", box(-199.0, 27.5, -53.5, -185.52, 36.5, 266.5), COL_BELT),
        ("gt2_9mm_belt_right", box(185.52, 27.5, -53.5, 199.0, 36.5, 266.5), COL_BELT),
        # Narrow 345 mm crossbar at DOCKED Z
        ("2020_crossbar_345mm_DOCKED", box(-CROSSBAR_HALF_LEN, POST_Y_FRONT, CROSSBAR_Z_DOCK_BOT, CROSSBAR_HALF_LEN, POST_Y_BACK, CROSSBAR_Z_DOCK_TOP), COL_ALU),
        # 300 mm Hat 2020 frame
        ("hat_front_post_L_300mm", box(-255, 0, 0, -235, 20, HAT_HEIGHT), COL_HAT_ALU),
        ("hat_front_post_R_300mm", box(235, 0, 0, 255, 20, HAT_HEIGHT), COL_HAT_ALU),
        ("hat_rear_post_L_300mm", box(-255, 490, 0, -235, 510, HAT_HEIGHT), COL_HAT_ALU),
        ("hat_rear_post_R_300mm", box(235, 490, 0, 255, 510, HAT_HEIGHT), COL_HAT_ALU),
        ("hat_top_front_470mm", box(-235, 0, HAT_HEIGHT - 20, 235, 20, HAT_HEIGHT), COL_HAT_ALU),
        ("hat_top_rear_470mm", box(-235, 490, HAT_HEIGHT - 20, 235, 510, HAT_HEIGHT), COL_HAT_ALU),
        ("hat_top_left_470mm", box(-255, 20, HAT_HEIGHT - 20, -235, 490, HAT_HEIGHT), COL_HAT_ALU),
        ("hat_top_right_470mm", box(235, 20, HAT_HEIGHT - 20, 255, 490, HAT_HEIGHT), COL_HAT_ALU),
        # Siboor main upper frame reference
        ("siboor_front_top_2020", box(-235, 0, -20, 235, 20, 0), COL_ALU),
        ("siboor_left_top_2020", box(-255, 20, -20, -235, 489.6, 0), COL_ALU),
        ("siboor_right_top_2020", box(235, 20, -20, 255, 489.6, 0), COL_ALU),
        # Siboor front AWD CNC brackets + NEMA 17 motor envelopes (read-only reference!)
        ("siboor_awd_brkt_L_upper", box(-255.0, -1.0, -131.0, -189.66, 51.5, -120.0), COL_AWD_CNC),
        ("siboor_awd_brkt_L_lower", box(-255.0, -1.0, -160.0, -189.66, 51.5, -149.0), COL_AWD_CNC),
        ("siboor_awd_brkt_R_upper", box(189.66, -1.0, -131.0, 255.0, 51.5, -120.0), COL_AWD_CNC),
        ("siboor_awd_brkt_R_lower", box(189.66, -1.0, -160.0, 255.0, 51.5, -149.0), COL_AWD_CNC),
        ("siboor_awd_motor_L", box(-233.7, 1.0, -165.0, -191.7, 51.0, -72.0), COL_MOTOR),
        ("siboor_awd_motor_R", box(191.7, 1.0, -165.0, 233.7, 51.0, -72.0), COL_MOTOR),
        # DockSlide top NEMA 17 42-40 motor envelopes (rear face Y=47..87)
        ("dockslide_nema17_L", box(-213.41, 47.0, 237.85, -171.11, 87.0, 280.15), COL_MOTOR),
        ("dockslide_nema17_R", box(171.11, 47.0, 237.85, 213.41, 87.0, 280.15), COL_MOTOR),
        # Bed reference
        ("siboor_pei_bed_350", box(-175.0, 32.8, -196.7, 175.0, 390.8, -195.9), COL_BED),
    ]

    # 8x Voron Dock v14 sets in docked position (centered on X = 0)
    dk_dir = os.path.join("cache", "dockslide_siboor", "docks_v14_brep")
    dock_raw_x_shift = -126.70
    dock_y_shift = POST_Y_FRONT - 95.25
    dock_z_shift = CROSSBAR_Z_DOCK_BOT - 48.319
    dock_breps = {}
    for bn, fname in [
        ("dock_mount", "dock_mount__1.brep"),
        ("dock", "dock__1.brep"),
        ("nozzle_blocker_mount", "nozzle_blocker_mount__1.brep"),
        ("[a]_nozzle_blocker", "[a]_nozzle_blocker__1.brep"),
    ]:
        p = os.path.join(dk_dir, fname)
        if os.path.exists(p):
            dock_breps[bn] = load_brep(p)

    # Center 8 docks at 39.0 mm pitch (7*39 + 36 = 309.0 mm -> X = [-154.5, +154.5], +5.0 mm clear of socket flange!)
    # dock_0 left edge = x0 - 15.705 = -154.5 -> x0 = -138.795
    tool_xs = [round(-138.795 + i * TOOL_PITCH, 3) for i in range(NUM_TOOLS)]
    for i, tx in enumerate(tool_xs):
        for bn, sh0 in dock_breps.items():
            placed = translate(sh0, dock_raw_x_shift + tx, dock_y_shift, dock_z_shift)
            col = COL_ACCENT if bn.startswith("[a]_") else COL_DOCK
            asm_items.append((f"T{i}_{bn}", placed, col))

    asm_path = os.path.join(OUT_CAD, "Siboor_Trident_350_AWD_DockSlide_Assembly.step")
    write_colored_assembly(asm_items, asm_path)

    meta = {
        "constants": {
            "hat_height_mm": HAT_HEIGHT,
            "post_z_range_mm": [POST_Z_BOT, POST_Z_TOP],
            "post_y_range_mm": [POST_Y_FRONT, POST_Y_BACK],
            "post_x_abs_mm": [POST_X_INNER, POST_X_OUTER],
            "rail_length_mm": RAIL_Z_TOP - RAIL_Z_BOT,
            "rail_z_range_mm": [RAIL_Z_BOT, RAIL_Z_TOP],
            "crossbar_length_mm": 2.0 * CROSSBAR_HALF_LEN,
            "crossbar_dock_z_mm": [CROSSBAR_Z_DOCK_BOT, CROSSBAR_Z_DOCK_TOP],
            "crossbar_stow_z_mm": [CROSSBAR_Z_STOW_BOT, CROSSBAR_Z_STOW_TOP],
            "dockslide_stroke_mm": CROSSBAR_Z_STOW_BOT - CROSSBAR_Z_DOCK_BOT,
            "mgn9c_dock_z_center_mm": MGN9C_DOCK_Z_CENTER,
            "mgn9c_stow_z_center_mm": MGN9C_DOCK_Z_CENTER + (CROSSBAR_Z_STOW_BOT - CROSSBAR_Z_DOCK_BOT),
            "num_tools": NUM_TOOLS,
            "tool_pitch_mm": TOOL_PITCH,
            "tool_nozzle_xs_canonical_mm": tool_xs,
        },
        "parts": manifest,
        "assembly_step": asm_path,
    }
    meta_path = os.path.join("cache", "dockslide_siboor", "remixed_manifest.json")
    with open(meta_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)
    print(f"Saved manifest -> {meta_path}", flush=True)


if __name__ == "__main__":
    main()
