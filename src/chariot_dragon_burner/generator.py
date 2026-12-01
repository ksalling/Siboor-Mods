"""Parametric CAD Generator for the Voron Chariot 9 mm Siboor AWD + Dragon Burner v8 Mod.

Generates:
1. `main_carriage_mount_9mm_db` — Voron Chariot main carriage remixed for Siboor 9 mm AWD belts,
   relocated upper front-plate heat-set inserts, M3x35 belt-pin capture sockets, and integrated
   support-free rear EBB36 mounting lugs for `Orbiter_v2_Carrier_DB_36.stl`.
2. `[a]_belt_clip_9mm_x2` & `[a]_belt_clip_insert_9mm_x2` — Symmetric 9 mm GT2 rolling belt clips
   and ridged inserts aligned to Siboor AWD's belt Y-plane and Z-spacing.
3. `front_plate_dragon_burner` — 100% flat-backed replacement Chariot front plate featuring full
   5-point Dragon Burner v8 mounting (2x M3x35 front inserts, central M3x12 rear boss + relief,
   2x lower rear duct tabs), 9 mm belt-clip pockets with driver access holes, and zero collisions.
4. `carriage_clamp_04i_db` — Clearance-trimmed 0.4 mm interference rail clamp clearing the EBB36
   carrier and integrated lugs with flush BHCS/low-profile SHCS pockets.
5. `[a]_probe_mount_cartographer_db` — Flat-bottom Cartographer V3 Flat Pack mount (31.6 mm M3
   inserts) raised +5.00 mm vs stock Chariot to hit 2.62 mm (Bambu X1C) / 2.94 mm (Rapido 2 HF)
   coil-to-nozzle height, with full duct and lower-screw driver clearance.
"""

import json
import math
import os
import shutil
import time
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
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepPrimAPI import (
    BRepPrimAPI_MakeBox,
    BRepPrimAPI_MakeCone,
    BRepPrimAPI_MakeCylinder,
    BRepPrimAPI_MakePrism,
)
from OCP.BRepTools import BRepTools
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS_Shape
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_DocumentTool
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec

CACHE_DIR = "cache/chariot_dragon_burner"
OUTPUT_ROOT = "Voron Chariot 9mm Dragon Burner"

# High-contrast sRGB color palette (so every part and interface reads clearly in STEP viewers)
COLOR_PRIMARY = [0.20, 0.21, 0.23]         # Fallback Primary
COLOR_ACCENT = [0.90, 0.16, 0.16]          # Voron Accent Red
COLOR_CARRIAGE = [0.15, 0.45, 0.85]        # Cobalt Blue (main_carriage_mount_9mm_db)
COLOR_CLIP = [0.90, 0.16, 0.16]            # Voron Red ([a]_belt_clip_9mm)
COLOR_INSERT = [1.00, 0.55, 0.05]          # Bright Orange ([a]_belt_clip_insert_9mm)
COLOR_FRONT_PLATE = [0.12, 0.72, 0.45]     # Emerald Green (front_plate_dragon_burner)
COLOR_CLAMP = [0.00, 0.78, 0.82]           # Cyan / Teal (carriage_clamp_04i_db)
COLOR_PROBE_MNT = [0.95, 0.22, 0.52]       # Magenta / Rose ([a]_probe_mount_cartographer_db)
COLOR_CARRIER = [0.62, 0.28, 0.90]         # Vivid Purple (Orbiter_v2_Carrier_Chariot_EBB36)
COLOR_STANDOFF = [0.98, 0.82, 0.12]        # Gold / Yellow (Orbiter_v2_Long_x2)
COLOR_EBB_COVER = [0.94, 0.24, 0.14]       # Electric Red-Orange ([a]_ebb36_cover_hinged)
COLOR_DB_BODY = [0.24, 0.27, 0.33]         # Slate Gunmetal (DragonBurner MainBody)
COLOR_DB_DUCT = [0.10, 0.55, 0.95]         # Sky Blue (DragonBurner Duct_Left / Right)
COLOR_DB_ORBITER_MNT = [0.35, 0.80, 0.20]  # Lime Green (Orbiter2_Mount)
COLOR_DB_HOTEND_MNT = [0.85, 0.22, 0.22]   # Crimson Red (RapidoHF_Mount)
COLOR_DB_DIFFUSER = [0.92, 0.95, 0.98]     # Frosted White ([c]_Voron_Diffuser)
COLOR_DB_NEOPIX = [0.95, 0.65, 0.15]       # Amber (NeoPixel parts)
COLOR_HARDWARE = [0.76, 0.79, 0.83]        # Brushed Steel / Aluminum
COLOR_COPPER = [0.82, 0.48, 0.22]          # Copper Coil
COLOR_BRASS = [0.85, 0.65, 0.18]           # Brass Heat-Set Inserts
COLOR_PCB = [0.06, 0.44, 0.18]             # Rich PCB Green
COLOR_ORBITER_DARK = [0.22, 0.24, 0.28]    # Readable Dark Graphite for Orbiter body

# --- Master Coordinate Frame (Chariot World Frame) ---
MGN_CENTER_Z = 38.36
MGN_FRONT_Y = -52.52
FRONT_MATE_Y = -58.12

# Dragon Burner v8 alignment (transforms Dragon_Burner_v0.2_v8.step into Chariot frame)
# MainBody rear = -119.43 -> +52.43 = -67.00 mm
# Main bolts X=135.22/160.22, Z=103.80 -> X=±12.50, Z=44.30
DB_DX = -147.69
DB_DY = 52.43
DB_DZ = -59.50
Y_DB_REAR = -67.00

# Front plate bolt pattern
UPPER_FP_X = 6.50
UPPER_FP_Z = 38.36
LOWER_FP_X = 15.70
LOWER_FP_Z = 15.06  # shifted -1.00 mm vs stock 16.06 for >=1.6 mm wall to M3x35 pin pocket

# Dragon Burner 5-point mounting coordinates in Chariot frame
DB_MAIN_X = 12.50
DB_MAIN_Z = 44.30
DB_CENTER_Z = 54.40
DB_DUCT_X = 20.92
DB_DUCT_Z = -1.75
DB_DUCT_REAR_Y = -62.00

# EBB36 rear lug & hinged cover coordinates (Orbiter_v2_Carrier_Chariot_EBB36)
EBB_LUG_X = 12.85
EBB_LUG_Z = 60.39
EBB_LUG_REAR_Y = -41.03
EBB_HINGE_X = -32.80
EBB_HINGE_Y = -35.00
EBB_HINGE_PIN_D = 2.15  # 1.75 mm filament hinge pin bore
EBB_COVER_REAR_Y = -9.50

# Orbiter v2.0/v2.5 & EBB36 v1.2 alignments in Chariot world frame
# Orbiter v2 flange neck / drive axis: (X=+1.34, Y=-7.88) -> (0.00, -78.34); motor rear standoffs align to (-25.28, 66.52) & (+12.66, 88.42)
ORBITER_DX = -1.32
ORBITER_DY = -70.45
ORBITER_DZ = 68.48
# EBB36 rotation (Ry 180 deg then Rx +90 deg) maps (x, y, z) -> (-x, z, y) so CAN/USB point +Z (up) and plugs face +Y (rear)
EBB36_DX = 25.70
EBB36_DY = -31.41
EBB36_DZ = 58.16
ORBITER_STANDOFF_R = (12.66, 88.42)
ORBITER_STANDOFF_L = (-25.28, 66.52)

# Siboor 9 mm AWD belt coordinates in Chariot frame
BELT_LOWER_Z1, BELT_LOWER_Z2 = 26.36, 36.61   # 10.25 mm tall, center 31.485 (dZ = -6.875)
BELT_UPPER_Z1, BELT_UPPER_Z2 = 40.11, 50.36   # 10.25 mm tall, center 45.235 (dZ = +6.875)
BELT_CLIP_Z1, BELT_CLIP_Z2 = 24.36, 52.36     # 28.00 mm tall symmetric clip
BELT_CLIP_PIN_X = 18.19                       # shifted +1.00 mm outward to clear DB insert boss
BELT_CLIP_PIN_Y = -56.57                       # shifted -1.12 mm forward to match Siboor AWD belt plane
BELT_CLIP_CLAMP_X = 22.05                      # BHCS + MakerBeam XL T-slot nut center X
BELT_CLIP_FRONT_Y = -61.80                     # front face of belt clip body


def load_brep(path: str) -> TopoDS_Shape:
    sh = TopoDS_Shape()
    BRepTools.Read_s(sh, path, BRep_Builder())
    return sh


def save_brep(sh: TopoDS_Shape, path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    BRepTools.Write_s(sh, path)


def translate_shape(sh: TopoDS_Shape, dx: float, dy: float, dz: float) -> TopoDS_Shape:
    trsf = gp_Trsf()
    trsf.SetTranslation(gp_Vec(dx, dy, dz))
    return BRepBuilderAPI_Transform(sh, trsf, True).Shape()


def mirror_x(sh: TopoDS_Shape) -> TopoDS_Shape:
    trsf = gp_Trsf()
    trsf.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)))
    return BRepBuilderAPI_Transform(sh, trsf, True).Shape()


def rotate_axis(sh: TopoDS_Shape, origin, axis_dir, angle_deg: float) -> TopoDS_Shape:
    trsf = gp_Trsf()
    trsf.SetRotation(gp_Ax1(gp_Pnt(*origin), gp_Dir(*axis_dir)), math.radians(angle_deg))
    return BRepBuilderAPI_Transform(sh, trsf, True).Shape()


def make_box(x1: float, y1: float, z1: float, x2: float, y2: float, z2: float) -> TopoDS_Shape:
    return BRepPrimAPI_MakeBox(
        gp_Pnt(min(x1, x2), min(y1, y2), min(z1, z2)),
        gp_Pnt(max(x1, x2), max(y1, y2), max(z1, z2)),
    ).Shape()


def make_cyl_y(x: float, z: float, y1: float, y2: float, r: float) -> TopoDS_Shape:
    ymin, ymax = min(y1, y2), max(y1, y2)
    ax = gp_Ax2(gp_Pnt(x, ymin, z), gp_Dir(0, 1, 0))
    return BRepPrimAPI_MakeCylinder(ax, r, ymax - ymin).Shape()


def make_cyl_z(x: float, y: float, z1: float, z2: float, r: float) -> TopoDS_Shape:
    zmin, zmax = min(z1, z2), max(z1, z2)
    ax = gp_Ax2(gp_Pnt(x, y, zmin), gp_Dir(0, 0, 1))
    return BRepPrimAPI_MakeCylinder(ax, r, zmax - zmin).Shape()


def make_cyl_dir(p0: tuple[float, float, float], d: tuple[float, float, float], length: float, r: float) -> TopoDS_Shape:
    ax = gp_Ax2(gp_Pnt(*p0), gp_Dir(*d))
    return BRepPrimAPI_MakeCylinder(ax, r, length).Shape()


def make_prism_xz_y(pts_xz: list[tuple[float, float]], y1: float, y2: float) -> TopoDS_Shape:
    poly = BRepBuilderAPI_MakePolygon()
    for x, z in pts_xz:
        poly.Add(gp_Pnt(x, y1, z))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, y2 - y1, 0.0)).Shape()


def make_prism_xy_z(pts_xy: list[tuple[float, float]], z1: float, z2: float) -> TopoDS_Shape:
    poly = BRepBuilderAPI_MakePolygon()
    for x, y in pts_xy:
        poly.Add(gp_Pnt(x, y, z1))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(0.0, 0.0, z2 - z1)).Shape()


def make_prism_yz_x(pts_yz: list[tuple[float, float]], x1: float, x2: float) -> TopoDS_Shape:
    poly = BRepBuilderAPI_MakePolygon()
    for y, z in pts_yz:
        poly.Add(gp_Pnt(x1, y, z))
    poly.Close()
    face = BRepBuilderAPI_MakeFace(poly.Wire()).Face()
    return BRepPrimAPI_MakePrism(face, gp_Vec(x2 - x1, 0.0, 0.0)).Shape()


def fuse_shapes(shapes: list[TopoDS_Shape]) -> TopoDS_Shape:
    res = shapes[0]
    for s in shapes[1:]:
        op = BRepAlgoAPI_Fuse(res, s)
        op.SetFuzzyValue(1e-3)
        op.Build()
        if not op.IsDone():
            raise RuntimeError("BRepAlgoAPI_Fuse failed")
        res = op.Shape()
    return res


def cut_shapes(base: TopoDS_Shape, cutters: list[TopoDS_Shape]) -> TopoDS_Shape:
    res = base
    for c in cutters:
        op = BRepAlgoAPI_Cut(res, c)
        op.SetFuzzyValue(1e-3)
        op.Build()
        if not op.IsDone():
            raise RuntimeError("BRepAlgoAPI_Cut failed")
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
    b = Bnd_Box()
    BRepBndLib.AddOptimal_s(sh, b)
    return [round(v, 3) for v in b.Get()]


def place_flat_on_bed(sh: TopoDS_Shape, rot_origin, rot_axis, rot_deg: float) -> TopoDS_Shape:
    """Rotates part into print orientation and shifts min Z = 0.0, centered around X=0, Y>=0."""
    rot = rotate_axis(sh, rot_origin, rot_axis, rot_deg)
    bb = get_bbox(rot)
    cx = 0.5 * (bb[0] + bb[3])
    return translate_shape(rot, -cx, -bb[1], -bb[2])


def build_main_carriage_mount_9mm_db(chariot_meta: dict) -> TopoDS_Shape:
    """Builds `main_carriage_mount_9mm_db` from stock Chariot `main_carriage_mount001`."""
    raw = load_brep(chariot_meta["main_carriage_mount001"]["brep"])

    # 1. Fill unused stock holes & lower front-plate holes, plus upper stock CW2 inserts.
    #    Overshoot front plugs to Y=-58.50 and trim flat at Y=-58.12 afterwards to avoid coplanar seams.
    plugs = []
    for sx in (-1.0, 1.0):
        plugs.append(make_cyl_y(sx * 8.30, 42.36, -58.50, -52.30, 2.50))
        plugs.append(make_cyl_y(sx * 16.20, 58.36, -58.50, -50.20, 3.10))
        plugs.append(make_cyl_y(sx * 15.70, 16.06, -58.50, -43.32, 3.10))
        # Fill old belt-pocket pin recesses & lower pocket floor cleanly before re-cutting 9mm pocket
        plugs.append(make_box(sx * 12.60, -58.50, 19.60, sx * 25.00, -52.30, 56.60))

    # 2. Integrated EBB36 Rear Mounting Lugs on +-X at X=+-12.85, Z=60.39, Y_rear=-41.03
    for sx in (-1.0, 1.0):
        x_in, x_out = sorted((sx * 9.90, sx * 17.60))
        lug = make_box(x_in, -45.50, 55.50, x_out, EBB_LUG_REAR_Y, 65.063)
        plugs.append(lug)

    fused = fuse_shapes([raw, *plugs])

    # 3. Cut updated 9 mm belt pockets, pin sockets, relocated front-plate inserts, and EBB36 lug inserts:
    cuts = [
        # Trim front face cleanly flat at Y=-58.122 (removes any overshoot from plugs)
        make_box(-30.0, -61.0, -5.0, 30.0, -58.122, 70.0),
    ]
    for sx in (-1.0, 1.0):
        # Expanded 9 mm belt clip pocket (|X|=12.55..26.20, Z=24.06..52.66, Y=-58.50..-52.52)
        px1, px2 = sorted((sx * 12.55, sx * 26.20))
        cuts.append(make_box(px1, -58.50, BELT_CLIP_Z1 - 0.30, px2, -52.52, BELT_CLIP_Z2 + 0.30))

        # Open 9 mm belt exit windows at outer flanks (|X|=22.0..26.2, Y=-56.2..-52.52)
        ex1, ex2 = sorted((sx * 22.00, sx * 26.20))
        cuts.append(make_box(ex1, -56.20, BELT_LOWER_Z1, ex2, -52.52, BELT_LOWER_Z2))
        cuts.append(make_box(ex1, -56.20, BELT_UPPER_Z1, ex2, -52.52, BELT_UPPER_Z2))

        # Vertical M3x35 SHCS wrap-pin capture sockets at X=+-18.19, Y=-56.57
        cuts.append(make_cyl_z(sx * BELT_CLIP_PIN_X, BELT_CLIP_PIN_Y, 20.40, 24.20, 3.10))
        cuts.append(make_cyl_z(sx * BELT_CLIP_PIN_X, BELT_CLIP_PIN_Y, 52.50, 58.80, 1.70))
        sx1, sx2 = sorted((sx * (BELT_CLIP_PIN_X - 3.10), sx * (BELT_CLIP_PIN_X + 3.10)))
        cuts.append(make_box(sx1, -58.50, 20.40, sx2, BELT_CLIP_PIN_Y, 24.20))

        # Relocated upper front-plate M3 heat-set insert bore: X=+-6.50, Z=38.36, D=4.70, depth 5.5mm
        cuts.append(make_cyl_y(sx * UPPER_FP_X, UPPER_FP_Z, -58.50, -52.60, 2.35))

        # Relocated lower front-plate M3x16 bore + rear heat-set insert at X=+-15.70, Z=15.06
        cuts.append(make_cyl_y(sx * LOWER_FP_X, LOWER_FP_Z, -58.50, -50.22, 1.70))
        cuts.append(make_cyl_y(sx * LOWER_FP_X, LOWER_FP_Z, -50.22, -45.50, 2.35))
        cuts.append(make_cyl_y(sx * LOWER_FP_X, LOWER_FP_Z, -45.50, -43.00, 3.00))

        # EBB36 rear lug heat-set insert bore: X=+-12.85, Z=60.39, D=4.70 entering from Y=-41.03
        cuts.append(make_cyl_y(sx * EBB_LUG_X, EBB_LUG_Z, EBB_LUG_REAR_Y - 5.50, EBB_LUG_REAR_Y + 0.50, 2.35))

    # 4. Integral Wire Routing Channels & Support-Free Zip-Tie Retention Bridges
    # Fuse 4 compact zip-tie bridge blocks beside open rear wire channels BEFORE cutting slots/grooves
    wire_bridges = [
        # Lower-Left (-X) Cartographer V3 zip-tie cheek beside channel
        make_box(-24.80, -48.50, 15.20, -23.00, -42.50, 20.40),
        # Lower-Right (+X) Omron D2F X-endstop zip-tie cheek just above switch pocket
        make_box(23.00, -48.50, 21.00, 24.80, -42.50, 25.60),
        # Upper-Left (-X) & Upper-Right (+X) cable exit retention ears above MGN12H (Z_max=51.86)
        make_box(-24.60, -52.20, 52.70, -18.80, -44.60, 56.50),
        make_box(18.80, -52.20, 52.70, 24.60, -44.60, 56.50),
    ]
    fused = fuse_shapes([fused, *wire_bridges])

    wire_cuts = [
        # Left (-X) Cartographer V3 open rear wire channel (clear of X=-15.70, Z=15.06 bolt counterbore)
        make_box(-23.20, -50.80, 12.00, -20.00, -41.00, 25.50),
        make_box(-25.20, -46.20, 16.00, -22.80, -44.40, 19.20),  # 3.2x1.8 mm zip-tie eye
        # Right (+X) Omron D2F X-endstop wire transition groove forward to belt corridor
        make_box(20.00, -50.80, 21.50, 23.20, -41.00, 25.60),
        make_box(22.80, -46.20, 21.60, 25.20, -44.40, 24.80),   # 3.2x1.8 mm zip-tie eye
        # Upper-Left & Upper-Right cable exit grooves + zip-tie eyes entering EBB36 cover bottom
        make_box(-23.20, -50.80, 52.50, -19.80, -41.00, 56.80),
        make_box(-25.00, -48.40, 53.10, -22.80, -46.60, 56.10),
        make_box(19.80, -50.80, 52.50, 23.20, -41.00, 56.80),
        make_box(22.80, -48.40, 53.10, 25.00, -46.60, 56.10),
    ]
    cuts.extend(wire_cuts)

    return cut_shapes(fused, cuts)


def build_belt_clip_9mm(side: int = 1) -> TopoDS_Shape:
    """Builds `[a]_belt_clip_9mm` (symmetric top/bottom around Z=38.36). `side=+1` is right (+X)."""
    # Clip envelope: X=[14.20, 25.00], Y=[-61.80, -54.00], Z=[24.36, 52.36]
    # Inner nose around pin X=18.19, Y=-56.57 stops at X=14.40 and tapers back to Y=-59.60 at X<=16.20
    # so it clears front_plate_dragon_burner's X=+-12.50, Z=44.30 insert boss completely!
    profile_xy = [
        (14.50, -54.20),
        (25.00, -54.20),
        (25.00, -61.80),
        (16.80, -61.80),
        (14.50, -59.50),
    ]
    body = make_prism_xy_z(profile_xy, BELT_CLIP_Z1, BELT_CLIP_Z2)

    cuts = [
        # Two 9 mm belt slots (10.25 mm tall) exiting across X=16.50..25.50 and wrapping around pin
        make_box(16.50, -59.75, BELT_LOWER_Z1, 25.50, -53.80, BELT_LOWER_Z2),
        make_box(16.50, -59.75, BELT_UPPER_Z1, 25.50, -53.80, BELT_UPPER_Z2),
        # Wrap-around channel on inner side of M3x35 pin (X=15.00..18.19, Y=-59.75..-53.80)
        make_cyl_z(BELT_CLIP_PIN_X, BELT_CLIP_PIN_Y, BELT_LOWER_Z1, BELT_LOWER_Z2, 3.20),
        make_cyl_z(BELT_CLIP_PIN_X, BELT_CLIP_PIN_Y, BELT_UPPER_Z1, BELT_UPPER_Z2, 3.20),
        # Vertical M3x35 wrap-pin through-bore (D=3.4)
        make_cyl_z(BELT_CLIP_PIN_X, BELT_CLIP_PIN_Y, BELT_CLIP_Z1 - 0.50, BELT_CLIP_Z2 + 0.50, 1.70),
        # Rear MakerBeam XL T-slot nut pocket (X=[19.25, 24.85], Y=[-56.50, -53.80], Z=[30.66, 46.06])
        make_box(19.25, -56.60, 30.66, 24.85, -53.80, 46.06),
        # Belt insert slide pocket (X=[19.25, 24.85], Y=[-58.60, -56.50], Z=[27.16, 49.56])
        make_box(19.25, -58.60, 27.16, 24.85, -56.40, 49.56),
        # Front M3x8 BHCS clamp bolt through-hole + shallow washer recess (0.6mm deep)
        make_cyl_y(BELT_CLIP_CLAMP_X, MGN_CENTER_Z, -62.20, -53.80, 1.70),
        make_cyl_y(BELT_CLIP_CLAMP_X, MGN_CENTER_Z, -62.20, -61.20, 3.70),
    ]
    clip = cut_shapes(body, cuts)
    return clip if side > 0 else mirror_x(clip)


def build_belt_clip_insert_9mm(side: int = 1) -> TopoDS_Shape:
    """Builds `[a]_belt_clip_insert_9mm` (22 mm tall ridged clamp plate for 9 mm belts)."""
    # Positioned inside clip pocket: X=[19.35, 24.75], Y=[-58.50, -56.55], Z=[27.36, 49.36]
    # Flat side faces +Y (against MakerBeam XL T-slot nut at Y=-56.55); GT2 teeth face -Y (toward clamped belt).
    base = make_box(19.35, -57.90, 27.36, 24.75, -56.55, 49.36)
    teeth = [base]
    # GT2 2.0 mm pitch ridges engaging the belt teeth in -Y
    for x_tooth in (19.95, 21.95, 23.95):
        teeth.append(make_box(x_tooth - 0.45, -58.50, 27.36, x_tooth + 0.45, -57.85, 49.36))
    fused = fuse_shapes(teeth)
    hole = make_cyl_y(BELT_CLIP_CLAMP_X, MGN_CENTER_Z, -59.00, -56.00, 1.75)
    ins = cut_shapes(fused, [hole])
    return ins if side > 0 else mirror_x(ins)


def build_front_plate_dragon_burner() -> TopoDS_Shape:
    """Builds 100% flat-backed (`Y=-58.12 mm`) replacement Chariot front plate for Dragon Burner v8."""
    # Rear mating plane = Y=-58.12 (flat on build plate!). Front DB mating plane = Y=-67.00 (8.88 mm thick).
    # Upper main body: X=[-27.50, +27.50], Z=[12.00, 58.00]
    upper = make_box(-27.50, Y_DB_REAR, 12.00, 27.50, FRONT_MATE_Y, 58.00)

    # Left/right lower legs supporting lower front-plate screws (X=+-15.70, Z=15.06) and lower duct tabs (X=+-20.92, Z=-1.75)
    # Lower duct wings start at |X|=18.00 to leave >=0.50 mm clearance to [a]_probe_mount_cartographer_db!
    leg_r_upper = make_box(12.20, Y_DB_REAR, 10.00, 25.50, FRONT_MATE_Y, 16.00)
    leg_r_duct = make_box(18.00, -61.90, -5.50, 25.20, FRONT_MATE_Y, 13.00)
    leg_l_upper = mirror_x(leg_r_upper)
    leg_l_duct = mirror_x(leg_r_duct)

    body = fuse_shapes([upper, leg_r_upper, leg_r_duct, leg_l_upper, leg_l_duct])

    cuts = [
        # 1. Orbiter2_Mount rear lip relief across top front (Y=[-67.50, -63.75], Z=[50.80, 58.50])
        make_box(-28.00, -67.50, 50.80, 28.00, -63.75, 58.50),
        # 2. Central M3x12 pre-loaded screw bore + rear counterbore at X=0.00, Z=54.40
        make_cyl_y(0.0, DB_CENTER_Z, -65.00, FRONT_MATE_Y + 0.50, 1.70),
        make_cyl_y(0.0, DB_CENTER_Z, -61.20, FRONT_MATE_Y + 0.50, 3.10),
    ]

    for sx in (-1.0, 1.0):
        # 3. Left/Right 9 mm belt clip clearance pockets (beveled to match belt clip with >=0.55 mm clearance)
        pocket_pts = [
            (sx * 13.80, FRONT_MATE_Y + 0.50),
            (sx * 25.80, FRONT_MATE_Y + 0.50),
            (sx * 25.80, -63.60),
            (sx * 16.62, -63.60),
            (sx * 16.62, -62.40),
            (sx * 13.80, -59.58),
        ]
        if sx < 0:
            pocket_pts = list(reversed(pocket_pts))
        cuts.append(make_prism_xy_z(pocket_pts, BELT_CLIP_Z1 - 0.36, BELT_CLIP_Z2 + 0.44))

        # Belt clip hex-driver access hole through front skin at X=+-22.05, Z=38.36 (D=6.4)
        cuts.append(make_cyl_y(sx * BELT_CLIP_CLAMP_X, MGN_CENTER_Z, Y_DB_REAR - 0.50, -63.00, 3.20))

        # 4. MGN12H M3x8 SHCS head clearance pockets at X=+-10.00, Z=28.36 & 48.36 (Y=-59.72..-58.12)
        cuts.append(make_cyl_y(sx * 10.00, 28.36, -59.80, FRONT_MATE_Y + 0.50, 3.20))
        cuts.append(make_cyl_y(sx * 10.00, 48.36, -59.80, FRONT_MATE_Y + 0.50, 3.20))

        # 5. Front-plate mounting bolts to main_carriage_mount_9mm_db:
        #    Upper pair: X=+-6.50, Z=38.36 (M3x10 SHCS, counterbore Y=-67.00..-63.20)
        cuts.append(make_cyl_y(sx * UPPER_FP_X, UPPER_FP_Z, Y_DB_REAR - 0.50, FRONT_MATE_Y + 0.50, 1.70))
        cuts.append(make_cyl_y(sx * UPPER_FP_X, UPPER_FP_Z, Y_DB_REAR - 0.50, -63.20, 3.00))
        #    Lower pair: X=+-15.70, Z=15.06 (M3x16 SHCS, counterbore Y=-67.00..-63.20)
        cuts.append(make_cyl_y(sx * LOWER_FP_X, LOWER_FP_Z, Y_DB_REAR - 0.50, FRONT_MATE_Y + 0.50, 1.70))
        cuts.append(make_cyl_y(sx * LOWER_FP_X, LOWER_FP_Z, Y_DB_REAR - 0.50, -63.20, 3.00))

        # 6. Dragon Burner main M3x35 brass heat-set inserts at X=+-12.50, Z=44.30:
        #    D=4.70 insert bore 5.5 mm deep (Y=-67.00..-61.50) + D=3.4 screw tip clearance to -60.30
        cuts.append(make_cyl_y(sx * DB_MAIN_X, DB_MAIN_Z, Y_DB_REAR - 0.50, Y_DB_REAR + 5.50, 2.35))
        cuts.append(make_cyl_y(sx * DB_MAIN_X, DB_MAIN_Z, Y_DB_REAR + 5.40, Y_DB_REAR + 6.70, 1.70))

        # 7. Lower rear duct M3x8 screw through-holes at X=+-20.92, Z=-1.75 (from rear Y=-58.12 into ducts at -62.00)
        cuts.append(make_cyl_y(sx * DB_DUCT_X, DB_DUCT_Z, -62.50, FRONT_MATE_Y + 0.50, 1.70))

    return cut_shapes(body, cuts)


def build_front_plate_universal_9mm() -> TopoDS_Shape:
    """Builds `front_plate_universal_9mm`: dual Dragon Burner v8 + Lineux Hotswap 9 mm front plate.

    Preserves the full 5-point Dragon Burner v8 interface (`build_front_plate_dragon_burner`) while adding:
    1. Bottom-center `led_mount` arch recess (`X=[-8.10, +8.10], Y=[-67.50, -60.50], Z=[10.00, 19.80]`).
    2. 2x lower Lineux M3x5x4 heat-set insert pockets at `X=+-5.25, Z=24.09` (`D=4.50 mm` + `0.45 mm` chamfer).
    3. Top-entry drop-in U-slot at `(0.0, Z=54.40..58.50)` so Dragon Burner's central `M3x12` screw lifts out
       without unbolting the front plate when swapping to Lineux.
    """
    fp = build_front_plate_dragon_burner()
    cuts = [
        # a. Bottom-center led_mount arch recess
        make_box(-8.10, -67.50, 10.00, 8.10, -60.50, 19.80),
        # c. Top-entry tool-free drop-in U-slot for Dragon Burner's central M3x12 screw
        make_box(-1.70, -64.50, 54.40, 1.70, -61.10, 58.50),
        make_box(-3.10, -61.20, 54.40, 3.10, -57.60, 58.50),
    ]
    for sx in (-1.0, 1.0):
        # b. 2x Lower Lineux M3x5x4 brass heat-set inserts at X=+-5.25, Z=24.09
        cuts.append(make_cyl_y(sx * 5.25, 24.09, -67.50, -61.50, 2.25))
        cuts.append(
            BRepPrimAPI_MakeCone(
                gp_Ax2(gp_Pnt(sx * 5.25, -67.05, 24.09), gp_Dir(0, 1, 0)),
                2.70,
                2.25,
                0.45,
            ).Shape()
        )
    return cut_shapes(fp, cuts)


def build_front_plate_universal_9mm_inserts() -> list[tuple[str, TopoDS_Shape]]:
    """Returns the 4 brass M3x5x4 heat-set insert reference bodies for `front_plate_universal_9mm` in Chariot frame."""
    ins_path = f"{CACHE_DIR}/chariot_M3_Threaded_Insert001.brep"
    raw_ins = load_brep(ins_path) if os.path.exists(ins_path) else None
    specs = [
        ("M3x5x4_Insert_Upper_Left_DB_Lineux", -12.50, 44.30),
        ("M3x5x4_Insert_Upper_Right_DB_Lineux", 12.50, 44.30),
        ("M3x5x4_Insert_Lower_Left_Lineux", -5.25, 24.09),
        ("M3x5x4_Insert_Lower_Right_Lineux", 5.25, 24.09),
    ]
    out: list[tuple[str, TopoDS_Shape]] = []
    for name, tx, tz in specs:
        if raw_ins is not None:
            # Source insert flat face sits at -Y = -58.122, centered at (6.500, -56.122, 58.563)
            sh = translate_shape(raw_ins, tx - 6.500, -67.000 - (-58.122), tz - 58.563)
        else:
            sh = cut_shapes(
                make_cyl_y(tx, tz, -67.000, -63.000, 2.50),
                [make_cyl_y(tx, tz, -67.100, -62.900, 1.50)],
            )
        out.append((name, sh))
    return out


def build_carriage_clamp_04i_db(chariot_meta: dict) -> TopoDS_Shape:
    """Builds `carriage_clamp_04i_db` cleared for EBB36 lugs and carrier (`Y_rear=-41.50`)."""
    raw = load_brep(chariot_meta["carriage_clamp_04i001"]["brep"])
    cuts = [
        # Trim rear face flat to Y=-41.50 (+0.47 mm clearance to Orbiter_v2_Carrier_DB_36 at -41.03)
        make_box(-15.0, -41.50, 40.0, 15.0, -35.0, 70.0),
        # Trim upper outer flanks above Z=54.50 to |X|<=9.60 (+0.30 mm clearance to EBB36 lugs at |X|=9.90)
        make_box(-15.0, -48.0, 54.50, -9.60, -41.0, 70.0),
        make_box(9.60, -48.0, 54.50, 15.0, -41.0, 70.0),
        # Re-cut shallow 1.8 mm counterbores at X=+-6.50, Z=58.56 for M3x12 BHCS / ultra-low-profile SHCS
        make_cyl_y(-6.50, 58.56, -43.30, -41.00, 3.00),
        make_cyl_y(6.50, 58.56, -43.30, -41.00, 3.00),
    ]
    return cut_shapes(raw, cuts)


def build_probe_mount_cartographer_db() -> TopoDS_Shape:
    """Builds parametric `[a]_probe_mount_cartographer_db` raised +5.00 mm for Dragon Burner v8.

    - Bottom Cartographer V3 shelf at Z=-3.59 mm (coil bottom Z=-7.80 mm -> +2.62 mm X1C / +2.94 mm Rapido 2 HF).
    - 2x D=4.70 brass heat-set inserts at X=+-15.80, Y=-53.91 (31.60 mm Beacon/Cartographer spacing).
    - Mates cleanly to main_carriage_mount's angled M3x6 BHCS inserts at X=+-19.35, Y=-53.02, Z=4.88.
    - Front contour stays at Y>=-61.40 across |X|>=11.5 to clear DB Duct_Left/Duct_Right (Y=-62.00).
    """
    z_bot = -3.59
    z_top_shelf = 1.80

    # 1. Flat horizontal Cartographer shelf (Y=[-61.40, -48.49], Z=[-3.59, 1.80])
    #    Keep |X|<=17.40 in front of Y=-57.60 to guarantee >=0.60 mm clearance to front_plate_db lower tabs (|X|>=18.00)!
    shelf_poly = [
        (-19.20, -48.49),
        (19.20, -48.49),
        (19.20, -57.60),
        (17.40, -57.60),
        (14.50, -61.40),
        (-14.50, -61.40),
        (-17.40, -57.60),
        (-19.20, -57.60),
    ]
    shelf = make_prism_xy_z(shelf_poly, z_bot, z_top_shelf)

    # 2. Angled side mounting ears matching main_carriage_mount's 45-deg bottom chamfers
    #    Inner 45-deg face stays outside main_carriage_mount's chamfer (17.15, 1.46)->(22.45, 6.76) with >=0.15 mm clearance.
    #    Bottom slope rises to Z=1.50 at X=24.80 so the lower-duct driver relief leaves zero detached sliver.
    ear_r = make_prism_xz_y(
        [(17.00, z_bot), (17.50, z_bot), (24.80, 1.50), (24.80, 3.80), (22.45, 6.76), (17.15, 1.46)],
        -57.60,
        -48.49,
    )
    ear_l = mirror_x(ear_r)

    body = fuse_shapes([shelf, ear_r, ear_l])

    cuts = [
        # Center Cartographer rear cable / connector pass-through window (X=[-6.50, +6.50], Y=[-53.0, -48.0])
        make_box(-6.50, -53.20, z_bot - 0.50, 6.50, -48.00, z_top_shelf + 1.00),
        # Relief around main_carriage_mount bottom tip (X=[-26,26], Y=[-58.5,-48.0], Z=[1.46, 8.0] inside |X|<17.8)
        make_box(-17.80, -58.50, 1.46, 17.80, -48.00, 8.00),
    ]

    for sx in (-1.0, 1.0):
        # 2x Cartographer V3 M3 heat-set insert holes (D=4.70, depth 4.80 mm from bottom Z=-3.59)
        cuts.append(make_cyl_z(sx * 15.80, -53.91, z_bot - 0.50, z_bot + 4.80, 2.35))

        # Angled M3x6 BHCS mounting bore + head counterbore into (sx*19.35, -53.02, 4.88)
        # Screw enters from outside-bottom: p_start = (sx*24.35, -53.02, -0.12), dir = (-sx*0.7071, 0, +0.7071)
        p_out = (sx * 24.35, -53.02, -0.12)
        d_in = (-sx * 0.70710678, 0.0, 0.70710678)
        cuts.append(make_cyl_dir(p_out, d_in, 10.0, 1.70))
        # Counterbore from outside (p_out) inward 3.60 mm so M3x6 BHCS head sits recessed
        cuts.append(make_cyl_dir(p_out, d_in, 3.60, 3.15))

        # Ensure outer rear corners clear a D=6.0 hex driver along Y at (X=+-20.92, Z=-1.75) for lower DB duct bolts!
        cuts.append(make_cyl_y(sx * DB_DUCT_X, DB_DUCT_Z, -62.00, -47.00, 3.20))

    return cut_shapes(body, cuts)


def build_orbiter_carrier_chariot_ebb36(pcb_meta: dict) -> TopoDS_Shape:
    """Remixed Orbiter v2 EBB36 carrier fitted to Chariot rear clamp lugs (Z=60.39 mm).

    - Trims lower Voron-V0 mounting tabs below Z=56.00 mm (`4.14 mm` clear of MGN12H Z_max=51.86 mm).
    - Drills 2x M3 through-holes (D=3.40 mm) at (X=+-12.85, Z=60.39 mm) matching Chariot lugs.
    - Adds Left (-X) 2-knuckle 1.75 mm filament hinge mounts, Right (+X) tool-less snap-latch catch lug,
      and 2x lower zip-tie slots (`3.2x1.8 mm`) for Cartographer/endstop harness strain relief.
    """
    raw = load_brep(pcb_meta["Orbiter_v2_Carrier_DB_36"]["brep"])
    carrier = translate_shape(raw, DB_DX, DB_DY, DB_DZ)
    carrier = cut_shapes(carrier, [make_box(-35.0, -45.0, 40.0, 35.0, -30.0, 56.00)])

    # Left (-X) 2-knuckle filament hinge mounts at (X=-32.80, Y=-35.00, R=2.60)
    hinge_lo = make_cyl_z(EBB_HINGE_X, EBB_HINGE_Y, 62.00, 69.50, 2.60)
    web_lo = make_box(EBB_HINGE_X, -41.031, 64.00, -27.90, EBB_HINGE_Y, 69.50)
    hinge_hi = make_cyl_z(EBB_HINGE_X, EBB_HINGE_Y, 86.50, 94.00, 2.60)
    web_hi_outer = make_box(EBB_HINGE_X, -41.031, 86.50, -27.50, EBB_HINGE_Y, 94.00)
    web_hi_root = make_box(-28.00, -41.031, 86.50, -17.50, -38.03, 94.00)

    # Right (+X) snap-latch catch lug (Z=73.50..82.50, 45 deg entry ramp peaking at X=+30.60, Y=-36.50)
    catch_pts_xy = [
        (23.50, -41.031),
        (29.20, -41.031),
        (28.80, -37.20),
        (30.60, -36.00),
        (28.80, -34.20),
        (23.50, -34.20),
    ]
    catch_lug = make_prism_xy_z(catch_pts_xy, 73.50, 82.50)

    carrier = fuse_shapes([carrier, hinge_lo, web_lo, hinge_hi, web_hi_outer, web_hi_root, catch_lug])

    cuts = [
        # Continuous filament hinge pin bore through both knuckles (D=2.15 mm)
        make_cyl_z(EBB_HINGE_X, EBB_HINGE_Y, 61.50, 94.50, EBB_HINGE_PIN_D / 2.0),
        # Re-clear left motor standoff screw pocket (-25.28, 66.52) so hex driver fits freely
        make_cyl_y(-25.28, 66.52, -38.50, -30.00, 3.10),
    ]
    for sx in (-1.0, 1.0):
        # Chariot rear lug M3 bores
        cuts.append(make_cyl_y(sx * EBB_LUG_X, EBB_LUG_Z, -42.50, -36.50, 1.70))
        # Lower cable zip-tie slots (3.2x1.8 mm) inboard of M3 lug bolts
        zx1, zx2 = sorted((sx * 5.50, sx * 8.70))
        cuts.append(make_box(zx1, -42.00, 56.80, zx2, -37.00, 58.60))
    return cut_shapes(carrier, cuts)


def build_ebb36_cover_hinged() -> TopoDS_Shape:
    """Lightweight, tool-less hinged Voron-style cover for BTT EBB36 v1.2 on Chariot.

    - Outer envelope: X=[-31.80, +31.80], Y=[-37.20, -9.50], Z=[55.00, 101.00]
    - Prints flat on its Y=-9.50 chamfered rear face (zero internal supports).
    - Inner clearance: >=10.6 mm behind tallest EBB36 connector (P1 at Y=-22.12) and >=4.0 mm on sides.
    - Tool-less operation: 1.75 mm filament hinge on Left (-X), compliant finger-tab snap latch on Right (+X).
    """
    c = 3.50
    xz_oct = [
        (-31.80 + c, 55.00), (31.80 - c, 55.00),
        (31.80, 55.00 + c), (31.80, 101.00 - c),
        (31.80 - c, 101.00), (-31.80 + c, 101.00),
        (-31.80, 101.00 - c), (-31.80, 55.00 + c),
    ]
    # Build rear beveled cap (-12.50 to -9.50) + main rectangular shroud (-37.20 to -12.50)
    rear_oct = make_prism_xz_y(xz_oct, -12.50, EBB_COVER_REAR_Y)
    main_shell = make_box(-31.80, -37.20, 55.00, 31.80, -12.00, 101.00)

    # Left (-X) center hinge knuckle (Z=70.50..85.50, 0.50 mm axial clearance to carrier knuckles)
    hinge_arm_xy = [
        (-31.80, -22.00),
        (-29.80, -22.00),
        (-29.80, -28.00),
        (-31.20, -35.00),
        (-34.20, -35.00),
        (-31.80, -25.00),
    ]
    hinge_arm = make_prism_xy_z(hinge_arm_xy, 70.50, 85.50)
    hinge_knuckle = make_cyl_z(EBB_HINGE_X, EBB_HINGE_Y, 70.50, 85.50, 2.60)

    # Right (+X) compliant latch inward catch rib & 45-deg self-supporting finger pull tab (Z=73.50..82.50)
    catch_tooth = make_prism_xy_z(
        [(29.80, -38.40), (31.20, -38.40), (31.20, -36.50), (29.20, -36.80), (29.20, -37.40)],
        73.50, 82.50,
    )
    pull_tab = make_prism_xy_z(
        [(31.20, -31.40), (34.40, -34.60), (34.40, -38.40), (31.20, -38.40)],
        73.50, 82.50,
    )

    body = fuse_shapes([main_shell, rear_oct, hinge_arm, hinge_knuckle, catch_tooth, pull_tab])

    cuts = [
        # Main hollow cavity (2.0 mm walls on sides/top/bottom/rear)
        make_box(-29.80, -39.00, 57.00, 29.80, -11.50, 99.00),
        # Center hinge filament pin bore (D=2.15 mm)
        make_cyl_z(EBB_HINGE_X, EBB_HINGE_Y, 70.00, 86.00, EBB_HINGE_PIN_D / 2.0),
        # Top umbilical exit around carrier strain relief & P1 CAN/power connector
        make_box(-10.00, -39.00, 95.00, 10.00, -18.00, 102.00),
        # Bottom-left entry (Cartographer V3 + Orbiter stepper)
        make_box(-26.50, -39.00, 54.00, -13.50, -25.00, 61.50),
        # Bottom-right entry (Omron D2F X-endstop + hotend/fans/NeoPixel)
        make_box(13.50, -39.00, 54.00, 26.50, -24.00, 62.50),
        # Left carrier knuckle clearance notches so cover swings open smoothly (>120 deg)
        make_box(-36.00, -39.00, 61.40, -29.40, -31.50, 70.00),
        make_box(-36.00, -39.00, 86.00, -29.40, -31.50, 94.60),
        # Trim right snap-arm cantilever relief slots (Z=71.8..73.1 & Z=82.9..84.2) so ABS flexes along XY wall
        make_box(29.00, -39.00, 71.80, 35.00, -19.50, 73.10),
        make_box(29.00, -39.00, 82.90, 35.00, -19.50, 84.20),
    ]

    # Voron-inspired diagonal cooling vents across rear wall (2.6 mm slots, 45 deg, support-free on bed!)
    slot_raw = make_box(-1.30, -12.50, -14.00, 1.30, -8.50, 14.00)
    for k in range(-2, 3):
        rot_slot = rotate_axis(slot_raw, (0.0, -10.5, 0.0), (0.0, 1.0, 0.0), 45.0)
        cuts.append(translate_shape(rot_slot, k * 6.50, 0.0, 78.00))

    return cut_shapes(body, cuts)


def transform_orbiter_shape(sh: TopoDS_Shape) -> TopoDS_Shape:
    return translate_shape(sh, ORBITER_DX, ORBITER_DY, ORBITER_DZ)


def transform_ebb36_shape(sh: TopoDS_Shape) -> TopoDS_Shape:
    r1 = rotate_axis(sh, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0), 180.0)
    r2 = rotate_axis(r1, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0)
    return translate_shape(r2, EBB36_DX, EBB36_DY, EBB36_DZ)


def _stitch_paired_boundary_loops(m: trimesh.Trimesh) -> None:
    """Stitch matching open circular/conical frustum boundary loops left by OCCT BRepMesh."""
    from collections import defaultdict
    import numpy as np

    e = m.edges
    e_sorted = m.edges_sorted
    _, idx, counts = np.unique(e_sorted, axis=0, return_index=True, return_counts=True)
    boundary = e[idx[counts == 1]]
    if len(boundary) == 0:
        return
    # Flip direction so loop traversal matches outward face winding around each hole
    adj = defaultdict(list)
    for a, b in boundary:
        adj[int(b)].append(int(a))
    visited = set()
    loops = []
    for start in list(adj.keys()):
        if start in visited:
            continue
        loop = []
        cur = start
        while cur not in visited and adj[cur]:
            visited.add(cur)
            loop.append(cur)
            nxt = [x for x in adj[cur] if x not in visited]
            if not nxt:
                break
            cur = nxt[0]
        if len(loop) >= 3:
            loops.append(loop)

    used = set()
    new_faces = []
    centers = [m.vertices[l].mean(axis=0) for l in loops]
    for i in range(len(loops)):
        if i in used:
            continue
        best_j, best_d = -1, float("inf")
        for j in range(i + 1, len(loops)):
            if j in used or len(loops[j]) != len(loops[i]):
                continue
            d_xy = float(np.linalg.norm(centers[i][:2] - centers[j][:2]))
            if d_xy < 0.25 and d_xy < best_d:
                best_j, best_d = j, d_xy
        if best_j < 0:
            continue
        used.add(i)
        used.add(best_j)
        la, lb = loops[i], loops[best_j]
        n = len(la)
        # Align starting index k and opposite orientation around lb to minimize chord lengths
        va = m.vertices[la]
        vb = m.vertices[lb]
        best_score, best_lb = float("inf"), lb
        for rev in (True, False):
            cand = lb[::-1] if rev else lb
            v_cand = m.vertices[cand]
            # Find index in cand nearest va[0]
            k0 = int(np.argmin(np.linalg.norm(v_cand - va[0], axis=1)))
            cand_rot = cand[k0:] + cand[:k0]
            # Pick the reversed direction relative to la so half-edges oppose boundary edges cleanly
            score = float(np.linalg.norm(m.vertices[cand_rot] - va, axis=1).sum())
            if rev and score < best_score:
                best_score, best_lb = score, cand_rot
        lb_aligned = best_lb
        for k in range(n):
            u0, u1 = la[k], la[(k + 1) % n]
            v0, v1 = lb_aligned[k], lb_aligned[(k + 1) % n]
            new_faces.append([u0, u1, v1])
            new_faces.append([u0, v1, v0])
    if new_faces:
        m.faces = np.vstack([m.faces, np.array(new_faces, dtype=m.faces.dtype)])
        m.fix_normals()


def export_stl(shape: TopoDS_Shape, path: str) -> None:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    BRepTools.Clean_s(shape)
    BRepMesh_IncrementalMesh(shape, 0.015, False, 0.12, True)
    writer = StlAPI_Writer()
    writer.ASCIIMode = False
    writer.Write(shape, path)
    # Remove any sub-millimeter stray mesh fragments and fill micro-seams if needed
    m = trimesh.load(path)
    parts = m.split(only_watertight=False)
    if len(parts) > 1:
        main_part = max(parts, key=lambda p: len(p.faces))
        main_part.export(path)
        m = main_part
    if not m.is_watertight:
        trimesh.repair.fill_holes(m)
        if not m.is_watertight:
            _stitch_paired_boundary_loops(m)
        m.export(path)


def create_xde_doc():
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.InitDocument(doc)
    return doc, XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()), XCAFDoc_DocumentTool.ColorTool_s(doc.Main())


def add_colored_part(
    shape_tool, color_tool, shape: TopoDS_Shape, name: str, rgb: list[float] | None, is_srgb: bool = True
):
    lbl = shape_tool.AddShape(shape, False)
    TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(name))
    c = rgb if rgb is not None else [0.55, 0.58, 0.62]
    toc = Quantity_TOC_sRGB if is_srgb else Quantity_TOC_RGB
    col = Quantity_Color(c[0], c[1], c[2], toc)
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
    if writer.Write(path) != IFSelect_RetDone:
        raise RuntimeError(f"Failed to write STEP: {path}")


def export_single_step(shape: TopoDS_Shape, name: str, rgb: list[float], path: str) -> None:
    doc, st, ct = create_xde_doc()
    add_colored_part(st, ct, shape, name, rgb)
    write_xde_step(doc, path)


def build_all():
    t0 = time.time()
    with open(f"{CACHE_DIR}/chariot_meta.json", "r", encoding="utf-8") as f:
        chariot_meta = json.load(f)
    with open(f"{CACHE_DIR}/dragon_burner_meta.json", "r", encoding="utf-8") as f:
        db_meta = json.load(f)
    with open(f"{CACHE_DIR}/pcb_meta.json", "r", encoding="utf-8") as f:
        pcb_meta = json.load(f)
    with open(f"{CACHE_DIR}/orbiter_meta.json", "r", encoding="utf-8") as f:
        orbiter_meta = json.load(f)
    with open(f"{CACHE_DIR}/ebb36_meta.json", "r", encoding="utf-8") as f:
        ebb36_meta = json.load(f)

    # Generate all modified Chariot + Orbiter/EBB36 CAD parts in Chariot world frame
    mcm = build_main_carriage_mount_9mm_db(chariot_meta)
    bc_r = build_belt_clip_9mm(side=1)
    bc_l = build_belt_clip_9mm(side=-1)
    bci_r = build_belt_clip_insert_9mm(side=1)
    bci_l = build_belt_clip_insert_9mm(side=-1)
    fp = build_front_plate_dragon_burner()
    fp_univ = build_front_plate_universal_9mm()
    cc = build_carriage_clamp_04i_db(chariot_meta)
    pm = build_probe_mount_cartographer_db()
    carrier_ebb36 = build_orbiter_carrier_chariot_ebb36(pcb_meta)
    ebb36_cover = build_ebb36_cover_hinged()
    standoff_r = translate_shape(load_brep(pcb_meta["Orbiter_v2_Long_x2"]["brep"]), DB_DX, DB_DY, DB_DZ)
    standoff_l = translate_shape(
        standoff_r,
        ORBITER_STANDOFF_L[0] - ORBITER_STANDOFF_R[0],
        0.0,
        ORBITER_STANDOFF_L[1] - ORBITER_STANDOFF_R[1],
    )
    orbiter2_mount = translate_shape(load_brep(db_meta["Orbiter2_Mount"]["brep"]), DB_DX, DB_DY, DB_DZ)

    # Save generated BREPs for fast 2D verification
    gen_cache = f"{CACHE_DIR}/generated"
    os.makedirs(gen_cache, exist_ok=True)
    brep_map = {
        "main_carriage_mount_9mm_db": mcm,
        "belt_clip_9mm_r": bc_r,
        "belt_clip_9mm_l": bc_l,
        "belt_clip_insert_9mm_r": bci_r,
        "belt_clip_insert_9mm_l": bci_l,
        "front_plate_dragon_burner": fp,
        "front_plate_universal_9mm": fp_univ,
        "carriage_clamp_04i_db": cc,
        "probe_mount_cartographer_db": pm,
        "Orbiter_v2_Carrier_Chariot_EBB36": carrier_ebb36,
        "ebb36_cover_hinged": ebb36_cover,
        "Orbiter_v2_Long_r": standoff_r,
        "Orbiter_v2_Long_l": standoff_l,
        "Orbiter2_Mount": orbiter2_mount,
    }
    for k, sh in brep_map.items():
        save_brep(sh, f"{gen_cache}/{k}.brep")

    # Export single-part STEPs & flat-on-bed STLs
    cad_dir = os.path.join(OUTPUT_ROOT, "CAD")
    stl_dir = os.path.join(OUTPUT_ROOT, "STL")
    os.makedirs(cad_dir, exist_ok=True)
    os.makedirs(stl_dir, exist_ok=True)

    # Print orientations (all flat on Z=0, zero supports!)
    parts_spec = [
        ("main_carriage_mount_9mm_db", mcm, COLOR_CARRIAGE, ((0, 0, 0), (1, 0, 0), 90.0)),
        ("[a]_belt_clip_9mm_x2", bc_r, COLOR_CLIP, ((0, 0, 0), (1, 0, 0), 90.0)),
        ("[a]_belt_clip_insert_9mm_x2", bci_r, COLOR_INSERT, ((0, 0, 0), (1, 0, 0), -90.0)),
        ("front_plate_dragon_burner", fp, COLOR_FRONT_PLATE, ((0, 0, 0), (1, 0, 0), -90.0)),
        ("front_plate_universal_9mm", fp_univ, COLOR_FRONT_PLATE, ((0, 0, 0), (1, 0, 0), -90.0)),
        ("carriage_clamp_04i_db", cc, COLOR_CLAMP, ((0, 0, 0), (1, 0, 0), -90.0)),
        ("[a]_probe_mount_cartographer_db", pm, COLOR_PROBE_MNT, ((0, 0, 0), (1, 0, 0), 0.0)),
        ("Orbiter_v2_Carrier_Chariot_EBB36", carrier_ebb36, COLOR_CARRIER, ((0, 0, 0), (1, 0, 0), 90.0)),
        ("[a]_ebb36_cover_hinged", ebb36_cover, COLOR_EBB_COVER, ((0, 0, 0), (1, 0, 0), -90.0)),
        ("Orbiter_v2_Long_x2", standoff_r, COLOR_STANDOFF, ((0, 0, 0), (1, 0, 0), 90.0)),
        ("Orbiter2_Mount", orbiter2_mount, COLOR_DB_ORBITER_MNT, ((0, 0, 0), (1, 0, 0), 0.0)),
    ]

    print("=== Generated Parts Summary ===")
    fp_univ_inserts = build_front_plate_universal_9mm_inserts()
    for name, sh, col, (org, ax, ang) in parts_spec:
        valid = BRepCheck_Analyzer(sh).IsValid()
        ns = count_solids(sh)
        bb = get_bbox(sh)
        print(f"  {name:34s} | valid={valid} | solids={ns} | world_bbox={bb}")
        step_path = os.path.join(cad_dir, f"{name}.step")
        if name == "front_plate_universal_9mm":
            doc_fp, st_fp, ct_fp = create_xde_doc()
            add_colored_part(st_fp, ct_fp, sh, name, col)
            for iname, ish in fp_univ_inserts:
                add_colored_part(st_fp, ct_fp, ish, iname, COLOR_BRASS, is_srgb=True)
            write_xde_step(doc_fp, step_path)
        else:
            export_single_step(sh, name, col, step_path)
        sh_stl = place_flat_on_bed(sh, org, ax, ang)
        export_stl(sh_stl, os.path.join(stl_dir, f"{name}.stl"))

    # Export Carriage Assembly STEP (without Dragon Burner toolhead)
    def export_asm(include_tool: bool, out_path: str):
        doc, st, ct = create_xde_doc()
        # Hardware: MGN12 rail & block + Omron D2F + Cartographer PCB
        hw_keys = [
            "mgn12_rail_100mm",
            "mgn12_carriage001", "mgn12_carriage002", "mgn12_carriage003", "mgn12_carriage004",
            "mgn12_carriage005", "mgn12_carriage006", "mgn12_carriage007", "mgn12_carriage008",
            "mgn12_carriage009",
            "Omron_D2F_Microswitch_Body", "Omron_D2F_Microswitch_Switch",
        ]
        for hk in hw_keys:
            if hk in chariot_meta:
                if hk == "mgn12_rail_100mm":
                    add_colored_part(st, ct, load_brep(chariot_meta[hk]["brep"]), hk, COLOR_HARDWARE, is_srgb=True)
                else:
                    add_colored_part(
                        st, ct, load_brep(chariot_meta[hk]["brep"]), hk,
                        chariot_meta[hk]["color"] or COLOR_HARDWARE, is_srgb=False,
                    )

        # Raised Cartographer / Beacon PCB (+5.00 mm in Z to match raised mount)
        for pk in ["BeaconG_LP", "BeaconG_LP001", "BeaconG_LP002", "BeaconG_LP003"]:
            if pk in chariot_meta:
                sh_p = translate_shape(load_brep(chariot_meta[pk]["brep"]), 0.0, 0.0, 5.00)
                col = COLOR_COPPER if pk == "BeaconG_LP" else COLOR_PCB
                add_colored_part(st, ct, sh_p, f"Cartographer_{pk}", col, is_srgb=True)

        # Modified Chariot 9mm DB parts (vivid high-contrast engineering colors)
        add_colored_part(st, ct, mcm, "main_carriage_mount_9mm_db", COLOR_CARRIAGE)
        add_colored_part(st, ct, bc_r, "[a]_belt_clip_9mm_R", COLOR_CLIP)
        add_colored_part(st, ct, bc_l, "[a]_belt_clip_9mm_L", COLOR_CLIP)
        add_colored_part(st, ct, bci_r, "[a]_belt_clip_insert_9mm_R", COLOR_INSERT)
        add_colored_part(st, ct, bci_l, "[a]_belt_clip_insert_9mm_L", COLOR_INSERT)
        add_colored_part(st, ct, fp, "front_plate_dragon_burner", COLOR_FRONT_PLATE)
        add_colored_part(st, ct, cc, "carriage_clamp_04i_db", COLOR_CLAMP)
        add_colored_part(st, ct, pm, "[a]_probe_mount_cartographer_db", COLOR_PROBE_MNT)

        if include_tool:
            db_colors = {
                "MainBody": COLOR_DB_BODY,
                "Duct_Left": COLOR_DB_DUCT,
                "Duct_Right": COLOR_DB_DUCT,
                "Orbiter2_Mount": COLOR_DB_ORBITER_MNT,
                "RapidoHF_Mount": COLOR_DB_HOTEND_MNT,
                "[c]_Voron_Diffuser": COLOR_DB_DIFFUSER,
                "[o]_Carrier_Neopixel": COLOR_DB_NEOPIX,
                "NeoPixel_Mount": COLOR_DB_NEOPIX,
            }
            for dname, dinfo in db_meta.items():
                if dname in ("Brace_Straight", "Bambu_Mount"):
                    continue
                sh_db = translate_shape(load_brep(dinfo["brep"]), DB_DX, DB_DY, DB_DZ)
                if dname in db_colors:
                    add_colored_part(st, ct, sh_db, f"DragonBurner_{dname}", db_colors[dname], is_srgb=True)
                else:
                    add_colored_part(st, ct, sh_db, f"DragonBurner_{dname}", dinfo["color"] or COLOR_PRIMARY, is_srgb=False)

            add_colored_part(st, ct, carrier_ebb36, "Orbiter_v2_Carrier_Chariot_EBB36", COLOR_CARRIER)
            add_colored_part(st, ct, ebb36_cover, "[a]_ebb36_cover_hinged", COLOR_EBB_COVER)
            add_colored_part(st, ct, standoff_r, "Orbiter_v2_Long_R", COLOR_STANDOFF)
            add_colored_part(st, ct, standoff_l, "Orbiter_v2_Long_L", COLOR_STANDOFF)

            for ok, oinfo in orbiter_meta.items():
                sh_orb = transform_orbiter_shape(load_brep(oinfo["brep"]))
                c = oinfo["color"] or COLOR_ORBITER_DARK
                if max(c) < 0.08:
                    add_colored_part(st, ct, sh_orb, f"OrbiterV2_{ok}", COLOR_ORBITER_DARK, is_srgb=True)
                else:
                    add_colored_part(st, ct, sh_orb, f"OrbiterV2_{ok}", c, is_srgb=False)

            for ek, einfo in ebb36_meta.items():
                sh_ebb = transform_ebb36_shape(load_brep(einfo["brep"]))
                if einfo["name"] == "Board":
                    add_colored_part(st, ct, sh_ebb, "EBB36_Board", COLOR_PCB, is_srgb=True)
                else:
                    add_colored_part(st, ct, sh_ebb, f"EBB36_{einfo['name']}", einfo["color"] or COLOR_HARDWARE, is_srgb=False)

        write_xde_step(doc, out_path)

    export_asm(False, os.path.join(cad_dir, "Chariot_9mm_Dragon_Burner_Carriage_Assembly.step"))
    export_asm(True, os.path.join(cad_dir, "Chariot_9mm_Dragon_Burner_Full_Toolhead_Assembly.step"))
    print(f"Done in {time.time() - t0:.2f}s")


if __name__ == "__main__":
    build_all()
