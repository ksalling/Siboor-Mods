"""Unified frame alignment, 2D clearance/collision analysis, and diagnostic plots
for Lineux-Hotswap belt-driven DockSlide v3 + Voron Docks v14 + Tool v28 + Carriage v37
on Siboor Voron Trident June 350 AWD with a 300 mm hat.

Canonical Trident 350 Coordinate Frame:
  X = 0 : frame X-centerline (Left -X, Right +X)
  Y = 0 : front outer face of MAIN Trident 2020 frame (+Y toward rear)
  Z = 0 : top outer face of MAIN Trident upper 2020 extrusions (+Z into 300mm hat, -Z into chamber)

NO 3D multi-part boolean intersections — bounding boxes and 2D BRepAlgoAPI_Section only.
"""

from __future__ import annotations

import json
import math
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np

OUT_JSON = os.path.join("cache", "dockslide_siboor", "awd_v3_report.json")
SCRATCH_DIR = r"C:\Users\ksall\.gemini\antigravity\brain\e60d3c18-e9a0-4524-936e-6f5a5859865f\scratch"
os.makedirs(SCRATCH_DIR, exist_ok=True)

# Raw -> Canonical shifts
SIBOOR_SHIFT = np.array([195.0, 60.0, 20.0])  # X_center=-195, Y_front=-60, Z_top=-20
HAT_HEIGHT = 300.0  # User requested 300 mm hat (Z = 0 .. +300)

# Dockslide v3 raw: X_left=-128, X_right=382 (center=+127), Y_front=-108, Z_hat_top=941.904
DS_V3_X_SHIFT = -127.0
DS_V3_Y_SHIFT = 108.0
DS_V3_Z_TOP_RAW = 941.904
DS_V3_Z_SHIFT = HAT_HEIGHT - DS_V3_Z_TOP_RAW  # places top of DS hat at Z = +300

# Hotswap Carriage v37 / Docks v14 / Tool v28 share a common datum:
#   X_center = 126.70
#   X-gantry 2020: Y = [182.90, 202.90], Z = [48.319, 68.319]
#   Dock crossbar 2020 (Voron group #1 without suffix): Y = [95.25, 115.25], Z = [48.319, 68.319]
#   Dock front face (mating plane to toolhead): Y = 127.90
HS_X_CENTER = 126.70
HS_CROSSBAR_Y_RAW = (95.25, 115.25)
HS_CROSSBAR_Z_RAW = (48.319, 68.319)
HS_GANTRY_Y_RAW = (182.90, 202.90)
HS_GANTRY_Z_RAW = (48.319, 68.319)


def shift_bb(bb, dx=0.0, dy=0.0, dz=0.0):
    return [
        round(bb[0] + dx, 2),
        round(bb[1] + dy, 2),
        round(bb[2] + dz, 2),
        round(bb[3] + dx, 2),
        round(bb[4] + dy, 2),
        round(bb[5] + dz, 2),
    ]


def bbox_overlap(a, b):
    ox = min(a[3], b[3]) - max(a[0], b[0])
    oy = min(a[4], b[4]) - max(a[1], b[1])
    oz = min(a[5], b[5]) - max(a[2], b[2])
    collides = bool(ox > 0.0 and oy > 0.0 and oz > 0.0)
    return {
        "collides": collides,
        "ox": round(ox, 2),
        "oy": round(oy, 2),
        "oz": round(oz, 2),
        "overlap_box": [
            round(max(a[0], b[0]), 2),
            round(max(a[1], b[1]), 2),
            round(max(a[2], b[2]), 2),
            round(min(a[3], b[3]), 2),
            round(min(a[4], b[4]), 2),
            round(min(a[5], b[5]), 2),
        ]
        if collides
        else None,
    }


def main():
    sib_all = json.load(open("cache/dockslide_siboor/siboor350_all_bboxes.json"))
    by_id = {s["id"]: s["bbox"] for s in sib_all["solids"]}

    def sc(eid):
        return shift_bb(by_id[eid], *SIBOOR_SHIFT)

    # Canonical Siboor Trident 350 AWD boxes
    sib = {
        "front_top_2020": sc(65755),
        "door_top_2020": sc(65756),
        "door_left_2020": sc(65866),
        "door_right_2020": sc(65846),
        "door_panel": sc(65586),
        "left_top_2020": sc(65773),
        "right_top_2020": sc(65771),
        "left_y_2020": sc(65772),
        "right_y_2020": sc(65770),
        "rear_y_2020": sc(65744),
        "x_gantry_2020_modelpos": sc(65737),
        "x_mgn12_rail_modelpos": sc(65738),
        "left_y_rail": sc(65720),
        "right_y_rail": sc(65727),
        "awd_L_upper_brkt": sc(65292),
        "awd_L_lower_brkt": sc(65322),
        "awd_R_upper_brkt": sc(65260),
        "awd_R_lower_brkt": sc(65286),
        "belt_lower": sc(64882),
        "belt_upper": sc(64883),
        "pei_plate": sc(64986),
        "bed_plate": sc(64987),
        "z_carriage_L": sc(65179),
        "z_carriage_R": sc(65127),
        "z_bed_L": sc(65181),
        "z_bed_R": sc(65128),
        "top_panel_stock": sc(65639),
        # From OPEN_SHELL (SBSM) scan
        "awd_L_motor": shift_bb([-428.7, -59.0, -185.0, -386.7, -9.0, -92.0], *SIBOOR_SHIFT),
        "awd_R_motor": shift_bb([-3.3, -59.0, -185.0, 38.7, -9.0, -92.0], *SIBOOR_SHIFT),
        "front_L_2020": shift_bb([-450.0, -58.0, -520.0, -430.0, -42.9, -20.0], *SIBOOR_SHIFT),
        "front_R_2020": shift_bb([40.0, -58.0, -520.0, 60.0, -42.9, -20.0], *SIBOOR_SHIFT),
        "rear_L_2020": shift_bb([-450.0, 430.0, -520.0, -430.0, 450.0, -20.0], *SIBOOR_SHIFT),
        "rear_R_2020": shift_bb([40.0, 430.0, -520.0, 60.0, 450.0, -20.0], *SIBOOR_SHIFT),
    }

    # Combine left/right AWD total keep-out zones (brackets + motors + connector margin)
    awd_L_total = [
        min(sib["awd_L_upper_brkt"][0], sib["awd_L_lower_brkt"][0], sib["awd_L_motor"][0]),
        min(sib["awd_L_upper_brkt"][1], sib["awd_L_lower_brkt"][1], sib["awd_L_motor"][1]),
        min(sib["awd_L_upper_brkt"][2], sib["awd_L_lower_brkt"][2], sib["awd_L_motor"][2]),
        max(sib["awd_L_upper_brkt"][3], sib["awd_L_lower_brkt"][3], sib["awd_L_motor"][3]),
        max(sib["awd_L_upper_brkt"][4], sib["awd_L_lower_brkt"][4], sib["awd_L_motor"][4]),
        max(sib["awd_L_upper_brkt"][5], sib["awd_L_lower_brkt"][5], sib["awd_L_motor"][5]),
    ]
    awd_R_total = [
        min(sib["awd_R_upper_brkt"][0], sib["awd_R_lower_brkt"][0], sib["awd_R_motor"][0]),
        min(sib["awd_R_upper_brkt"][1], sib["awd_R_lower_brkt"][1], sib["awd_R_motor"][1]),
        min(sib["awd_R_upper_brkt"][2], sib["awd_R_lower_brkt"][2], sib["awd_R_motor"][2]),
        max(sib["awd_R_upper_brkt"][3], sib["awd_R_lower_brkt"][3], sib["awd_R_motor"][3]),
        max(sib["awd_R_upper_brkt"][4], sib["awd_R_lower_brkt"][4], sib["awd_R_motor"][4]),
        max(sib["awd_R_upper_brkt"][5], sib["awd_R_lower_brkt"][5], sib["awd_R_motor"][5]),
    ]

    # Exact XY Joint / Y-rail front stop -> X-gantry front-most Y!
    # In model: Y_rail front = 55.50. Wait: where are the XY joint carriages relative to X-gantry 2020?
    # Let's check using Siboor 350 bed front edge (PEI Y=32.80..390.80, bed 40.80..390.80)
    # Stock Lineux Hotswap nozzle offset relative to X-gantry 2020 front face:
    #   Carriage v37: gantry 2020 front Y=182.90; Tool v28 nozzle center Y = 141.80 (from Nozzle bbox 137.758..145.841)
    #   -> nozzle is 41.10 mm in FRONT of X-gantry 2020 front face!
    #   When nozzle is at bed Y = 40.80 (print area front):
    #     X-gantry 2020 front Y = 40.80 + 41.10 = 81.90 mm
    #   When nozzle is at bed Y = 32.80 (very front of PEI tab):
    #     X-gantry 2020 front Y = 32.80 + 41.10 = 73.90 mm
    #   Wait: check actual Siboor 350 XY joints in all_bboxes to get EXACT front Y limit!
    xy_joint_cands = []
    for s in sib_all["solids"]:
        x0, y0, z0, x1, y1, z1 = shift_bb(s["bbox"], *SIBOOR_SHIFT)
        if z1 > -162 and z0 < -118 and y0 > 240 and y1 < 320 and (x0 < -210 or x1 > 210):
            if 10 <= max(s["dims"]) <= 120:
                xy_joint_cands.append((s["id"], s["name"], [x0, y0, z0, x1, y1, z1]))

    gantry_y_front_model = sib["x_gantry_2020_modelpos"][1]
    xy_joint_y_front_min = min((b[1] for _, _, b in xy_joint_cands), default=gantry_y_front_model - 20.0)
    xy_joint_overhang_front = gantry_y_front_model - xy_joint_y_front_min
    # Left/right Y-rail front end is 55.50; AWD bracket rear is 51.50; MGN9/12 block cannot pass 55.50!
    # So gantry front-most Y (2020 front face):
    # Wait: check exact rail block inside xy_joint_cands
    y_blocks = []
    for s in sib_all["solids"]:
        x0, y0, z0, x1, y1, z1 = shift_bb(s["bbox"], *SIBOOR_SHIFT)
        if z1 > -158 and z0 < -145 and (x0 < -238 or x1 > 238) and 25 <= (y1 - y0) <= 55 and 240 <= y0 <= 300:
            y_blocks.append((s["id"], [x0, y0, z0, x1, y1, z1]))
    y_block_len = max((b[4] - b[1] for _, b in y_blocks), default=45.4)
    y_block_front_offset = gantry_y_front_model - min((b[1] for _, b in y_blocks), default=gantry_y_front_model)

    # Stock Dockslide v3 key parts aligned to canonical frame (X=0 center, Y=0 front outer face, Z=+300 hat top)
    ds_meta = json.load(open("cache/dockslide_siboor/dockslide_v3_meta.json"))
    ds_parts = {}
    for e in ds_meta["entries"]:
        nm = e["name"]
        if nm in (
            "dockslide_idler_left",
            "dockslide_idler_right",
            "dockslide_mount_left",
            "dockslide_mount_right",
            "dockslide_motor_mount_left",
            "dockslide_motor_mount_right",
            "2020 Extrusion 400mm",
            "mgn 9 rail 650mm",
            "mgn 9 rail 650mm (1)",
            "GT2 9mm Belt",
            "GT2 9mm Belt (1)",
            "Nema 17 42-40",
            "Nema 17 42-40 (1)",
        ):
            ds_parts[nm] = shift_bb(e["bbox"], DS_V3_X_SHIFT, DS_V3_Y_SHIFT, DS_V3_Z_SHIFT)

    # Dockslide v3 docking position derived from Siboor 350 X-gantry Z = [-150, -130]
    # and stock Voron 2.4r2 front-extrusion-aligned Y = [13.35, 33.35]
    # (crossbar front = 13.35, crossbar rear = 33.35 -> flush inside 20mm rail offset like Voron 2.4r2!)
    crossbar_dock_y = (13.35, 33.35)
    crossbar_dock_z = (-150.0, -130.0)
    # Crossbar shifted down to exact docking Z:
    dz_to_dock = crossbar_dock_z[0] - (-150.0)

    # Convert Voron Dock v14 + Tool v28 into canonical frame at docking position
    # Raw crossbar in Docks v14: Y=[95.25, 115.25], Z=[48.319, 68.319]
    dk_dy = crossbar_dock_y[0] - HS_CROSSBAR_Y_RAW[0]
    dk_dz = crossbar_dock_z[0] - HS_CROSSBAR_Z_RAW[0]
    dock_voron = {
        "2020_crossbar_400": [-200.0, crossbar_dock_y[0], crossbar_dock_z[0], 200.0, crossbar_dock_y[1], crossbar_dock_z[1]],
        "dock_mount": shift_bb([110.995, 95.25, 68.319, 146.995, 115.25, 95.692], -HS_X_CENTER, dk_dy, dk_dz),
        "dock": shift_bb([110.995, 115.25, 57.361, 146.995, 127.9, 95.692], -HS_X_CENTER, dk_dy, dk_dz),
        "dowel_pin": shift_bb([135.8, 119.4, 78.172, 140.8, 154.4, 83.172], -HS_X_CENTER, dk_dy, dk_dz),
        "nozzle_blocker_mount": shift_bb([110.995, 95.25, -12.09, 142.2, 115.25, 48.319], -HS_X_CENTER, dk_dy, dk_dz),
        "nozzle_blocker": shift_bb([118.252, 100.25, -11.09, 137.557, 158.547, -1.99], -HS_X_CENTER, dk_dy, dk_dz),
        # Docked Tool v28 envelope (standard hotend, e.g. Rapido HF / V6 CHP / TZ V6 3.0 / Revo)
        "toolhead": shift_bb([112.495, 127.9, 57.16, 140.905, 153.062, 130.36], -HS_X_CENTER, dk_dy, dk_dz),
        "hotend_shroud": shift_bb([110.95, 127.9, 18.66, 142.45, 153.05, 57.16], -HS_X_CENTER, dk_dy, dk_dz),
        "nozzle_tip": shift_bb([123.2, 137.76, -3.14, 130.2, 145.84, 17.86], -HS_X_CENTER, dk_dy, dk_dz),
        "fan_3010": shift_bb([111.7, 117.9, 18.66, 141.7, 127.9, 55.06], -HS_X_CENTER, dk_dy, dk_dz),
        "connector_cover_cabletie": shift_bb([113.45, 118.25, 97.06, 139.95, 127.9, 150.66], -HS_X_CENTER, dk_dy, dk_dz),
        "cable_clip_12mm": shift_bb([118.45, 123.6, 177.36, 134.95, 144.0, 182.36], -HS_X_CENTER, dk_dy, dk_dz),
        "ptfe_loop_top": shift_bb([124.7, 139.8, 104.36, 128.7, 143.8, 162.36], -HS_X_CENTER, dk_dy, dk_dz),
    }

    # Where is X-gantry 2020 when Carriage v37 docks onto this crossbar?
    # Raw X-gantry 2020 front Y = 182.90, dock crossbar front Y = 95.25 -> offset = +87.65 mm
    gantry_dock_y_front = crossbar_dock_y[0] + 87.65
    gantry_dock_nozzle_y = gantry_dock_y_front - 41.10  # nozzle center when docked
    # Carriage v37 at docking position:
    cg_dy = gantry_dock_y_front - HS_GANTRY_Y_RAW[0]
    cg_dz = crossbar_dock_z[0] - HS_GANTRY_Z_RAW[0]
    carriage_dock = {
        "x_gantry_2020": [-215.0, gantry_dock_y_front, -150.0, 215.0, gantry_dock_y_front + 20.0, -130.0],
        "mgn12h_rail": [-200.0, gantry_dock_y_front - 8.0, -146.0, 200.0, gantry_dock_y_front, -134.0],
        "carriage": shift_bb([95.409, 149.6, 27.219, 157.974, 160.5, 139.271], -HS_X_CENTER, cg_dy, cg_dz),
        "latch": shift_bb([131.574, 133.0, 78.192, 153.493, 155.4, 142.159], -HS_X_CENTER, cg_dy, cg_dz),
        "duct": shift_bb([103.942, 142.571, -1.186, 149.458, 169.865, 44.819], -HS_X_CENTER, cg_dy, cg_dz),
        "nema14": shift_bb([98.977, 154.5, 81.819, 145.765, 180.5, 118.319], -HS_X_CENTER, cg_dy, cg_dz),
        "adapter_5015": shift_bb([95.409, 198.256, 72.599, 157.974, 218.857, 151.824], -HS_X_CENTER, cg_dy, cg_dz),
        "pug_top": shift_bb([117.637, 180.339, 137.41, 135.772, 197.939, 200.824], -HS_X_CENTER, cg_dy, cg_dz),
    }

    # Check if X-gantry CAN reach gantry_dock_y_front on Siboor 350 AWD!
    # Minimum possible gantry 2020 front Y from Y-rail front stop (55.50) + y_block_front_offset:
    gantry_min_y_from_rail = sib["left_y_rail"][1] + y_block_front_offset
    gantry_min_y_from_bed = sib["bed_plate"][1] + 41.10  # nozzle at Y_bed_front (40.80)

    # Stowed position check inside 300 mm hat (Z = 0 .. +300)
    # Stock Dockslide v3 top motor mount sits at Z = [236.99, 300.00]
    # Lowest point of docked tool + nozzle blocker relative to crossbar bottom:
    blocker_below_crossbar = dock_voron["2020_crossbar_400"][2] - dock_voron["nozzle_blocker_mount"][2]  # 60.41 mm
    # Highest point of docked tool (connector_cover_cabletie / cable_clip / ptfe) relative to crossbar bottom:
    tool_top_above_crossbar = dock_voron["connector_cover_cabletie"][5] - dock_voron["2020_crossbar_400"][2]
    cable_clip_above_crossbar = dock_voron["cable_clip_12mm"][5] - dock_voron["2020_crossbar_400"][2]
    # Highest point of Carriage v37 (excluding pug umbilical bend):
    carriage_solid_top_z = carriage_dock["adapter_5015"][5]  # -46.50 mm!
    carriage_pug_top_z = carriage_dock["pug_top"][5]  # +2.50 mm!
    # Highest point of AWD motor:
    awd_top_z = awd_L_total[5]  # -72.00 mm!

    # Minimum stowed crossbar bottom Z to clear carriage_adapter_5015 (+10mm margin):
    min_stow_crossbar_bot_clear_5015 = carriage_solid_top_z + 10.0 + blocker_below_crossbar
    # Minimum stowed crossbar bottom Z to clear pug top (+5mm margin):
    min_stow_crossbar_bot_clear_pug = carriage_pug_top_z + 5.0 + blocker_below_crossbar
    # Required crossbar travel from docked (-150) to stowed:
    # And MAX stowed crossbar bottom Z so cable_clip / toolhead / dockslide motor mount fits inside Z=+300 hat!
    # Stock Dockslide v3 motor mount bottom is Z = 300 - 63.0 = +237.0 (NEMA 17 occupies X=±190..±242, Y=5..65, Z=237.8..280.1)
    # Center docks clear the NEMA 17 in X! So toolhead top just needs to clear top panel Z=+300 (leave 20mm umbilical room -> Z<=280).
    max_stow_crossbar_bot_hat300 = 280.0 - cable_clip_above_crossbar
    # Also check: where is crossbar top if dockslide_mount_left/right hits motor mount bottom Z=237?
    # dockslide_mount top is +10.0mm above crossbar top (+30mm above crossbar bottom):
    max_stow_crossbar_bot_motor_clr = 237.0 - 30.0  # +207.0 mm

    # Check AWD collisions of stock Dockslide v3 mounts/crossbar/idlers/rails at docking Z
    ds_mount_L_dock = shift_bb(ds_parts["dockslide_mount_left"], 0, 0, crossbar_dock_z[0] - (ds_parts["2020 Extrusion 400mm"][2]))
    ds_mount_R_dock = shift_bb(ds_parts["dockslide_mount_right"], 0, 0, crossbar_dock_z[0] - (ds_parts["2020 Extrusion 400mm"][2]))
    ds_xbar_dock = shift_bb(ds_parts["2020 Extrusion 400mm"], 0, 0, crossbar_dock_z[0] - (ds_parts["2020 Extrusion 400mm"][2]))
    # Stock Dockslide v3 idler sits at the bottom of the 2020 vertical extrusion:
    #   In v3, idler bottom is -38.096, crossbar dock was -150 -> let's place idler at Z=[-170, -84.35] (spanning AWD!)
    ds_idler_L_at_dock = shift_bb(ds_parts["dockslide_idler_left"], 0, 0, -170.0 - ds_parts["dockslide_idler_left"][2])
    ds_idler_R_at_dock = shift_bb(ds_parts["dockslide_idler_right"], 0, 0, -170.0 - ds_parts["dockslide_idler_right"][2])

    # Option 1 (AWD-clear Z): put bottom of Dockslide MGN9 rail + idler ABOVE AWD motor top (Z = -72)!
    #   Wait: then can a cantilevered drop-bracket lower the crossbar from Z = -55 down to Z = -150?
    #   YES! Check total stroke from docked (-150) to stowed (+140..+180) = 290..330 mm!
    #   Or MGN9 rail starts at Z = -68, extends to Z = +235 (~300mm or 350mm MGN9C rail!),
    #   with carriage mount dropping down 82 mm ONLY inside X = [-188, +188] (clear of AWD)!
    #   OR mount narrow vertical 2020 rails INSIDE X = [-188, +188] (then Xbar = ~320-340mm) — wait: compare tool count!

    collisions_stock_v3 = {
        "xbar_400_vs_awd_L_total": bbox_overlap(ds_xbar_dock, awd_L_total),
        "xbar_400_vs_awd_R_total": bbox_overlap(ds_xbar_dock, awd_R_total),
        "mount_L_vs_awd_L_total": bbox_overlap(ds_mount_L_dock, awd_L_total),
        "mount_R_vs_awd_R_total": bbox_overlap(ds_mount_R_dock, awd_R_total),
        "idler_L_vs_awd_L_total": bbox_overlap(ds_idler_L_at_dock, awd_L_total),
        "idler_R_vs_awd_R_total": bbox_overlap(ds_idler_R_at_dock, awd_R_total),
        "xbar_400_vs_awd_L_motor": bbox_overlap(ds_xbar_dock, sib["awd_L_motor"]),
        "xbar_400_vs_awd_R_motor": bbox_overlap(ds_xbar_dock, sib["awd_R_motor"]),
        "xbar_400_vs_awd_L_upper_brkt": bbox_overlap(ds_xbar_dock, sib["awd_L_upper_brkt"]),
        "xbar_400_vs_awd_L_lower_brkt": bbox_overlap(ds_xbar_dock, sib["awd_L_lower_brkt"]),
    }

    # Tool count calculations!
    # Voron Dock v14:
    #   dock width = 36.00 mm (left of nozzle = 15.705 mm, right of nozzle = 20.295 mm)
    #   toolhead shroud width = 31.50 mm (symmetric +/- 15.75 mm around nozzle)
    #   minimum pitch without dock touching = 36.00 mm (use 37.0 or 38.0 mm for clean 1-2 mm gap, or check 36.0)
    # Clear X span between AWD CNC brackets (with 2 mm per-side clearance):
    awd_clear_span_raw = awd_R_total[0] - awd_L_total[3]  # 379.32 mm
    awd_clear_with_margin = awd_clear_span_raw - 4.0  # 375.32 mm (2 mm/side)
    # Wait: if the drop-arms / mounts ride INSIDE the AWD brackets (X=±189.66):
    #   Option A: Side vertical rails stay at ±235 (ABOVE AWD, Z >= -72), drop-arms at ±178..±188 (10 mm thick)
    #     -> crossbar length = ~356 mm!
    #   Option B: Narrower frame-mounted vertical rails at ±185 (full vertical travel right past AWD!)
    #     -> crossbar length = ~310-320 mm (dockslide mounts take ~30mm each side -> ~60mm total)!
    #   Option C: 2020 crossbar length = 374 mm if cantilevered from ABOVE? Wait: drop-arm thickness eats 2 * t_arm!
    #     Check actual X clearance needed for a rigid drop-arm (10-12 mm wide ABS/CF) between AWD bracket (±189.66) and dock body!
    tool_count_table = {}
    for bar_len in (370, 360, 355, 350, 340, 330, 320, 310):
        # Note dock_mount is 36.0 wide, asymmetric: left 15.705, right 20.295
        # Total span for N docks at pitch P: (N-1)*P + 36.0 <= bar_len - 4.0 (2mm end clearance)
        row = {}
        for pitch in (36.5, 38.0, 40.0):
            n_max = int(math.floor((bar_len - 4.0 - 36.0) / pitch)) + 1
            row[f"pitch_{pitch}"] = {
                "max_tools": n_max,
                "used_x": round((n_max - 1) * pitch + 36.0, 2),
                "margin_each_end": round(0.5 * (bar_len - ((n_max - 1) * pitch + 36.0)), 2),
            }
        # Also note the official Lineux Excel formula: ROUNDDOWN((bar_len - 22) / 35, 0)
        row["official_excel_formula"] = int(math.floor((bar_len - 22.0) / 35.0))
        tool_count_table[f"bar_{bar_len}mm"] = row

    # Check if drop-arm passes BETWEEN AWD motor (±191.7) and front_top_2020 — NO, Y=13..33 overlaps motor Y=1..51!
    # What about Y of drop-arm? Can drop-arm go BEHIND AWD motor (Y > 51.5)?
    # Check: AWD motor/bracket rear Y = 51.50! Y_rail starts at 55.50!
    # And what about toolhead / gantry hitting a drop-arm at Y > 51.5? NO, XY-joint is at X=±220..±250, Y>=55.5!
    # Wait: if the drop-arm goes IN FRONT of the AWD bracket? AWD bracket Y_min = -1.0! Door gasket Y = -3.0..0.0! NO room in front!
    # So to clear AWD brackets (X = ±189.66 .. ±255.0, Y = -1.0 .. 51.5, Z = -160 .. -72),
    # the crossbar + drop-arms MUST stay inside X = [-189.66, +189.66]!

    # 300 mm Hat Extrusions & Panel Dimensions (matching Siboor Trident 350 outer frame 510 x 510 mm!)
    hat_300 = {
        "frame_outer_xy_mm": [510.0, 510.0],
        "frame_inner_clear_xy_mm": [470.0, 470.0],
        "hat_height_mm": HAT_HEIGHT,
        "hat_vertical_2020_x4_mm": HAT_HEIGHT,  # sits on top of main frame Z=0..+300
        "hat_top_horizontal_2020_x4_mm": 470.0,  # connects between the 4 corner 2020 posts
        "dockslide_front_vertical_2020_fullheight_option_x2_mm": 500.0 + HAT_HEIGHT,  # 800 mm if replacing front verticals (vs 1000mm on Voron 2.4r2 470mm hat)
        "hat_side_panels_x2_mm": [504.0, HAT_HEIGHT - 6.0],  # matches 1ri / Voron 2.4 panel inset pattern
        "hat_rear_panel_x1_mm": [484.0, HAT_HEIGHT - 6.0],
        "hat_top_panel_x1_mm": [484.0, 504.0],
        "note_panels": "Exact panel sizes depend on blind-joint vs corner-bracket assembly and 3mm foam tape/panel clips; verify before cutting acrylic.",
    }

    report = {
        "canonical_frame_definition": {
            "X": "0 at centerline (Left=-255..-235, Right=+235..+255)",
            "Y": "0 at front outer face of MAIN 2020 frame (inner front=20, rear outer=510; Siboor door frame at -23..-3)",
            "Z": "0 at top outer face of MAIN upper 2020 frame (chamber=-500..0, 300mm hat=0..+300)",
        },
        "siboor_350_canonical": sib,
        "awd_keepout_zones": {
            "left_total": awd_L_total,
            "right_total": awd_R_total,
            "clear_x_between_motors_mm": round(sib["awd_R_motor"][0] - sib["awd_L_motor"][3], 2),
            "clear_x_between_cnc_brackets_mm": round(awd_clear_span_raw, 2),
            "awd_motor_top_z_mm": awd_top_z,
            "awd_motor_depth_from_main_front_mm": round(sib["awd_L_motor"][4], 2),
            "awd_bracket_depth_from_main_front_mm": round(sib["awd_L_upper_brkt"][4], 2),
        },
        "docking_kinematics": {
            "crossbar_dock_y_mm": list(crossbar_dock_y),
            "crossbar_dock_z_mm": list(crossbar_dock_z),
            "gantry_dock_2020_front_y_mm": round(gantry_dock_y_front, 2),
            "gantry_dock_nozzle_y_mm": round(gantry_dock_nozzle_y, 2),
            "gantry_model_2020_front_y_mm": round(gantry_y_front_model, 2),
            "y_block_length_detected_mm": round(y_block_len, 2),
            "y_block_front_offset_from_gantry_2020_mm": round(y_block_front_offset, 2),
            "gantry_min_y_from_y_rail_stop_mm": round(gantry_min_y_from_rail, 2),
            "gantry_min_y_for_bed_y40_8_mm": round(gantry_min_y_from_bed, 2),
            "can_stock_carriage_reach_dock_at_y13_35": bool(gantry_dock_y_front >= gantry_min_y_from_rail),
            "dock_y_slack_vs_rail_stop_mm": round(gantry_dock_y_front - gantry_min_y_from_rail, 2),
            "dock_voron_canonical": dock_voron,
            "carriage_dock_canonical": carriage_dock,
        },
        "hat_300_vertical_budget": {
            "hat_height_mm": HAT_HEIGHT,
            "blocker_below_crossbar_bot_mm": round(blocker_below_crossbar, 2),
            "tool_connector_above_crossbar_bot_mm": round(tool_top_above_crossbar, 2),
            "cable_clip_above_crossbar_bot_mm": round(cable_clip_above_crossbar, 2),
            "carriage_5015_top_z_mm": round(carriage_solid_top_z, 2),
            "carriage_pug_top_z_mm": round(carriage_pug_top_z, 2),
            "min_stow_crossbar_bot_clear_5015_mm": round(min_stow_crossbar_bot_clear_5015, 2),
            "min_stow_crossbar_bot_clear_pug_mm": round(min_stow_crossbar_bot_clear_pug, 2),
            "max_stow_crossbar_bot_for_cable_clip_in_300hat_mm": round(max_stow_crossbar_bot_hat300, 2),
            "max_stow_crossbar_bot_below_motor_mount_mm": round(max_stow_crossbar_bot_motor_clr, 2),
            "feasible_stow_window_clear_5015_mm": [
                round(min_stow_crossbar_bot_clear_5015, 2),
                round(min(max_stow_crossbar_bot_hat300, max_stow_crossbar_bot_motor_clr), 2),
            ],
            "feasible_stow_window_clear_pug_mm": [
                round(min_stow_crossbar_bot_clear_pug, 2),
                round(min(max_stow_crossbar_bot_hat300, max_stow_crossbar_bot_motor_clr), 2),
            ],
            "stroke_needed_clear_5015_mm": round(min_stow_crossbar_bot_clear_5015 - crossbar_dock_z[0], 2),
            "stroke_needed_clear_pug_mm": round(min_stow_crossbar_bot_clear_pug - crossbar_dock_z[0], 2),
        },
        "stock_dockslide_v3_canonical": ds_parts,
        "collisions_stock_v3_at_dock_z": collisions_stock_v3,
        "tool_count_analysis": tool_count_table,
        "hat_300_extrusions_panels": hat_300,
    }

    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump(report, f, indent=2)
    print(f"Saved report -> {OUT_JSON}")

    # Quick console summary
    print("\n=== SUMMARY ===")
    print(f"AWD clear X between CNC brackets : {awd_clear_span_raw:.2f} mm (L={awd_L_total[3]:.2f}, R={awd_R_total[0]:.2f})")
    print(f"AWD motor Z range                : [{sib['awd_L_motor'][2]:.1f}, {sib['awd_L_motor'][5]:.1f}] mm (top is {abs(awd_top_z):.1f} mm below frame top)")
    print(f"AWD bracket Z range              : [{sib['awd_L_lower_brkt'][2]:.1f}, {sib['awd_L_upper_brkt'][5]:.1f}] mm, Y=[{sib['awd_L_upper_brkt'][1]:.1f}, {sib['awd_L_upper_brkt'][4]:.1f}] mm")
    print(f"Dock crossbar docking Y/Z        : Y={crossbar_dock_y}, Z={crossbar_dock_z}")
    print(f"X-gantry 2020 front Y at dock    : {gantry_dock_y_front:.2f} mm (nozzle Y={gantry_dock_nozzle_y:.2f})")
    print(f"X-gantry min Y from rail stop    : {gantry_min_y_from_rail:.2f} mm (slack = {gantry_dock_y_front - gantry_min_y_from_rail:+.2f} mm)")
    print(f"X-gantry min Y for bed Y=40.8    : {gantry_min_y_from_bed:.2f} mm")
    print(f"300mm hat stow window (clr 5015) : [{min_stow_crossbar_bot_clear_5015:.1f}, {min(max_stow_crossbar_bot_hat300, max_stow_crossbar_bot_motor_clr):.1f}] mm (stroke >= {min_stow_crossbar_bot_clear_5015 - crossbar_dock_z[0]:.1f} mm)")
    print(f"300mm hat stow window (clr pug)  : [{min_stow_crossbar_bot_clear_pug:.1f}, {min(max_stow_crossbar_bot_hat300, max_stow_crossbar_bot_motor_clr):.1f}] mm (stroke >= {min_stow_crossbar_bot_clear_pug - crossbar_dock_z[0]:.1f} mm)")
    print(f"  (cable_clip ceiling = {max_stow_crossbar_bot_hat300:.1f}, motor_mount ceiling = {max_stow_crossbar_bot_motor_clr:.1f})")
    print("\nCollisions of STOCK DockSlide v3 at docking Z:")
    for k, v in collisions_stock_v3.items():
        if v["collides"]:
            print(f"  COLLIDE {k}: ox={v['ox']}, oy={v['oy']}, oz={v['oz']}")
    print("\nMax Tool Count Table (Voron Dock v14 width=36.0mm):")
    for bl, row in tool_count_table.items():
        print(f"  {bl}: p36.5->{row['pitch_36.5']['max_tools']} | p38.0->{row['pitch_38.0']['max_tools']} | p40.0->{row['pitch_40.0']['max_tools']} | excel={row['official_excel_formula']}")

    # ------------------------------------------------------------------
    # Diagnostic Plot 1: Top-down XY view (front 180 mm)
    # ------------------------------------------------------------------
    def rect(ax, bb, idx=(0, 1), **kw):
        i, j = idx
        r = mpatches.Rectangle((bb[i], bb[j]), bb[i + 3] - bb[i], bb[j + 3] - bb[j], **kw)
        ax.add_patch(r)

    fig, ax = plt.subplots(figsize=(13, 6.5))
    # Frame
    rect(ax, sib["front_top_2020"], facecolor="#d0d0d0", edgecolor="#555", lw=1, label="Main 2020 frame")
    rect(ax, sib["front_L_2020"], facecolor="#a0a0a0", edgecolor="#333", lw=1)
    rect(ax, sib["front_R_2020"], facecolor="#a0a0a0", edgecolor="#333", lw=1)
    rect(ax, sib["door_top_2020"], facecolor="#e8e8e8", edgecolor="#888", ls="--", lw=1, label="Siboor door 2020 (Y=-23..-3)")
    # AWD brackets + motors
    rect(ax, sib["awd_L_upper_brkt"], facecolor="#e74c3c", alpha=0.45, edgecolor="#922b21", lw=1.5, label="AWD CNC bracket (Z=-160..-120)")
    rect(ax, sib["awd_R_upper_brkt"], facecolor="#e74c3c", alpha=0.45, edgecolor="#922b21", lw=1.5)
    rect(ax, sib["awd_L_motor"], facecolor="#c0392b", alpha=0.75, edgecolor="#641e16", lw=1.5, label="AWD NEMA 17 motor (Z=-165..-72)")
    rect(ax, sib["awd_R_motor"], facecolor="#c0392b", alpha=0.75, edgecolor="#641e16", lw=1.5)
    # Bed & Y rails
    rect(ax, sib["pei_plate"], facecolor="#fef9e7", edgecolor="#b7950b", lw=1, label="PEI bed 350x350")
    rect(ax, sib["left_y_rail"], facecolor="#7f8c8d", edgecolor="#2c3e50", lw=1)
    rect(ax, sib["right_y_rail"], facecolor="#7f8c8d", edgecolor="#2c3e50", lw=1)
    # X-gantry at docking Y
    rect(ax, carriage_dock["x_gantry_2020"], facecolor="#2980b9", alpha=0.35, edgecolor="#1b4f72", lw=1.5, label=f"X-gantry 2020 @ dock Y={gantry_dock_y_front:.1f}")
    rect(ax, carriage_dock["carriage"], facecolor="#3498db", alpha=0.6, edgecolor="#1b4f72", lw=1)
    # Stock DockSlide v3 mounts & 400mm crossbar (RED outline = collides!)
    rect(ax, ds_xbar_dock, facecolor="none", edgecolor="#ff00ff", lw=2, ls="--", label="Stock DS v3 400mm crossbar (COLLIDES)")
    rect(ax, ds_mount_L_dock, facecolor="none", edgecolor="#ff00ff", lw=2, ls=":")
    rect(ax, ds_mount_R_dock, facecolor="none", edgecolor="#ff00ff", lw=2, ls=":")
    # Proposed narrow 350mm crossbar + 9 tools (36.5..38mm pitch demo: 9@38 or 8@38)
    prop_bar = [-175.0, crossbar_dock_y[0], crossbar_dock_z[0], 175.0, crossbar_dock_y[1], crossbar_dock_z[1]]
    rect(ax, prop_bar, facecolor="#2ecc71", alpha=0.45, edgecolor="#196f3d", lw=1.5, label="Narrow 350mm crossbar (clear of AWD)")
    n_demo, p_demo = 8, 38.0
    xs_demo = np.linspace(-0.5 * (n_demo - 1) * p_demo, 0.5 * (n_demo - 1) * p_demo, n_demo)
    for idx, xc in enumerate(xs_demo):
        dk_box = [xc - 15.705, crossbar_dock_y[1], 0, xc + 20.295, crossbar_dock_y[1] + 12.65, 0]
        tl_box = [xc - 15.75, crossbar_dock_y[1] + 12.65, 0, xc + 15.75, crossbar_dock_y[1] + 37.8, 0]
        rect(ax, dk_box, facecolor="#27ae60", alpha=0.7, edgecolor="#145a32", lw=0.8)
        rect(ax, tl_box, facecolor="#58d68d", alpha=0.5, edgecolor="#145a32", lw=0.8)
        ax.text(xc, crossbar_dock_y[1] + 25, f"T{idx}", ha="center", va="center", fontsize=7, weight="bold")
    ax.axvline(-189.66, color="#922b21", ls=":", lw=1)
    ax.axvline(189.66, color="#922b21", ls=":", lw=1)
    ax.text(0, 56, f"Clear X between AWD CNC brackets = {awd_clear_span_raw:.1f} mm", ha="center", fontsize=9, color="#922b21", weight="bold")
    ax.set_xlim(-270, 270)
    ax.set_ylim(-35, 165)
    ax.set_aspect("equal")
    ax.set_xlabel("X (mm, 0 = center)")
    ax.set_ylabel("Y (mm, 0 = main frame front outer face)")
    ax.set_title("Siboor Trident 350 AWD — Top-Down XY Clearance (Front Zone + 8 Demo Tools @ 38mm Pitch)")
    ax.legend(loc="upper right", fontsize=7.5, ncol=2)
    ax.grid(True, alpha=0.25)
    plt.tight_layout()
    p1 = os.path.join(SCRATCH_DIR, "diag_xy_gantry_awd.png")
    plt.savefig(p1, dpi=150)
    plt.close(fig)

    # ------------------------------------------------------------------
    # Diagnostic Plot 2: Front XZ view (chamber top + 300mm hat)
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(12, 8.5))
    # Main frame + 300 mm hat
    rect(ax, [-255, 0, -500, -235, 20, 0], (0, 2), facecolor="#b0b0b0", edgecolor="#444")
    rect(ax, [235, 0, -500, 255, 20, 0], (0, 2), facecolor="#b0b0b0", edgecolor="#444")
    rect(ax, sib["front_top_2020"], (0, 2), facecolor="#d0d0d0", edgecolor="#444", lw=1.2, label="Main frame upper 2020 (Z=-20..0)")
    # Hat verticals & top bar
    rect(ax, [-255, 0, 0, -235, 20, HAT_HEIGHT], (0, 2), facecolor="#d6eaf8", edgecolor="#2e86c1", lw=1.2, label="300 mm Hat 2020 (Z=0..+300)")
    rect(ax, [235, 0, 0, 255, 20, HAT_HEIGHT], (0, 2), facecolor="#d6eaf8", edgecolor="#2e86c1", lw=1.2)
    rect(ax, [-235, 0, HAT_HEIGHT - 20, 235, 20, HAT_HEIGHT], (0, 2), facecolor="#d6eaf8", edgecolor="#2e86c1", lw=1.2)
    # AWD brackets + motors
    rect(ax, sib["awd_L_upper_brkt"], (0, 2), facecolor="#e74c3c", alpha=0.5, edgecolor="#922b21", label="AWD CNC brkt & motor")
    rect(ax, sib["awd_L_lower_brkt"], (0, 2), facecolor="#e74c3c", alpha=0.5, edgecolor="#922b21")
    rect(ax, sib["awd_R_upper_brkt"], (0, 2), facecolor="#e74c3c", alpha=0.5, edgecolor="#922b21")
    rect(ax, sib["awd_R_lower_brkt"], (0, 2), facecolor="#e74c3c", alpha=0.5, edgecolor="#922b21")
    rect(ax, sib["awd_L_motor"], (0, 2), facecolor="#c0392b", alpha=0.8, edgecolor="#641e16")
    rect(ax, sib["awd_R_motor"], (0, 2), facecolor="#c0392b", alpha=0.8, edgecolor="#641e16")
    # DS v3 top motor mounts + motors at Z=237..300
    rect(ax, ds_parts["dockslide_motor_mount_left"], (0, 2), facecolor="#8e44ad", alpha=0.65, edgecolor="#4a235a", label="DS v3 top motor mount & NEMA 17")
    rect(ax, ds_parts["dockslide_motor_mount_right"], (0, 2), facecolor="#8e44ad", alpha=0.65, edgecolor="#4a235a")
    rect(ax, ds_parts["Nema 17 42-40"], (0, 2), facecolor="#6c3483", alpha=0.5, edgecolor="#4a235a", ls="--")
    rect(ax, ds_parts["Nema 17 42-40 (1)"], (0, 2), facecolor="#6c3483", alpha=0.5, edgecolor="#4a235a", ls="--")
    # Carriage top lines
    ax.axhline(carriage_solid_top_z, color="#2980b9", ls="--", lw=1.2, label=f"Carriage 5015 top (Z={carriage_solid_top_z:.1f})")
    ax.axhline(carriage_pug_top_z, color="#1f618d", ls=":", lw=1.2, label=f"Carriage pug top (Z={carriage_pug_top_z:.1f})")
    # Stock Dockslide v3 400mm crossbar @ docked Z (collides!)
    rect(ax, ds_xbar_dock, (0, 2), facecolor="none", edgecolor="#ff00ff", lw=2, ls="--", label="Stock 400mm Xbar @ dock Z (COLLIDES)")
    # Proposed narrow 350mm crossbar @ DOCKED Z (-150..-130)
    rect(ax, [-175, 0, -150, 175, 0, -130], (0, 2), facecolor="#2ecc71", alpha=0.7, edgecolor="#145a32", lw=1.5, label="Narrow 350mm Xbar (DOCKED Z=-150..-130)")
    # Stowed Z (clear 5015 + 10mm = Z_bot = min_stow_crossbar_bot_clear_5015, or clear pug)
    z_stow = min_stow_crossbar_bot_clear_pug
    rect(ax, [-175, 0, z_stow, 175, 0, z_stow + 20], (0, 2), facecolor="#f39c12", alpha=0.75, edgecolor="#7e5109", lw=1.5, label=f"Narrow Xbar (STOWED Z={z_stow:.0f}..{z_stow+20:.0f}, clears pug)")
    # Docked tools silhouette at stowed Z
    for xc in xs_demo:
        rect(ax, [xc - 15.75, 0, z_stow - blocker_below_crossbar, xc + 15.75, 0, z_stow + tool_top_above_crossbar], (0, 2), facecolor="#f8c471", alpha=0.55, edgecolor="#9c640c", lw=0.8)
    # Proposed MGN9 rail ABOVE AWD (Z = -65 .. +235 -> 300 mm rail!)
    rect(ax, [-235, 0, -65, -228.5, 0, 235], (0, 2), facecolor="#1abc9c", alpha=0.8, edgecolor="#0e6251", label="Proposed MGN9 rail Z=-65..+235 (above AWD)")
    rect(ax, [228.5, 0, -65, 235, 0, 235], (0, 2), facecolor="#1abc9c", alpha=0.8, edgecolor="#0e6251")
    ax.axhline(0, color="#000", lw=1.0, ls="-")
    ax.text(-250, 6, "Frame top Z=0", fontsize=7.5, weight="bold")
    ax.text(0, -140, "DOCKED Xbar", ha="center", va="center", fontsize=8, weight="bold")
    ax.text(0, z_stow + 10, f"STOWED Xbar (+{z_stow - (-150):.0f}mm stroke)", ha="center", va="center", fontsize=8, weight="bold")
    ax.set_xlim(-275, 275)
    ax.set_ylim(-235, 320)
    ax.set_aspect("equal")
    ax.set_xlabel("X (mm, 0 = center)")
    ax.set_ylabel("Z (mm, 0 = main frame top)")
    ax.set_title("Siboor Trident 350 AWD + 300 mm Hat — Front XZ Elevation (Docked vs. Stowed)")
    ax.legend(loc="lower center", fontsize=7.5, ncol=2, bbox_to_anchor=(0.5, -0.22))
    ax.grid(True, alpha=0.25)
    plt.tight_layout()
    p2 = os.path.join(SCRATCH_DIR, "diag_xz_front_view.png")
    plt.savefig(p2, dpi=150, bbox_inches="tight")
    plt.close(fig)

    # ------------------------------------------------------------------
    # Diagnostic Plot 3: Side YZ cross-section
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(10, 9))
    # Main front 2020 + hat front 2020
    rect(ax, [0, 0, -20, 0, 20, 0], (1, 2), facecolor="#b0b0b0", edgecolor="#333", label="Main front top 2020 (Y=0..20, Z=-20..0)")
    rect(ax, [0, -23, -230, 0, -3, 0], (1, 2), facecolor="#e8e8e8", edgecolor="#888", ls="--", label="Siboor door 2020 (Y=-23..-3)")
    rect(ax, [0, 0, 0, 0, 20, HAT_HEIGHT], (1, 2), facecolor="#d6eaf8", edgecolor="#2e86c1", lw=1.2, label="300mm Hat front 2020")
    rect(ax, [0, 0, HAT_HEIGHT - 20, 0, 20, HAT_HEIGHT], (1, 2), facecolor="#d6eaf8", edgecolor="#2e86c1", lw=1.2)
    # AWD motor envelope projected (behind front 2020, at X=±190..235)
    rect(ax, sib["awd_L_motor"], (1, 2), facecolor="#e74c3c", alpha=0.35, edgecolor="#922b21", ls="--", lw=1.5, label="AWD motor (projected, X=±191.7..233.7)")
    # DS v3 top NEMA 17 motor (projected)
    rect(ax, ds_parts["Nema 17 42-40"], (1, 2), facecolor="#8e44ad", alpha=0.35, edgecolor="#4a235a", ls="--", lw=1.5, label="DS v3 top NEMA 17 (projected)")
    # X-gantry + Carriage v37 at docking position
    rect(ax, carriage_dock["x_gantry_2020"], (1, 2), facecolor="#2980b9", alpha=0.6, edgecolor="#1b4f72", label=f"X-gantry 2020 @ dock Y={gantry_dock_y_front:.1f}")
    rect(ax, carriage_dock["carriage"], (1, 2), facecolor="#3498db", alpha=0.55, edgecolor="#1b4f72")
    rect(ax, carriage_dock["duct"], (1, 2), facecolor="#5dade2", alpha=0.55, edgecolor="#1b4f72")
    rect(ax, carriage_dock["nema14"], (1, 2), facecolor="#2e4053", alpha=0.55, edgecolor="#1c2833")
    rect(ax, carriage_dock["adapter_5015"], (1, 2), facecolor="#1f618d", alpha=0.55, edgecolor="#154360", label="Carriage 5015 adapter")
    rect(ax, carriage_dock["pug_top"], (1, 2), facecolor="#85c1e9", alpha=0.45, edgecolor="#1b4f72", ls=":")
    # Dock v14 + Tool v28 DOCKED
    rect(ax, dock_voron["2020_crossbar_400"], (1, 2), facecolor="#2ecc71", alpha=0.8, edgecolor="#145a32", label="Crossbar + Voron Dock v14 (DOCKED)")
    rect(ax, dock_voron["dock_mount"], (1, 2), facecolor="#27ae60", alpha=0.7, edgecolor="#145a32")
    rect(ax, dock_voron["dock"], (1, 2), facecolor="#27ae60", alpha=0.7, edgecolor="#145a32")
    rect(ax, dock_voron["nozzle_blocker_mount"], (1, 2), facecolor="#1e8449", alpha=0.7, edgecolor="#145a32")
    rect(ax, dock_voron["nozzle_blocker"], (1, 2), facecolor="#e67e22", alpha=0.8, edgecolor="#7e5109")
    rect(ax, dock_voron["toolhead"], (1, 2), facecolor="#f5b041", alpha=0.5, edgecolor="#9c640c", label="Tool v28 docked")
    rect(ax, dock_voron["hotend_shroud"], (1, 2), facecolor="#f8c471", alpha=0.5, edgecolor="#9c640c")
    rect(ax, dock_voron["nozzle_tip"], (1, 2), facecolor="#d35400", alpha=0.9, edgecolor="#6e2c00")
    # Dock v14 + Tool v28 STOWED
    dz_s = z_stow - crossbar_dock_z[0]
    for key, fc, ec in [
        ("2020_crossbar_400", "#f39c12", "#7e5109"),
        ("dock_mount", "#f5b041", "#7e5109"),
        ("dock", "#f5b041", "#7e5109"),
        ("nozzle_blocker_mount", "#d68910", "#7e5109"),
        ("nozzle_blocker", "#e67e22", "#7e5109"),
        ("toolhead", "#fdebd0", "#9c640c"),
        ("hotend_shroud", "#fdebd0", "#9c640c"),
        ("connector_cover_cabletie", "#eb984e", "#7e5109"),
        ("cable_clip_12mm", "#d35400", "#6e2c00"),
    ]:
        rect(ax, shift_bb(dock_voron[key], 0, 0, dz_s), (1, 2), facecolor=fc, alpha=0.6, edgecolor=ec)
    # Bed front edge
    rect(ax, sib["pei_plate"], (1, 2), facecolor="#f9e79f", edgecolor="#b7950b", lw=1.5, label="PEI bed (Y=32.8..390.8, Z=-196)")
    ax.axhline(0, color="#000", lw=0.8)
    ax.axhline(HAT_HEIGHT, color="#2e86c1", lw=1.2)
    ax.axvline(sib["left_y_rail"][1], color="#7f8c8d", ls=":", lw=1)
    ax.text(sib["left_y_rail"][1] + 2, -215, f"Y-rail start\nY={sib['left_y_rail'][1]:.1f}", fontsize=7, color="#555")
    ax.set_xlim(-35, 165)
    ax.set_ylim(-235, 320)
    ax.set_aspect("equal")
    ax.set_xlabel("Y (mm, 0 = main frame front outer face)")
    ax.set_ylabel("Z (mm, 0 = main frame top)")
    ax.set_title("Siboor Trident 350 AWD + 300 mm Hat — Side YZ Section (Docked vs. Stowed)")
    ax.legend(loc="lower right", fontsize=7.2)
    ax.grid(True, alpha=0.25)
    plt.tight_layout()
    p3 = os.path.join(SCRATCH_DIR, "diag_yz_side_section.png")
    plt.savefig(p3, dpi=150)
    plt.close(fig)
    print(f"Saved diagnostic plots:\n  {p1}\n  {p2}\n  {p3}")


if __name__ == "__main__":
    main()
