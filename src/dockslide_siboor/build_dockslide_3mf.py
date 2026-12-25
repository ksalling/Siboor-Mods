"""Build and OrcaSlicer-CLI-verify the 3-plate ABS .3mf project file for:
  Siboor Voron Trident 350 AWD — Lineux-Hotswap Belt-Driven DockSlide v3 (300 mm Hat)

Plates (Voron Trident 350x350 mm bed, Sunlu ABS, 0.20mm, 4 walls, 5 top/bot, 40% gyroid, no supports):
  Plate 1 — Primary ABS: DockSlide AWD Remixed Mechanism + Hat Brackets (14 parts)
  Plate 2 — Primary ABS: 8x Lineux Hotswap Voron Docks, Standard Hotend (24 parts in 8 tool columns)
  Plate 3 — Accent ABS ([a]_): 2x belt tensioner + 8x nozzle blocker (10 parts)

Output:
  Siboor Lineux Mod/DockSlide_Trident_350_AWD_300mmHat/Siboor_Trident_350_AWD_DockSlide_300mmHat_ABS.3mf
"""

from __future__ import annotations

import json
import math
import os
import re
import shutil
import subprocess
import sys
import zipfile

import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as mpatches
import matplotlib.pyplot as plt
import numpy as np
import trimesh

THIS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(THIS_DIR, "..", ".."))
WW_DIR = os.path.join(ROOT, "src", "woodworking_3mf")
if WW_DIR not in sys.path:
    sys.path.insert(0, WW_DIR)

import build_woodworking_3mfs as ww

OUT_BASE = os.path.join(ROOT, "Siboor Lineux Mod", "DockSlide_Trident_350_AWD_300mmHat")
REMIX_STL = os.path.join(OUT_BASE, "STL")
STOCK_DS_STL = os.path.join(ROOT, "inputs", "Lineux-Hotswap", "STLs", "Dockslide", "Voron 2.4 r2 350")
STOCK_DK_STL = os.path.join(ROOT, "inputs", "Lineux-Hotswap", "STLs", "Dock", "Voron")
OUT_3MF = os.path.join(OUT_BASE, "Siboor_Trident_350_AWD_DockSlide_300mmHat_ABS.3mf")
ORCA_EXE = r"C:\Program Files\OrcaSlicer\orca-slicer.exe"
SCRATCH_DIR = r"C:\Users\ksall\.gemini\antigravity\brain\e60d3c18-e9a0-4524-936e-6f5a5859865f\scratch"
ORCA_OUT = os.path.join(SCRATCH_DIR, "orca_dockslide_verify")
PREVIEW_PNG = os.path.join(SCRATCH_DIR, "verify_3mf_plates.png")

VORON_PROCESS_OVERRIDES = {
    "wall_loops": "4",
    "top_shell_layers": "5",
    "bottom_shell_layers": "5",
    "sparse_infill_density": "40%",
    "sparse_infill_pattern": "gyroid",
    "enable_support": "0",
}


def load_oriented(path: str, rot_x: float = 0.0, rot_y: float = 0.0, rot_z: float = 0.0) -> tuple[trimesh.Trimesh, np.ndarray]:
    m = trimesh.load(path, force="mesh")
    if rot_x:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_x), [1, 0, 0]))
    if rot_y:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_y), [0, 1, 0]))
    if rot_z:
        m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rot_z), [0, 0, 1]))
    m, sz = ww.center_mesh(m)
    return m, sz


def best_flat_rotation(path: str) -> tuple[trimesh.Trimesh, np.ndarray]:
    """Selects the axis-aligned 90-deg orientation with maximum flat face contact area on Z=0
    (keeps already-flat remixed parts untouched if their bottom contact is already strong)."""
    m0 = trimesh.load(path, force="mesh")
    candidates = [
        (0, 0),
        (90, 0),
        (-90, 0),
        (0, 90),
        (0, -90),
        (180, 0),
    ]
    best = None
    best_score = -1.0
    for rx, ry in candidates:
        m = m0.copy()
        if rx:
            m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(rx), [1, 0, 0]))
        if ry:
            m.apply_transform(trimesh.transformations.rotation_matrix(math.radians(ry), [0, 1, 0]))
        zmin = m.bounds[0, 2]
        zc = m.triangles_center[:, 2]
        nz = m.face_normals[:, 2]
        area = float(m.area_faces[(zc <= zmin + 0.12) & (nz < -0.95)].sum())
        # Mild preference for lower Z height (faster/more stable ABS printing) when tied
        score = area - 0.5 * float(m.extents[2])
        if score > best_score:
            best_score = score
            best = (rx, ry)
    return load_oriented(path, rot_x=best[0], rot_y=best[1])


def place_item(plate: int, name: str, mesh: trimesh.Trimesh, sz: np.ndarray, x: float, y: float, extr: int = 1) -> dict:
    return {
        "name": name,
        "mesh": mesh,
        "sz": sz,
        "plate": plate,
        "pos": (float(x), float(y)),
        "extruder": extr,
    }


def main():
    print("Loading & orienting parts for 3-plate Voron 350 ABS .3mf...", flush=True)
    items: list[dict] = []

    # ------------------------------------------------------------------
    # PLATE 1 — Primary ABS: AWD DockSlide Mechanism + 300mm Hat Brackets (14 parts)
    # Bed: X,Y in [0..350], center (175, 175)
    # ------------------------------------------------------------------
    p1_specs = [
        # Row 1 (Y=255): 2x tall drop-arm mounts (44 x 181.45 mm each) + 2x motor mounts (45 x 63) + 2x idlers (56 x 50)
        # Better layout: drop-arm mounts rotated horizontally (181.45 x 44 mm!) across bottom & top rows!
        ("dockslide_mount_awd_left", load_oriented(os.path.join(REMIX_STL, "dockslide_mount_awd_left.stl"), rot_z=90), 120.0, 290.0),
        ("dockslide_mount_awd_right", load_oriented(os.path.join(REMIX_STL, "dockslide_mount_awd_right.stl"), rot_z=90), 120.0, 225.0),
        # Idlers (56 x 50 mm)
        ("dockslide_idler_awd_left", load_oriented(os.path.join(REMIX_STL, "dockslide_idler_awd_left.stl")), 280.0, 290.0),
        ("dockslide_idler_awd_right", load_oriented(os.path.join(REMIX_STL, "dockslide_idler_awd_right.stl")), 280.0, 220.0),
        # Motor mounts (45 x 63 mm)
        ("dockslide_motor_mount_awd_left", load_oriented(os.path.join(REMIX_STL, "dockslide_motor_mount_awd_left.stl")), 70.0, 140.0),
        ("dockslide_motor_mount_awd_right", load_oriented(os.path.join(REMIX_STL, "dockslide_motor_mount_awd_right.stl")), 145.0, 140.0),
        # Rail post frame clamps (40 x 52 mm)
        ("rail_post_frame_clamp_left", load_oriented(os.path.join(REMIX_STL, "rail_post_frame_clamp_left.stl")), 220.0, 140.0),
        ("rail_post_frame_clamp_right", load_oriented(os.path.join(REMIX_STL, "rail_post_frame_clamp_right.stl")), 285.0, 140.0),
        # 4x hat corner joiners (20 x 60 mm) + 2x rail guards
        ("hat_corner_joiner_1", load_oriented(os.path.join(REMIX_STL, "hat_corner_joiner.stl")), 55.0, 60.0),
        ("hat_corner_joiner_2", load_oriented(os.path.join(REMIX_STL, "hat_corner_joiner.stl")), 95.0, 60.0),
        ("hat_corner_joiner_3", load_oriented(os.path.join(REMIX_STL, "hat_corner_joiner.stl")), 135.0, 60.0),
        ("hat_corner_joiner_4", load_oriented(os.path.join(REMIX_STL, "hat_corner_joiner.stl")), 175.0, 60.0),
        ("rail_guard_1", best_flat_rotation(os.path.join(STOCK_DS_STL, "rail_guard_x2.stl")), 230.0, 60.0),
        ("rail_guard_2", best_flat_rotation(os.path.join(STOCK_DS_STL, "rail_guard_x2.stl")), 265.0, 60.0),
    ]
    for nm, (m, sz), px, py in p1_specs:
        items.append(place_item(1, nm, m, sz, px, py, extr=1))

    # ------------------------------------------------------------------
    # PLATE 2 — Primary ABS: 8x Lineux Hotswap Voron Docks (8 clean columns!)
    # Delete any right-hand column in OrcaSlicer if building fewer than 8 tools.
    # ------------------------------------------------------------------
    m_dock, sz_dock = best_flat_rotation(os.path.join(STOCK_DK_STL, "dock.stl"))
    m_dmnt, sz_dmnt = best_flat_rotation(os.path.join(STOCK_DK_STL, "dock_mount.stl"))
    m_nbm, sz_nbm = best_flat_rotation(os.path.join(STOCK_DK_STL, "nozzle_blocker_mount.stl"))
    # Rotate if needed so narrowest side is along X for tidy 8-column layout
    if sz_dock[0] > sz_dock[1]:
        m_dock.apply_transform(trimesh.transformations.rotation_matrix(math.radians(90), [0, 0, 1]))
        m_dock, sz_dock = ww.center_mesh(m_dock)
    if sz_dmnt[0] > sz_dmnt[1]:
        m_dmnt.apply_transform(trimesh.transformations.rotation_matrix(math.radians(90), [0, 0, 1]))
        m_dmnt, sz_dmnt = ww.center_mesh(m_dmnt)
    if sz_nbm[0] > sz_nbm[1]:
        m_nbm.apply_transform(trimesh.transformations.rotation_matrix(math.radians(90), [0, 0, 1]))
        m_nbm, sz_nbm = ww.center_mesh(m_nbm)

    print(
        f"  Dock oriented dims: dock={np.round(sz_dock,1).tolist()}, "
        f"dock_mount={np.round(sz_dmnt,1).tolist()}, nbm={np.round(sz_nbm,1).tolist()}"
    )
    # 8 columns centered on X=175 -> pitch 40.0 mm => X = [35, 75, 115, 155, 195, 235, 275, 315]
    # Check max X width <= 36 -> 4 mm minimum gap between columns (wait: bump pitch slightly to 40.5 or 41? check!)
    col_xs = [28.0 + i * 42.0 for i in range(8)]  # 28..322 (28mm margin left/right on 350 bed? Check max width!)
    for i, cx in enumerate(col_xs):
        items.append(place_item(2, f"T{i}_dock", m_dock.copy(), sz_dock, cx, 240.0, extr=1))
        items.append(place_item(2, f"T{i}_dock_mount", m_dmnt.copy(), sz_dmnt, cx, 175.0, extr=1))
        items.append(place_item(2, f"T{i}_nozzle_blocker_mount", m_nbm.copy(), sz_nbm, cx, 100.0, extr=1))

    # ------------------------------------------------------------------
    # PLATE 3 — Accent ABS ([a]_): 2x belt tensioner + 8x nozzle blocker (10 parts)
    # ------------------------------------------------------------------
    m_bt, sz_bt = best_flat_rotation(os.path.join(STOCK_DS_STL, "[a]_belt_tensioner_x2.stl"))
    m_nb, sz_nb = best_flat_rotation(os.path.join(STOCK_DK_STL, "[a]_nozzle_blocker.stl"))
    print(f"  Accent oriented dims: belt_tensioner={np.round(sz_bt,1).tolist()}, nozzle_blocker={np.round(sz_nb,1).tolist()}")
    for i in range(8):
        row = i // 4
        col = i % 4
        px = 85.0 + col * 60.0
        py = 225.0 - row * 85.0
        items.append(place_item(3, f"T{i}_[a]_nozzle_blocker", m_nb.copy(), sz_nb, px, py, extr=1))
    items.append(place_item(3, "[a]_belt_tensioner_1", m_bt.copy(), sz_bt, 150.0, 65.0, extr=1))
    items.append(place_item(3, "[a]_belt_tensioner_2", m_bt.copy(), sz_bt, 200.0, 65.0, extr=1))

    # Check zero bounding-box overlaps on EVERY plate + inside 350x350 bed (10mm edge margin)
    plate_names = {
        1: "Primary ABS - DockSlide AWD & Hat Brackets",
        2: "Primary ABS - 8x Voron Docks (Std Hotend)",
        3: "Accent ABS - Tensioners & Nozzle Blockers",
    }
    for pid in (1, 2, 3):
        pitems = [it for it in items if it["plate"] == pid]
        boxes = []
        for it in pitems:
            x, y = it["pos"]
            sx, sy, _ = it["sz"]
            b = (x - 0.5 * sx, y - 0.5 * sy, x + 0.5 * sx, y + 0.5 * sy)
            assert b[0] >= 5.0 and b[1] >= 5.0 and b[2] <= 345.0 and b[3] <= 345.0, f"Out of bed bounds: {it['name']} {b}"
            for nm2, b2 in boxes:
                ox = min(b[2], b2[2]) - max(b[0], b2[0])
                oy = min(b[3], b2[3]) - max(b[1], b2[1])
                if ox > 0 and oy > 0:
                    raise RuntimeError(f"Plate {pid} OVERLAP: {it['name']} vs {nm2} (ox={ox:.2f}, oy={oy:.2f})")
            boxes.append((it["name"], b))
        print(f"Plate {pid} ({plate_names[pid]}): {len(pitems)} parts — ZERO overlaps, within [5..345] mm bed!")

    # Render top-down 3-panel preview PNG
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.6))
    for pid, ax in enumerate(axes, 1):
        ax.add_patch(mpatches.Rectangle((0, 0), 350, 350, facecolor="#f4f6f7", edgecolor="#2c3e50", lw=1.5))
        ax.add_patch(mpatches.Rectangle((10, 10), 330, 330, facecolor="none", edgecolor="#bbb", ls=":", lw=0.8))
        pitems = [it for it in items if it["plate"] == pid]
        fc = "#3498db" if pid == 1 else ("#2ecc71" if pid == 2 else "#e74c3c")
        for it in pitems:
            x, y = it["pos"]
            sx, sy, _ = it["sz"]
            ax.add_patch(mpatches.Rectangle((x - 0.5 * sx, y - 0.5 * sy), sx, sy, facecolor=fc, alpha=0.65, edgecolor="#1c2833", lw=0.8))
            short = it["name"].replace("dockslide_", "ds_").replace("nozzle_blocker", "nb").replace("rail_post_frame_clamp_", "clamp_").replace("hat_corner_joiner_", "join_")
            ax.text(x, y, short, ha="center", va="center", fontsize=4.8, rotation=0 if sx >= sy else 90)
        ax.set_xlim(-8, 358)
        ax.set_ylim(-8, 358)
        ax.set_aspect("equal")
        ax.set_title(f"Plate {pid}: {len(pitems)} parts\n{plate_names[pid]}", fontsize=8.5, weight="bold")
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")
    plt.suptitle("Siboor Trident 350 AWD DockSlide v3 (300mm Hat) — Multi-Plate Layout Preview", fontsize=11)
    plt.tight_layout()
    plt.savefig(PREVIEW_PNG, dpi=150)
    plt.close(fig)
    print(f"Saved layout preview -> {PREVIEW_PNG}")

    # Build OrcaSlicer-compatible multi-plate .3mf using proven `build_woodworking_3mfs` helpers
    plates_meta = {
        1: {"name": "Plate 1 - Primary ABS: DockSlide AWD & Hat Brackets", "color": (52, 152, 219)},
        2: {"name": "Plate 2 - Primary ABS: 8x Voron Docks (Std Hotend)", "color": (46, 204, 113)},
        3: {"name": "Plate 3 - Accent ABS: Tensioners & Nozzle Blockers", "color": (231, 76, 60)},
    }
    fil_primary = ww.abs_filament_slot(shrink_xy="99.4%", shrink_z="99.7%")
    fil_accent = {
        "id": "Sunlu ABS Accent - Custom Voron (Shrink 99.4%)",
        "color": "#C82020",
        "overrides": {
            **fil_primary["overrides"],
            "filament_settings_id": "Sunlu ABS Accent - Custom Voron (Shrink 99.4%)",
            "filament_colour": "#C82020",
        },
    }
    proc_ov = ww.abs_precision_process_overrides(brim_width="4")
    proc_ov.update(VORON_PROCESS_OVERRIDES)
    mach_ov = ww.voron_04_machine_overrides("brass")

    # Start from the verified OrcaSlicer-passing Wood_Square_Clamp_ABS.3mf project_settings.config
    # (exact list shapes, Voron Trident 350 0.4mm, Sunlu ABS + shrink comp) and apply our overrides!
    known_3mf = os.path.join(ROOT, "Woodworking Christmas Gifts", "Wood_Square_Clamp_ABS.3mf")
    with zipfile.ZipFile(known_3mf) as zk:
        project_cfg = json.loads(zk.read("Metadata/project_settings.config").decode("utf-8"))
    for k, v in VORON_PROCESS_OVERRIDES.items():
        project_cfg[k] = str(v)
    project_cfg["print_settings_id"] = "0.20mm Voron Structural ABS (4w/5tb/40% gyroid)"
    project_cfg["filament_settings_id"] = ["Sunlu ABS - Custom Voron (Shrink 99.4%)"]
    project_cfg["filament_colour"] = ["#2E3238"]
    # Use extruder 1 on all 3 plates (swap spool to accent color for Plate 3 — single-extruder Voron Trident!)
    filament_slots = [fil_primary]

    items_spec = []
    for it in items:
        short = (
            it["name"]
            .replace("dockslide_", "ds_")
            .replace("nozzle_blocker", "nb")
            .replace("rail_post_frame_clamp_", "clamp_")
            .replace("hat_corner_joiner_", "join_")
        )
        items_spec.append(
            {
                "name": it["name"],
                "short_name": short,
                "mesh": it["mesh"],
                "extents": it["sz"],
                "plate_id": it["plate"],
                "extruder": 1,
            }
        )

    packed = ww.write_3mf_project(
        out_path=OUT_3MF,
        title="Siboor Trident 350 AWD Lineux-Hotswap DockSlide v3 (300mm Hat)",
        plates_meta=plates_meta,
        items_spec=items_spec,
        project_cfg=project_cfg,
        filament_slots=filament_slots,
    )

    # Render layout preview PNG directly from packed coordinates written into the .3mf!
    fig, axes = plt.subplots(1, 3, figsize=(16, 5.6))
    for pid, ax in enumerate(axes, 1):
        ax.add_patch(mpatches.Rectangle((0, 0), 350, 350, facecolor="#f4f6f7", edgecolor="#2c3e50", lw=1.5))
        ax.add_patch(mpatches.Rectangle((10, 10), 330, 330, facecolor="none", edgecolor="#bbb", ls=":", lw=0.8))
        pitems = packed[pid]
        fc = "#3498db" if pid == 1 else ("#2ecc71" if pid == 2 else "#e74c3c")
        for it in pitems:
            x, y = it["bed_x"], it["bed_y"]
            sx, sy, _ = it["extents"]
            ax.add_patch(mpatches.Rectangle((x - 0.5 * sx, y - 0.5 * sy), sx, sy, facecolor=fc, alpha=0.65, edgecolor="#1c2833", lw=0.8))
            short = it["name"].replace("dockslide_", "ds_").replace("nozzle_blocker", "nb").replace("rail_post_frame_clamp_", "clamp_").replace("hat_corner_joiner_", "join_")
            ax.text(x, y, short, ha="center", va="center", fontsize=4.8, rotation=0 if sx >= sy else 90)
        ax.set_xlim(-8, 358)
        ax.set_ylim(-8, 358)
        ax.set_aspect("equal")
        ax.set_title(f"Plate {pid}: {len(pitems)} parts\n{plate_names[pid]}", fontsize=8.5, weight="bold")
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")
    plt.suptitle("Siboor Trident 350 AWD DockSlide v3 (300mm Hat) — Packed 3MF Layout Preview", fontsize=11)
    plt.tight_layout()
    plt.savefig(PREVIEW_PNG, dpi=150)
    plt.close(fig)
    print(f"Saved packed layout preview -> {PREVIEW_PNG}")

    print(f"Wrote 3MF -> {OUT_3MF} ({os.path.getsize(OUT_3MF)/1e6:.2f} MB)")

    # Mandatory OrcaSlicer CLI slicing verification across ALL 3 plates
    if os.path.exists(ORCA_OUT):
        shutil.rmtree(ORCA_OUT)
    os.makedirs(ORCA_OUT, exist_ok=True)
    cmd = [ORCA_EXE, "--slice", "0", "--outputdir", ORCA_OUT, OUT_3MF]
    print("Running OrcaSlicer CLI:", " ".join(cmd), flush=True)
    res = subprocess.run(cmd, capture_output=True, text=True, timeout=300)
    print("OrcaSlicer exit code:", res.returncode)
    if res.stdout:
        print("STDOUT tail:\n", "\n".join(res.stdout.splitlines()[-25:]))
    if res.stderr:
        print("STDERR tail:\n", "\n".join(res.stderr.splitlines()[-25:]))

    # Parse generated gcode headers for weight & print time per plate
    gcodes = sorted(f for f in os.listdir(ORCA_OUT) if f.endswith(".gcode")) if os.path.isdir(ORCA_OUT) else []
    print("Generated gcodes:", gcodes)
    stats = {}
    for gf in gcodes:
        gp = os.path.join(ORCA_OUT, gf)
        tail_txt = open(gp, "r", encoding="utf-8", errors="ignore").read()[-12000:]
        m_time = re.search(r"estimated printing time \(normal mode\) = ([^\n]+)", tail_txt)
        m_gram = re.search(r"total filament used \[g\] = ([^\n]+)", tail_txt)
        has_sup = ";TYPE:Support" in open(gp, "r", encoding="utf-8", errors="ignore").read()
        stats[gf] = {
            "time": m_time.group(1).strip() if m_time else "N/A",
            "grams": m_gram.group(1).strip() if m_gram else "N/A",
            "has_support": has_sup,
            "size_mb": round(os.path.getsize(gp) / 1e6, 2),
        }
        print(f"  {gf}: time={stats[gf]['time']}, filament={stats[gf]['grams']} g, support={has_sup} ({stats[gf]['size_mb']} MB)")

    with open(os.path.join(ROOT, "cache", "dockslide_siboor", "3mf_verify.json"), "w", encoding="utf-8") as f:
        json.dump({"returncode": res.returncode, "gcodes": stats, "preview": PREVIEW_PNG, "3mf": OUT_3MF}, f, indent=2)


def write_orca_3mf(out_path, items, plate_names, machine_cfg, fil_abs, proc_cfg, proc_overrides):
    """Minimal clean OrcaSlicer multi-plate .3mf writer reusing ww.plate_origins_for_count."""
    import io
    import uuid
    from xml.sax.saxutils import escape as xml_escape

    n_plates = len(plate_names)
    origins = ww.plate_origins_for_count(n_plates)

    # Start from ww.TEMPLATE_3MF settings template if available
    with zipfile.ZipFile(ww.TEMPLATE_3MF) as zt:
        proj_cfg = json.loads(zt.read("Metadata/project_settings.config").decode("utf-8"))

    # Apply machine/filament/process overrides cleanly
    for k, v in machine_cfg.items():
        if k in proj_cfg and k not in ("version", "name", "type", "from", "inherits", "is_custom_defined"):
            proj_cfg[k] = v
    for k, v in fil_abs.items():
        if k in proj_cfg and k not in ("version", "name", "type", "from", "inherits", "is_custom_defined"):
            proj_cfg[k] = v if isinstance(v, list) else [str(v)] if isinstance(proj_cfg[k], list) else str(v)
    for k, v in proc_cfg.items():
        if k in proj_cfg and k not in ("version", "name", "type", "from", "inherits", "is_custom_defined"):
            proj_cfg[k] = v
    for k, v in proc_overrides.items():
        proj_cfg[k] = str(v)
    proj_cfg["printable_area"] = ["0x0", "350x0", "350x350", "0x350"]

    # Build 3D/3dmodel.model + per-object STL/model XML
    obj_xml_parts = []
    build_items = []
    slic3r_objs = []
    plate_xml_parts = []
    plate_buckets: dict[int, list[tuple[int, int]]] = {pid: [] for pid in plate_names}

    for idx, it in enumerate(items, 1):
        oid = idx * 2
        comp_id = oid - 1
        m = it["mesh"]
        sx, sy, sz = it["sz"]
        px, py = it["pos"]
        pid = it["plate"]
        ox, oy = origins[pid]
        wx, wy, wz = ox + px, oy + py, 0.5 * float(sz)

        # Write mesh vertices/triangles
        v_lines = [f'<vertex x="{v[0]:.5f}" y="{v[1]:.5f}" z="{v[2]:.5f}"/>' for v in m.vertices]
        t_lines = [f'<triangle v1="{f[0]}" v2="{f[1]}" v3="{f[2]}"/>' for f in m.faces]
        part_model = (
            '<?xml version="1.0" encoding="UTF-8"?>\n'
            '<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">\n'
            ' <resources><object id="1" type="model"><mesh><vertices>\n'
            + "\n".join(v_lines)
            + "\n</vertices><triangles>\n"
            + "\n".join(t_lines)
            + "\n</triangles></mesh></object></resources><build/></model>"
        )
        obj_xml_parts.append((f"3D/Objects/object_{oid}.model", part_model))

        nm_esc = xml_escape(it["name"])
        uid = str(uuid.uuid4())
        build_items.append(
            f'  <item objectid="{oid}" transform="1 0 0 0 1 0 0 0 1 {wx:.4f} {wy:.4f} {wz:.4f}" printable="1"/>'
        )
        slic3r_objs.append(
            f'  <object id="{oid}">\n'
            f'    <metadata key="name" value="{nm_esc}"/>\n'
            f'    <metadata key="extruder" value="{it["extruder"]}"/>\n'
            f'    <part id="1" subtype="normal_part">\n'
            f'      <metadata key="name" value="{nm_esc}"/>\n'
            f'      <metadata key="matrix" value="1 0 0 0 0 1 0 0 0 0 1 0 0 0 0 1"/>\n'
            f'      <metadata key="source_object_id" value="{comp_id}"/>\n'
            f'      <metadata key="source_volume_id" value="0"/>\n'
            f'    </part>\n'
            f'  </object>'
        )
        plate_buckets[pid].append((oid, uid))

    # Build top-level 3D/3dmodel.model referencing sub-objects via p:path
    res_objs = []
    for idx, it in enumerate(items, 1):
        oid = idx * 2
        res_objs.append(
            f'  <object id="{oid}" type="model">\n'
            f'   <components>\n'
            f'    <component p:path="/3D/Objects/object_{oid}.model" objectid="1" transform="1 0 0 0 1 0 0 0 1 0 0 0"/>\n'
            f'   </components>\n'
            f'  </object>'
        )

    main_model = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<model unit="millimeter" xml:lang="en-US" '
        'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02" '
        'xmlns:BambuStudio="http://schemas.bambulab.com/package/2021" '
        'xmlns:p="http://schemas.microsoft.com/3dmanufacturing/production/2015/06" '
        'requiredextensions="p">\n'
        ' <metadata name="Application">BambuStudio-02.02.00.00</metadata>\n'
        ' <resources>\n' + "\n".join(res_objs) + "\n </resources>\n"
        ' <build>\n' + "\n".join(build_items) + "\n </build>\n</model>"
    )

    for pid, ptitle in plate_names.items():
        insts = []
        for oid, _ in plate_buckets[pid]:
            insts.append(
                f'    <model_instance>\n'
                f'      <metadata key="object_id" value="{oid}"/>\n'
                f'      <metadata key="instance_id" value="0"/>\n'
                f'      <metadata key="identify_id" value="{oid}"/>\n'
                f'    </model_instance>'
            )
        plate_xml_parts.append(
            f'  <plate>\n'
            f'    <metadata key="plater_id" value="{pid}"/>\n'
            f'    <metadata key="plater_name" value="{xml_escape(ptitle)}"/>\n'
            f'    <metadata key="locked" value="false"/>\n'
            + "\n".join(insts)
            + "\n  </plate>"
        )

    model_settings = (
        '<?xml version="1.0" encoding="UTF-8"?>\n<config>\n'
        + "\n".join(slic3r_objs)
        + "\n"
        + "\n".join(plate_xml_parts)
        + "\n</config>"
    )

    content_types = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">\n'
        ' <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>\n'
        ' <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>\n'
        ' <Default Extension="config" ContentType="text/plain"/>\n'
        '</Types>'
    )
    rels = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        ' <Relationship Target="/3D/3dmodel.model" Id="rel-1" '
        'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>\n'
        '</Relationships>'
    )
    model_rels = (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">\n'
        + "\n".join(
            f' <Relationship Target="/3D/Objects/object_{idx*2}.model" Id="rel-{idx}" '
            'Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
            for idx in range(1, len(items) + 1)
        )
        + "\n</Relationships>"
    )

    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    with zipfile.ZipFile(out_path, "w", compression=zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", content_types)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", main_model)
        z.writestr("3D/_rels/3dmodel.model.rels", model_rels)
        for p, xml in obj_xml_parts:
            z.writestr(p, xml)
        z.writestr("Metadata/model_settings.config", model_settings)
        z.writestr("Metadata/project_settings.config", json.dumps(proj_cfg, indent=2))


if __name__ == "__main__":
    main()
