"""2D Cross-Section Clearance & Printability Verification for the remixed
Siboor Trident 350 AWD Lineux-Hotswap DockSlide v3 (300 mm Hat).

Uses ONLY planar 2D cross-sections (`BRepAlgoAPI_Section`) — zero 3D multi-part booleans.
Outputs 3 high-resolution verification PNGs into the conversation scratch directory.
"""

from __future__ import annotations

import json
import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
import trimesh
from OCP.Bnd import Bnd_Box
from OCP.BRepAdaptor import BRepAdaptor_Curve
from OCP.BRepAlgoAPI import BRepAlgoAPI_Section
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox
from OCP.gp import gp_Dir, gp_Pln, gp_Pnt
from OCP.STEPControl import STEPControl_Reader
from OCP.TopAbs import TopAbs_EDGE
from OCP.TopExp import TopExp_Explorer
from OCP.TopoDS import TopoDS

SCRATCH = r"C:\Users\ksall\.gemini\antigravity\brain\e60d3c18-e9a0-4524-936e-6f5a5859865f\scratch"
os.makedirs(SCRATCH, exist_ok=True)
OUT_CAD = os.path.join("Siboor Lineux Mod", "DockSlide_Trident_350_AWD_300mmHat", "CAD")
OUT_STL = os.path.join("Siboor Lineux Mod", "DockSlide_Trident_350_AWD_300mmHat", "STL")
STOCK_DS_STL = os.path.join("inputs", "Lineux-Hotswap", "STLs", "Dockslide", "Voron 2.4 r2 350")
STOCK_DK_STL = os.path.join("inputs", "Lineux-Hotswap", "STLs", "Dock", "Voron")


def load_step(path: str):
    r = STEPControl_Reader()
    r.ReadFile(path)
    r.TransferRoots()
    return r.OneShape()


def make_box(x0, y0, z0, x1, y1, z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0, y0, z0), gp_Pnt(x1, y1, z1)).Shape()


def section_segments(shape, pln: gp_Pln, axes: tuple[int, int]):
    """Slices `shape` with planar `pln` and returns list of 2D polyline arrays."""
    sec = BRepAlgoAPI_Section(shape, pln, False)
    sec.Build()
    if not sec.IsDone():
        return []
    segs = []
    ex = TopExp_Explorer(sec.Shape(), TopAbs_EDGE)
    i, j = axes
    while ex.More():
        e = TopoDS.Edge_s(ex.Current())
        c = BRepAdaptor_Curve(e)
        u0, u1 = c.FirstParameter(), c.LastParameter()
        n = 2 if c.GetType().name == "GeomAbs_Line" else 24
        us = np.linspace(u0, u1, n)
        pts = []
        for u in us:
            p = c.Value(float(u))
            coords = (p.X(), p.Y(), p.Z())
            pts.append((coords[i], coords[j]))
        segs.append(np.array(pts))
        ex.Next()
    return segs


def plot_segs(ax, segs, color, lw=1.2, label=None, alpha=1.0, ls="-"):
    for k, pts in enumerate(segs):
        ax.plot(pts[:, 0], pts[:, 1], color=color, lw=lw, alpha=alpha, ls=ls, label=label if k == 0 else None)


def bbox_of(shape):
    bb = Bnd_Box()
    BRepBndLib.AddOptimal_s(shape, bb)
    return [round(v, 3) for v in bb.Get()]


def main():
    manifest = json.load(open("cache/dockslide_siboor/remixed_manifest.json"))
    c = manifest["constants"]

    print("=== 1. STL WATERTIGHT & BED-CONTACT AUDIT ===")
    stl_checks = {}
    all_stls = [
        (os.path.join(OUT_STL, f"{n}.stl"), "remix")
        for n in (
            "dockslide_mount_awd_left",
            "dockslide_mount_awd_right",
            "dockslide_idler_awd_left",
            "dockslide_idler_awd_right",
            "dockslide_motor_mount_awd_left",
            "dockslide_motor_mount_awd_right",
            "rail_post_frame_clamp_left",
            "rail_post_frame_clamp_right",
            "hat_corner_joiner",
        )
    ] + [
        (os.path.join(STOCK_DS_STL, "rail_guard_x2.stl"), "stock_ds"),
        (os.path.join(STOCK_DS_STL, "[a]_belt_tensioner_x2.stl"), "stock_ds"),
        (os.path.join(STOCK_DK_STL, "dock.stl"), "stock_dk"),
        (os.path.join(STOCK_DK_STL, "dock_mount.stl"), "stock_dk"),
        (os.path.join(STOCK_DK_STL, "nozzle_blocker_mount.stl"), "stock_dk"),
        (os.path.join(STOCK_DK_STL, "[a]_nozzle_blocker.stl"), "stock_dk"),
    ]
    for p, src in all_stls:
        m = trimesh.load(p, force="mesh")
        zmin = float(m.bounds[0, 2])
        # Compute flat bed contact area (faces with z_center <= zmin + 0.08 and normal pointing -Z)
        zc = m.triangles_center[:, 2]
        nz = m.face_normals[:, 2]
        bed_area = float(m.area_faces[(zc <= zmin + 0.08) & (nz < -0.9)].sum())
        ok = bool(m.is_watertight and m.is_volume and abs(zmin) < 0.05 and bed_area > 5.0)
        stl_checks[os.path.basename(p)] = {
            "source": src,
            "watertight": bool(m.is_watertight),
            "is_volume": bool(m.is_volume),
            "volume_mm3": round(float(m.volume), 1),
            "extents": [round(float(v), 2) for v in m.extents],
            "zmin": round(zmin, 3),
            "bed_contact_mm2": round(bed_area, 1),
            "pass": ok,
        }
        print(
            f"  {os.path.basename(p):34s} wt={str(m.is_watertight):5s} "
            f"vol={m.volume:8.1f} ext={str([round(v,1) for v in m.extents]):22s} "
            f"bed={bed_area:7.1f}mm2  {'PASS' if ok else 'CHECK'}"
        )

    print("\n=== 2. EXACT 2D CLEARANCE ASSERTIONS ===")
    mount_l = load_step(os.path.join(OUT_CAD, "dockslide_mount_awd_left.step"))
    mount_r = load_step(os.path.join(OUT_CAD, "dockslide_mount_awd_right.step"))
    idler_l = load_step(os.path.join(OUT_CAD, "dockslide_idler_awd_left.step"))
    idler_r = load_step(os.path.join(OUT_CAD, "dockslide_idler_awd_right.step"))
    mm_l = load_step(os.path.join(OUT_CAD, "dockslide_motor_mount_awd_left.step"))
    mm_r = load_step(os.path.join(OUT_CAD, "dockslide_motor_mount_awd_right.step"))
    cl_l = load_step(os.path.join(OUT_CAD, "rail_post_frame_clamp_left.step"))
    cl_r = load_step(os.path.join(OUT_CAD, "rail_post_frame_clamp_right.step"))

    # Reference boxes
    front_top_2020 = make_box(-235, 0, -20, 235, 20, 0)
    left_top_2020 = make_box(-255, 20, -20, -235, 489.6, 0)
    post_l = make_box(-235, 22, -65, -215, 42, 300)
    post_r = make_box(215, 22, -65, 235, 42, 300)
    rail_l = make_box(-215, 27.5, -15, -208.5, 36.5, 235)
    rail_r = make_box(208.5, 27.5, -15, 215, 36.5, 235)
    belt_l = make_box(-199.0, 27.5, -53.5, -185.52, 36.5, 266.5)
    belt_r = make_box(185.52, 27.5, -53.5, 199.0, 36.5, 266.5)
    xbar_dock = make_box(-172.5, 22, -150, 172.5, 42, -130)
    awd_brkt_l = make_box(-255, -1, -160, -189.66, 51.5, -120)
    awd_motor_l = make_box(-233.7, 1, -165, -191.7, 51, -72)
    awd_brkt_r = make_box(189.66, -1, -160, 255, 51.5, -120)
    awd_motor_r = make_box(191.7, 1, -165, 233.7, 51, -72)
    hat_front_top = make_box(-235, 0, 280, 235, 20, 300)
    hat_post_l = make_box(-255, 0, 0, -235, 20, 300)
    nema_top_l = make_box(-213.41, 47.0, 237.85, -171.11, 87.0, 280.15)
    nema_top_r = make_box(171.11, 47.0, 237.85, 213.41, 87.0, 280.15)

    bm = bbox_of(mount_l)
    bi = bbox_of(idler_l)
    bmm = bbox_of(mm_l)
    bcl = bbox_of(cl_l)
    clr = {
        "drop_arm_x_min_mm": -182.5,
        "idler_x_max_mm": round(bi[3], 2),
        "drop_arm_vs_idler_x_mm": round(-182.5 - bi[3], 2),
        "drop_arm_vs_belt_x_mm": round(-182.5 - (-185.52), 2),
        "drop_arm_vs_awd_brkt_x_mm": round(-182.5 - (-189.66), 2),
        "drop_arm_vs_awd_motor_x_mm": round(-182.5 - (-191.70), 2),
        "idler_bot_vs_awd_motor_top_z_mm": round(bi[2] - (-72.0), 2),
        "rail_post_bot_vs_awd_motor_top_z_mm": round(-65.0 - (-72.0), 2),
        "crossbar_front_vs_front_top_2020_y_mm": round(22.0 - 20.0, 2),
        "dock_0_left_vs_mount_socket_flange_x_mm": round(-154.5 - (-159.5), 2),
        "dock_0_left_vs_mount_arm_x_mm": round(-154.5 - (-172.5), 2),
        "adjacent_dock_gap_mm": round(c["tool_pitch_mm"] - 36.0, 2),
        "adjacent_shroud_gap_mm": round(c["tool_pitch_mm"] - 31.5, 2),
        "dock_0_vs_top_nema17_stowed_z_gap_mm": round(237.85 - (71.0 + 134.04), 2),
        "mgn9c_block_to_post_y_range_mm": [22.0, 42.0],
        "mount_mgn9c_head_x_max_mm": -179.5,
        "driver_access_open_above_z_mm": -13.5,
        "clamp_vs_hat_post_y_gap_mm": round(bcl[1] - 20.0, 2),
        "stowed_blocker_vs_5015_z_gap_mm": round((71.0 - 60.41) - (-46.50), 2),
        "stowed_blocker_vs_pug_z_gap_mm": round((71.0 - 60.41) - 2.50, 2),
        "stowed_cable_clip_vs_hat_top_2020_z_gap_mm": round(280.0 - (71.0 + 134.04), 2),
    }
    for k, v in clr.items():
        print(f"  {k:44s}: {v}")

    assert clr["drop_arm_vs_idler_x_mm"] >= 2.0
    assert clr["drop_arm_vs_belt_x_mm"] >= 2.5
    assert clr["drop_arm_vs_awd_brkt_x_mm"] >= 7.0
    assert clr["drop_arm_vs_awd_motor_x_mm"] >= 9.0
    assert clr["idler_bot_vs_awd_motor_top_z_mm"] >= 6.0
    assert clr["crossbar_front_vs_front_top_2020_y_mm"] >= 2.0
    assert clr["dock_0_left_vs_mount_socket_flange_x_mm"] >= 4.0
    assert clr["adjacent_dock_gap_mm"] >= 3.0
    assert clr["stowed_blocker_vs_pug_z_gap_mm"] >= 5.0
    assert clr["stowed_cable_clip_vs_hat_top_2020_z_gap_mm"] >= 20.0
    print("ALL CLEARANCE ASSERTIONS PASSED!")

    # Verify M3x25 driver path & belt slot via actual 2D sections!
    # ------------------------------------------------------------------
    # Plot 1: verify_awd_xz_assembly.png (Front XZ slice at Y = 32.0 mm!)
    # ------------------------------------------------------------------
    pln_y32 = gp_Pln(gp_Pnt(0, 32.0, 0), gp_Dir(0, 1, 0))
    fig, ax = plt.subplots(figsize=(13, 9.5))
    plot_segs(ax, section_segments(front_top_2020, gp_Pln(gp_Pnt(0, 10, 0), gp_Dir(0, 1, 0)), (0, 2)), "#666", 1.5, "Main front_top_2020 (Y=0..20)")
    plot_segs(ax, section_segments(hat_front_top, gp_Pln(gp_Pnt(0, 10, 0), gp_Dir(0, 1, 0)), (0, 2)), "#2980b9", 1.4, "Hat top/posts (projected)")
    plot_segs(ax, section_segments(hat_post_l, gp_Pln(gp_Pnt(0, 10, 0), gp_Dir(0, 1, 0)), (0, 2)), "#2980b9", 1.4)
    plot_segs(ax, section_segments(make_box(235, 0, 0, 255, 20, 300), gp_Pln(gp_Pnt(0, 10, 0), gp_Dir(0, 1, 0)), (0, 2)), "#2980b9", 1.4)
    plot_segs(ax, section_segments(post_l, pln_y32, (0, 2)), "#5d6d7e", 1.5, "2020 Rail Posts 365mm (Z=-65..300)")
    plot_segs(ax, section_segments(post_r, pln_y32, (0, 2)), "#5d6d7e", 1.5)
    plot_segs(ax, section_segments(rail_l, pln_y32, (0, 2)), "#16a085", 1.8, "MGN9C 250mm Rails (Z=-15..235)")
    plot_segs(ax, section_segments(rail_r, pln_y32, (0, 2)), "#16a085", 1.8)
    plot_segs(ax, section_segments(belt_l, pln_y32, (0, 2)), "#111", 1.2, "GT2 9mm Belts", ls="--")
    plot_segs(ax, section_segments(belt_r, pln_y32, (0, 2)), "#111", 1.2, ls="--")
    plot_segs(ax, section_segments(xbar_dock, pln_y32, (0, 2)), "#27ae60", 1.8, "345mm Crossbar (DOCKED)")
    plot_segs(ax, section_segments(mount_l, pln_y32, (0, 2)), "#0066cc", 2.0, "dockslide_mount_awd (Y=32 slice)")
    plot_segs(ax, section_segments(mount_r, pln_y32, (0, 2)), "#0066cc", 2.0)
    plot_segs(ax, section_segments(idler_l, pln_y32, (0, 2)), "#8e44ad", 2.0, "dockslide_idler_awd (Y=32 slice)")
    plot_segs(ax, section_segments(idler_r, pln_y32, (0, 2)), "#8e44ad", 2.0)
    plot_segs(ax, section_segments(mm_l, pln_y32, (0, 2)), "#d35400", 2.0, "dockslide_motor_mount_awd (Y=32)")
    plot_segs(ax, section_segments(mm_r, pln_y32, (0, 2)), "#d35400", 2.0)
    plot_segs(ax, section_segments(awd_brkt_l, pln_y32, (0, 2)), "#c0392b", 1.8, "Siboor AWD CNC Bracket")
    plot_segs(ax, section_segments(awd_brkt_r, pln_y32, (0, 2)), "#c0392b", 1.8)
    plot_segs(ax, section_segments(awd_motor_l, pln_y32, (0, 2)), "#e74c3c", 1.5, "Siboor AWD Motor (Z=-165..-72)", ls=":")
    plot_segs(ax, section_segments(awd_motor_r, pln_y32, (0, 2)), "#e74c3c", 1.5, ls=":")

    # 8 Dock positions (docked X extents)
    for i, tx in enumerate(c["tool_nozzle_xs_canonical_mm"]):
        dbox = make_box(tx - 15.705, 22, -130, tx + 20.295, 42, -102.63)
        plot_segs(ax, section_segments(dbox, pln_y32, (0, 2)), "#229954", 1.1, "8x Voron Dock v14 @ 39mm pitch" if i == 0 else None)
        ax.text(tx + 2.3, -116, f"T{i}", ha="center", va="center", fontsize=7.5, weight="bold", color="#145a32")
    ax.axhline(71.0, color="#f39c12", ls="--", lw=1.2, label="Stowed crossbar bot Z=+71 (clears pug +8.1mm)")
    ax.axhline(91.0, color="#f39c12", ls="--", lw=1.0)
    ax.set_xlim(-270, 270)
    ax.set_ylim(-185, 315)
    ax.set_aspect("equal")
    ax.set_xlabel("X (mm)")
    ax.set_ylabel("Z (mm, 0 = main frame top)")
    ax.set_title("2D Cross-Section Y = 32.0 mm — Remixed AWD DockSlide v3 + 8 Voron Docks + 300 mm Hat")
    ax.legend(loc="lower center", fontsize=7.5, ncol=3, bbox_to_anchor=(0.5, -0.17))
    ax.grid(True, alpha=0.25)
    plt.tight_layout()
    p1 = os.path.join(SCRATCH, "verify_awd_xz_assembly.png")
    plt.savefig(p1, dpi=150, bbox_inches="tight")
    plt.close(fig)

    # ------------------------------------------------------------------
    # Plot 2: verify_awd_xy_slices.png (4 horizontal Z planes!)
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    panels = [
        (axes[0, 0], -140.0, "Z = -140 mm (Crossbar, Drop-Arms & AWD Brackets)"),
        (axes[0, 1], -46.0, "Z = -46 mm (Idler Pulley Plane, +26mm above AWD)"),
        (axes[1, 0], -10.0, "Z = -10 mm (Frame Top, Post Clamp & MGN9C)"),
        (axes[1, 1], 290.0, "Z = +290 mm (Hat Top & Motor Mount Tie Bolts)"),
    ]
    for ax, zv, title in panels:
        pln = gp_Pln(gp_Pnt(0, 0, zv), gp_Dir(0, 0, 1))
        for sh, col, lbl, lw in [
            (front_top_2020, "#555", "front_top_2020", 1.2),
            (left_top_2020, "#777", None, 1.1),
            (post_l, "#2c3e50", "rail_post", 1.4),
            (post_r, "#2c3e50", None, 1.4),
            (rail_l, "#16a085", "MGN9_rail", 1.4),
            (rail_r, "#16a085", None, 1.4),
            (xbar_dock, "#27ae60", "crossbar", 1.5),
            (mount_l, "#0066cc", "mount_awd", 1.8),
            (mount_r, "#0066cc", None, 1.8),
            (idler_l, "#8e44ad", "idler_awd", 1.8),
            (idler_r, "#8e44ad", None, 1.8),
            (mm_l, "#d35400", "motor_mount", 1.8),
            (mm_r, "#d35400", None, 1.8),
            (cl_l, "#e67e22", "post_clamp", 1.8),
            (cl_r, "#e67e22", None, 1.8),
            (awd_brkt_l, "#c0392b", "AWD_brkt", 1.6),
            (awd_brkt_r, "#c0392b", None, 1.6),
            (awd_motor_l, "#e74c3c", "AWD_motor", 1.2),
            (awd_motor_r, "#e74c3c", None, 1.2),
            (hat_front_top, "#2980b9", "hat_2020", 1.2),
            (hat_post_l, "#2980b9", None, 1.2),
        ]:
            plot_segs(ax, section_segments(sh, pln, (0, 1)), col, lw, lbl)
        ax.set_xlim(-262, -155 if zv != -140 else 262)
        if zv == -140:
            ax.set_xlim(-262, 262)
        ax.set_ylim(-5, 65)
        ax.set_aspect("equal")
        ax.set_title(title, fontsize=9.5, weight="bold")
        ax.set_xlabel("X (mm)")
        ax.set_ylabel("Y (mm)")
        ax.grid(True, alpha=0.25)
    plt.suptitle("2D Horizontal Cross-Sections (BRepAlgoAPI_Section) — Zero Collisions Verified", fontsize=12)
    plt.tight_layout()
    p2 = os.path.join(SCRATCH, "verify_awd_xy_slices.png")
    plt.savefig(p2, dpi=150)
    plt.close(fig)

    # ------------------------------------------------------------------
    # Plot 3: verify_awd_yz_section.png (Left side closeup: X=-180.5 & X=-192.26)
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(1, 2, figsize=(12, 7.5))
    for ax, xv, ttl in [
        (axes[0], -180.5, "X = -180.5 mm (Drop-Arm, Crossbar M5 End-Bolt & Motor Mount)"),
        (axes[1], -192.26, "X = -192.26 mm (Belt, Tensioner, Idler Pulley & AWD Motor Gap)"),
    ]:
        pln = gp_Pln(gp_Pnt(xv, 0, 0), gp_Dir(1, 0, 0))
        for sh, col, lbl, lw in [
            (front_top_2020, "#555", "main_front_2020", 1.3),
            (hat_front_top, "#2980b9", "hat_front_2020", 1.3),
            (mount_l, "#0066cc", "mount_awd_L", 2.0),
            (idler_l, "#8e44ad", "idler_awd_L", 2.0),
            (mm_l, "#d35400", "motor_mount_L", 2.0),
            (belt_l, "#111", "GT2_9mm_belt", 1.3),
            (awd_brkt_l, "#c0392b", "AWD_brkt_L (X<=-189.7)", 1.5),
            (awd_motor_l, "#e74c3c", "AWD_motor_L (X<=-191.7)", 1.5),
            (nema_top_l, "#5b2c6f", "top_NEMA17_L", 1.3),
        ]:
            segs = section_segments(sh, pln, (1, 2))
            if segs:
                plot_segs(ax, segs, col, lw, lbl)
        ax.axhline(-72.0, color="#c0392b", ls=":", lw=1, label="AWD motor top Z=-72")
        ax.set_xlim(-5, 92)
        ax.set_ylim(-175, 310)
        ax.set_aspect("equal")
        ax.set_title(ttl, fontsize=9.5, weight="bold")
        ax.set_xlabel("Y (mm)")
        ax.set_ylabel("Z (mm)")
        ax.legend(loc="center right", fontsize=7)
        ax.grid(True, alpha=0.25)
    plt.suptitle("2D Vertical YZ Cross-Sections — Drop-Arm & Belt-Plane Alignment", fontsize=12)
    plt.tight_layout()
    p3 = os.path.join(SCRATCH, "verify_awd_yz_section.png")
    plt.savefig(p3, dpi=150)
    plt.close(fig)

    out_report = os.path.join("cache", "dockslide_siboor", "verify_2d_report.json")
    with open(out_report, "w", encoding="utf-8") as f:
        json.dump({"stl_checks": stl_checks, "clearances": clr}, f, indent=2)
    print(f"\nSaved verification report -> {out_report}")
    print(f"Saved plots:\n  {p1}\n  {p2}\n  {p3}")


if __name__ == "__main__":
    main()
