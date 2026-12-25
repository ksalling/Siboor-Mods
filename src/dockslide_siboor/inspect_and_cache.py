"""Parse and cache XCAF assembly trees, bounding boxes, colors, and key solids
from 1ri's DockSlide Trident 350 STEP files and the Siboor Trident June 350 AWD STEP file.

Uses OCP's STEPCAFControl_Reader + XCAFDoc_DocumentTool pattern from src/siboor_lineux/cache_inputs.py.
Outputs go to `cache/dockslide_siboor/`.
"""

from __future__ import annotations

import json
import os
import re
import sys
import time
from collections import Counter

from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepTools import BRepTools
from OCP.Quantity import Quantity_Color
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_SOLID
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

CACHE_DIR = os.path.join("cache", "dockslide_siboor")
os.makedirs(CACHE_DIR, exist_ok=True)


def get_name(label: TDF_Label) -> str:
    name_attr = TDataStd_Name()
    if label.FindAttribute(TDataStd_Name.GetID_s(), name_attr):
        return name_attr.Get().ToExtString()
    return ""


def get_shape_color(color_tool, shape):
    c = Quantity_Color()
    for ctype in (
        XCAFDoc_ColorType.XCAFDoc_ColorSurf,
        XCAFDoc_ColorType.XCAFDoc_ColorGen,
        XCAFDoc_ColorType.XCAFDoc_ColorCurv,
    ):
        if color_tool.GetColor(shape, ctype, c):
            return [round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4)]
    exp = TopExp_Explorer(shape, TopAbs_SOLID)
    if exp.More():
        sol = exp.Current()
        for ctype in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if color_tool.GetColor(sol, ctype, c):
                return [round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4)]
    exp = TopExp_Explorer(shape, TopAbs_FACE)
    if exp.More():
        face = exp.Current()
        for ctype in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if color_tool.GetColor(face, ctype, c):
                return [round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4)]
    return None


def safe_filename(name: str) -> str:
    s = re.sub(r"[^A-Za-z0-9._-]+", "_", name).strip("_")
    return s[:80] if s else "part"


def parse_step(
    step_path: str,
    prefix: str,
    save_brep_filter=None,
    skip_subtree_fn=None,
    max_brep_per_name: int = 8,
):
    t0 = time.time()
    print(f"[{prefix}] Reading {step_path} ({os.path.getsize(step_path)/1e6:.1f} MB)...", flush=True)
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    status = reader.ReadFile(step_path)
    print(f"[{prefix}] ReadFile status={status} in {time.time() - t0:.1f}s", flush=True)
    t1 = time.time()
    ok = reader.Transfer(doc)
    print(f"[{prefix}] Transfer ok={ok} in {time.time() - t1:.1f}s", flush=True)

    shape_tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    color_tool = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    brep_dir = os.path.join(CACHE_DIR, f"{prefix}_brep")
    os.makedirs(brep_dir, exist_ok=True)

    entries = []
    name_counts = Counter()
    brep_counts = Counter()

    def walk(label: TDF_Label, loc: TopLoc_Location, path_names: list[str], depth: int):
        name = get_name(label)
        cur_loc = loc.Multiplied(shape_tool.GetLocation_s(label))
        r = TDF_Label()
        is_ref = shape_tool.GetReferredShape_s(label, r)
        target = r if is_ref else label
        ref_name = get_name(r) if is_ref else name
        display_name = ref_name or name or "UNNAMED"
        clean_path = path_names + [display_name]

        if skip_subtree_fn and skip_subtree_fn(display_name, name, clean_path):
            return

        is_asm = shape_tool.IsAssembly_s(target)
        if not is_asm:
            raw_shape = shape_tool.GetShape_s(target)
            moved_shape = raw_shape.Moved(cur_loc)
            bbox = Bnd_Box()
            BRepBndLib.Add_s(moved_shape, bbox)
            if not bbox.IsVoid():
                xmin, ymin, zmin, xmax, ymax, zmax = bbox.Get()
                b = [round(v, 3) for v in (xmin, ymin, zmin, xmax, ymax, zmax)]
                dims = [round(xmax - xmin, 3), round(ymax - ymin, 3), round(zmax - zmin, 3)]
            else:
                b = []
                dims = []
            col = get_shape_color(color_tool, raw_shape) or get_shape_color(color_tool, moved_shape)
            name_counts[display_name] += 1
            idx = name_counts[display_name]

            brep_path = None
            if save_brep_filter is None or save_brep_filter(display_name, clean_path, dims, b):
                if brep_counts[display_name] < max_brep_per_name:
                    brep_counts[display_name] += 1
                    fname = f"{safe_filename(display_name)}__{brep_counts[display_name]}.brep"
                    brep_path = os.path.join(brep_dir, fname)
                    BRepTools.Write_s(moved_shape, brep_path)

            entries.append(
                {
                    "name": display_name,
                    "label_name": name,
                    "instance": idx,
                    "path": " / ".join(clean_path),
                    "depth": depth,
                    "bbox": b,
                    "dims": dims,
                    "color": col,
                    "brep": brep_path,
                }
            )
            return

        children = TDF_LabelSequence()
        shape_tool.GetComponents_s(target, children)
        for i in range(1, children.Length() + 1):
            walk(children.Value(i), cur_loc, clean_path, depth + 1)

    roots = TDF_LabelSequence()
    shape_tool.GetFreeShapes(roots)
    print(f"[{prefix}] Free roots: {roots.Length()}", flush=True)
    for i in range(1, roots.Length() + 1):
        walk(roots.Value(i), TopLoc_Location(), [], 0)

    out_json = os.path.join(CACHE_DIR, f"{prefix}_tree.json")
    summary = {
        "source": step_path,
        "total_leaves": len(entries),
        "unique_names": len(name_counts),
        "name_counts": dict(name_counts.most_common()),
        "entries": entries,
    }
    with open(out_json, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2, ensure_ascii=False)
    print(
        f"[{prefix}] Done in {time.time() - t0:.1f}s: "
        f"{len(entries)} leaves, {len(name_counts)} unique names -> {out_json}",
        flush=True,
    )


def dockslide_skip(display_name: str, name: str, path: list[str]) -> bool:
    low = (display_name + " " + name).lower()
    if any(k in low for k in ["ebb36", "pcb", "smd", "resistor", "capacitor", "connector_pin"]):
        return True
    return False


def dockslide_save_brep(display_name: str, path: list[str], dims: list[float], bbox: list[float]) -> bool:
    if not dims:
        return False
    low = (display_name + " " + " ".join(path)).lower()
    # Skip tiny fasteners/nuts/washers/magnets to keep cache lean
    if max(dims) < 18.0:
        return False
    if any(k in low for k in ["din ", "iso ", "shcs", "bhcs", "fhcs", "screw", "bolt", "m3x", "m5x", "m2", "washer", "insert", "t-nut", "nut "]):
        return False
    return True


def siboor_skip(display_name: str, name: str, path: list[str]) -> bool:
    low = (display_name + " " + name).lower()
    skip_words = [
        "octopus", "m8p", "cb1", "cb2", "rp2040", "pcb", "display", "screen",
        "psu", "power supply", "meanwell", "lrs-", "fan_guard", "wire", "cable",
        "wago", "din rail", "ebb", "sb2209", "sht", "heater", "thermistor",
        "bed_silicone", "screw", "washer", "heatset", "insert", "magnet",
        "m2x", "m3x", "m4x", "m5x", "m6x", "iso4762", "iso7380", "din912",
        "din934", "din125", "shcs", "bhcs", "fhcs", "t-nut", "t_nut", "nut",
        "zip_tie", "ziptie", "foot", "skirt", "hinge", "panel", "deck", "bottom_panel",
    ]
    # Keep frame/AWD/gantry/motor/rail parts; skip obvious electronics/fasteners/skirts
    return any(w in low for w in skip_words)


def siboor_save_brep(display_name: str, path: list[str], dims: list[float], bbox: list[float]) -> bool:
    if not dims:
        return False
    if max(dims) < 25.0:
        return False
    low = (display_name + " " + " ".join(path)).lower()
    keep_hints = [
        "2020", "extrusion", "frame", "awd", "motor", "nema", "42sth", "stepper",
        "front", "idler", "gantry", "mgn", "rail", "carriage", "x_joint", "xy_joint",
        "belt", "pulley", "cnc", "mount", "bracket", "beam", "z_drive", "leadscrew",
        "top", "corner", "profile",
    ]
    return any(h in low for h in keep_hints) or max(dims) >= 120.0


if __name__ == "__main__":
    mode = sys.argv[1] if len(sys.argv) > 1 else "all"
    if mode in ("all", "dockslide"):
        parse_step(
            os.path.join("inputs", "dockslide_1ri", "dockslide-trident-350.step"),
            "dockslide_1ri",
            save_brep_filter=dockslide_save_brep,
            skip_subtree_fn=dockslide_skip,
            max_brep_per_name=12,
        )
    if mode in ("all", "carriage"):
        parse_step(
            os.path.join("inputs", "dockslide_1ri", "lineux-one-trident-carriage-girat.step"),
            "carriage_girat",
            save_brep_filter=dockslide_save_brep,
            skip_subtree_fn=dockslide_skip,
            max_brep_per_name=6,
        )
    if mode in ("all", "siboor"):
        parse_step(
            os.path.join("inputs", "siboor_trident_350", "SIBOOR Trident JUNE AWD 350 MODEL .stp"),
            "siboor350",
            save_brep_filter=siboor_save_brep,
            skip_subtree_fn=siboor_skip,
            max_brep_per_name=16,
        )
