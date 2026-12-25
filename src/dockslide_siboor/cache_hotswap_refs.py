"""Extract and cache Lineux Hotswap reference assemblies:
  - Dockslide Voron 2.4r2 v3
  - Docks v14 (Voron, Voron CNC Tap, Vzbot — matched against STLs)
  - Tool v28
  - Carriage Voron v37

Outputs tight (AddOptimal_s) bounding boxes and .brep solids under `cache/dockslide_siboor/`.
"""

from __future__ import annotations

import json
import os
import re
import time
import zipfile
from collections import Counter

import trimesh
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

REF_DIR = os.path.join("cache", "dockslide_siboor", "lineux_hotswap_ref")
OUT_DIR = os.path.join("cache", "dockslide_siboor")
os.makedirs(REF_DIR, exist_ok=True)


def ensure_unzipped(zip_path: str, expected_substr: str) -> str:
    with zipfile.ZipFile(zip_path) as z:
        step_names = [n for n in z.namelist() if n.lower().endswith((".step", ".stp"))]
        if not step_names:
            raise FileNotFoundError(f"No STEP in {zip_path}")
        target = step_names[0]
        out_path = os.path.join(REF_DIR, os.path.basename(target))
        if not os.path.exists(out_path):
            print(f"Extracting {target} -> {out_path}", flush=True)
            with z.open(target) as src, open(out_path, "wb") as dst:
                dst.write(src.read())
        return out_path


def get_name(label: TDF_Label) -> str:
    na = TDataStd_Name()
    return na.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), na) else ""


def get_color(ct, shape):
    c = Quantity_Color()
    for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
        if ct.GetColor(shape, t, c):
            return [round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4)]
    ex = TopExp_Explorer(shape, TopAbs_SOLID)
    if ex.More():
        s = ex.Current()
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if ct.GetColor(s, t, c):
                return [round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4)]
    ex = TopExp_Explorer(shape, TopAbs_FACE)
    if ex.More():
        f = ex.Current()
        for t in (XCAFDoc_ColorType.XCAFDoc_ColorSurf, XCAFDoc_ColorType.XCAFDoc_ColorGen):
            if ct.GetColor(f, t, c):
                return [round(c.Red(), 4), round(c.Green(), 4), round(c.Blue(), 4)]
    return None


def safe(name: str) -> str:
    return re.sub(r"[^A-Za-z0-9._\[\]-]+", "_", name).strip("_")[:70] or "part"


def cache_asm(step_path: str, prefix: str, save_brep: bool = True, max_per_name: int = 4, skip_kw: tuple[str, ...] = ()):
    t0 = time.time()
    print(f"[{prefix}] Loading {step_path} ({os.path.getsize(step_path)/1e6:.1f} MB)...", flush=True)
    doc = TDocStd_Document(TCollection_ExtendedString("XmlOcaf"))
    r = STEPCAFControl_Reader()
    r.SetColorMode(True)
    r.SetNameMode(True)
    r.ReadFile(step_path)
    r.Transfer(doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    brep_dir = os.path.join(OUT_DIR, f"{prefix}_brep")
    if save_brep:
        os.makedirs(brep_dir, exist_ok=True)

    entries = []
    counts = Counter()
    bcounts = Counter()

    def walk(lbl: TDF_Label, loc: TopLoc_Location, path: list[str]):
        nm = get_name(lbl)
        cl = loc.Multiplied(st.GetLocation_s(lbl))
        rf = TDF_Label()
        is_r = st.GetReferredShape_s(lbl, rf)
        tgt = rf if is_r else lbl
        rnm = get_name(rf) if is_r else nm
        dn = rnm or nm or "UNNAMED"
        cp = path + [dn]
        low = dn.lower()
        if any(k in low for k in skip_kw):
            return
        if not st.IsAssembly_s(tgt):
            raw = st.GetShape_s(tgt)
            sh = raw.Moved(cl)
            bb = Bnd_Box()
            BRepBndLib.AddOptimal_s(sh, bb)
            if bb.IsVoid():
                b, dims = [], []
            else:
                x0, y0, z0, x1, y1, z1 = bb.Get()
                b = [round(v, 3) for v in (x0, y0, z0, x1, y1, z1)]
                dims = [round(x1 - x0, 3), round(y1 - y0, 3), round(z1 - z0, 3)]
            counts[dn] += 1
            bp = None
            if save_brep and dims and max(dims) >= 10.0 and not any(
                w in low for w in ("shcs", "bhcs", "fhcs", "screw", "bolt", "washer", "insert", "t-nut", "nut ", "vhb", "foam tape", "panel clip", "hinge", "latch panel")
            ):
                if bcounts[dn] < max_per_name:
                    bcounts[dn] += 1
                    bp = os.path.join(brep_dir, f"{safe(dn)}__{bcounts[dn]}.brep")
                    BRepTools.Write_s(sh, bp)
            entries.append(
                {
                    "name": dn,
                    "label_name": nm,
                    "instance": counts[dn],
                    "path": " / ".join(cp),
                    "bbox": b,
                    "dims": dims,
                    "color": get_color(ct, raw) or get_color(ct, sh),
                    "brep": bp,
                }
            )
            return
        cs = TDF_LabelSequence()
        st.GetComponents_s(tgt, cs)
        for i in range(1, cs.Length() + 1):
            walk(cs.Value(i), cl, cp)

    rs = TDF_LabelSequence()
    st.GetFreeShapes(rs)
    for i in range(1, rs.Length() + 1):
        walk(rs.Value(i), TopLoc_Location(), [])

    out = os.path.join(OUT_DIR, f"{prefix}_meta.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(
            {
                "source": step_path,
                "total_leaves": len(entries),
                "unique_names": len(counts),
                "name_counts": dict(counts.most_common()),
                "entries": entries,
            },
            f,
            indent=2,
        )
    print(f"[{prefix}] Done in {time.time() - t0:.1f}s: {len(entries)} leaves -> {out}", flush=True)


def measure_voron_dock_stls():
    stl_dir = os.path.join("inputs", "Lineux-Hotswap", "STLs", "Dock")
    info = {}
    for sub in ("Voron", "Voron CNC Tap", "Vzbot"):
        info[sub] = {}
        dp = os.path.join(stl_dir, sub)
        for fn in sorted(os.listdir(dp)):
            if fn.endswith(".stl"):
                m = trimesh.load(os.path.join(dp, fn), force="mesh")
                info[sub][fn] = [round(float(x), 3) for x in m.extents]
    out = os.path.join(OUT_DIR, "hotswap_dock_stl_dims.json")
    with open(out, "w", encoding="utf-8") as f:
        json.dump(info, f, indent=2)
    print("Dock STL dims ->", out, json.dumps(info, indent=2), flush=True)


if __name__ == "__main__":
    measure_voron_dock_stls()
    ds_stp = ensure_unzipped(
        r"inputs\Lineux-Hotswap\CAD\Dockslide\Voron 2.4 r2\Lineux Hotswap Dockslide Voron 2.4r2 v3.zip",
        "Dockslide",
    )
    dk_stp = ensure_unzipped(
        r"inputs\Lineux-Hotswap\CAD\Dock\Lineux Hotswap Docks v14.zip",
        "Docks",
    )
    tl_stp = ensure_unzipped(
        r"inputs\Lineux-Hotswap\CAD\Tool\Lineux Hotswap Tool v28.zip",
        "Tool",
    )
    cg_stp = ensure_unzipped(
        r"inputs\Lineux-Hotswap\CAD\Carriage\Lineux Hotswap Voron v37.zip",
        "Voron",
    )
    cache_asm(ds_stp, "dockslide_v3", save_brep=True, max_per_name=4)
    cache_asm(dk_stp, "docks_v14", save_brep=True, max_per_name=4)
    cache_asm(tl_stp, "tool_v28", save_brep=True, max_per_name=2, skip_kw=("ebb36", "pcb", "smd", "resistor", "capacitor"))
    cache_asm(cg_stp, "carriage_v37", save_brep=True, max_per_name=2, skip_kw=("ebb36", "pcb", "smd", "resistor", "capacitor"))
