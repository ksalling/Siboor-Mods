"""Fast pure-Python bounding-box extractor for the 608 MB Rhino-exported
`SIBOOR Trident JUNE AWD 350 MODEL .stp`.

Pass 1 streams the ISO-10303-21 ASCII file (~10-20s) to build parent->child links:
  MANIFOLD_SOLID_BREP -> CLOSED_SHELL -> ADVANCED_FACE -> FACE_OUTER_BOUND/FACE_BOUND
  -> EDGE_LOOP -> ORIENTED_EDGE -> EDGE_CURVE -> VERTEX_POINT -> CARTESIAN_POINT
and computes tight vertex bounding boxes for all ~2,987 MANIFOLD_SOLID_BREP solids.

Usage:
  python extract_siboor350_fast.py bboxes
  python extract_siboor350_fast.py subset <id1,id2,...> <out.stp>
"""

from __future__ import annotations

import json
import os
import re
import sys
import time
from collections import defaultdict

import numpy as np

STEP_PATH = os.path.join(
    "inputs", "siboor_trident_350", "SIBOOR Trident JUNE AWD 350 MODEL .stp"
)
CACHE_DIR = os.path.join("cache", "dockslide_siboor")
os.makedirs(CACHE_DIR, exist_ok=True)
OUT_JSON = os.path.join(CACHE_DIR, "siboor350_all_bboxes.json")

RE_HASH = re.compile(r"#(\d+)")
RE_COORDS = re.compile(
    r"\(\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*,\s*"
    r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*,\s*"
    r"([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)\s*\)"
)

WANTED_TYPES = {
    "MANIFOLD_SOLID_BREP",
    "CLOSED_SHELL",
    "ADVANCED_FACE",
    "FACE_OUTER_BOUND",
    "FACE_BOUND",
    "EDGE_LOOP",
    "ORIENTED_EDGE",
    "EDGE_CURVE",
    "VERTEX_POINT",
    "CARTESIAN_POINT",
}


def compute_all_bboxes():
    t0 = time.time()
    print(f"Streaming {STEP_PATH} ...", flush=True)

    msb_name: dict[int, str] = {}
    msb_shell: dict[int, int] = {}
    shell_faces: dict[int, list[int]] = {}
    face_bounds: dict[int, list[int]] = {}
    bound_loop: dict[int, int] = {}
    loop_oes: dict[int, list[int]] = {}
    oe_ec: dict[int, int] = {}
    ec_vps: dict[int, tuple[int, ...]] = {}
    vp_cp: dict[int, int] = {}
    cp_xyz: dict[int, tuple[float, float, float]] = {}

    # Also track multi-line entity continuations (rare for topology, common for long lists)
    pending = ""
    line_count = 0
    with open(STEP_PATH, "r", encoding="latin-1") as f:
        for raw in f:
            line_count += 1
            s = raw.strip()
            if not s:
                continue
            if pending:
                pending += s
                if not s.endswith(";"):
                    continue
                rec = pending
                pending = ""
            else:
                if not s.startswith("#"):
                    continue
                eq = s.find("=")
                if eq < 0:
                    continue
                paren = s.find("(", eq + 1)
                if paren < 0:
                    continue
                etype = s[eq + 1 : paren].strip()
                if etype not in WANTED_TYPES:
                    continue
                if not s.endswith(";"):
                    pending = s
                    continue
                rec = s

            eq = rec.find("=")
            eid = int(rec[1:eq])
            paren = rec.find("(", eq + 1)
            etype = rec[eq + 1 : paren].strip()
            body = rec[paren + 1 : -2] if rec.endswith(");") else rec[paren + 1 :]

            if etype == "CARTESIAN_POINT":
                # Skip unnamed/non-vertex points? No, keep all fast as tuple
                mc = RE_COORDS.search(body)
                if mc:
                    cp_xyz[eid] = (float(mc.group(1)), float(mc.group(2)), float(mc.group(3)))
            elif etype == "VERTEX_POINT":
                refs = RE_HASH.findall(body)
                if refs:
                    vp_cp[eid] = int(refs[-1])
            elif etype == "EDGE_CURVE":
                refs = RE_HASH.findall(body)
                if len(refs) >= 2:
                    ec_vps[eid] = (int(refs[0]), int(refs[1]))
            elif etype == "ORIENTED_EDGE":
                refs = RE_HASH.findall(body)
                if refs:
                    oe_ec[eid] = int(refs[-1])
            elif etype == "EDGE_LOOP":
                loop_oes[eid] = [int(x) for x in RE_HASH.findall(body)]
            elif etype in ("FACE_OUTER_BOUND", "FACE_BOUND"):
                refs = RE_HASH.findall(body)
                if refs:
                    bound_loop[eid] = int(refs[0])
            elif etype == "ADVANCED_FACE":
                refs = RE_HASH.findall(body)
                if len(refs) >= 2:
                    face_bounds[eid] = [int(x) for x in refs[:-1]]
            elif etype == "CLOSED_SHELL":
                shell_faces[eid] = [int(x) for x in RE_HASH.findall(body)]
            elif etype == "MANIFOLD_SOLID_BREP":
                nm = body.split(",", 1)[0].strip().strip("'")
                refs = RE_HASH.findall(body)
                msb_name[eid] = nm
                if refs:
                    msb_shell[eid] = int(refs[-1])

    print(
        f"Parsed {line_count:,} lines in {time.time() - t0:.1f}s: "
        f"MSB={len(msb_shell)}, SHELL={len(shell_faces)}, FACE={len(face_bounds)}, "
        f"VP={len(vp_cp)}, CP={len(cp_xyz)}",
        flush=True,
    )

    t1 = time.time()
    results = []
    for mid, sh_id in msb_shell.items():
        xs = []
        ys = []
        zs = []
        seen_cp = set()
        for fid in shell_faces.get(sh_id, ()):
            for bid in face_bounds.get(fid, ()):
                lid = bound_loop.get(bid)
                if lid is None:
                    continue
                for oeid in loop_oes.get(lid, ()):
                    ecid = oe_ec.get(oeid)
                    if ecid is None:
                        continue
                    for vpid in ec_vps.get(ecid, ()):
                        cpid = vp_cp.get(vpid)
                        if cpid is not None and cpid not in seen_cp:
                            seen_cp.add(cpid)
                            xyz = cp_xyz.get(cpid)
                            if xyz is not None:
                                xs.append(xyz[0])
                                ys.append(xyz[1])
                                zs.append(xyz[2])
        if xs:
            xmin, xmax = min(xs), max(xs)
            ymin, ymax = min(ys), max(ys)
            zmin, zmax = min(zs), max(zs)
            results.append(
                {
                    "id": mid,
                    "name": msb_name.get(mid, ""),
                    "n_verts": len(xs),
                    "bbox": [round(xmin, 3), round(ymin, 3), round(zmin, 3), round(xmax, 3), round(ymax, 3), round(zmax, 3)],
                    "dims": [round(xmax - xmin, 3), round(ymax - ymin, 3), round(zmax - zmin, 3)],
                }
            )
    print(f"Computed {len(results)} MSB bboxes in {time.time() - t1:.1f}s", flush=True)

    # Print global extents across all MSBs
    if results:
        arr = np.array([r["bbox"] for r in results])
        print("Global extents across all MSBs:", np.round([arr[:,0].min(), arr[:,1].min(), arr[:,2].min(), arr[:,3].max(), arr[:,4].max(), arr[:,5].max()], 2).tolist())

    with open(OUT_JSON, "w", encoding="utf-8") as f:
        json.dump({"source": STEP_PATH, "count": len(results), "solids": results}, f, indent=2)
    print(f"Saved -> {OUT_JSON} (total {time.time() - t0:.1f}s)", flush=True)


def extract_subset_step(target_ids: set[int], out_stp: str):
    """Extract transitive entity closure of the selected MANIFOLD_SOLID_BREP IDs
    into a tiny standalone ISO-10303-21 STEP file for instant OCP loading.
    """
    t0 = time.time()
    print(f"Indexing entity lines for subset of {len(target_ids)} MSBs...", flush=True)
    header_lines = []
    in_data = False
    defs: dict[int, str] = {}
    pending_id = None
    pending_buf = []
    with open(STEP_PATH, "r", encoding="latin-1") as f:
        for raw in f:
            s = raw.rstrip("\r\n")
            if not in_data:
                if s.strip() == "DATA;":
                    in_data = True
                else:
                    header_lines.append(s)
                continue
            st = s.strip()
            if st == "ENDSEC;":
                break
            if pending_id is not None:
                pending_buf.append(s)
                if st.endswith(";"):
                    defs[pending_id] = "\n".join(pending_buf)
                    pending_id = None
                    pending_buf = []
                continue
            if st.startswith("#"):
                eq = st.find("=")
                if eq > 1:
                    eid = int(st[1:eq])
                    if st.endswith(";"):
                        defs[eid] = s
                    else:
                        pending_id = eid
                        pending_buf = [s]
    print(f"Indexed {len(defs):,} entities in {time.time() - t0:.1f}s", flush=True)

    # Transitive closure via BFS
    keep = set()
    stack = [tid for tid in target_ids if tid in defs]
    while stack:
        cur = stack.pop()
        if cur in keep:
            continue
        keep.add(cur)
        txt = defs.get(cur)
        if not txt:
            continue
        eq = txt.find("=")
        rhs = txt[eq + 1 :] if eq >= 0 else txt
        for m in RE_HASH.finditer(rhs):
            ref = int(m.group(1))
            if ref not in keep and ref in defs:
                stack.append(ref)

    sorted_ids = sorted(keep)
    sorted_msbs = sorted(tid for tid in target_ids if tid in defs)
    msb_refs = ",".join(f"#{i}" for i in sorted_msbs)

    # Find a geometric representation context if present in header/keep
    ctx_id = None
    for eid in sorted_ids:
        if "GEOMETRIC_REPRESENTATION_CONTEXT" in defs[eid] and "LENGTH_UNIT" in defs[eid]:
            ctx_id = eid
            break
    if ctx_id is None:
        # Grab original context entity from #67726 (brep_rep_0)
        br = defs.get(67726, "")
        refs = [int(x) for x in RE_HASH.findall(br)]
        if refs:
            ctx_id = refs[-1]
            # Add its closure too
            st2 = [ctx_id]
            while st2:
                c = st2.pop()
                if c in keep:
                    continue
                keep.add(c)
                txt = defs.get(c, "")
                eq = txt.find("=")
                for m in RE_HASH.finditer(txt[eq + 1 :] if eq >= 0 else txt):
                    r = int(m.group(1))
                    if r not in keep and r in defs:
                        st2.append(r)
            sorted_ids = sorted(keep)

    max_id = max(sorted_ids) + 10
    p_app = max_id
    p_ctx = max_id + 1
    p_prod = max_id + 2
    p_pdf = max_id + 3
    p_pds = max_id + 4
    p_rep = max_id + 5
    p_sdr = max_id + 6

    os.makedirs(os.path.dirname(out_stp), exist_ok=True)
    with open(out_stp, "w", encoding="latin-1") as out:
        for h in header_lines:
            out.write(h + "\n")
        out.write("DATA;\n")
        for eid in sorted_ids:
            out.write(defs[eid] + "\n")
        out.write(f"#{p_app}=APPLICATION_CONTEXT('configuration controlled 3d designs of mechanical parts and assemblies');\n")
        out.write(f"#{p_ctx}=PRODUCT_CONTEXT('part definition',#{p_app},'mechanical');\n")
        out.write(f"#{p_prod}=PRODUCT('siboor350_subset','siboor350_subset','',(#{p_ctx}));\n")
        out.write(f"#{p_pdf}=PRODUCT_DEFINITION_FORMATION('','',#{p_prod});\n")
        out.write(f"#{p_pds}=PRODUCT_DEFINITION_CONTEXT('part definition',#{p_app},'design');\n")
        out.write(f"#{p_rep}=PRODUCT_DEFINITION('design','',#{p_pdf},#{p_pds});\n")
        out.write(f"#{p_sdr}=PRODUCT_DEFINITION_SHAPE('','',#{p_rep});\n")
        out.write(f"#{max_id+20}=ADVANCED_BREP_SHAPE_REPRESENTATION('subset',({msb_refs}),#{ctx_id});\n")
        out.write(f"#{max_id+21}=SHAPE_DEFINITION_REPRESENTATION(#{p_sdr},#{max_id+20});\n")
        out.write("ENDSEC;\nEND-ISO-10303-21;\n")
    print(
        f"Wrote {out_stp} ({os.path.getsize(out_stp)/1e6:.2f} MB, {len(sorted_ids):,} entities) in {time.time() - t0:.1f}s",
        flush=True,
    )


if __name__ == "__main__":
    if len(sys.argv) >= 2 and sys.argv[1] == "subset":
        ids = {int(x) for x in sys.argv[2].split(",") if x.strip()}
        extract_subset_step(ids, sys.argv[3])
    else:
        compute_all_bboxes()
