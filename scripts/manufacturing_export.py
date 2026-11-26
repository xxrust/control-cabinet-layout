#!/usr/bin/env python3
"""Shop-Floor Manufacturing Package Exporter:
  1. 下料与端接表.csv — Separates 3D CAD centerline length from strip/dress cut allowances
     (per AGENTS.md discipline), lists per-end crimp ferrule/lug specs, wire-marker sleeves,
     and explicit READY / PARTIAL / PENDING / FIELD release flags.
  2. 器件与辅材BOM.csv — Devices, crimp ferrules/lugs, wire purchase totals (+15% buffer),
     and DIN rail / slotted duct cut lengths.
  3. 底板开孔图_CNC.dxf + 底板开孔图_CNC.svg — Standard AutoCAD ASCII DXF (6 CNC layers:
     OUTLINE, CUTOUT, MOUNT_HOLES, CENTERLINES, DIMENSIONS, TITLE) + 1:1 annotated vector SVG
     with automated edge/hole ligament clearance verification.
"""
from __future__ import annotations

import argparse
import csv
import html
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import ontology as ont

# Strip + terminal dress allowance per wire end (mm) — kept strictly separate from 3D centerline!
END_ALLOWANCE_MM = {
    "FERRULE": 25.0,       # 8-10 mm strip + 15 mm dress slack
    "Y_LUG": 28.0,         # 10 mm strip + fork lug + dress slack
    "R_LUG": 28.0,         # 10 mm strip + ring lug + dress slack
    "INLINE_SPLICE": 20.0, # TE butt splice strip + dress
    "FACTORY_PLUG": 0.0,   # Prefabricated factory connector
    "PREFAB_HARNESS": 0.0,
    "IEC_C13_PLUG": 0.0,
    "DEFAULT": 25.0,
}

# Real datasheet sheet-metal panel cutout specifications (mm)
# shape: 'circle' (d), 'd_circle' (d, flat), 'rect' (w, h, corner_r)
# mounts: list of (dx, dy, hole_d) relative to port center
BULKHEAD_CUTOUT_SPECS: dict[str, dict[str, Any]] = {
    "mennekes_826": {
        "label": "MENNEKES 826 (16A 2P+PE)",
        "shape": "circle",
        "d": 45.0,
        "flange": (75.0, 75.0),
        "mounts": [(-19.0, -19.0, 4.5), (19.0, -19.0, 4.5), (19.0, 19.0, 4.5), (-19.0, 19.0, 4.5)],
        "note": "Ø45.0 主孔 + 4×Ø4.5 (38×38)",
    },
    "murr_m12_4pin_bulkhead": {
        "label": "Murr M12 4P (M16×1.5)",
        "shape": "d_circle",
        "d": 16.3,
        "flat": 14.8,
        "flange": (18.0, 18.0),
        "mounts": [],
        "note": "Ø16.3 防转 D 孔 (14.8)",
    },
    "murr_m12_8pin_bulkhead": {
        "label": "Murr M12 8P (M16×1.5)",
        "shape": "d_circle",
        "d": 16.3,
        "flat": 14.8,
        "flange": (22.0, 22.0),
        "mounts": [],
        "note": "Ø16.3 防转 D 孔 (14.8)",
    },
    "lutze_492076_rj45": {
        "label": "LUTZE 492076 RJ45",
        "shape": "circle",
        "d": 22.5,
        "flange": (32.0, 32.0),
        "mounts": [],
        "note": "Ø22.5 标准圆孔",
    },
    "icotek_kel_u_10": {
        "label": "icotek KEL-U 10",
        "shape": "rect",
        "w": 65.0,
        "h": 36.0,
        "corner_r": 2.0,
        "flange": (98.0, 58.0),
        "mounts": [(-41.5, -16.0, 5.5), (41.5, -16.0, 5.5), (41.5, 16.0, 5.5), (-41.5, 16.0, 5.5)],
        "note": "65×36 方孔 + 4×Ø5.5 (83×32)",
    },
}

# Fallback port-name -> component_id inference when manifest uses custom binding
PORT_PREFIX_TO_CID = {
    "J_AC": "mennekes_826",
    "J_RJ": "lutze_492076_rj45",
    "J_SPLIT": "icotek_kel_u_10",
    "J_PLC": "murr_m12_8pin_bulkhead",
    "J_ENC": "murr_m12_8pin_bulkhead",
    "J_CAM": "murr_m12_4pin_bulkhead",
    "J_PC24": "murr_m12_4pin_bulkhead",
    "J_MOT": "murr_m12_4pin_bulkhead",
}


def _round_up_5(val: float) -> int:
    return int(math.ceil(val / 5.0) * 5)


def _infer_termination(
    dev_tag: str,
    pin: str,
    sq: float | None,
    domain: str,
    lib: dict[str, Any],
    dev_cid_map: dict[str, str],
) -> tuple[str, str]:
    """Return (termination_code, termination_type) for a wire endpoint."""
    cid = dev_cid_map.get(dev_tag)
    if cid and cid in lib:
        for t in lib[cid].get("terminals", []):
            if t["name"] == pin:
                tcode = t.get("recommended_termination", "")
                if tcode:
                    return tcode, _term_type(tcode)
    # Composite terminal strips X0/X1/X2/X3 -> DIN ferrules by wire gauge
    if dev_tag.startswith(("X0", "X1", "X2", "X3")):
        if sq is None or sq <= 0.5:
            return "E0508", "FERRULE"
        if sq <= 0.75:
            return "E7508", "FERRULE"
        return "E1508", "FERRULE"
    if dev_tag == "TB1":
        if pin == "MIL34":
            return "PREFAB_MIL34", "PREFAB_HARNESS"
        return ("E0508" if (sq or 0.3) <= 0.5 else "E7508"), "FERRULE"
    if dev_tag.startswith("J_"):
        if dev_tag == "J_AC":
            return "R1.25-4", "R_LUG"
        return "FACTORY_PLUG", "FACTORY_PLUG"
    if domain == "PE":
        return "R1.25-3.5", "R_LUG"
    if sq is None or sq <= 0.5:
        return "E0508", "FERRULE"
    if sq <= 0.75:
        return "E7508", "FERRULE"
    return "E1508", "FERRULE"


def _term_type(code: str) -> str:
    if code.startswith("E"):
        return "FERRULE"
    if code.startswith("R"):
        return "R_LUG"
    if code.startswith("Y") or code.startswith("UT"):
        return "Y_LUG"
    if "PREFAB" in code or "MIL" in code:
        return "PREFAB_HARNESS"
    if "FACTORY" in code or "PLUG" in code or "RJ45" in code or "C13" in code:
        return "FACTORY_PLUG"
    return "DEFAULT"


# ==============================================================================
# 1. Wire Cutting Schedule & BOM Exporter
# ==============================================================================
def export_cutting_and_bom(
    trial_dir: Path,
    out_dir: Path,
) -> dict[str, Any]:
    out_dir.mkdir(parents=True, exist_ok=True)
    lib = ont.load_library()

    wiring_csv = trial_dir / "wiring.csv"
    with wiring_csv.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))

    # Load optional ontology-binding.json, 工艺标签.json, 接线复核.json, 装配包络.json
    binding = json.loads((trial_dir / "ontology-binding.json").read_text(encoding="utf-8")) if (trial_dir / "ontology-binding.json").exists() else {}
    craft = json.loads((trial_dir / "工艺标签.json").read_text(encoding="utf-8")) if (trial_dir / "工艺标签.json").exists() else {}
    review = json.loads((trial_dir / "接线复核.json").read_text(encoding="utf-8")) if (trial_dir / "接线复核.json").exists() else {}
    envelopes = json.loads((trial_dir / "装配包络.json").read_text(encoding="utf-8")) if (trial_dir / "装配包络.json").exists() else {}

    dev_cid_map: dict[str, str] = {}
    for dtag, dinfo in binding.get("devices", {}).items():
        if dinfo.get("component_id"):
            dev_cid_map[dtag] = dinfo["component_id"]

    wire_craft = craft.get("wire_craft", {})
    pending_reasons = review.get("pending", {})
    partial_set = set(review.get("partial_inlet", []))

    cut_rows: list[dict[str, Any]] = []
    term_counter: Counter[str] = Counter()
    splice_counter: Counter[str] = Counter()
    wire_totals_model: dict[tuple[str, str], float] = defaultdict(float)
    wire_totals_cut: dict[tuple[str, str], float] = defaultdict(float)

    for r in rows:
        wno = r["wire_number"].strip()
        d1, p1 = r["from_device"].strip(), r["from_terminal"].strip()
        d2, p2 = r["to_device"].strip(), r["to_terminal"].strip()
        sq_str = r.get("wire_sq", "").strip()
        sq = float(sq_str) if sq_str else None
        col = r.get("color", "").strip()
        dom = r.get("voltage_domain", "").strip()
        sig = r.get("signal", "").strip()
        cable_pn = r.get("cable_part_number", "").strip()
        splice_pn = r.get("inline_splice_part", "").strip()
        status = r.get("cad_route_status", "").strip() or "UNKNOWN"
        clen_str = r.get("cad_centerline_mm", "").strip()
        clen = float(clen_str) if clen_str else None

        is_prefab = bool(cable_pn) or wno.startswith("C")
        t1_code, t1_type = ("PREFAB", "PREFAB_HARNESS") if is_prefab else _infer_termination(d1, p1, sq, dom, lib, dev_cid_map)
        t2_code, t2_type = ("PREFAB", "PREFAB_HARNESS") if is_prefab else _infer_termination(d2, p2, sq, dom, lib, dev_cid_map)

        a1 = 0.0 if is_prefab else END_ALLOWANCE_MM.get(t1_type, END_ALLOWANCE_MM["DEFAULT"])
        a2 = 0.0 if is_prefab else END_ALLOWANCE_MM.get(t2_type, END_ALLOWANCE_MM["DEFAULT"])
        a_splice = END_ALLOWANCE_MM["INLINE_SPLICE"] if splice_pn else 0.0
        total_allow = a1 + a2 + a_splice

        if clen is not None and not is_prefab:
            cut_len: int | str = _round_up_5(clen + total_allow)
            wire_totals_model[(sq_str or "0.3", col)] += clen
            wire_totals_cut[(sq_str or "0.3", col)] += float(cut_len)
        elif clen is not None and is_prefab:
            cut_len = f"成品/护套缆 ({clen:.0f})"
        else:
            cut_len = ""

        # Release classification
        if status == "FIELD":
            release = "FIELD_ONLY"
            note = "全程柜外敷设，不计入柜内下料"
        elif wno in pending_reasons:
            release = "HOLD_PENDING"
            note = pending_reasons[wno]
        elif wno in partial_set or status == "PARTIAL":
            release = "HOLD_PARTIAL"
            note = "J_AC 进线后腔螺柱实测后复核余量"
        else:
            release = "READY"
            note = f"含中间压接 {splice_pn}" if splice_pn else ("原厂预制线束" if cable_pn else "")

        if release != "FIELD_ONLY" and not is_prefab:
            if t1_type in ("FERRULE", "Y_LUG", "R_LUG"):
                term_counter[t1_code] += 1
            if t2_type in ("FERRULE", "Y_LUG", "R_LUG"):
                term_counter[t2_code] += 1
            if splice_pn:
                splice_counter[splice_pn] += 1

        wc = wire_craft.get(wno, {})
        cut_rows.append({
            "线号": wno,
            "线号管印字": f"{wno} / {sig}",
            "起点": f"{d1}.{p1}",
            "起点端头": t1_code,
            "终点": f"{d2}.{p2}",
            "终点端头": t2_code,
            "中间续接": splice_pn,
            "线径_mm2": sq_str,
            "线色": col,
            "电压域": dom,
            "工艺分层": wc.get("z_layer_band", ""),
            "成束分组": wc.get("bundle_group", "") or "",
            "模型中心线长_mm": f"{clen:.1f}" if clen is not None else "",
            "端头剥线理线余量_mm": f"{total_allow:.0f}" if (clen is not None and not is_prefab) else "0",
            "建议下料长_mm": str(cut_len),
            "放行状态": release,
            "工艺备注": note,
        })

    cut_csv = out_dir / "下料与端接表.csv"
    with cut_csv.open("w", encoding="utf-8-sig", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(cut_rows[0].keys()), lineterminator="\n")
        wr.writeheader()
        wr.writerows(cut_rows)

    # 2. Complete BOM CSV (Devices + Crimp Terminals + Wire Purchase Totals + Rails/Ducts)
    bom_rows: list[dict[str, Any]] = []
    # Group cabinet devices by (part_number)
    dev_groups: dict[str, list[str]] = defaultdict(list)
    dev_meta: dict[str, tuple[str, str]] = {}
    for dtag, dinfo in sorted(binding.get("devices", {}).items()):
        if dinfo.get("installation_domain") != "cabinet_inside" and not dtag.startswith("J_"):
            continue
        pn = str(dinfo.get("part_number") or dinfo.get("model") or dtag)
        cid = dinfo.get("component_id")
        mfr = lib[cid]["manufacturer"] if (cid and cid in lib) else ""
        dev_groups[pn].append(dtag)
        dev_meta[pn] = (mfr, dinfo.get("function", ""))

    for pn, tags in sorted(dev_groups.items(), key=lambda kv: kv[1][0]):
        mfr, fn = dev_meta[pn]
        bom_rows.append({
            "类别": "电气/穿板器件",
            "品牌": mfr,
            "型号规格": pn,
            "数量": len(tags),
            "单位": "件",
            "关联位号/说明": ", ".join(tags),
        })

    # Crimp terminals (+10% shop spare)
    for tcode, cnt in sorted(term_counter.items()):
        bom_rows.append({
            "类别": "冷压端头",
            "品牌": "DIN / JIS 标准件",
            "型号规格": tcode,
            "数量": cnt,
            "单位": "只",
            "关联位号/说明": f"实配 {cnt} 只（建议申购 {math.ceil(cnt * 1.15)} 只含损耗）",
        })
    for sp, cnt in sorted(splice_counter.items()):
        bom_rows.append({
            "类别": "中间压接管",
            "品牌": "TE Connectivity",
            "型号规格": sp,
            "数量": cnt,
            "单位": "只",
            "关联位号/说明": "FS1 原厂引线柜内续接",
        })

    # Wire purchase summary by (sq, color)
    for (sq_k, col_k) in sorted(wire_totals_cut.keys()):
        m_len = wire_totals_model[(sq_k, col_k)] / 1000.0
        c_len = wire_totals_cut[(sq_k, col_k)] / 1000.0
        buy_len = math.ceil(c_len * 1.2 * 2) / 2.0  # +20% coil buffer rounded to 0.5 m
        bom_rows.append({
            "类别": "柜内散线 (KIV)",
            "品牌": "JIS C 3316 KIV",
            "型号规格": f"KIV {sq_k} mm² · {col_k}",
            "数量": f"{buy_len:.1f}",
            "单位": "米",
            "关联位号/说明": f"模型净长 {m_len:.2f} m / 含余量下料 {c_len:.2f} m",
        })

    # Structural rails & ducts from 装配包络.json
    bodies = envelopes.get("bodies", {})
    for bname, bb in sorted(bodies.items()):
        if any(k in bname for k in ("Rail", "Duct", "DIN", "导轨", "线槽")):
            lx = abs(bb[3] - bb[0])
            ly = abs(bb[4] - bb[1])
            length = max(lx, ly)
            bom_rows.append({
                "类别": "导轨/线槽结构件",
                "品牌": "标准型材",
                "型号规格": bname,
                "数量": f"{length:.0f}",
                "单位": "mm",
                "关联位号/说明": f"包络 {lx:.1f}×{ly:.1f} mm",
            })

    bom_csv = out_dir / "器件与辅材BOM.csv"
    with bom_csv.open("w", encoding="utf-8-sig", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(bom_rows[0].keys()), lineterminator="\n")
        wr.writeheader()
        wr.writerows(bom_rows)

    status_counts = Counter(r["放行状态"] for r in cut_rows)
    return {
        "cut_csv": str(cut_csv),
        "bom_csv": str(bom_csv),
        "total_wires": len(cut_rows),
        "status_counts": dict(status_counts),
        "total_ferrules_lugs": sum(term_counter.values()),
        "total_wire_model_m": round(sum(wire_totals_model.values()) / 1000.0, 2),
        "total_wire_cut_m": round(sum(wire_totals_cut.values()) / 1000.0, 2),
    }


# ==============================================================================
# 2. Pure-Python AutoCAD ASCII DXF Writer + 1:1 Vector SVG Preview
# ==============================================================================
class SimpleDXF:
    """Zero-dependency AutoCAD R12/2000 ASCII DXF writer with standard CNC layers."""

    def __init__(self) -> None:
        self.entities: list[str] = []

    def line(self, x1: float, y1: float, x2: float, y2: float, layer: str = "OUTLINE") -> None:
        self.entities.append(
            f"0\nLINE\n8\n{layer}\n10\n{x1:.3f}\n20\n{y1:.3f}\n30\n0.0\n"
            f"11\n{x2:.3f}\n21\n{y2:.3f}\n31\n0.0\n"
        )

    def circle(self, cx: float, cy: float, r: float, layer: str = "CUTOUT") -> None:
        self.entities.append(
            f"0\nCIRCLE\n8\n{layer}\n10\n{cx:.3f}\n20\n{cy:.3f}\n30\n0.0\n40\n{r:.3f}\n"
        )

    def arc(self, cx: float, cy: float, r: float, a_start: float, a_end: float, layer: str = "CUTOUT") -> None:
        self.entities.append(
            f"0\nARC\n8\n{layer}\n10\n{cx:.3f}\n20\n{cy:.3f}\n30\n0.0\n40\n{r:.3f}\n"
            f"50\n{a_start:.3f}\n51\n{a_end:.3f}\n"
        )

    def rect(self, x0: float, y0: float, w: float, h: float, layer: str = "CUTOUT") -> None:
        x1, y1 = x0 + w, y0 + h
        self.line(x0, y0, x1, y0, layer)
        self.line(x1, y0, x1, y1, layer)
        self.line(x1, y1, x0, y1, layer)
        self.line(x0, y1, x0, y0, layer)

    def text(self, x: float, y: float, msg: str, height: float = 3.5, layer: str = "DIMENSIONS") -> None:
        # ASCII-safe for legacy R12 CNC loaders (keeps full Unicode in SVG preview!)
        safe = msg.encode("ascii", "replace").decode("ascii")
        self.entities.append(
            f"0\nTEXT\n8\n{layer}\n10\n{x:.3f}\n20\n{y:.3f}\n30\n0.0\n40\n{height:.3f}\n1\n{safe}\n"
        )

    def save(self, path: Path) -> Path:
        layers = [
            ("OUTLINE", 7),      # White/Black
            ("CUTOUT", 1),       # Red (CNC inner laser cut)
            ("MOUNT_HOLES", 3),  # Green (Drilled/tapped holes)
            ("CENTERLINES", 4),  # Cyan
            ("DIMENSIONS", 5),   # Blue
            ("TITLE", 7),
        ]
        ltable = ["0\nTABLE\n2\nLAYER\n70\n" + str(len(layers)) + "\n"]
        for lname, lcol in layers:
            ltable.append(f"0\nLAYER\n2\n{lname}\n70\n0\n62\n{lcol}\n6\nCONTINUOUS\n")
        ltable.append("0\nENDTAB\n")

        content = (
            "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1009\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n"
            "0\nSECTION\n2\nTABLES\n" + "".join(ltable) + "0\nENDSEC\n"
            "0\nSECTION\n2\nENTITIES\n" + "".join(self.entities) + "0\nENDSEC\n"
            "0\nEOF\n"
        )
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content, encoding="utf-8")
        return path


def export_panel_cutout_dxf(
    trial_dir: Path,
    out_dir: Path,
    plate_w_mm: float = 490.0,
    plate_d_mm: float = 240.0,
) -> dict[str, Any]:
    """Generate 2D CNC Bottom I/O Panel Cutout DXF + 1:1 Annotated SVG Preview + Ligament Check."""
    out_dir.mkdir(parents=True, exist_ok=True)
    craft = json.loads((trial_dir / "工艺标签.json").read_text(encoding="utf-8"))
    ports = craft.get("panel_ports", {})
    if not ports:
        raise ValueError(f"No panel_ports found in {trial_dir / '工艺标签.json'}")

    dxf = SimpleDXF()
    # Plate perimeter: (0,0) -> (plate_w, plate_d); cabinet X maps to dx = X + plate_w/2, Z maps to dy = Z
    dxf.rect(0.0, 0.0, plate_w_mm, plate_d_mm, "OUTLINE")
    # 4 corner mounting/bend margin reference guide (dashed conceptually)
    dxf.text(8.0, plate_d_mm - 12.0, f"BOTTOM I/O PANEL CNC CUTOUT - {plate_w_mm:.0f}x{plate_d_mm:.0f} mm (DATUM 0,0 = REAR-LEFT)", 4.2, "TITLE")

    port_records: list[dict[str, Any]] = []
    for ptag, pinfo in sorted(ports.items(), key=lambda kv: kv[1]["x"]):
        cx = round(float(pinfo["x"]) + plate_w_mm / 2.0, 2)
        cy = round(float(pinfo["z"]), 2)
        cid = next((v for pref, v in PORT_PREFIX_TO_CID.items() if ptag.startswith(pref)), "murr_m12_4pin_bulkhead")
        spec = BULKHEAD_CUTOUT_SPECS[cid]

        # Draw main cutout in DXF
        if spec["shape"] == "circle":
            r = spec["d"] / 2.0
            dxf.circle(cx, cy, r, "CUTOUT")
            cut_half_x, cut_half_y = r, r
        elif spec["shape"] == "d_circle":
            r = spec["d"] / 2.0
            flat_y = spec["flat"] - r  # Distance from center to flat top edge
            half_chord = math.sqrt(max(r * r - flat_y * flat_y, 0.0))
            ang = math.degrees(math.acos(flat_y / r))
            # Arc from (90 + ang) around bottom to (90 - ang), closed by horizontal flat at cy + flat_y
            dxf.arc(cx, cy, r, 90.0 + ang, 450.0 - ang, "CUTOUT")
            dxf.line(cx - half_chord, cy + flat_y, cx + half_chord, cy + flat_y, "CUTOUT")
            cut_half_x, cut_half_y = r, r
        else:
            rw, rh = spec["w"], spec["h"]
            dxf.rect(cx - rw / 2.0, cy - rh / 2.0, rw, rh, "CUTOUT")
            cut_half_x, cut_half_y = rw / 2.0, rh / 2.0

        # Mounting holes
        for mdx, mdy, md in spec["mounts"]:
            dxf.circle(cx + mdx, cy + mdy, md / 2.0, "MOUNT_HOLES")

        # Crosshair centerlines
        cl = max(cut_half_x, cut_half_y) + 6.0
        dxf.line(cx - cl, cy, cx + cl, cy, "CENTERLINES")
        dxf.line(cx, cy - cl, cx, cy + cl, "CENTERLINES")
        dxf.text(cx - 12.0, cy + cut_half_y + 7.0, f"{ptag} ({cx:.1f},{cy:.1f})", 3.0, "DIMENSIONS")

        port_records.append({
            "tag": ptag, "cx": cx, "cy": cy, "cab_x": float(pinfo["x"]), "cab_z": float(pinfo["z"]),
            "zone": pinfo.get("zone_domain", ""), "group": pinfo.get("field_device_group") or "",
            "spec": spec, "cut_half_x": cut_half_x, "cut_half_y": cut_half_y,
        })

    # Compute minimum sheet-metal ligament clearance (cutout edge, mounting hole edge, flange boundary, & pair distance)
    min_edge_mm = 999.0
    min_flange_edge_mm = 999.0
    min_pair_mm = 999.0
    min_pair_names = ("", "")
    for pr in port_records:
        edge = min(pr["cx"] - pr["cut_half_x"], plate_w_mm - (pr["cx"] + pr["cut_half_x"]),
                   pr["cy"] - pr["cut_half_y"], plate_d_mm - (pr["cy"] + pr["cut_half_y"]))
        for mdx, mdy, md in pr["spec"]["mounts"]:
            mx, my, mr = pr["cx"] + mdx, pr["cy"] + mdy, md / 2.0
            edge = min(edge, mx - mr, plate_w_mm - (mx + mr), my - mr, plate_d_mm - (my + mr))
        fw, fh = pr["spec"]["flange"]
        f_edge = min(pr["cx"] - fw / 2.0, plate_w_mm - (pr["cx"] + fw / 2.0),
                     pr["cy"] - fh / 2.0, plate_d_mm - (pr["cy"] + fh / 2.0))
        min_edge_mm = min(min_edge_mm, edge)
        min_flange_edge_mm = min(min_flange_edge_mm, f_edge)
    for i, a in enumerate(port_records):
        for b in port_records[i + 1 :]:
            dx = max(0.0, abs(a["cx"] - b["cx"]) - (a["cut_half_x"] + b["cut_half_x"]))
            dy = max(0.0, abs(a["cy"] - b["cy"]) - (a["cut_half_y"] + b["cut_half_y"]))
            dist = math.hypot(dx, dy)
            if dist < min_pair_mm:
                min_pair_mm = dist
                min_pair_names = (a["tag"], b["tag"])

    dxf_path = dxf.save(out_dir / "底板开孔图_CNC.dxf")

    # Render crisp 1:1 engineering SVG preview of the CNC cutout drawing!
    svg_path = out_dir / "底板开孔图_CNC.svg"
    svg_path.write_text(_render_cutout_svg(port_records, plate_w_mm, plate_d_mm, min_edge_mm, min_pair_mm, min_pair_names), encoding="utf-8")

    return {
        "dxf_path": str(dxf_path),
        "svg_path": str(svg_path),
        "plate_mm": [plate_w_mm, plate_d_mm],
        "port_count": len(port_records),
        "min_plate_edge_clearance_mm": round(min_edge_mm, 2),
        "min_flange_edge_clearance_mm": round(min_flange_edge_mm, 2),
        "min_cutout_ligament_mm": round(min_pair_mm, 2),
        "closest_cutout_pair": list(min_pair_names),
        "cnc_ligament_passed": min_edge_mm >= 8.0 and min_flange_edge_mm >= 0.0 and min_pair_mm >= 5.0,
    }


def _render_cutout_svg(
    ports: list[dict[str, Any]],
    pw: float,
    pd: float,
    min_edge: float,
    min_pair: float,
    pair_names: tuple[str, str],
) -> str:
    """Render an ISO engineering sheet-metal CNC cutout drawing (SVG) with datum dimensions & hole table."""
    scale = 2.6  # 1 mm = 2.6 px -> 490mm = 1274 px cleanly fits 1560x1040 viewBox!
    ox, oy = 140.0, 145.0  # Top-left of plate in SVG (SVG Y increases downward; we map dy=0 rear at TOP, dy=pd front at BOTTOM, or dy=0 at BOTTOM!)
    # Standard engineering view (looking down at bottom plate from inside cabinet: Rear backplate Z=0 at TOP, Front door Z=240 at BOTTOM!)
    W, H = 1560, 1080

    def sx(x_mm: float) -> float:
        return ox + x_mm * scale

    def sy(y_mm: float) -> float:
        return oy + y_mm * scale

    out = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" '
        f'style="background:#FFFFFF;font-family:\'PingFang SC\',\'Helvetica Neue\',sans-serif;">',
        f'<rect x="16" y="16" width="{W-32}" height="{H-32}" fill="#FFFFFF" stroke="#0F172A" stroke-width="2"/>',
        f'<text x="36" y="48" font-size="18" font-weight="700" fill="#0F172A">CP-02 控制柜底板 I/O 面板 CNC 开孔加工图（1:1 比例基准 · 单位 mm）</text>',
        f'<text x="36" y="70" font-size="11.5" fill="#475569">视角：自柜内俯视底板（上边 Z=0 靠安装背板，下边 Z=240 靠柜门）｜ 基准原点 (0, 0) 为左上角 ｜ 最小孔间筋宽 {min_pair:.1f} mm（{pair_names[0]}↔{pair_names[1]}），最小边距 {min_edge:.1f} mm</text>',
        # Plate sheet metal body
        f'<rect x="{sx(0):.1f}" y="{sy(0):.1f}" width="{pw*scale:.1f}" height="{pd*scale:.1f}" fill="#F8FAFC" stroke="#0F172A" stroke-width="2.2"/>',
        # Overall width dimension (top)
        f'<line x1="{sx(0):.1f}" y1="{sy(0)-42:.1f}" x2="{sx(pw):.1f}" y2="{sy(0)-42:.1f}" stroke="#1D4ED8" stroke-width="1.2"/>',
        f'<line x1="{sx(0):.1f}" y1="{sy(0)-48:.1f}" x2="{sx(0):.1f}" y2="{sy(0)-6:.1f}" stroke="#1D4ED8" stroke-width="0.9"/>',
        f'<line x1="{sx(pw):.1f}" y1="{sy(0)-48:.1f}" x2="{sx(pw):.1f}" y2="{sy(0)-6:.1f}" stroke="#1D4ED8" stroke-width="0.9"/>',
        f'<text x="{sx(pw/2):.1f}" y="{sy(0)-48:.1f}" text-anchor="middle" font-size="12" font-weight="700" fill="#1D4ED8">L = {pw:.1f} mm</text>',
        # Overall depth dimension (left)
        f'<line x1="{sx(0)-48:.1f}" y1="{sy(0):.1f}" x2="{sx(0)-48:.1f}" y2="{sy(pd):.1f}" stroke="#1D4ED8" stroke-width="1.2"/>',
        f'<line x1="{sx(0)-54:.1f}" y1="{sy(0):.1f}" x2="{sx(0)-6:.1f}" y2="{sy(0):.1f}" stroke="#1D4ED8" stroke-width="0.9"/>',
        f'<line x1="{sx(0)-54:.1f}" y1="{sy(pd):.1f}" x2="{sx(0)-6:.1f}" y2="{sy(pd):.1f}" stroke="#1D4ED8" stroke-width="0.9"/>',
        f'<text x="{sx(0)-58:.1f}" y="{sy(pd/2):.1f}" text-anchor="middle" font-size="12" font-weight="700" fill="#1D4ED8" transform="rotate(-90 {sx(0)-58:.1f},{sy(pd/2):.1f})">D = {pd:.1f} mm (Z 轴)</text>',
        # Datum origin marker
        f'<circle cx="{sx(0):.1f}" cy="{sy(0):.1f}" r="5" fill="#DC2626"/>',
        f'<text x="{sx(0)-6:.1f}" y="{sy(0)-10:.1f}" text-anchor="end" font-size="10.5" font-weight="700" fill="#DC2626">基准 (0,0)</text>',
        f'<text x="{sx(pw/2):.1f}" y="{sy(0)+16:.1f}" text-anchor="middle" font-size="10" fill="#64748B">▲ 后侧背板边 (Z = 0 mm)</text>',
        f'<text x="{sx(pw/2):.1f}" y="{sy(pd)-8:.1f}" text-anchor="middle" font-size="10" fill="#64748B">▼ 前侧柜门边 (Z = {pd:.0f} mm)</text>',
    ]

    # Z=55 and Z=115 horizontal alignment reference centerlines
    for zv in (55.0, 115.0):
        out.append(f'<line x1="{sx(0):.1f}" y1="{sy(zv):.1f}" x2="{sx(pw):.1f}" y2="{sy(zv):.1f}" stroke="#CBD5E1" stroke-width="0.8" stroke-dasharray="6,4"/>')
        out.append(f'<text x="{sx(pw)+8:.1f}" y="{sy(zv)+4:.1f}" font-size="10" fill="#1D4ED8" font-weight="600">Z={zv:.0f}</text>')

    # Draw every port flange outline, CNC cutout (red), mounting holes (green), centerlines, and X datum leader!
    for idx, pr in enumerate(ports):
        cx, cy = pr["cx"], pr["cy"]
        spec = pr["spec"]
        fw, fh = spec["flange"]
        # Dashed flange envelope
        out.append(
            f'<rect x="{sx(cx - fw/2):.1f}" y="{sy(cy - fh/2):.1f}" width="{fw*scale:.1f}" height="{fh*scale:.1f}" '
            f'fill="none" stroke="#94A3B8" stroke-width="0.9" stroke-dasharray="4,3"/>'
        )
        # Main cutout (red CNC inner contour)
        if spec["shape"] == "circle":
            out.append(f'<circle cx="{sx(cx):.1f}" cy="{sy(cy):.1f}" r="{spec["d"]/2*scale:.1f}" fill="#FEE2E2" fill-opacity="0.55" stroke="#DC2626" stroke-width="1.8"/>')
        elif spec["shape"] == "d_circle":
            r = spec["d"] / 2.0
            flat_d = spec["flat"] - r
            hc = math.sqrt(max(r * r - flat_d * flat_d, 0.0))
            # Flat at top (y = cy - flat_d in SVG)
            x_l, x_r = sx(cx - hc), sx(cx + hc)
            y_f = sy(cy - flat_d)
            out.append(
                f'<path d="M {x_l:.1f},{y_f:.1f} L {x_r:.1f},{y_f:.1f} '
                f'A {r*scale:.1f},{r*scale:.1f} 0 1 1 {x_l:.1f},{y_f:.1f} Z" '
                f'fill="#FEE2E2" fill-opacity="0.55" stroke="#DC2626" stroke-width="1.8"/>'
            )
        else:
            rw, rh = spec["w"], spec["h"]
            out.append(
                f'<rect x="{sx(cx - rw/2):.1f}" y="{sy(cy - rh/2):.1f}" width="{rw*scale:.1f}" height="{rh*scale:.1f}" '
                f'rx="3" fill="#FEE2E2" fill-opacity="0.55" stroke="#DC2626" stroke-width="1.8"/>'
            )
        # Mounting holes (green)
        for mdx, mdy, md in spec["mounts"]:
            out.append(f'<circle cx="{sx(cx+mdx):.1f}" cy="{sy(cy+mdy):.1f}" r="{md/2*scale:.1f}" fill="#DCFCE7" stroke="#15803D" stroke-width="1.4"/>')
        # Crosshair
        cl = (max(pr["cut_half_x"], pr["cut_half_y"]) + 5.0) * scale
        out.append(f'<line x1="{sx(cx)-cl:.1f}" y1="{sy(cy):.1f}" x2="{sx(cx)+cl:.1f}" y2="{sy(cy):.1f}" stroke="#0891B2" stroke-width="0.9" stroke-dasharray="5,2,1.5,2"/>')
        out.append(f'<line x1="{sx(cx):.1f}" y1="{sy(cy)-cl:.1f}" x2="{sx(cx):.1f}" y2="{sy(cy)+cl:.1f}" stroke="#0891B2" stroke-width="0.9" stroke-dasharray="5,2,1.5,2"/>')
        # Port tag & X coordinate callout below front edge
        ly = sy(pd) + 22 + (idx % 2) * 18
        out.append(f'<line x1="{sx(cx):.1f}" y1="{sy(cy)+cl:.1f}" x2="{sx(cx):.1f}" y2="{ly-11:.1f}" stroke="#94A3B8" stroke-width="0.7" stroke-dasharray="2,2"/>')
        out.append(f'<text x="{sx(cx):.1f}" y="{ly:.1f}" text-anchor="middle" font-size="10.5" font-weight="700" fill="#0F172A">{html.escape(pr["tag"])}</text>')
        out.append(f'<text x="{sx(cx):.1f}" y="{sy(0)-12 - (idx%2)*14:.1f}" text-anchor="middle" font-size="9.2" fill="#1D4ED8">X={cx:.1f}</text>')

    # Bottom CNC Hole Coordinate Schedule Table
    ty = 835
    out.append(f'<rect x="36" y="{ty}" width="{W-72}" height="215" fill="#FFFFFF" stroke="#0F172A" stroke-width="1.2"/>')
    out.append(f'<rect x="36" y="{ty}" width="{W-72}" height="24" fill="#1E293B"/>')
    out.append(f'<text x="48" y="{ty+16}" font-size="11" font-weight="700" fill="#FFFFFF">底板 CNC 开孔坐标表（相对左上基准原点 0,0 ｜ 红色轮廓 = 激光内割，绿色圆孔 = 钻孔/攻丝）</text>')
    headers = [(48, "位号"), (145, "器件型号"), (415, "基准 X (mm)"), (520, "基准 Z (mm)"), (625, "柜系 X (mm)"), (740, "开孔加工规格"), (1070, "EMC 分区 / 外部组")]
    out.append(f'<rect x="36" y="{ty+24}" width="{W-72}" height="20" fill="#F1F5F9"/>')
    for hx, ht in headers:
        out.append(f'<text x="{hx}" y="{ty+38}" font-size="9.5" font-weight="700" fill="#334155">{ht}</text>')
    for i, pr in enumerate(ports):
        ry = ty + 44 + i * 18.5
        if i % 2 == 1:
            out.append(f'<rect x="37" y="{ry:.1f}" width="{W-74}" height="18.5" fill="#F8FAFC"/>')
        ztxt = pr["zone"] + (f" · {pr['group']}" if pr["group"] else "")
        vals = [
            (48, pr["tag"], True),
            (145, pr["spec"]["label"], False),
            (415, f"{pr['cx']:.1f}", True),
            (520, f"{pr['cy']:.1f}", True),
            (625, f"{pr['cab_x']:+.1f}", False),
            (740, pr["spec"]["note"], False),
            (1070, ztxt, False),
        ]
        for vx, vt, bold in vals:
            fw_s = "700" if bold else "400"
            out.append(f'<text x="{vx}" y="{ry+13:.1f}" font-size="9.5" font-weight="{fw_s}" fill="#0F172A">{html.escape(vt)}</text>')

    out.append("</svg>")
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Export Shop-Floor Cutting List, BOM, and CNC Panel Cutout DXF")
    ap.add_argument("trial_dir", type=Path, help="Trial directory containing wiring.csv, 工艺标签.json, ontology-binding.json")
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--plate-w", type=float, default=490.0)
    ap.add_argument("--plate-d", type=float, default=240.0)
    args = ap.parse_args(argv)
    res_cut = export_cutting_and_bom(args.trial_dir, args.out_dir)
    res_dxf = export_panel_cutout_dxf(args.trial_dir, args.out_dir, args.plate_w, args.plate_d)
    print(json.dumps({"cutting_and_bom": res_cut, "panel_cnc": res_dxf}, ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
