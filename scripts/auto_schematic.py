#!/usr/bin/env python3
"""Universal Data-Driven Multi-Folio IEC 60617 Schematic Compiler.

Compiles ANY control cabinet project (cabinet-manifest.json + wiring.csv) with ZERO
project-specific hardcoded coordinates into:
  1. A native multi-folio QElectroTech (.qet) project using authentic IEC 60617 symbols
     (MCB thermal-magnetic breaker, AC/DC & DC/DC converters, split Relay Master Coils
     & Slave Contacts with cross-reference mirror tables, IEC solenoid valves, optical
     sensors, circular terminal banks with same-potential jumper bars, bulkhead chevrons,
     and EPLAN vertical PLC I/O blocks).
  2. ISO A3 Landscape (420x297 mm) IEC 61082 vector SVG sheets (with 1..10 / A..F grids,
     GB/IEC title blocks, orthogonal zero-clutter routing, and auto-derived Terminal Plan
     + BOM summary sheet).
  3. Built-in 100% netlist parity verification (check_qet_wires + ontology validate-qet).
"""
from __future__ import annotations

import argparse
import csv
import html
import json
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path
from typing import Any

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import iec_symbols as sym
import ontology as ont
import schematic_engine as se

DEFAULT_DOMAIN_COLOR = {
    "AC_220V": {"ac_l": "Red", "ac_n": "LightBlue", "default": "Red"},
    "AC_380V": {"default": "Red"},
    "PE": {"default": "YellowGreen"},
    "DC_24V": {"dc_pos": "Brown", "dc_neg": "DarkBlue", "dc_do_pnp": "Yellow", "dc_do_npn": "Yellow", "default": "Yellow"},
    "DC_5V": {"dc_5v_pos": "Orange", "dc_5v_neg": "Black", "default": "Orange"},
    "ETHERNET": {"default": "Blue"},
    "SIGNAL": {"default": "Gray"},
}

DEFAULT_DOMAIN_SQ = {
    "AC_220V": "1.5",
    "PE": "1.5",
    "DC_24V": "0.75",
    "DC_5V": "0.5",
    "ETHERNET": "0.5",
    "SIGNAL": "0.3",
}


def load_wiring_csv_flexible(wiring_csv: Path) -> list[dict[str, str]]:
    """Load wiring.csv supporting both comma & semicolon delimiters and QET/CAD column aliases."""
    text = wiring_csv.read_text(encoding="utf-8-sig")
    first_line = text.splitlines()[0] if text.splitlines() else ""
    delim = ";" if first_line.count(";") > first_line.count(",") else ","
    rows: list[dict[str, str]] = []
    for raw in csv.DictReader(text.splitlines(), delimiter=delim):
        wno = (raw.get("wire_number") or raw.get("wire") or "").strip()
        if not wno:
            continue
        d1 = (raw.get("from_device") or raw.get("from_element_label") or "").strip()
        p1 = (raw.get("from_terminal") or "").strip()
        d2 = (raw.get("to_device") or raw.get("to_element_label") or "").strip()
        p2 = (raw.get("to_terminal") or "").strip()
        rows.append({
            "wire_number": wno,
            "from_device": d1,
            "from_terminal": p1,
            "to_device": d2,
            "to_terminal": p2,
            "wire_sq": (raw.get("wire_sq") or "").strip(),
            "color": (raw.get("color") or "").strip(),
            "signal": (raw.get("signal") or "").strip(),
            "voltage_domain": (raw.get("voltage_domain") or "").strip(),
            "cable_part_number": (raw.get("cable_part_number") or "").strip(),
            "cad_centerline_mm": (raw.get("cad_centerline_mm") or "").strip(),
        })
    return rows


def _infer_wire_meta(w: dict[str, str], devices: dict[str, Any]) -> dict[str, str]:
    """Enrich missing voltage_domain, color, wire_sq, and signal from resolved ontology."""
    d1, p1 = w["from_device"], w["from_terminal"]
    d2, p2 = w["to_device"], w["to_terminal"]
    t1 = devices.get(d1, {}).get("terminals", {}).get(p1, {})
    t2 = devices.get(d2, {}).get("terminals", {}).get(p2, {})
    dom = w["voltage_domain"] or t1.get("voltage_class") or t2.get("voltage_class") or "DC_24V"
    if dom == "ANY":
        dom = t2.get("voltage_class") if t1.get("voltage_class") == "ANY" else t1.get("voltage_class", "DC_24V")
    role = t1.get("electrical_role") or t2.get("electrical_role") or ""
    if role == "pass_through":
        role = t2.get("electrical_role", "")
    col = w["color"]
    if not col:
        dmap = DEFAULT_DOMAIN_COLOR.get(dom, {"default": "Black"})
        col = dmap.get(role, dmap["default"])
    sq = w["wire_sq"] or DEFAULT_DOMAIN_SQ.get(dom, "0.75")
    sig = w["signal"] or f"{d1}.{p1}->{d2}.{p2}"
    out = dict(w)
    out.update(voltage_domain=dom, electrical_role=role, color=col, wire_sq=sq, signal=sig)
    return out


def _device_stage_rank(cat: str, tag: str, folio_kind: str) -> int:
    """Assign left-to-right electrical flow column rank for automatic placement."""
    if folio_kind == "power":
        if cat == "Inlet" or tag.startswith(("XP", "J_AC")):
            return 0
        if cat == "Terminal" and tag in ("X0",):
            return 1
        if cat == "MCB" or tag.startswith("QF"):
            return 2
        if cat == "Terminal":
            return 3
        if cat == "PS" or tag.startswith("PS"):
            return 4
        return 5
    # Signal / Control flow: Power/Terminal -> PLC/Breakout -> Conditioning/Driver -> Actuator/Field Connector
    if cat == "Terminal" and tag.startswith(("X2", "X1", "X0")):
        return 0
    if cat in ("PLC", "Breakout"):
        return 1
    if cat in ("Terminal", "Sensor", "Controller"):
        return 2
    if cat in ("Driver", "Relay"):
        return 3
    if cat in ("YV", "Connector", "Feedthrough"):
        return 4
    return 3


def _build_slice_symbol(
    sym_id: str,
    tag: str,
    dev: dict[str, Any],
    pins: list[str],
    folio_kind: str,
    side_pref: str = "auto",
) -> ET.Element:
    """Create a genuine IEC 60617 vector .elmt slice containing ONLY the pins used on this folio."""
    cat = dev.get("category", "")
    mfr = dev.get("manufacturer", "")
    pn = dev.get("part_number", "")
    terms = dev.get("terminals", {})

    # 1. MCB -> authentic IEC 2P thermal-magnetic breaker
    if cat == "MCB" and len(pins) == 4:
        ordered = sorted(pins, key=lambda x: int(x) if x.isdigit() else 99)
        return sym.make_mcb_2p(sym_id, mfr, pn, f"2P {pn}", tuple(ordered))

    # 2. Inlet -> IEC 2P+PE plug/socket chevrons
    if cat == "Inlet" and set(pins) <= {"L", "N", "PE"}:
        return sym.make_ac_inlet_3p(sym_id, mfr, pn)

    # 3. AC-DC PSU -> IEC ~/= converter
    if cat == "PS" and any(terms.get(p, {}).get("voltage_class") == "AC_220V" for p in pins):
        in_p = [p for p in pins if terms.get(p, {}).get("voltage_class") in ("AC_220V", "PE")]
        out_p = [p for p in pins if p not in in_p]
        if len(in_p) == 3 and len(out_p) == 2:
            # Sort L, N, PE/FG and +V, -V/0V
            in_p.sort(key=lambda n: 0 if "L" in n else (1 if "N" in n else 2))
            out_p.sort(key=lambda n: 0 if "+" in n else 1)
            return sym.make_ac_dc_psu(sym_id, mfr, pn, pn, tuple(in_p), tuple(out_p))

    # 4. DC-DC PSU -> IEC =/= converter
    if cat == "PS" and len(pins) == 4:
        in_p = [p for p in pins if "in" in p.lower() or "24" in p]
        out_p = [p for p in pins if p not in in_p]
        if len(in_p) == 2 and len(out_p) == 2:
            return sym.make_dc_dc_psu(sym_id, mfr, pn, pn, tuple(in_p), tuple(out_p))

    # 5. Solenoid Valve -> IEC coil + 2-pos valve symbol
    if cat == "YV" and len(pins) == 2:
        def_el, desc = sym._new_def(
            sym_id, width=130, height=90, hx=65, hy=45,
            name_zh=f"电磁阀 {pn}", name_en=f"Solenoid Valve {pn}",
            manufacturer=mfr, part_number=pn, prefix=tag, label_pos=(-48, -32),
        )
        sym._rect(desc, -36, -14, 38, 28, sym.S_FILL_WHITE)
        sym._line(desc, -36, 14, 2, -14, sym.S_NORM)
        sym._rect(desc, 2, -14, 34, 28, sym.S_FILL_LIGHT)
        sym._line(desc, 8, -5, 30, -5, sym.S_NORM)
        sym._line(desc, 8, 5, 30, 5, sym.S_NORM)
        sym._text(desc, 19, 25, pn, size=5.5, color="#475569", anchor="middle")
        p_pos = sorted(pins, key=lambda n: 0 if "+" in n or "1" in n else 1)
        sym._line(desc, -17, -34, -17, -14, sym.S_NORM)
        sym._line(desc, -17, 14, -17, 34, sym.S_NORM)
        sym._term(desc, sym_id, p_pos[0], -17, -34, "n")
        sym._term(desc, sym_id, p_pos[1], -17, 34, "s")
        sym._text(desc, -12, -21, p_pos[0], size=6.0, bold=True)
        sym._text(desc, -12, 28, p_pos[1], size=6.0, bold=True)
        return def_el

    # 6. Optical Sensor
    if cat == "Sensor" and "BLK_OUT" in pins and "FIBER" in pins:
        return sym.make_optical_sensor(sym_id, mfr, pn, include_power_pins=("BRN_+24V" in pins))

    # 7. Terminal strip bank -> IEC circular terminals grouped vertically or horizontally
    if cat == "Terminal":
        all_pe = all(terms.get(p, {}).get("voltage_class") == "PE" for p in pins)
        if side_pref == "horizontal_south":
            return sym.make_terminal_rail_slice(
                sym_id, tag, [(p, p) for p in pins], pitch=50, pe=all_pe,
                jumpered=True, orientation="south",
                bus_color=sym.S_PE_LINE if all_pe else sym.S_NORM,
                manufacturer=mfr, part_number=pn,
            )
        # Vertical terminal bank with clean right-side or both-side circular terminals
        n = len(pins)
        pitch = 38
        h = max(60, (n - 1) * pitch + 44)
        def_el, desc = sym._new_def(
            sym_id, width=110, height=h + 20, hx=55, hy=(h + 20) // 2,
            name_zh=f"端子排 {tag}", name_en=f"Terminal {tag}",
            link_type="terminal", manufacturer=mfr, part_number=pn,
            prefix=tag, label_pos=(-40, -h // 2 - 4),
        )
        sym._rect(desc, -40, -h // 2, 80, h, sym.S_DASH_GRAY)
        y0 = -((n - 1) * pitch) / 2
        prev_role = None
        for i, pname in enumerate(pins):
            py = y0 + i * pitch
            tinfo = terms.get(pname, {})
            is_pe = tinfo.get("voltage_class") == "PE"
            role = (tinfo.get("voltage_class", ""), tinfo.get("electrical_role", ""))
            col_style = sym.S_PE_LINE if is_pe else (sym.S_RED_LINE if role[1] == "ac_l" else (sym.S_BLUE_LINE if role[1] in ("ac_n", "dc_neg") else sym.S_NORM))
            if i > 0 and role == prev_role and role[1] in ("ac_l", "ac_n", "pe", "dc_pos", "dc_neg"):
                sym._line(desc, 0, py - pitch + 5, 0, py - 5, col_style)
            prev_role = role
            sym._circle(desc, 0, py, 5, sym.S_PE_FILL if is_pe else sym.S_FILL_WHITE)
            if side_pref == "west":
                sym._line(desc, -50, py, -5, py, col_style)
                sym._term(desc, sym_id, pname, -50, py, "w")
                sym._text(desc, 8, py + 3, pname, size=5.6, color="#15803D" if is_pe else "#1E293B")
            else:
                sym._line(desc, 5, py, 50, py, col_style)
                sym._term(desc, sym_id, pname, 50, py, "e")
                sym._text(desc, -8, py + 3, pname, size=5.6, color="#15803D" if is_pe else "#1E293B", anchor="end")
        if all_pe:
            sym._pe_icon(desc, -26, -h // 2 + 12, scale=0.65)
        return def_el

    # 8. Connector / Feedthrough -> IEC chevrons
    if cat in ("Connector", "Feedthrough"):
        return sym.make_bulkhead_connector(
            sym_id, tag, mfr, pn, [(p, p) for p in pins], side="left", pitch=36,
        )

    # 9. PLC / Breakout -> EPLAN vertical I/O card
    if cat in ("PLC", "Breakout"):
        return sym.make_plc_io_slice(
            sym_id, f"{tag} · {pn}", pn,
            [(p, p, terms.get(p, {}).get("electrical_role", "")) for p in pins],
            side="right" if side_pref != "west" else "left", pitch=42,
        )

    # 10. Generic functional industrial device (Controller / Driver / etc.)
    icon = "laser" if "lj_" in dev.get("component_id", "") else ("led_ctrl" if "opt_" in dev.get("component_id", "") else "generic")
    if side_pref == "west":
        l_pins, r_pins = [(p, p) for p in pins], []
    elif side_pref == "east":
        l_pins, r_pins = [], [(p, p) for p in pins]
    else:
        mid = (len(pins) + 1) // 2
        l_pins = [(p, p) for p in pins[:mid]]
        r_pins = [(p, p) for p in pins[mid:]]
    return sym.make_functional_controller(
        sym_id, tag, f"{mfr} {pn}", cat or "Device", mfr, pn,
        left_pins=l_pins, right_pins=r_pins, width=165, pitch=38, icon_kind=icon,
    )


class AutoSchematicCompiler:
    """Generic multi-folio IEC 60617 compiler for arbitrary cabinet manifests."""

    def __init__(self, manifest_path: Path, wiring_csv: Path, asset_root: Path | None = None):
        self.manifest_path = manifest_path
        self.wiring_csv = wiring_csv
        self.resolved = ont.resolve_manifest(manifest_path, asset_root=asset_root)
        self.devices = self.resolved["devices"]
        self.project_title = self.resolved.get("cabinet") or manifest_path.parent.name
        raw_wires = load_wiring_csv_flexible(wiring_csv)
        self.wires = [_infer_wire_meta(w, self.devices) for w in raw_wires]
        self.builder = se.MultiFolioBuilder(
            project_title=self.project_title,
            location_code="=A1+CAB",
            wiring_rows=self.wires,
        )

    def compile(self) -> se.MultiFolioBuilder:
        # Step 1: Partition wires into clean functional folios (each wire assigned to EXACTLY ONE folio!)
        buckets: dict[str, list[dict[str, str]]] = {
            "power_ac_pe": [],
            "dc_bus": [],
            "relay_iso": [],
            "control_io": [],
        }
        for w in self.wires:
            d1, d2 = w["from_device"], w["to_device"]
            c1 = self.devices.get(d1, {}).get("category", "")
            c2 = self.devices.get(d2, {}).get("category", "")
            dom = w["voltage_domain"]
            role = w["electrical_role"]

            if c1 == "Relay" or c2 == "Relay":
                buckets["relay_iso"].append(w)
            elif c1 == "YV" or c2 == "YV":
                # Keep actuator drive + 0V return together on Control I/O so IEC solenoid valve renders whole!
                buckets["control_io"].append(w)
            elif dom in ("AC_220V", "AC_380V", "PE") or (c1 == "PS" and c2 == "Terminal" and dom == "DC_24V") or (c2 == "PS" and c1 == "Terminal" and dom == "DC_24V"):
                buckets["power_ac_pe"].append(w)
            elif dom == "DC_24V" and role in ("dc_pos", "dc_neg") and ("Terminal" in (c1, c2) or "PS" in (c1, c2)):
                buckets["dc_bus"].append(w)
            else:
                buckets["control_io"].append(w)

        sheet_idx = 1

        # Folio 1: Main Power AC & PE Star Grounding
        if buckets["power_ac_pe"]:
            self._compile_flow_folio(
                order=sheet_idx,
                sheet_code=f"AUTO-E-{sheet_idx:02d}",
                title="主电源配电、开关电源转换与 PE 保护接地",
                subtitle="自动按能量流拓扑排布（进线 → 断路器 → 交流端子 → 电源 → 星型接地）",
                wires=buckets["power_ac_pe"],
                folio_kind="power",
            )
            sheet_idx += 1

        # Folio 2: DC 24V / 0V Distribution Bus
        if buckets["dc_bus"]:
            self._compile_dc_bus_folio(
                order=sheet_idx,
                sheet_code=f"AUTO-E-{sheet_idx:02d}",
                wires=buckets["dc_bus"],
            )
            sheet_idx += 1

        # Folio 3+: Control I/O, Actuators, Sensors & Communications (auto-paginated <= 16 wires/page)
        ctrl = buckets["control_io"]
        if ctrl:
            chunk_size = 16
            for ci in range(0, len(ctrl), chunk_size):
                sub = ctrl[ci : ci + chunk_size]
                part_suffix = f" ({ci // chunk_size + 1})" if len(ctrl) > chunk_size else ""
                self._compile_flow_folio(
                    order=sheet_idx,
                    sheet_code=f"AUTO-E-{sheet_idx:02d}",
                    title=f"PLC 控制、执行器与现场 I/O 信号回路{part_suffix}",
                    subtitle="自动左向右信号流排布（PLC / 转接端子 → 驱动与传感器 → 执行器 / 穿板接口）",
                    wires=sub,
                    folio_kind="signal",
                )
                sheet_idx += 1

        # Relay Galvanic Isolation Ladder Folio (automatic Master Coil / Slave Contact split!)
        if buckets["relay_iso"]:
            self._compile_relay_ladder_folio(
                order=sheet_idx,
                sheet_code=f"AUTO-E-{sheet_idx:02d}",
                wires=buckets["relay_iso"],
            )
            sheet_idx += 1

        # Final Folio: Auto-Derived Terminal Strip Plans + Device BOM Summary
        self._compile_terminal_and_bom_folio(
            order=sheet_idx,
            sheet_code=f"AUTO-E-{sheet_idx:02d}",
        )
        return self.builder

    def _compile_flow_folio(
        self,
        order: int,
        sheet_code: str,
        title: str,
        subtitle: str,
        wires: list[dict[str, str]],
        folio_kind: str,
    ) -> None:
        folio = se.FolioSpec(order=order, sheet_code=sheet_code, title=title, subtitle=subtitle)

        # Collect active pins per device on this folio
        dev_pins: dict[str, list[str]] = defaultdict(list)
        for w in wires:
            for d, p in ((w["from_device"], w["from_terminal"]), (w["to_device"], w["to_terminal"])):
                if p not in dev_pins[d]:
                    dev_pins[d].append(p)

        # Group devices into ranked flow columns (left -> right)
        cols: dict[int, list[str]] = defaultdict(list)
        for d in dev_pins:
            cat = self.devices.get(d, {}).get("category", "")
            cols[_device_stage_rank(cat, d, folio_kind)].append(d)

        sorted_col_keys = sorted(cols.keys())
        n_cols = max(len(sorted_col_keys), 1)
        x_start, x_end = 210.0, 1460.0
        col_xs = (
            [840.0] if n_cols == 1
            else [x_start + i * (x_end - x_start) / (n_cols - 1) for i in range(n_cols)]
        )

        inst_for_dev: dict[str, str] = {}
        dev_pos: dict[str, tuple[float, float]] = {}

        for ci, ck in enumerate(sorted_col_keys):
            dlist = sorted(cols[ck])
            cx = round(col_xs[ci] / 10.0) * 10.0
            n_rows = len(dlist)
            y_top, y_bot = 210.0, 900.0
            ys = (
                [500.0] if n_rows == 1
                else [y_top + r * (y_bot - y_top) / (n_rows - 1) for r in range(n_rows)]
            )
            for ri, dtag in enumerate(dlist):
                cy = round(ys[ri] / 10.0) * 10.0
                dev = self.devices.get(dtag, {"category": "", "manufacturer": "", "part_number": "", "terminals": {}})
                side_pref = "east" if ci == 0 else ("west" if ci == n_cols - 1 else "auto")
                sname = f"auto_f{order}_{dtag.lower()}.elmt"
                def_el = _build_slice_symbol(
                    f"auto_f{order}_{dtag.lower()}", dtag, dev, dev_pins[dtag], folio_kind, side_pref=side_pref,
                )
                self.builder.add_symbol(sname, def_el)
                inst_id = f"F{order}_{dtag}"
                inst_for_dev[dtag] = inst_id
                dev_pos[dtag] = (cx, cy)
                folio.elements.append(se.FolioElement(
                    inst_id=inst_id, sym_name=sname, x=cx, y=cy,
                    tag=dtag, manufacturer=dev.get("manufacturer", ""), part_number=dev.get("part_number", ""),
                ))

        # Route wires orthogonally using staggered corridor channels between columns
        corridor_slot: dict[tuple[int, int], int] = defaultdict(int)
        sym_terms = {
            sname: {t.attrib["name"]: (float(t.attrib["x"]), float(t.attrib["y"]))
                    for t in def_el.findall("description/terminal")}
            for sname, def_el in self.builder.symbols.items()
        }
        inst_map = {e.inst_id: e for e in folio.elements}

        dev_col_idx: dict[str, int] = {}
        for ci, ck in enumerate(sorted_col_keys):
            for dtag in cols[ck]:
                dev_col_idx[dtag] = ci

        span_slot = 0
        for w in wires:
            e1 = inst_map[inst_for_dev[w["from_device"]]]
            e2 = inst_map[inst_for_dev[w["to_device"]]]
            t1 = sym_terms[e1.sym_name][w["from_terminal"]]
            t2 = sym_terms[e2.sym_name][w["to_terminal"]]
            p1 = (e1.x + t1[0], e1.y + t1[1])
            p2 = (e2.x + t2[0], e2.y + t2[1])
            col_gap = abs(dev_col_idx[w["from_device"]] - dev_col_idx[w["to_device"]])
            # Multi-column spanning wire -> route cleanly along top/bottom bypass lane so it NEVER crosses an intermediate symbol!
            if col_gap >= 2:
                lane_y = 95.0 + (span_slot % 4) * 18.0 if span_slot % 2 == 0 else 1015.0 - (span_slot % 4) * 18.0
                span_slot += 1
                x1_out = p1[0] + (28.0 if p2[0] > p1[0] else -28.0)
                x2_out = p2[0] + (-28.0 if p2[0] > p1[0] else 28.0)
                wps = [(x1_out, p1[1]), (x1_out, lane_y), (x2_out, lane_y), (x2_out, p2[1])]
            elif abs(p1[0] - p2[0]) < 15:
                wps = []
            elif abs(p1[1] - p2[1]) < 12:
                wps = []
            else:
                ckey = (int(round(min(p1[0], p2[0]) / 120)), int(round(max(p1[0], p2[0]) / 120)))
                slot = corridor_slot[ckey]
                corridor_slot[ckey] += 1
                mid_x = 0.5 * (p1[0] + p2[0]) + ((slot % 7) - 3) * 18.0
                y1_out = p1[1] + (22 if t1[1] > 15 else (-22 if t1[1] < -15 else 0))
                y2_out = p2[1] + (22 if t2[1] > 15 else (-22 if t2[1] < -15 else 0))
                wps = [(p1[0], y1_out), (mid_x, y1_out), (mid_x, y2_out), (p2[0], y2_out)]

            folio.wires.append(self.builder._wire(
                w["wire_number"], e1.inst_id, w["from_terminal"], e2.inst_id, w["to_terminal"],
                waypoints=wps, is_cable=w["wire_number"].startswith("C"),
            ))

        self.builder.folios.append(folio)

    def _compile_dc_bus_folio(self, order: int, sheet_code: str, wires: list[dict[str, str]]) -> None:
        """Auto-build an EPLAN zero-crossing horizontal +24V / 0V vertical-feeder distribution folio!"""
        folio = se.FolioSpec(
            order=order,
            sheet_code=sheet_code,
            title="DC 24V / 0V 配电母线与垂直馈线分配",
            subtitle="自动识别电源汇流端子排 · 顶部 +24V 母排 / 底部 0V 母排 · 垂直直下零交叉",
        )
        # Identify the primary DC terminal strip (most frequent Terminal device in dc_bus)
        term_counts: dict[str, int] = defaultdict(int)
        for w in wires:
            for d in (w["from_device"], w["to_device"]):
                if self.devices.get(d, {}).get("category") == "Terminal":
                    term_counts[d] += 1
        if not term_counts:
            self._compile_flow_folio(order, sheet_code, "DC 24V 电源分配", "直流电源回路", wires, "signal")
            return

        bus_dev = max(term_counts, key=term_counts.get)
        # Group loads connected to bus_dev: load_key -> {pos: (bus_pin, load_pin, wno), neg: ...}
        col_entries: list[dict[str, Any]] = []
        load_map: dict[str, dict[str, Any]] = {}
        leftover: list[dict[str, str]] = []

        for w in wires:
            if w["from_device"] == bus_dev:
                bpin, ldev, lpin = w["from_terminal"], w["to_device"], w["to_terminal"]
            elif w["to_device"] == bus_dev:
                bpin, ldev, lpin = w["to_terminal"], w["from_device"], w["from_terminal"]
            else:
                leftover.append(w)
                continue
            role = self.devices[bus_dev]["terminals"].get(bpin, {}).get("electrical_role", w["electrical_role"])
            side = "pos" if role == "dc_pos" else "neg"
            # If this load already has a wire on the same polarity, start a second column for it
            entry = load_map.get(ldev)
            if entry is None or side in entry:
                entry = {"load_dev": ldev}
                col_entries.append(entry)
                if side not in entry:
                    load_map[ldev] = entry
            entry[side] = (bpin, lpin, w["wire_number"])

        if leftover:
            # Fallback if complex non-bus wires exist
            self._compile_flow_folio(order, sheet_code, "DC 24V / 0V 配电母线", "直流配电回路", wires, "signal")
            return

        n_cols = len(col_entries)
        pitch = min(160, max(105, int(1240 // max(n_cols, 1))))
        x0 = 840 - ((n_cols - 1) * pitch) / 2

        # Build top +24V & bottom 0V custom comb-jumpered rails aligned EXACTLY to each column X!
        pos_pins = [(i, e["pos"][0]) for i, e in enumerate(col_entries) if "pos" in e]
        neg_pins = [(i, e["neg"][0]) for i, e in enumerate(col_entries) if "neg" in e]

        bus_meta = self.devices[bus_dev]
        for rail_id, plist, rail_y, exit_dir, col_s, txt_c in (
            (f"auto_f{order}_bus_p24", pos_pins, 220, "s", sym.S_NORM, "#92400E"),
            (f"auto_f{order}_bus_0v", neg_pins, 860, "n", sym.S_BLUE_LINE, "#1D4ED8"),
        ):
            if not plist:
                continue
            rdef, rdesc = sym._new_def(
                rail_id, width=1320, height=60, hx=660, hy=30,
                name_zh=f"{bus_dev} 母排", name_en=f"{bus_dev} Bus",
                link_type="terminal", manufacturer=bus_meta.get("manufacturer", ""),
                part_number=bus_meta.get("part_number", ""),
                prefix=bus_dev, label_pos=(-610, -20 if exit_dir == "s" else 30),
            )
            xs_local = [x0 + ci * pitch - 840 for ci, _ in plist]
            if len(xs_local) > 1:
                sym._line(rdesc, min(xs_local), 0, max(xs_local), 0, col_s)
            for ci, pname in plist:
                lx = x0 + ci * pitch - 840
                sym._circle(rdesc, lx, 0, 5, sym.S_FILL_WHITE)
                if exit_dir == "s":
                    sym._line(rdesc, lx, 5, lx, 10, col_s)
                    sym._term(rdesc, rail_id, pname, lx, 10, "s")
                    sym._text(rdesc, lx, -10, pname, size=5.5, color=txt_c, anchor="middle")
                else:
                    sym._line(rdesc, lx, -5, lx, -10, col_s)
                    sym._term(rdesc, rail_id, pname, lx, -10, "n")
                    sym._text(rdesc, lx, 17, pname, size=5.5, color=txt_c, anchor="middle")
            self.builder.add_symbol(f"{rail_id}.elmt", rdef)
            folio.elements.append(se.FolioElement(
                inst_id=rail_id, sym_name=f"{rail_id}.elmt", x=840, y=rail_y,
                tag=bus_dev, manufacturer=bus_meta.get("manufacturer", ""), part_number=bus_meta.get("part_number", ""),
            ))

        # Place each vertical load column cleanly at y=530!
        for i, entry in enumerate(col_entries):
            cx = x0 + i * pitch
            ldev = entry["load_dev"]
            dev = self.devices.get(ldev, {})
            pins_here = []
            if "pos" in entry:
                pins_here.append(entry["pos"][1])
            if "neg" in entry:
                pins_here.append(entry["neg"][1])
            sname = f"auto_f{order}_load_{i}_{ldev.lower()}.elmt"
            self.builder.add_symbol(sname, sym.make_power_load_stub(
                f"auto_f{order}_load_{i}_{ldev.lower()}", ldev, dev.get("part_number", ldev),
                pins_here, manufacturer=dev.get("manufacturer", ""), part_number=dev.get("part_number", ""),
            ))
            inst_id = f"F{order}_L{i}_{ldev}"
            folio.elements.append(se.FolioElement(
                inst_id=inst_id, sym_name=sname, x=cx, y=530,
                tag=ldev, manufacturer=dev.get("manufacturer", ""), part_number=dev.get("part_number", ""),
            ))
            if "pos" in entry:
                bpin, lpin, wno = entry["pos"]
                folio.wires.append(self.builder._wire(
                    wno, f"auto_f{order}_bus_p24", bpin, inst_id, lpin, label_pos=(cx + 42, 370),
                ))
            if "neg" in entry:
                bpin, lpin, wno = entry["neg"]
                folio.wires.append(self.builder._wire(
                    wno, f"auto_f{order}_bus_0v", bpin, inst_id, lpin, label_pos=(cx + 42, 700),
                ))

        self.builder.folios.append(folio)

    def _compile_relay_ladder_folio(self, order: int, sheet_code: str, wires: list[dict[str, str]]) -> None:
        """Auto-split every Relay into IEC Master Coil (A1/A2 + mirror table) & Slave NO Contact (11-14)."""
        folio = se.FolioSpec(
            order=order,
            sheet_code=sheet_code,
            title="继电器隔离控制回路（线圈/触点分离 IEC 梯形图）",
            subtitle="自动将所有继电器拆分为主线圈（带触点镜像交叉索引）与从常开触点",
        )
        relays = sorted({
            d for w in wires for d in (w["from_device"], w["to_device"])
            if self.devices.get(d, {}).get("category") == "Relay"
        })
        # Left half: coils; Right half: NO contacts
        n_r = len(relays)
        coil_pitch = min(115, max(80, int(620 // max(n_r, 1))))
        cont_pitch = coil_pitch
        coil_x0 = 160
        cont_x0 = 920

        relay_coil_inst: dict[str, str] = {}
        relay_cont_inst: dict[str, str] = {}
        for i, rtag in enumerate(relays):
            dev = self.devices[rtag]
            cx = coil_x0 + i * coil_pitch
            kx = cont_x0 + i * cont_pitch
            coil_col = int((cx - se.DRAW_X0) // se.COL_W) + 1
            cont_col = int((kx - se.DRAW_X0) // se.COL_W) + 1

            c_sym = f"auto_f{order}_{rtag.lower()}_coil.elmt"
            self.builder.add_symbol(c_sym, sym.make_relay_coil(
                f"auto_f{order}_{rtag.lower()}_coil", dev.get("manufacturer", ""), dev.get("part_number", ""),
                contact_xref=f"/{order}.{cont_col}",
            ))
            k_sym = f"auto_f{order}_{rtag.lower()}_no.elmt"
            self.builder.add_symbol(k_sym, sym.make_relay_no_contact(
                f"auto_f{order}_{rtag.lower()}_no", dev.get("manufacturer", ""), dev.get("part_number", ""),
                coil_xref=f"/{order}.{coil_col}",
            ))
            cid, kid = f"F{order}_{rtag}_C", f"F{order}_{rtag}_NO"
            relay_coil_inst[rtag] = cid
            relay_cont_inst[rtag] = kid
            folio.elements.append(se.FolioElement(cid, c_sym, cx, 460, rtag, dev.get("manufacturer", ""), dev.get("part_number", "")))
            folio.elements.append(se.FolioElement(kid, k_sym, kx, 460, rtag, dev.get("manufacturer", ""), dev.get("part_number", "")))

        # Place peer (non-relay) devices cleanly above & below
        peer_pins: dict[str, list[str]] = defaultdict(list)
        for w in wires:
            for d, p in ((w["from_device"], w["from_terminal"]), (w["to_device"], w["to_terminal"])):
                if d not in relays and p not in peer_pins[d]:
                    peer_pins[d].append(p)

        peer_inst: dict[str, str] = {}
        peers = sorted(peer_pins.keys())
        for i, ptag in enumerate(peers):
            dev = self.devices.get(ptag, {})
            sname = f"auto_f{order}_peer_{ptag.lower()}.elmt"
            self.builder.add_symbol(sname, sym.make_terminal_rail_slice(
                f"auto_f{order}_peer_{ptag.lower()}", ptag, [(p, p) for p in peer_pins[ptag]],
                pitch=45, jumpered=False, orientation="south" if i % 2 == 0 else "north",
                manufacturer=dev.get("manufacturer", ""), part_number=dev.get("part_number", ""),
            ))
            px = 260 + i * (1100 // max(len(peers), 1))
            py = 190 if i % 2 == 0 else 800
            iid = f"F{order}_P_{ptag}"
            peer_inst[ptag] = iid
            folio.elements.append(se.FolioElement(iid, sname, px, py, ptag, dev.get("manufacturer", ""), dev.get("part_number", "")))

        def resolve_inst(d: str, p: str) -> str:
            if d in relays:
                return relay_coil_inst[d] if p in ("A1", "A2") else relay_cont_inst[d]
            return peer_inst[d]

        for idx, w in enumerate(wires):
            i1 = resolve_inst(w["from_device"], w["from_terminal"])
            i2 = resolve_inst(w["to_device"], w["to_terminal"])
            folio.wires.append(self.builder._wire(w["wire_number"], i1, w["from_terminal"], i2, w["to_terminal"]))

        self.builder.folios.append(folio)

    def _compile_terminal_and_bom_folio(self, order: int, sheet_code: str) -> None:
        folio = se.FolioSpec(
            order=order,
            sheet_code=sheet_code,
            title="端子排接线图、器件 BOM 汇总与 IEC 线色图例",
            subtitle="由统一元件本体与接线表自动派生 · 同电位分段桥接 · 零人工抄录",
        )
        # Collect all Terminal devices dynamically
        term_strips = sorted(tag for tag, d in self.devices.items() if d.get("category") == "Terminal")
        term_map: dict[str, list[tuple[str, str, str, str, str]]] = {t: [] for t in term_strips}
        for w in self.wires:
            wno = w["wire_number"]
            sq = f"{w['wire_sq']}²" if w["wire_sq"] else "—"
            cc = se.WIRE_COLOR_CODE.get(w["color"], w["color"][:2].upper())
            for side in ("from", "to"):
                dev = w[f"{side}_device"]
                pin = w[f"{side}_terminal"]
                other = "to" if side == "from" else "from"
                target = f"{w[f'{other}_device']}.{w[f'{other}_terminal']}"
                if dev in term_map:
                    term_map[dev].append((pin, wno, sq, cc, target))

        # Render custom generic terminal + BOM page via a dedicated note
        bom_rows = [
            (tag, d.get("manufacturer", ""), d.get("part_number", ""), d.get("category", ""))
            for tag, d in sorted(self.devices.items())
        ]
        folio.notes = [se.FolioNote("text", {"x": 80, "y": 98, "text": f"项目：{self.project_title}  |  器件总数：{len(self.devices)}  |  导线总数：{len(self.wires)}", "color": "#0F172A", "size": 12.0})]

        # Draw each terminal strip + BOM table as crisp SVG zone boxes / tables via custom note injection
        y_cur = 120
        x_col = 80
        for ttag in term_strips:
            rows = term_map[ttag]
            lines = [f"{pin:12s}  {wno:5s} ({sq} {cc})  →  {tgt}" for pin, wno, sq, cc, tgt in rows]
            h = max(70, 36 + len(lines) * 24)
            if y_cur + h > 1050:
                x_col += 520
                y_cur = 120
            folio.notes.append(se.FolioNote("zone_box", {
                "x": x_col, "y": y_cur, "w": 490, "h": h,
                "title": f"{ttag} · {self.devices[ttag].get('part_number', '端子排')} ({len(rows)} 线)",
                "color": "#1E3A8A", "lines": lines,
            }))
            y_cur += h + 18

        bom_lines = [f"{tag:8s} | {mfr:18s} | {pn}" for tag, mfr, pn, _ in bom_rows]
        folio.notes.append(se.FolioNote("zone_box", {
            "x": 1090, "y": 120, "w": 500, "h": min(920, 40 + len(bom_lines) * 24),
            "title": f"整柜主要器件清单 BOM（共 {len(bom_rows)} 件）",
            "color": "#0F172A", "lines": bom_lines[:36],
        }))
        self.builder.folios.append(folio)


def run_auto_schematic(
    manifest_path: Path,
    wiring_csv: Path,
    out_qet: Path,
    svg_dir: Path,
    asset_root: Path | None = None,
) -> dict[str, Any]:
    compiler = AutoSchematicCompiler(manifest_path, wiring_csv, asset_root=asset_root)
    builder = compiler.compile()
    builder.write_qet(out_qet)
    svgs = builder.render_folios_svg(svg_dir)

    # Audit against wiring_csv (supporting flexible delimiter/header)
    import check_qet_wires as cqw
    records, conflicts = cqw.resolve_drawing(out_qet)
    qet_map, qet_errs = cqw.index_rows(records, "QET")
    csv_rows = load_wiring_csv_flexible(wiring_csv)
    csv_map, csv_errs = cqw.index_rows(
        [(r["wire_number"], r["from_device"], r["from_terminal"], r["to_device"], r["to_terminal"]) for r in csv_rows],
        "CSV",
    )
    missing = sorted(set(csv_map) - set(qet_map))
    extra = sorted(set(qet_map) - set(csv_map))
    mismatched = {k: {"qet": qet_map[k], "csv": csv_map[k]} for k in sorted(set(csv_map) & set(qet_map)) if qet_map[k] != csv_map[k]}

    # Also run ontology validate_qet_file!
    ont_res = ont.validate_qet_file(out_qet, manifest_path, wiring_csv, asset_root=asset_root)
    passed = not any((conflicts, qet_errs, csv_errs, missing, extra, mismatched)) and ont_res["passed"]
    return {
        "passed": passed,
        "netlist_parity": not any((conflicts, qet_errs, csv_errs, missing, extra, mismatched)),
        "ontology_valid": ont_res["passed"],
        "ontology_errors": ont_res["errors"],
        "folios": len(builder.folios),
        "embedded_symbols": len(builder.symbols),
        "qet_wires": len(qet_map),
        "csv_wires": len(csv_map),
        "missing": missing,
        "extra": extra,
        "mismatched": mismatched,
        "qet_path": str(out_qet),
        "svg_files": [str(p) for p in svgs],
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="Universal Data-Driven IEC 60617 Multi-Folio Schematic Compiler")
    ap.add_argument("manifest", type=Path, help="cabinet-manifest.json")
    ap.add_argument("wiring_csv", type=Path, help="wiring.csv (comma or semicolon)")
    ap.add_argument("--out-qet", type=Path, required=True)
    ap.add_argument("--svg-dir", type=Path, required=True)
    ap.add_argument("--asset-root", type=Path, default=None)
    args = ap.parse_args(argv)
    res = run_auto_schematic(args.manifest, args.wiring_csv, args.out_qet, args.svg_dir, args.asset_root)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    return 0 if res["passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
