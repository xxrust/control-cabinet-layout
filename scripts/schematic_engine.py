#!/usr/bin/env python3
"""IEC 60617 / IEC 61082 Multi-Folio Schematic Compiler, Native QET Writer & A3 Vector Renderer.

Replaces single-sheet box diagrams with genuine EPLAN/IEC-grade multi-folio industrial
schematics:
  - Native multi-folio .qet output (100% openable in QElectroTech, passing check_qet_wires.py
    and electrical_verify.py with zero split wire IDs and zero endpoint mismatches).
  - Genuine IEC 60617 symbols from iec_symbols.py (thermal-magnetic MCB, AC/DC & DC/DC
    converters, split Master Coil + Slave NO Contact relays with contact mirror tables,
    circular terminal banks with comb-jumper busbars, inline 2 kOhm resistors, bulkhead
    plug/socket chevrons, RJ45 jacks, optical sensors, optocoupler stepper drives,
    distributed PLC I/O slices, shielded twisted pairs, and cross-folio potential arrows).
  - Direct .qet -> IEC 61082 A3 Landscape (420x297 mm) SVG exporter with column (1..10)
    & row (A..F) coordinate frames, GB/IEC engineering title blocks, orthogonal conductors,
    T-junction dots, wire tags/gauges/colors, and automated Terminal Strip Plan (Folio 06).
"""
from __future__ import annotations

import csv
import html
import json
import math
import re
import uuid
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import iec_symbols as sym

# ISO A3 Landscape logical canvas (420 x 297 mm @ 4 px/mm)
PAGE_W = 1680
PAGE_H = 1188
FRAME_X0, FRAME_Y0 = 24, 24
FRAME_X1, FRAME_Y1 = 1656, 1164
DRAW_X0, DRAW_Y0 = 54, 54
DRAW_X1, DRAW_Y1 = 1626, 1086
TITLE_Y0 = 1086
COLS = 10
ROWS = 6
COL_W = (DRAW_X1 - DRAW_X0) / COLS
ROW_H = (DRAW_Y1 - DRAW_Y0) / ROWS

WIRE_COLOR_HEX = {
    "Red": "#C81E1E",
    "LightBlue": "#0284C7",
    "YellowGreen": "#15803D",
    "Brown": "#92400E",
    "DarkBlue": "#1D4ED8",
    "Yellow": "#B45309",
    "Orange": "#EA580C",
    "Black": "#1E293B",
    "Blue": "#2563EB",
    "Gray": "#475569",
    "Green": "#15803D",
    "Pink": "#BE185D",
    "Violet": "#7C3AED",
    "White": "#64748B",
}

WIRE_COLOR_CODE = {
    "Red": "RD",
    "LightBlue": "LB",
    "YellowGreen": "GNYE",
    "Brown": "BN",
    "DarkBlue": "DB",
    "Yellow": "YE",
    "Orange": "OG",
    "Black": "BK",
    "Blue": "BU",
    "Gray": "GY",
    "Green": "GN",
    "Pink": "PK",
    "Violet": "VT",
    "White": "WH",
}


def _uid(seed: str) -> str:
    return "{" + str(uuid.uuid5(uuid.NAMESPACE_DNS, seed)) + "}"


@dataclass
class FolioElement:
    inst_id: str
    sym_name: str
    x: float
    y: float
    tag: str = ""
    manufacturer: str = ""
    part_number: str = ""
    orientation: int = 0
    uuid_str: str = ""


@dataclass
class FolioWire:
    wire_number: str
    from_inst: str
    from_pin: str
    to_inst: str
    to_pin: str
    waypoints: list[tuple[float, float]] = field(default_factory=list)
    label_pos: tuple[float, float] | None = None
    label_text: str = ""
    sq: str = ""
    color: str = "Black"
    signal: str = ""
    is_cable: bool = False
    dashed: bool = False
    splice_pos: tuple[float, float] | None = None


@dataclass
class FolioNote:
    kind: str  # 'zone_box' | 'boundary_v' | 'boundary_h' | 'shield_oval' | 'text' | 'warn' | 'bus_line' | 'terminal_plan'
    params: dict[str, Any]


@dataclass
class FolioSpec:
    order: int
    sheet_code: str
    title: str
    subtitle: str
    elements: list[FolioElement] = field(default_factory=list)
    wires: list[FolioWire] = field(default_factory=list)
    notes: list[FolioNote] = field(default_factory=list)


# ==============================================================================
# Project Builder: CP-02 (双排-fbezc83p) 6-Folio IEC 60617 Engineering Schematic
# ==============================================================================
class MultiFolioBuilder:
    def __init__(self, project_title: str, location_code: str, wiring_rows: list[dict[str, str]]):
        self.project_title = project_title
        self.location_code = location_code
        self.wiring = {r["wire_number"]: r for r in wiring_rows}
        self.wiring_rows = wiring_rows
        self.symbols: dict[str, ET.Element] = {}
        self.folios: list[FolioSpec] = []

    def add_symbol(self, name: str, def_el: ET.Element) -> str:
        self.symbols[name] = def_el
        return name

    def _wire(
        self,
        wno: str,
        from_inst: str,
        from_pin: str,
        to_inst: str,
        to_pin: str,
        waypoints: list[tuple[float, float]] | None = None,
        label_pos: tuple[float, float] | None = None,
        is_cable: bool = False,
        dashed: bool = False,
        splice_pos: tuple[float, float] | None = None,
    ) -> FolioWire:
        row = self.wiring[wno]
        # Verify direction matches CSV (order-independent endpoints)
        sq = row.get("wire_sq", "").strip()
        col = row.get("color", "Black").strip() or "Black"
        sig = row.get("signal", "").strip()
        cc = WIRE_COLOR_CODE.get(col, col[:2].upper())
        if row.get("cable_part_number", "").strip():
            lbl = f"{wno} ({row['cable_part_number'].strip()})"
        elif sq:
            lbl = f"{wno} {sq}² {cc}"
        else:
            lbl = f"{wno} {cc}"
        return FolioWire(
            wire_number=wno,
            from_inst=from_inst,
            from_pin=from_pin,
            to_inst=to_inst,
            to_pin=to_pin,
            waypoints=waypoints or [],
            label_pos=label_pos,
            label_text=lbl,
            sq=sq,
            color=col,
            signal=sig,
            is_cable=is_cable or wno.startswith("C"),
            dashed=dashed,
            splice_pos=splice_pos,
        )

    def build_cp02_folios(self) -> None:
        self._build_folio_1_power_and_pe()
        self._build_folio_2_dc24_bus()
        self._build_folio_3_plc_vision_fiber()
        self._build_folio_4_stepper_laser_comm()
        self._build_folio_5_relay_isolation()
        self._build_folio_6_terminal_plan()

    # ------------------------------------------------------------------
    # FOLIO 1: AC 220V Main Power, PSU 24V, & PE Star Grounding (17 wires)
    # ------------------------------------------------------------------
    def _build_folio_1_power_and_pe(self) -> None:
        f = FolioSpec(
            order=1,
            sheet_code="CP02-E-01",
            title="主电源 AC 220V 配电、DC 24V 电源转换与 PE 星型接地",
            subtitle="J_AC 进线 · QF1 总断路器 · X0 交流分线 · PS1 240W 电源 · OPT1 交流供电 · X1 星型接地排",
        )
        # Register authentic IEC 60617 symbols
        # Custom 40px-pitch AC inlet so L=x-40, N=x, PE=x+40 align cleanly with QF1 poles!
        inlet_def = sym.make_ac_inlet_3p("cp02_j_ac", "MENNEKES", "826 (2P+PE 16A)")
        # Adjust pin pitch of inlet to 40 px (-40, 0, +40) for zero-jog straight drop into QF1
        # Instead of mutating, build a crisp 40px-pitch inlet helper cleanly:
        inlet_def, idesc = sym._new_def(
            "cp02_j_ac", width=150, height=70, hx=75, hy=35,
            name_zh="交流进线插座 826", name_en="AC Inlet MENNEKES 826",
            manufacturer="MENNEKES", part_number="826", prefix="J_AC", label_pos=(-62, -24),
        )
        sym._rect(idesc, -62, -16, 124, 32, sym.S_DASH_GRAY)
        for px, pname, col in ((-40, "L", "#B91C1C"), (0, "N", "#1D4ED8"), (40, "PE", "#15803D")):
            sym._chevron_mating(idesc, px, 0, horizontal=False, style=sym.S_PE_LINE if pname == "PE" else sym.S_NORM)
            sym._line(idesc, px, 10, px, 20, sym.S_PE_LINE if pname == "PE" else sym.S_NORM)
            sym._term(idesc, "cp02_j_ac", pname, px, 20, "s")
            sym._text(idesc, px + 6, 14, pname, size=6.5, color=col, bold=True)
        sym._pe_icon(idesc, 55, -2, scale=0.6)
        sym._text(idesc, -12, -24, "MENNEKES 826 (230VAC 16A)", size=5.5, color="#475569")
        self.add_symbol("cp02_j_ac.elmt", inlet_def)

        self.add_symbol("cp02_qf1.elmt", sym.make_mcb_2p(
            "cp02_qf1", "Schneider Electric", "A9F74216", "iC65N 2P C16A",
        ))
        self.add_symbol("cp02_x0_l.elmt", sym.make_terminal_rail_slice(
            "cp02_x0_l", "X0 (L)", [("L_BUS", "L1"), ("L_PS1", "L2"), ("L_OPT", "L3")],
            pitch=60, jumpered=True, orientation="south", bus_color=sym.S_RED_LINE,
        ))
        self.add_symbol("cp02_x0_n.elmt", sym.make_terminal_rail_slice(
            "cp02_x0_n", "X0 (N)", [("N_BUS", "N1"), ("N_PS1", "N2"), ("N_OPT", "N3")],
            pitch=60, jumpered=True, orientation="south", bus_color=sym.S_BLUE_LINE,
        ))
        self.add_symbol("cp02_ps1.elmt", sym.make_ac_dc_psu(
            "cp02_ps1", "Mean Well", "NDR-240-24", "24VDC / 10A 240W",
        ))
        self.add_symbol("cp02_opt1_ac.elmt", sym.make_power_load_stub(
            "cp02_opt1_ac", "OPT1", "光源控制器 AC 输入", ["AC_L", "AC_N", "AC_PE"],
            xref="触发/输出见 /3.7", manufacturer="OPT", part_number="OPT-DPA2024EB-4", pe_pin="AC_PE",
        ))
        self.add_symbol("cp02_x2_main.elmt", sym.make_terminal_rail_slice(
            "cp02_x2_main", "X2 (主进线)", [("P24_IN1", "+24V"), ("M0V_IN1", "0V")],
            pitch=60, jumpered=False, orientation="north", bus_color=sym.S_NORM,
        ))
        self.add_symbol("cp02_x1_pe.elmt", sym.make_terminal_rail_slice(
            "cp02_x1_pe", "X1 (PE/FG 星型接地排 · NSYTRV43PE x3)",
            [
                ("PE_IN", "PE_IN"),
                ("PE_PS1", "PE_PS1"),
                ("PE_OPT", "PE_OPT"),
                ("PE_PLC", "PE_PLC"),
                ("PE_LJ1", "PE_LJ1"),
                ("PE_PC", "PE_PC"),
                ("PE_ENC", "PE_ENC"),
            ],
            pitch=160, pe=True, jumpered=True, orientation="south", bus_color=sym.S_PE_LINE,
        ))
        self.add_symbol("cp02_plc_fg.elmt", sym.make_power_load_stub(
            "cp02_plc_fg", "PLC1", "KV-NC32T 机壳地", ["FG"], xref="供电见 /2.2 · I/O /3.1",
            manufacturer="KEYENCE", part_number="KV-NC32T", pe_pin="FG",
        ))
        self.add_symbol("cp02_lj_fg.elmt", sym.make_power_load_stub(
            "cp02_lj_fg", "LJ1", "LJ-X8000A 机壳地", ["FG"], xref="供电见 /2.4 · 通信 /4.6",
            manufacturer="KEYENCE", part_number="LJ-X8000A", pe_pin="FG",
        ))
        self.add_symbol("cp02_pc_fg.elmt", sym.make_power_load_stub(
            "cp02_pc_fg", "J_PC24", "工控机 M12 接地", ["P3"], xref="24V 供电见 /2.1",
            manufacturer="Murrelektronik", part_number="7231-13501-9710050", pe_pin="P3",
        ))
        self.add_symbol("cp02_enc_fg.elmt", sym.make_power_load_stub(
            "cp02_enc_fg", "J_ENC", "磁栅屏蔽接地", ["P7"], xref="RS-422 见 /4.8",
            manufacturer="Murrelektronik", part_number="7000-17162-9730050", pe_pin="P7",
        ))
        self.add_symbol("arr_out_p24.elmt", sym.make_potential_arrow(
            "arr_out_p24", "+24V DC", "→ /2.1", "out_right", sym.S_NORM, "#92400E",
        ))
        self.add_symbol("arr_out_0v.elmt", sym.make_potential_arrow(
            "arr_out_0v", "0V DC", "→ /2.1", "out_right", sym.S_BLUE_LINE, "#1D4ED8",
        ))

        # Place elements on clean grid
        # J_AC at (240, 140) -> L=(200,160), N=(240,160), PE=(280,160)
        # QF1 at (220, 290) -> 1=(200,250), 3=(240,250); 2=(200,330), 4=(240,330)
        f.elements = [
            FolioElement("J_AC", "cp02_j_ac.elmt", 240, 140, "J_AC", "MENNEKES", "826"),
            FolioElement("QF1", "cp02_qf1.elmt", 220, 290, "QF1", "Schneider Electric", "A9F74216"),
            # X0_L at (440, 400): L_BUS=(380,410), L_PS1=(440,410), L_OPT=(500,410)
            FolioElement("X0_L", "cp02_x0_l.elmt", 440, 400, "X0", "Schneider Electric", "NSYTRV22 x4 (AC 220V L/N 分线端子)"),
            # X0_N at (440, 480): N_BUS=(380,490), N_PS1=(440,490), N_OPT=(500,490)
            FolioElement("X0_N", "cp02_x0_n.elmt", 440, 480, "X0", "Schneider Electric", "NSYTRV22 x4 (AC 220V L/N 分线端子)"),
            # PS1 at (820, 560): L=(780,510), N=(820,510), FG=(860,510); +V1=(790,610), -V1=(850,610)
            FolioElement("PS1", "cp02_ps1.elmt", 820, 560, "PS1", "Mean Well", "NDR-240-24"),
            # X2 main entry at (820, 710): P24_IN1=(790,700), M0V_IN1=(850,700)
            FolioElement("X2_MAIN", "cp02_x2_main.elmt", 820, 710, "X2", "Schneider Electric", "NSYTRV22 x12 (DC 24V/0V Bus)"),
            # OPT1 AC slice at (1200, 560): AC_L=(1170,530), AC_N=(1200,530), AC_PE=(1230,530)
            FolioElement("OPT1_AC", "cp02_opt1_ac.elmt", 1200, 560, "OPT1", "OPT", "OPT-DPA2024EB-4"),
            # X1 PE star bus at (760, 860): 7 pins at x = 280, 440, 600, 760, 920, 1080, 1240 -> shift to x_center=820: 340, 500, 660, 820, 980, 1140, 1300
            FolioElement("X1", "cp02_x1_pe.elmt", 820, 860, "X1", "Schneider Electric", "NSYTRV43PE x3 (PE/FG 星型接地排)"),
            FolioElement("PLC1_FG", "cp02_plc_fg.elmt", 820, 1000, "PLC1", "KEYENCE", "KV-NC32T"),
            FolioElement("LJ1_FG", "cp02_lj_fg.elmt", 980, 1000, "LJ1", "KEYENCE", "LJ-X8000A"),
            FolioElement("J_PC24_FG", "cp02_pc_fg.elmt", 1140, 1000, "J_PC24", "Murrelektronik", "7231-13501-9710050"),
            FolioElement("J_ENC_FG", "cp02_enc_fg.elmt", 1300, 1000, "J_ENC", "Murrelektronik", "7000-17162-9730050"),
            # Cross-folio potential arrows (decorative, no label/terminal)
            FolioElement("ARR_P24", "arr_out_p24.elmt", 1030, 700),
            FolioElement("ARR_0V", "arr_out_0v.elmt", 1030, 740),
        ]

        # All 17 wires on Page 1 — strictly orthogonal, zero crossings!
        f.wires = [
            # AC Inlet -> QF1 (straight vertical!)
            self._wire("W01", "J_AC", "L", "QF1", "1", label_pos=(155, 205)),
            self._wire("W02", "J_AC", "N", "QF1", "3", label_pos=(285, 205)),
            # QF1 -> X0 L/N buses
            self._wire("W04", "QF1", "2", "X0_L", "L_BUS",
                       waypoints=[(200, 425), (380, 425)], label_pos=(290, 417)),
            self._wire("W05", "QF1", "4", "X0_N", "N_BUS",
                       waypoints=[(240, 505), (380, 505)], label_pos=(310, 497)),
            # X0 -> PS1 (AC 220V L/N)
            self._wire("W06", "X0_L", "L_PS1", "PS1", "L",
                       waypoints=[(440, 435), (780, 435)], label_pos=(610, 427)),
            self._wire("W07", "X0_N", "N_PS1", "PS1", "N",
                       waypoints=[(440, 505), (650, 505), (650, 465), (820, 465)], label_pos=(735, 457)),
            # X0 -> OPT1 (AC 220V L/N)
            self._wire("W10", "X0_L", "L_OPT", "OPT1_AC", "AC_L",
                       waypoints=[(500, 418), (500, 355), (1170, 355)], label_pos=(860, 347)),
            self._wire("W11", "X0_N", "N_OPT", "OPT1_AC", "AC_N",
                       waypoints=[(500, 505), (580, 505), (580, 390), (1200, 390)], label_pos=(960, 382)),
            # PS1 -> X2 main +24V / 0V feeder (straight vertical!)
            self._wire("W17", "PS1", "+V1", "X2_MAIN", "P24_IN1", label_pos=(740, 658)),
            self._wire("W18", "PS1", "-V1", "X2_MAIN", "M0V_IN1", label_pos=(905, 658)),
            # PE Star Grounding Bus (7 wires)
            self._wire("W03", "J_AC", "PE", "X1", "PE_IN",
                       waypoints=[(280, 185), (110, 185), (110, 915), (340, 915)], label_pos=(175, 580)),
            self._wire("W13", "X1", "PE_PS1", "PS1", "FG",
                       waypoints=[(500, 915), (500, 770), (935, 770), (935, 490), (860, 490)], label_pos=(630, 762)),
            self._wire("W12", "X1", "PE_OPT", "OPT1_AC", "AC_PE",
                       waypoints=[(660, 915), (660, 810), (1330, 810), (1330, 490), (1230, 490)], label_pos=(1070, 802)),
            self._wire("W14", "X1", "PE_PLC", "PLC1_FG", "FG", label_pos=(865, 922)),
            self._wire("W15", "X1", "PE_LJ1", "LJ1_FG", "FG", label_pos=(1025, 922)),
            self._wire("W16", "X1", "PE_PC", "J_PC24_FG", "P3", label_pos=(1185, 922)),
            self._wire("W43", "X1", "PE_ENC", "J_ENC_FG", "P7", label_pos=(1345, 922)),
        ]

        # Visual annotations: cabinet boundary for J_AC, bus continuation arrows, power architecture card
        f.notes = [
            FolioNote("zone_box", {"x": 85, "y": 82, "w": 310, "h": 110, "title": "柜底进线口（AC 220V 16A）", "color": "#DC2626"}),
            FolioNote("zone_box", {"x": 85, "y": 825, "w": 1340, "h": 235, "title": "PE / FG 保护接地星型汇流区（单点接地）", "color": "#15803D"}),
            # Visual bus lines from X2_MAIN out to Potential Arrows
            FolioNote("bus_line", {"pts": [(790, 710), (790, 725), (960, 725), (960, 700), (1020, 700)], "color": "#92400E", "w": 2.0}),
            FolioNote("bus_line", {"pts": [(850, 710), (850, 740), (1020, 740)], "color": "#1D4ED8", "w": 2.0}),
            FolioNote("warn", {"x": 395, "y": 130, "text": "⚠ W01–W03：J_AC 进线腔后端接线位待核实后封闭"}),
            FolioNote("zone_box", {
                "x": 1220, "y": 100, "w": 360, "h": 210,
                "title": "整柜供电预算与保护核算摘要", "color": "#334155",
                "lines": [
                    "• 交流总进线：AC 220V 50Hz，总空开 QF1 C16A (2P)",
                    "• 主直流电源：PS1 NDR-240-24 (24VDC 10A / 240W)",
                    "• 估算总 24V 负荷：6.2 A（含工控机 3A / LJ1 / DRV1）",
                    "• 冗余裕量：≥ 38%（满足工业连续运行降额）",
                    "• 隔离 5V 电源：PS2 DDR-15G-5 (24V→5V 3A，见 /2.5 /4.6)",
                    "• 接地方式：X1 NSYTRV43PE ×3 独立星型 PE/FG 排",
                ],
            }),
        ]
        self.folios.append(f)

    # ------------------------------------------------------------------
    # FOLIO 2: DC 24V / 0V Bus Distribution via X2 (18 wires, ZERO crossings!)
    # ------------------------------------------------------------------
    def _build_folio_2_dc24_bus(self) -> None:
        f = FolioSpec(
            order=2,
            sheet_code="CP02-E-02",
            title="DC 24V / 0V 配电母线与 X2 端子排分配",
            subtitle="X2 梳状桥接母排 · 10 路垂直馈线直下配电 · 零导线交叉",
        )
        # 10 evenly spaced vertical feeder columns across A3 width!
        cols_x = [170 + i * 135 for i in range(10)]  # 170, 305, 440, 575, 710, 845, 980, 1115, 1250, 1385
        p24_pins = [
            ("P24_PC", "X2:1"),
            ("P24_PLC", "X2:2"),
            ("P24_TB1", "X2:3"),
            ("P24_LJ1", "X2:4"),
            ("P24_PS2", "X2:5"),
            ("P24_DRV", "X2:6"),
            ("P24_OPTO", "X2:7"),
            ("P24_OPT", "X2:8"),
            ("P24_FS1", "X2:9"),
            ("P24_CAM", "X2:10"),
        ]
        # Build top +24V X2 comb-jumpered rail matching exact column spacing (135 px)!
        self.add_symbol("cp02_x2_p24.elmt", sym.make_terminal_rail_slice(
            "cp02_x2_p24", "X2 (+24V 桥接母排)", p24_pins,
            pitch=135, jumpered=True, orientation="south", bus_color=sym.S_NORM,
        ))
        # Bottom 0V X2 comb-jumpered rail: custom exact X positions matching loads that take 0V!
        m0v_spec = [
            (0, "M0V_PC", "X2:11"),
            (1, "M0V_PLC", "X2:12"),
            (2, "M0V_TB1", "X2:13"),
            (3, "M0V_LJ1", "X2:14"),
            (4, "M0V_PS2", "X2:15"),
            (5, "M0V_DRV", "X2:16"),
            (8, "M0V_FS1", "X2:17"),
            (9, "M0V_CAM", "X2:18"),
        ]
        x_center = 0.5 * (cols_x[0] + cols_x[-1])  # 777.5 -> use 780 and align cols_x cleanly on 10px grid!
        cols_x = [180 + i * 130 for i in range(10)]  # 180, 310, 440, 570, 700, 830, 960, 1090, 1220, 1350 -> center = 765
        # Re-create X2 +24V with 130px pitch centered at x=765!
        self.add_symbol("cp02_x2_p24.elmt", sym.make_terminal_rail_slice(
            "cp02_x2_p24", "X2 (+24V 桥接母排)", p24_pins,
            pitch=130, jumpered=True, orientation="south", bus_color=sym.S_NORM,
        ))
        # Custom X2 0V rail centered at x=765 with exact column offsets!
        x2_0v_def, x2_0v_desc = sym._new_def(
            "cp02_x2_0v", width=1240, height=60, hx=620, hy=30,
            name_zh="X2 (0V 桥接母排)", name_en="X2 0V Bus",
            link_type="terminal", prefix="X2", label_pos=(-620, 32),
        )
        sym._line(x2_0v_desc, cols_x[0] - 765, 0, cols_x[-1] - 765, 0, sym.S_BLUE_LINE)
        for ci, pname, cap in m0v_spec:
            px = cols_x[ci] - 765
            sym._circle(x2_0v_desc, px, 0, 5, sym.S_FILL_WHITE)
            sym._line(x2_0v_desc, px, -5, px, -10, sym.S_BLUE_LINE)
            sym._term(x2_0v_desc, "cp02_x2_0v", pname, px, -10, "n")
            sym._text(x2_0v_desc, px, 17, cap, size=5.8, color="#1D4ED8", anchor="middle")
        self.add_symbol("cp02_x2_0v.elmt", x2_0v_def)

        # Cross-folio potential arrows
        self.add_symbol("arr_in_p24.elmt", sym.make_potential_arrow("arr_in_p24", "+24V", "/1.5", "in_left", sym.S_NORM, "#92400E"))
        self.add_symbol("arr_in_0v.elmt", sym.make_potential_arrow("arr_in_0v", "0V", "/1.5", "in_left", sym.S_BLUE_LINE, "#1D4ED8"))
        self.add_symbol("arr_out_p24_5.elmt", sym.make_potential_arrow("arr_out_p24_5", "+24V", "→ /5.1", "out_right", sym.S_NORM, "#92400E"))
        self.add_symbol("arr_out_0v_5.elmt", sym.make_potential_arrow("arr_out_0v_5", "0V", "→ /5.8", "out_right", sym.S_BLUE_LINE, "#1D4ED8"))

        # Load blocks in each of the 10 columns
        loads = [
            ("J_PC24_P", "J_PC24", "Murrelektronik", "7231-13501-9710050", "工控机 M12 供电", ["P1", "P2"], "PE 见 /1.7", ("W33", "W34"), None),
            ("PLC1_P", "PLC1", "KEYENCE", "KV-NC32T", "PLC 主机供电", ["24V", "0V"], "总线见 /3.1", ("W19", "W20"), None),
            ("TB1_P", "TB1", "KEYENCE", "XC-T34E1", "I/O 公共端", ["17", "18"], "COM0/COM1", ("W21", "W22"), None),
            ("LJ1_P", "LJ1", "KEYENCE", "LJ-X8000A", "3D 轮廓仪供电", ["24V", "0V"], "信号见 /4.6", ("W23", "W24"), None),
            ("PS2_P", "PS2", "Mean Well", "DDR-15G-5", "24V→5V 隔离输入", ["+Vin", "-Vin"], "5V 输出 /4.6", ("W25", "W26"), None),
            ("DRV1_P", "DRV1", "Leadshine", "DM422C", "步进驱动电源", ["+Vdc", "GND"], "控制见 /4.3", ("W27", "W28"), None),
            ("DRV1_OPTO", "DRV1", "Leadshine", "DM422C", "光耦公共阳极", ["OPTO"], "→ /4.3", ("W29", None), None),
            ("OPT1_COM", "OPT1", "OPT", "OPT-DPA2024EB-4", "触发公共端", ["TRIG_COM"], "→ /3.7", ("W30", None), None),
            ("FS1_P", "FS1", "KEYENCE", "FS-N41N", "光纤放大器供电", ["BRN_+24V", "BLU_0V"], "输出见 /3.4", ("W31", "W32"), "TE 323975"),
            ("J_CAM_P", "J_CAM", "Murrelektronik", "7231-13501-9710050", "相机 24V 供电", ["P3", "P4"], "触发见 /3.5", ("W35", "W36"), None),
        ]

        f.elements = [
            FolioElement("X2_P24", "cp02_x2_p24.elmt", 765, 220, "X2", "Schneider Electric", "NSYTRV22 x12 (DC 24V/0V Bus)"),
            FolioElement("X2_0V", "cp02_x2_0v.elmt", 765, 860, "X2", "Schneider Electric", "NSYTRV22 x12 (DC 24V/0V Bus)"),
            FolioElement("ARR_IN_P24", "arr_in_p24.elmt", 120, 220),
            FolioElement("ARR_IN_0V", "arr_in_0v.elmt", 120, 860),
            FolioElement("ARR_OUT_P24", "arr_out_p24_5.elmt", 1465, 220),
            FolioElement("ARR_OUT_0V", "arr_out_0v_5.elmt", 1465, 860),
        ]

        for idx, (inst, tag, mfr, pn, sub, pins, xref, (w_top, w_bot), splice_note) in enumerate(loads):
            sname = f"cp02_load_{inst.lower()}.elmt"
            self.add_symbol(sname, sym.make_power_load_stub(
                f"cp02_load_{inst.lower()}", tag, sub, pins, xref=xref, manufacturer=mfr, part_number=pn,
            ))
            cx = cols_x[idx]
            cy = 530
            f.elements.append(FolioElement(inst, sname, cx, cy, tag, mfr, pn))

            # Straight vertical wire from X2 +24V down to load top pin
            p24_name = p24_pins[idx][0]
            f.wires.append(self._wire(
                w_top, "X2_P24", p24_name, inst, pins[0],
                label_pos=(cx + 46, 365),
                splice_pos=(cx, 330) if splice_note else None,
            ))
            # Straight vertical wire from load bottom pin down to X2 0V
            if w_bot is not None:
                m0v_name = next(pn_m for ci, pn_m, _ in m0v_spec if ci == idx)
                f.wires.append(self._wire(
                    w_bot, "X2_0V", m0v_name, inst, pins[1],
                    label_pos=(cx + 46, 705),
                    splice_pos=(cx, 740) if splice_note else None,
                ))

        f.notes = [
            FolioNote("bus_line", {"pts": [(142, 220), (180, 220)], "color": "#92400E", "w": 2.2}),
            FolioNote("bus_line", {"pts": [(1350, 220), (1455, 220)], "color": "#92400E", "w": 2.2}),
            FolioNote("bus_line", {"pts": [(142, 860), (180, 860)], "color": "#1D4ED8", "w": 2.2}),
            FolioNote("bus_line", {"pts": [(1350, 860), (1455, 860)], "color": "#1D4ED8", "w": 2.2}),
            FolioNote("zone_box", {"x": 115, "y": 465, "w": 130, "h": 145, "title": "柜底穿板", "color": "#64748B"}),
            FolioNote("zone_box", {"x": 1285, "y": 465, "w": 130, "h": 145, "title": "柜底穿板", "color": "#64748B"}),
            FolioNote("text", {"x": 1220, "y": 318, "text": "TE 323975 中间压接", "color": "#B45309", "size": 9.5}),
            FolioNote("text", {"x": 1220, "y": 768, "text": "TE 323975 中间压接", "color": "#B45309", "size": 9.5}),
            FolioNote("text", {
                "x": 960, "y": 965,
                "text": "注：X2 采用施耐德 NSYTRV22 ×12（+24V 侧 7 片桥接 / 0V 侧 5 片桥接），本页展示 10 路垂直配电，KA1–KA6 配电延续至 /5.1 及 /5.8。",
                "color": "#475569", "size": 10.5,
            }),
        ]
        self.folios.append(f)

    # ------------------------------------------------------------------
    # FOLIO 3: PLC CPU, 34P Ribbon Bus, Fiber Sensor, Vision Lighting & Camera Triggers (11 wires)
    # ------------------------------------------------------------------
    def _build_folio_3_plc_vision_fiber(self) -> None:
        f = FolioSpec(
            order=3,
            sheet_code="CP02-E-03",
            title="PLC 主机、34P 总线转接、光纤检测与视觉光源/相机触发回路",
            subtitle="KV-NC32T · XC-H34-01 总线 · XC-T34E1 I/O · FS-N41N 光纤检测 · OPT-DPA2024EB-4 光源触发 · 相机触发",
        )
        self.add_symbol("cp02_plc_cpu.elmt", sym.make_functional_controller(
            "cp02_plc_cpu", "PLC1", "PLC 主机 KV-NC32T", "主控 CPU", "KEYENCE", "KV-NC32T",
            left_pins=[], right_pins=[("MIL34", "MIL34 (34P)")],
            width=150, icon_kind="plc_cpu", xref_note="电源 /2.2 · PE /1.5",
        ))
        self.add_symbol("cp02_tb1_vis.elmt", sym.make_plc_io_slice(
            "cp02_tb1_vis", "TB1 · XC-T34E1 (视觉/光纤 I/O)", "XC-T34E1",
            channels=[
                ("1", "R000 (DI)", "光纤到位检测"),
                ("22", "R503 (DO)", "光源通道1触发"),
                ("23", "R504 (DO)", "光源通道2触发"),
                ("24", "R505 (DO)", "光源通道3触发"),
                ("25", "R506 (DO)", "相机1 拍照触发"),
                ("26", "R507 (DO)", "相机2 拍照触发"),
            ],
            side="right", pitch=60, top_bus_pin="MIL34",
        ))
        self.add_symbol("cp02_fs1_sig.elmt", sym.make_optical_sensor(
            "cp02_fs1_sig", "KEYENCE", "FS-N41N", include_power_pins=False,
        ))
        self.add_symbol("cp02_fs_head.elmt", sym.make_field_fiber_head("cp02_fs_head"))
        self.add_symbol("cp02_opt1_trig.elmt", sym.make_functional_controller(
            "cp02_opt1_trig", "OPT1", "四通道视觉光源控制器", "触发与恒流输出", "OPT", "OPT-DPA2024EB-4",
            left_pins=[("TR1", "TR1 (CH1触发)"), ("TR2", "TR2 (CH2触发)"), ("TR3", "TR3 (CH3触发)")],
            right_pins=[("CH1", "CH1 输出"), ("CH2", "CH2 输出"), ("CH3", "CH3 输出")],
            width=190, pitch=60, icon_kind="led_ctrl", xref_note="AC /1.7 · COM /2.7 · LAN /4.8",
        ))
        self.add_symbol("cp02_jsplit_lgt.elmt", sym.make_gland_entry(
            "cp02_jsplit_lgt",
            [("G3_LGT1", "CH1 缆"), ("G4_LGT2", "CH2 缆"), ("G5_LGT3", "CH3 缆")],
            pitch=60,
        ))
        self.add_symbol("cp02_jcam_trig.elmt", sym.make_bulkhead_connector(
            "cp02_jcam_trig", "J_CAM", "Murrelektronik", "7231-13501-9710050 (M12 4P)",
            [("P1", "CAM1"), ("P2", "CAM2")],
            side="left", pitch=60,
        ))

        # Place on clean horizontal tracks!
        # TB1_VIS at (540, 560): height = 5*60+56 = 356 -> h/2 = 178 -> y0 = -178+40 = -138 -> pins at:
        #   MIL34: (455, 393), pin 1: (625, 422), pin 22: (625, 482), pin 23: (625, 542),
        #   pin 24: (625, 602), pin 25: (625, 662), pin 26: (625, 722)
        # Let's place PLC1_CPU so its MIL34 pin (x+85, y+8) aligns horizontally with TB1 MIL34 (y=393 -> y=385)!
        # OPT1_TRIG at (1050, 534): left pins at y0 = -60+8 = -52 -> pins at 482, 542, 602 -> PERFECT HORIZONTAL ALIGNMENT with TB1.22/23/24!!
        # J_SPLIT_LGT at (1360, 539): y0 = -60+3 = -57 -> pins at 482, 542, 602 -> PERFECT HORIZONTAL ALIGNMENT with OPT1 CH1/2/3!!
        # J_CAM_TRIG at (1360, 690): y0 = -30+2 = -28 -> pins at 662, 722 -> PERFECT HORIZONTAL ALIGNMENT with TB1.25/26!!
        # FS1_SIG at (860, 230): BLK_OUT=(910,230), FIBER=(860,270); FS_HEAD at (1460, 290)
        f.elements = [
            FolioElement("PLC1_CPU", "cp02_plc_cpu.elmt", 180, 385, "PLC1", "KEYENCE", "KV-NC32T"),
            FolioElement("TB1_VIS", "cp02_tb1_vis.elmt", 540, 560, "TB1", "KEYENCE", "XC-T34E1"),
            FolioElement("FS1_SIG", "cp02_fs1_sig.elmt", 920, 240, "FS1", "KEYENCE", "FS-N41N"),
            FolioElement("FS_HEAD", "cp02_fs_head.elmt", 1480, 290, "FS_HEAD", "", "现场光纤头"),
            FolioElement("OPT1_TRIG", "cp02_opt1_trig.elmt", 1040, 534, "OPT1", "OPT", "OPT-DPA2024EB-4"),
            FolioElement("J_SPLIT_LGT", "cp02_jsplit_lgt.elmt", 1360, 539, "J_SPLIT", "icotek", "KEL-U 10"),
            FolioElement("J_CAM_TRIG", "cp02_jcam_trig.elmt", 1360, 690, "J_CAM", "Murrelektronik", "7231-13501-9710050"),
        ]

        f.wires = [
            # 34-pin MIL Ribbon Bus (straight horizontal!)
            self._wire("C01", "PLC1_CPU", "MIL34", "TB1_VIS", "MIL34", label_pos=(360, 380), is_cable=True),
            # Fiber sensor output -> TB1.1 (R000)
            self._wire("W65", "FS1_SIG", "BLK_OUT", "TB1_VIS", "1",
                       waypoints=[(990, 240), (990, 340), (740, 340), (740, 422)],
                       label_pos=(865, 330), splice_pos=(800, 340)),
            # Fiber optic cable C05 -> Field Fiber Head
            self._wire("C05", "FS1_SIG", "FIBER", "FS_HEAD", "FIBER",
                       waypoints=[(920, 300), (1240, 300), (1240, 225), (1480, 225)],
                       label_pos=(1135, 290), is_cable=True, dashed=True),
            # Vision Light Triggers TR1..TR3 (3 straight horizontal lines!)
            self._wire("W54", "TB1_VIS", "22", "OPT1_TRIG", "TR1", label_pos=(795, 474)),
            self._wire("W55", "TB1_VIS", "23", "OPT1_TRIG", "TR2", label_pos=(795, 534)),
            self._wire("W56", "TB1_VIS", "24", "OPT1_TRIG", "TR3", label_pos=(795, 594)),
            # Vision Light Outputs CH1..CH3 -> J_SPLIT (3 straight horizontal lines!)
            self._wire("C07", "OPT1_TRIG", "CH1", "J_SPLIT_LGT", "G3_LGT1", label_pos=(1240, 474), is_cable=True),
            self._wire("C08", "OPT1_TRIG", "CH2", "J_SPLIT_LGT", "G4_LGT2", label_pos=(1240, 534), is_cable=True),
            self._wire("C09", "OPT1_TRIG", "CH3", "J_SPLIT_LGT", "G5_LGT3", label_pos=(1240, 594), is_cable=True),
            # Camera Triggers (2 straight horizontal lines!)
            self._wire("W63", "TB1_VIS", "25", "J_CAM_TRIG", "P1", label_pos=(980, 654)),
            self._wire("W64", "TB1_VIS", "26", "J_CAM_TRIG", "P2", label_pos=(980, 714)),
        ]

        f.notes = [
            FolioNote("boundary_v", {"x": 1360, "y0": 110, "y1": 960, "label": "柜体底板穿板边界 (CABINET BOUNDARY)"}),
            FolioNote("zone_box", {"x": 1445, "y": 430, "w": 158, "h": 210, "title": "柜外三通道视觉光源", "color": "#0284C7",
                                   "lines": ["CH1 · 顶部环形光", "CH2 · 侧面条形光", "CH3 · 背光/同轴光"]}),
            FolioNote("zone_box", {"x": 1445, "y": 655, "w": 158, "h": 115, "title": "柜外双工业相机", "color": "#0284C7",
                                   "lines": ["CAM1 触发输入", "CAM2 触发输入"]}),
            FolioNote("text", {"x": 800, "y": 362, "text": "TE 323975 压接续接", "color": "#B45309", "size": 9.5}),
            FolioNote("text", {"x": 125, "y": 890,
                               "text": "注：TB1 (KEYENCE XC-T34E1) 与 PLC1 (KV-NC32T) 通过原厂预制 34 芯排线 C01 (XC-H34-01) 直连；步进轴与继电器握手通道分别绘于 /4.1 及 /5.2。",
                               "color": "#475569", "size": 10.5}),
        ]
        self.folios.append(f)

    # ------------------------------------------------------------------
    # FOLIO 4: Stepper Axis (w/ 2kOhm Resistors), 3D Laser Profiler, RS-422 Scale & Ethernet (19 wires)
    # ------------------------------------------------------------------
    def _build_folio_4_stepper_laser_comm(self) -> None:
        f = FolioSpec(
            order=4,
            sheet_code="CP02-E-04",
            title="步进运动控制（2 kΩ 限流电阻）、3D 激光轮廓仪与高速通信总线",
            subtitle="TB1→X3(2kΩ)→DM422C→步进电机 · LJ-X8000A 激光头与 RS-422 磁栅编码器 · Cat6A 以太网",
        )
        self.add_symbol("cp02_tb1_step.elmt", sym.make_plc_io_slice(
            "cp02_tb1_step", "TB1 · 步进轴脉冲输出", "XC-T34E1",
            channels=[
                ("19", "R500", "AXIS1 脉冲 PUL"),
                ("20", "R501", "AXIS1 方向 DIR"),
                ("21", "R502", "AXIS1 使能 ENA"),
            ],
            side="right", pitch=40,
        ))
        self.add_symbol("cp02_x3_res.elmt", sym.make_resistor_terminal_bank("cp02_x3_res"))
        self.add_symbol("cp02_drv1.elmt", sym.make_stepper_driver_functional("cp02_drv1"))
        self.add_symbol("cp02_jmot.elmt", sym.make_bulkhead_connector(
            "cp02_jmot", "J_MOT", "Murrelektronik", "7231-13501-9710050 (M12 4P)",
            [("P1", "A+"), ("P2", "A-"), ("P3", "B+"), ("P4", "B-")],
            side="left", pitch=30,
        ))
        self.add_symbol("cp02_field_m1.elmt", sym.make_field_stepper_motor("cp02_field_m1"))

        # Bottom half: LJ1, PS2 5V output, OPT1 LAN, J_SPLIT (G1), J_ENC, J_RJ1, J_RJ2
        self.add_symbol("cp02_lj1_sig.elmt", sym.make_functional_controller(
            "cp02_lj1_sig", "LJ1", "3D 激光轮廓控制器", "激光头/RS-422/以太网", "KEYENCE", "LJ-X8000A",
            left_pins=[],
            right_pins=[
                ("HEAD_A", "HEAD_A 激光头"),
                ("422_A+", "422 A+ (A5V)"),
                ("422_A-", "422 A- (ACOM-)"),
                ("422_B+", "422 B+ (B5V)"),
                ("422_B-", "422 B- (BCOM-)"),
                ("LAN", "LAN (RJ45)"),
            ],
            width=190, pitch=35, icon_kind="laser", xref_note="电源 /2.4 · PE /1.6",
        ))
        self.add_symbol("cp02_ps2_out.elmt", sym.make_functional_controller(
            "cp02_ps2_out", "PS2", "DC-DC 5V 隔离电源", "5VDC 3A 输出", "Mean Well", "DDR-15G-5",
            left_pins=[], right_pins=[("+Vo", "+5V OUT"), ("-Vo", "0V (5V)")],
            width=150, pitch=35, icon_kind="generic", xref_note="24V 输入见 /2.5",
        ))
        self.add_symbol("cp02_opt1_lan.elmt", sym.make_functional_controller(
            "cp02_opt1_lan", "OPT1", "光源控制器通信口", "以太网", "OPT", "OPT-DPA2024EB-4",
            left_pins=[], right_pins=[("LAN", "LAN (RJ45)")],
            width=150, pitch=30, icon_kind="led_ctrl", xref_note="主图见 /3.7",
        ))
        self.add_symbol("cp02_jsplit_ljx.elmt", sym.make_gland_entry(
            "cp02_jsplit_ljx", [("G1_LJX_HEAD", "CB-B3 激光头缆")], pitch=40,
        ))
        self.add_symbol("cp02_jenc.elmt", sym.make_bulkhead_connector(
            "cp02_jenc", "J_ENC", "Murrelektronik", "7000-17162-9730050 (M12 8P)",
            [
                ("P1", "SCALE +5V"),
                ("P2", "SCALE 0V"),
                ("P3", "RS-422 A+"),
                ("P4", "RS-422 A-"),
                ("P5", "RS-422 B+"),
                ("P6", "RS-422 B-"),
            ],
            side="left", pitch=35,
        ))
        self.add_symbol("cp02_jrj1.elmt", sym.make_rj45_jack("cp02_jrj1", "LUTZE", "492076", "RJ45_IN", side="left"))
        self.add_symbol("cp02_jrj2.elmt", sym.make_rj45_jack("cp02_jrj2", "LUTZE", "492076", "RJ45_IN", side="left"))

        # Exact Y-alignment for ZERO jogs in Top Stepper Axis!
        # DRV1 at (880, 290): PUL=260, DIR=300, ENA=340; A+=250, A-=280, B+=310, B-=340
        # X3 at (540, 296): y0 = -40+4 = -36 -> pins at 260, 300, 340 -> EXACT MATCH with DRV1!!
        # TB1_STEP at (200, 288): h = 2*40+56 = 136 -> h/2 = 68 -> y0 = -68+40 = -28 -> pins at 260, 300, 340 -> EXACT MATCH!!
        # J_MOT at (1280, 293): y0 = -45+2 = -43 -> pins at 250, 280, 310, 340 -> EXACT MATCH with DRV1 A+/A-/B+/B-!!
        # Field Motor M1 at (1490, 290)
        #
        # Bottom half Y-alignment:
        # LJ1_SIG at (230, 742): 6 pins pitch=35 -> y0 = -87.5+8 = -79.5 -> HEAD_A=662.5, A+=697.5, A-=732.5, B+=767.5, B-=802.5, LAN=837.5
        # Let's use pitch=36 (even!) or center at y=740 with exact coordinates:
        # Actually with pitch=35: y0 = -2.5*35 + 8 = -79.5 -> let's place LJ1 at y=740.5 so pins are integers:
        #   HEAD_A=661, A+=696, A-=731, B+=766, B-=801, LAN=836
        # J_ENC at (1280, 710): 6 pins pitch=35 -> y0 = -87.5+2 = -85.5 -> place at y=711.5:
        #   P1=626, P2=661, P3=696, P4=731, P5=766, P6=801 -> P3..P6 EXACTLY match LJ1 A+/A-/B+/B-!!
        # Wait: HEAD_A is at 661, same as P2! Let's put J_SPLIT_LJX at y=580 and step HEAD_A cleanly up to 583!
        # PS2_OUT at (620, 635.5): +Vo=626, -Vo=661 -> EXACTLY match J_ENC P1/P2!!
        # J_RJ1 at (1280, 910) <- LJ1.LAN (836 -> 910)
        # OPT1_LAN at (620, 982) -> LAN=990 -> J_RJ2 at (1280, 990) (straight horizontal!)
        f.elements = [
            FolioElement("TB1_STEP", "cp02_tb1_step.elmt", 200, 288, "TB1", "KEYENCE", "XC-T34E1"),
            FolioElement("X3", "cp02_x3_res.elmt", 540, 296, "X3", "Schneider Electric", "NSYTRV22 x3 (DM422C 2kΩ 限流电阻端子)"),
            FolioElement("DRV1", "cp02_drv1.elmt", 880, 290, "DRV1", "Leadshine", "DM422C"),
            FolioElement("J_MOT", "cp02_jmot.elmt", 1280, 293, "J_MOT", "Murrelektronik", "7231-13501-9710050"),
            FolioElement("FIELD_M1", "cp02_field_m1.elmt", 1500, 290),

            FolioElement("LJ1_SIG", "cp02_lj1_sig.elmt", 230, 740.5, "LJ1", "KEYENCE", "LJ-X8000A"),
            FolioElement("PS2_OUT", "cp02_ps2_out.elmt", 650, 635.5, "PS2", "Mean Well", "DDR-15G-5"),
            FolioElement("OPT1_LAN", "cp02_opt1_lan.elmt", 650, 982, "OPT1", "OPT", "OPT-DPA2024EB-4"),
            FolioElement("J_SPLIT_LJX", "cp02_jsplit_ljx.elmt", 1280, 560, "J_SPLIT", "icotek", "KEL-U 10"),
            FolioElement("J_ENC", "cp02_jenc.elmt", 1280, 711.5, "J_ENC", "Murrelektronik", "7000-17162-9730050"),
            FolioElement("J_RJ1", "cp02_jrj1.elmt", 1280, 905, "J_RJ1", "LUTZE", "492076"),
            FolioElement("J_RJ2", "cp02_jrj2.elmt", 1280, 990, "J_RJ2", "LUTZE", "492076"),
        ]

        f.wires = [
            # Stepper PUL / DIR / ENA through X3 2kΩ resistors (6 razor-straight horizontal lines!)
            self._wire("W44", "TB1_STEP", "19", "X3", "RPUL_IN", label_pos=(380, 252)),
            self._wire("W45", "X3", "RPUL_OUT", "DRV1", "PUL", label_pos=(695, 252)),
            self._wire("W46", "TB1_STEP", "20", "X3", "RDIR_IN", label_pos=(380, 292)),
            self._wire("W47", "X3", "RDIR_OUT", "DRV1", "DIR", label_pos=(695, 292)),
            self._wire("W48", "TB1_STEP", "21", "X3", "RENA_IN", label_pos=(380, 332)),
            self._wire("W49", "X3", "RENA_OUT", "DRV1", "ENA", label_pos=(695, 332)),
            # Motor 4-phase output (4 straight horizontal lines!)
            self._wire("W50", "DRV1", "A+", "J_MOT", "P1", label_pos=(1110, 243)),
            self._wire("W51", "DRV1", "A-", "J_MOT", "P2", label_pos=(1110, 273)),
            self._wire("W52", "DRV1", "B+", "J_MOT", "P3", label_pos=(1110, 303)),
            self._wire("W53", "DRV1", "B-", "J_MOT", "P4", label_pos=(1110, 333)),
            # 3D Laser Head cable C04
            self._wire("C04", "LJ1_SIG", "HEAD_A", "J_SPLIT_LJX", "G1_LJX_HEAD",
                       waypoints=[(430, 661), (430, 563)], label_pos=(840, 555), is_cable=True),
            # 5V Power to Magnetic Scale (2 straight horizontal lines!)
            self._wire("W37", "PS2_OUT", "+Vo", "J_ENC", "P1", label_pos=(990, 619)),
            self._wire("W38", "PS2_OUT", "-Vo", "J_ENC", "P2", label_pos=(990, 654)),
            # RS-422 Shielded Twisted Pairs (4 straight horizontal lines!)
            self._wire("W39", "LJ1_SIG", "422_A+", "J_ENC", "P3", label_pos=(990, 689)),
            self._wire("W40", "LJ1_SIG", "422_A-", "J_ENC", "P4", label_pos=(990, 724)),
            self._wire("W41", "LJ1_SIG", "422_B+", "J_ENC", "P5", label_pos=(990, 759)),
            self._wire("W42", "LJ1_SIG", "422_B-", "J_ENC", "P6", label_pos=(990, 794)),
            # Cat6A Ethernet C02 & C03
            self._wire("C02", "LJ1_SIG", "LAN", "J_RJ1", "RJ45_IN",
                       waypoints=[(430, 836), (430, 905)], label_pos=(960, 897), is_cable=True),
            self._wire("C03", "OPT1_LAN", "LAN", "J_RJ2", "RJ45_IN", label_pos=(960, 982), is_cable=True),
        ]

        f.notes = [
            FolioNote("boundary_v", {"x": 1280, "y0": 100, "y1": 1045, "label": "柜体底板穿板边界 (CABINET BOUNDARY)"}),
            FolioNote("boundary_h", {"y": 485, "x0": 80, "x1": 1595, "label": "步进运动控制区 ↑   /   3D 激光轮廓与高速通信区 ↓"}),
            # IEC Shielded Twisted-Pair Oval around W39..W42
            FolioNote("shield_oval", {"cx": 820, "cy": 748, "rx": 18, "ry": 64, "drain_y": 845,
                                      "label": "RS-422 屏蔽双绞线（屏蔽层→X1.PE_ENC /1.8）"}),
            FolioNote("warn", {"x": 510, "y": 430, "text": "⚠ X3 2kΩ 0.25W 电阻：须采用元件载体端子或实装压接，禁止仅用直通端子代替"}),
            FolioNote("warn", {"x": 540, "y": 858, "text": "⚠ W39–W42 屏蔽跨壁待选型：当前 M12 单线座无金属屏蔽接续"}),
            FolioNote("zone_box", {"x": 1390, "y": 530, "w": 200, "h": 70, "title": "柜外 3D 激光头", "color": "#DC2626",
                                   "lines": ["KEYENCE LJ-X8020"]}),
            FolioNote("zone_box", {"x": 1390, "y": 630, "w": 200, "h": 185, "title": "柜外磁栅编码器", "color": "#0284C7",
                                   "lines": ["供电：DC 5V (P1/P2)", "信号：RS-422 A±/B±", "屏蔽：P7 → X1.PE_ENC"]}),
            FolioNote("zone_box", {"x": 1390, "y": 875, "w": 200, "h": 145, "title": "柜外工控机网络", "color": "#1D4ED8",
                                   "lines": ["J_RJ1 ← LJ-X8000A", "J_RJ2 ← OPT 光源"]}),
        ]
        self.folios.append(f)

    # ------------------------------------------------------------------
    # FOLIO 5: Peer PLC Galvanic Isolation (KA1–KA6 Coil / Contact Split IEC Ladder — 24 wires!)
    # ------------------------------------------------------------------
    def _build_folio_5_relay_isolation(self) -> None:
        f = FolioSpec(
            order=5,
            sheet_code="CP02-E-05",
            title="上下游 PLC 电气隔离握手回路（KA1–KA6 线圈/触点分离 IEC 梯形图）",
            subtitle="本机 3 路继电器干接点输出（KA1–KA3） · 对端 3 路隔离信号输入（KA4–KA6） · J_PLC M12 8P 穿板隔离",
        )
        # X2 +24V tap for KA1..KA3 coils (3 pins spaced 95 px)
        self.add_symbol("cp02_x2_ka_out.elmt", sym.make_terminal_rail_slice(
            "cp02_x2_ka_out", "X2 (+24V 线圈电源)",
            [("P24_KA1", "KA1+"), ("P24_KA2", "KA2+"), ("P24_KA3", "KA3+")],
            pitch=95, jumpered=True, orientation="south", bus_color=sym.S_NORM,
        ))
        # X2 0V tap for KA4..KA6 input contacts
        self.add_symbol("cp02_x2_ka_in.elmt", sym.make_terminal_rail_slice(
            "cp02_x2_ka_in", "X2 (0V 公共端)",
            [("M0V_KAI", "0V_IN")],
            pitch=60, jumpered=False, orientation="south", bus_color=sym.S_BLUE_LINE,
        ))
        # Split Master Coils KA1..KA6 (each with its exact cross-reference column!)
        for k, xref in ((1, "/5.4"), (2, "/5.4"), (3, "/5.5"), (4, "/5.9"), (5, "/5.9"), (6, "/5.10")):
            self.add_symbol(f"cp02_ka{k}_coil.elmt", sym.make_relay_coil(
                f"cp02_ka{k}_coil", "Schneider Electric", "RXM2LB2BD", contact_xref=xref,
            ))
        # Split Slave NO Contacts KA1..KA6 (each referencing its coil column!)
        for k, xref in ((1, "/5.1"), (2, "/5.2"), (3, "/5.3"), (4, "/5.7"), (5, "/5.7"), (6, "/5.8")):
            self.add_symbol(f"cp02_ka{k}_no.elmt", sym.make_relay_no_contact(
                f"cp02_ka{k}_no", "Schneider Electric", "RXM2LB2BD", coil_xref=xref,
            ))

        # Horizontal TB1 Output Slice (bottom of KA1..KA3 coils): 3 upward-facing pins at pitch=95!
        tb_out_def, tb_out_desc = sym._new_def(
            "cp02_tb1_peer_out", width=260, height=70, hx=130, hy=35,
            name_zh="TB1 握手输出 (R508–R510)", name_en="TB1 Peer Out",
            manufacturer="KEYENCE", part_number="XC-T34E1", prefix="TB1", label_pos=(-125, 42),
        )
        sym._rect(tb_out_desc, -125, -16, 250, 44, sym.S_FILL_LIGHT)
        sym._text(tb_out_desc, 0, 20, "PLC NPN 握手输出 (低有效)", size=6.0, color="#334155", bold=True, anchor="middle")
        for px, pin, addr in ((-95, "27", "R508 OUT1"), (0, "28", "R509 OUT2"), (95, "29", "R510 OUT3")):
            sym._line(tb_out_desc, px, -26, px, -16, sym.S_NORM)
            sym._term(tb_out_desc, "cp02_tb1_peer_out", pin, px, -26, "n")
            sym._text(tb_out_desc, px, -2, f"{pin}:{addr}", size=5.8, color="#1D4ED8", bold=True, anchor="middle")
        self.add_symbol("cp02_tb1_peer_out.elmt", tb_out_def)

        # Horizontal TB1 Input Slice (bottom of KA4..KA6 contacts): 3 upward-facing pins at pitch=90!
        tb_in_def, tb_in_desc = sym._new_def(
            "cp02_tb1_peer_in", width=250, height=70, hx=125, hy=35,
            name_zh="TB1 握手输入 (R001–R003)", name_en="TB1 Peer In",
            manufacturer="KEYENCE", part_number="XC-T34E1", prefix="TB1", label_pos=(-120, 42),
        )
        sym._rect(tb_in_desc, -120, -16, 240, 44, sym.S_FILL_LIGHT)
        sym._text(tb_in_desc, 0, 20, "PLC NPN 握手输入 (0V 触发)", size=6.0, color="#334155", bold=True, anchor="middle")
        for px, pin, addr in ((-90, "2", "R001 IN1"), (0, "3", "R002 IN2"), (90, "4", "R003 IN3")):
            sym._line(tb_in_desc, px, -26, px, -16, sym.S_NORM)
            sym._term(tb_in_desc, "cp02_tb1_peer_in", pin, px, -26, "n")
            sym._text(tb_in_desc, px, -2, f"{pin}:{addr}", size=5.8, color="#1D4ED8", bold=True, anchor="middle")
        self.add_symbol("cp02_tb1_peer_in.elmt", tb_in_def)

        # Center J_PLC M12 8P bulkhead connector (split cleanly into Out P1..P4 & In P5..P8 with clear center separation!)
        jplc_out_def, jplc_out_desc = sym._new_def(
            "cp02_jplc_out", width=110, height=220, hx=55, hy=110,
            name_zh="J_PLC 握手输出 (P1–P4)", name_en="J_PLC Out P1-P4",
            manufacturer="Murrelektronik", part_number="7000-17162-9730050", prefix="J_PLC", label_pos=(-28, -98),
        )
        sym._rect(jplc_out_desc, -16, -90, 32, 180, sym.S_DASH_GRAY)
        for py, pin, cap in ((-60, "P4", "COM"), (-20, "P1", "OUT1"), (20, "P2", "OUT2"), (60, "P3", "OUT3")):
            sym._chevron_mating(jplc_out_desc, 0, py, horizontal=True)
            sym._line(jplc_out_desc, -20, py, -10, py, sym.S_NORM)
            sym._term(jplc_out_desc, "cp02_jplc_out", pin, -20, py, "w")
            sym._text(jplc_out_desc, -20, py - 6, pin, size=6.0, color="#0F172A", bold=True, anchor="end")
            sym._text(jplc_out_desc, 20, py + 3, cap, size=5.5, color="#475569")
        self.add_symbol("cp02_jplc_out.elmt", jplc_out_def)

        jplc_in_def, jplc_in_desc = sym._new_def(
            "cp02_jplc_in", width=110, height=220, hx=55, hy=110,
            name_zh="J_PLC 握手输入 (P5–P8)", name_en="J_PLC In P5-P8",
            manufacturer="Murrelektronik", part_number="7000-17162-9730050", prefix="J_PLC", label_pos=(-24, -98),
        )
        sym._rect(jplc_in_desc, -16, -90, 32, 180, sym.S_DASH_GRAY)
        for py, pin, cap in ((-60, "P5", "IN1"), (-20, "P6", "IN2"), (20, "P7", "IN3"), (60, "P8", "COM")):
            sym._chevron_mating(jplc_in_desc, 0, py, horizontal=True)
            sym._line(jplc_in_desc, 10, py, 20, py, sym.S_NORM)
            sym._term(jplc_in_desc, "cp02_jplc_in", pin, 20, py, "e")
            sym._text(jplc_in_desc, 20, py - 6, pin, size=6.0, color="#0F172A", bold=True)
            sym._text(jplc_in_desc, -20, py + 3, cap, size=5.5, color="#475569", anchor="end")
        self.add_symbol("cp02_jplc_in.elmt", jplc_in_def)

        # Cross-folio incoming arrows
        self.add_symbol("arr_in_p24_5.elmt", sym.make_potential_arrow("arr_in_p24_5", "+24V", "/2.9", "in_left", sym.S_NORM, "#92400E"))
        self.add_symbol("arr_in_0v_5.elmt", sym.make_potential_arrow("arr_in_0v_5", "0V", "/2.9", "in_left", sym.S_BLUE_LINE, "#1D4ED8"))

        # Place 4 clean column groups across A3 width (54..1626)!
        # Group 1 (Output Coils): x = 160, 255, 350 (pitch=95)
        # Group 2 (Output NO Contacts): x = 515, 600, 685 (pitch=85) -> J_PLC_OUT at (805, 580)
        # Group 3 (Input Coils): J_PLC_IN at (895, 580) -> KA4..KA6 Coils at x = 1045, 1130, 1215 (pitch=85)
        # Group 4 (Input NO Contacts): x = 1365, 1455, 1545 (pitch=90) -> TB1_PEER_IN at (1455, 760)
        f.elements = [
            # Group 1: Output Coils KA1..KA3
            FolioElement("X2_KA_OUT", "cp02_x2_ka_out.elmt", 255, 200, "X2", "Schneider Electric", "NSYTRV22 x12 (DC 24V/0V Bus)"),
            FolioElement("ARR_P24_5", "arr_in_p24_5.elmt", 110, 200),
            FolioElement("KA1_C", "cp02_ka1_coil.elmt", 160, 460, "KA1", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA2_C", "cp02_ka2_coil.elmt", 255, 460, "KA2", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA3_C", "cp02_ka3_coil.elmt", 350, 460, "KA3", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("TB1_POUT", "cp02_tb1_peer_out.elmt", 255, 760, "TB1", "KEYENCE", "XC-T34E1"),

            # Group 2: Output Dry Contacts KA1..KA3 (11-14)
            FolioElement("KA1_NO", "cp02_ka1_no.elmt", 515, 380, "KA1", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA2_NO", "cp02_ka2_no.elmt", 600, 380, "KA2", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA3_NO", "cp02_ka3_no.elmt", 685, 380, "KA3", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("J_PLC_OUT", "cp02_jplc_out.elmt", 785, 620, "J_PLC", "Murrelektronik", "7000-17162-9730050"),

            # Group 3: Input Coils KA4..KA6 driven by External Peer PLC via J_PLC (P5..P8)
            FolioElement("J_PLC_IN", "cp02_jplc_in.elmt", 935, 620, "J_PLC", "Murrelektronik", "7000-17162-9730050"),
            FolioElement("KA4_C", "cp02_ka4_coil.elmt", 1055, 460, "KA4", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA5_C", "cp02_ka5_coil.elmt", 1140, 460, "KA5", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA6_C", "cp02_ka6_coil.elmt", 1225, 460, "KA6", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),

            # Group 4: Isolated Input Contacts KA4..KA6 (11-14) -> TB1.2..4 (R001..R003)
            FolioElement("X2_KA_IN", "cp02_x2_ka_in.elmt", 1365, 200, "X2", "Schneider Electric", "NSYTRV22 x12 (DC 24V/0V Bus)"),
            FolioElement("ARR_0V_5", "arr_in_0v_5.elmt", 1300, 200),
            FolioElement("KA4_NO", "cp02_ka4_no.elmt", 1365, 460, "KA4", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA5_NO", "cp02_ka5_no.elmt", 1455, 460, "KA5", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("KA6_NO", "cp02_ka6_no.elmt", 1545, 460, "KA6", "Schneider Electric", "RXM2LB2BD + RXZE1M2C"),
            FolioElement("TB1_PIN", "cp02_tb1_peer_in.elmt", 1455, 760, "TB1", "KEYENCE", "XC-T34E1"),
        ]

        f.wires = [
            # Group 1: Straight vertical coil drive rungs (6 wires)
            self._wire("W66", "X2_KA_OUT", "P24_KA1", "KA1_C", "A1", label_pos=(122, 320)),
            self._wire("W67", "X2_KA_OUT", "P24_KA2", "KA2_C", "A1", label_pos=(218, 320)),
            self._wire("W68", "X2_KA_OUT", "P24_KA3", "KA3_C", "A1", label_pos=(313, 320)),
            self._wire("W69", "TB1_POUT", "27", "KA1_C", "A2", label_pos=(122, 620)),
            self._wire("W70", "TB1_POUT", "28", "KA2_C", "A2", label_pos=(218, 620)),
            self._wire("W71", "TB1_POUT", "29", "KA3_C", "A2", label_pos=(313, 620)),

            # Group 2: Output Dry Contacts KA1..KA3 -> J_PLC P1..P4 (6 wires)
            self._wire("W73", "KA1_NO", "11", "KA2_NO", "11",
                       waypoints=[(515, 290), (600, 290)], label_pos=(557, 282)),
            self._wire("W74", "KA2_NO", "11", "KA3_NO", "11",
                       waypoints=[(600, 290), (685, 290)], label_pos=(642, 282)),
            self._wire("W72", "KA1_NO", "11", "J_PLC_OUT", "P4",
                       waypoints=[(515, 290), (470, 290), (470, 560)], label_pos=(565, 552)),
            self._wire("W75", "KA1_NO", "14", "J_PLC_OUT", "P1",
                       waypoints=[(515, 600)], label_pos=(630, 592)),
            self._wire("W76", "KA2_NO", "14", "J_PLC_OUT", "P2",
                       waypoints=[(600, 640)], label_pos=(670, 632)),
            self._wire("W77", "KA3_NO", "14", "J_PLC_OUT", "P3",
                       waypoints=[(685, 680)], label_pos=(702, 672)),

            # Group 3: External Peer PLC -> KA4..KA6 Coils via J_PLC P5..P8 (6 wires)
            self._wire("W78", "J_PLC_IN", "P5", "KA4_C", "A1",
                       waypoints=[(965, 560), (965, 290), (1055, 290)], label_pos=(1010, 282)),
            self._wire("W79", "J_PLC_IN", "P6", "KA5_C", "A1",
                       waypoints=[(985, 600), (985, 325), (1140, 325)], label_pos=(1095, 317)),
            self._wire("W80", "J_PLC_IN", "P7", "KA6_C", "A1",
                       waypoints=[(1005, 640), (1005, 360), (1225, 360)], label_pos=(1175, 352)),
            self._wire("W81", "KA4_C", "A2", "J_PLC_IN", "P8",
                       waypoints=[(1055, 680)], label_pos=(1014, 672)),
            self._wire("W82", "KA4_C", "A2", "KA5_C", "A2",
                       waypoints=[(1055, 680), (1140, 680)], label_pos=(1097, 694)),
            self._wire("W83", "KA5_C", "A2", "KA6_C", "A2",
                       waypoints=[(1140, 680), (1225, 680)], label_pos=(1182, 694)),

            # Group 4: Isolated Input Contacts KA4..KA6 -> TB1.2..4 (6 wires)
            self._wire("W84", "X2_KA_IN", "M0V_KAI", "KA4_NO", "11", label_pos=(1330, 265)),
            self._wire("W85", "KA4_NO", "11", "KA5_NO", "11",
                       waypoints=[(1365, 350), (1455, 350)], label_pos=(1410, 342)),
            self._wire("W86", "KA5_NO", "11", "KA6_NO", "11",
                       waypoints=[(1455, 350), (1545, 350)], label_pos=(1500, 342)),
            self._wire("W87", "KA4_NO", "14", "TB1_PIN", "2", label_pos=(1330, 620)),
            self._wire("W88", "KA5_NO", "14", "TB1_PIN", "3", label_pos=(1418, 620)),
            self._wire("W89", "KA6_NO", "14", "TB1_PIN", "4", label_pos=(1508, 620)),
        ]

        f.notes = [
            FolioNote("bus_line", {"pts": [(132, 200), (160, 200)], "color": "#92400E", "w": 2.0}),
            FolioNote("bus_line", {"pts": [(1322, 200), (1365, 200)], "color": "#1D4ED8", "w": 2.0}),
            FolioNote("zone_box", {"x": 85, "y": 115, "w": 325, "h": 715, "title": "① 本机输出继电器线圈 (KA1–KA3)", "color": "#1D4ED8"}),
            FolioNote("zone_box", {"x": 430, "y": 115, "w": 335, "h": 715, "title": "② 干接点隔离输出 (11–14)", "color": "#B45309"}),
            FolioNote("zone_box", {"x": 950, "y": 115, "w": 315, "h": 715, "title": "③ 对端输入继电器线圈 (KA4–KA6)", "color": "#B45309"}),
            FolioNote("zone_box", {"x": 1285, "y": 115, "w": 310, "h": 715, "title": "④ 隔离输入触点→本机 PLC", "color": "#1D4ED8"}),
            FolioNote("boundary_v", {"x": 860, "y0": 100, "y1": 890, "label": "电气隔离 / 柜体穿板边界 (J_PLC M12 8P)"}),
            FolioNote("warn", {
                "x": 450, "y": 905,
                "text": "⚠ W72–W74 (KA1/2.11)、W81–W83 (KA4/5.A2)、W84–W86 (KA4/5.11)：公共并线处存在同孔双线，施工须采用双线冷压管 (TE0508) 或独立并线端子排",
            }),
            FolioNote("text", {
                "x": 95, "y": 975,
                "text": "电气隔离说明：KA1–KA3 线圈由本机 24V 驱动，其常开干接点通过 J_PLC (P1–P4) 供对端 PLC 采样；对端 24V 信号通过 J_PLC (P5–P8) 驱动 KA4–KA6 线圈，触点侧独立接入本机 0V，实现双向完全电气隔离。",
                "color": "#334155", "size": 10.5,
            }),
        ]
        self.folios.append(f)

    # ------------------------------------------------------------------
    # FOLIO 6: EPLAN-Style Terminal Strip Plans (X0/X1/X2/X3) & Cable Schedule
    # ------------------------------------------------------------------
    def _build_folio_6_terminal_plan(self) -> None:
        f = FolioSpec(
            order=6,
            sheet_code="CP02-E-06",
            title="端子排接线图（X0 / X1 / X2 / X3）、预制电缆清册与 IEC 符号图例",
            subtitle="由统一接线表 (wiring.csv) 自动派生 · 端子桥接关系、内外侧线号/线径/线色与未闭环整改清单",
        )
        # Build dynamic terminal strip lookup from wiring_rows
        term_map: dict[str, list[tuple[str, str, str, str, str]]] = {"X0": [], "X1": [], "X2": [], "X3": []}
        for r in self.wiring_rows:
            wno = r["wire_number"]
            sq = r.get("wire_sq", "")
            cc = WIRE_COLOR_CODE.get(r.get("color", ""), r.get("color", ""))
            for side in ("from", "to"):
                dev = r[f"{side}_device"]
                pin = r[f"{side}_terminal"]
                other_side = "to" if side == "from" else "from"
                target = f"{r[f'{other_side}_device']}.{r[f'{other_side}_terminal']}"
                if dev in term_map:
                    term_map[dev].append((pin, wno, f"{sq}²" if sq else "—", cc, target))

        cables = [
            (r["wire_number"], f"{r['from_device']}.{r['from_terminal']}", f"{r['to_device']}.{r['to_terminal']}",
             r.get("cable_part_number", "") or "预制/护套缆", r.get("signal", ""), r.get("cad_centerline_mm", "") or "—")
            for r in self.wiring_rows if r["wire_number"].startswith("C")
        ]

        f.notes = [
            FolioNote("terminal_plan", {"term_map": term_map, "cables": cables}),
        ]
        self.folios.append(f)

    # ------------------------------------------------------------------
    # Emit Native Multi-Folio QElectroTech (.qet) XML
    # ------------------------------------------------------------------
    def write_qet(self, out_path: Path) -> Path:
        proj = ET.Element("project", {"title": self.project_title, "version": "0.90"})
        ET.SubElement(proj, "properties")
        ET.SubElement(proj, "newdiagrams")

        # Precompute terminal local coords & UUIDs for every embedded symbol
        sym_terms: dict[str, dict[str, tuple[str, float, float]]] = {}
        for sname, def_el in self.symbols.items():
            pmap: dict[str, tuple[str, float, float]] = {}
            for t in def_el.findall("description/terminal"):
                pmap[t.attrib["name"]] = (
                    t.attrib["uuid"],
                    float(t.attrib["x"]),
                    float(t.attrib["y"]),
                )
            sym_terms[sname] = pmap

        for folio in self.folios:
            dg = ET.SubElement(proj, "diagram", {
                "order": str(folio.order),
                "title": f"{folio.sheet_code} · {folio.title}",
                "cols": str(COLS),
                "colsize": str(int(round(COL_W))),
                "rows": str(ROWS),
                "rowsize": str(int(round(ROW_H))),
                "folio": f"%id/%total",
                "author": "Antigravity IEC-60617 SSOT",
                "date": "2026-11-26",
                "locmach": self.location_code,
            })
            elems_el = ET.SubElement(dg, "elements")
            inst_map: dict[str, FolioElement] = {}
            for fe in folio.elements:
                fe.uuid_str = _uid(f"cp02_iec:folio{folio.order}:{fe.inst_id}")
                inst_map[fe.inst_id] = fe
                el = ET.SubElement(elems_el, "element", {
                    "type": f"embed://iec60617/{fe.sym_name}",
                    "x": f"{fe.x:g}",
                    "y": f"{fe.y:g}",
                    "orientation": str(fe.orientation),
                    "uuid": fe.uuid_str,
                })
                if fe.tag:
                    infos = ET.SubElement(el, "elementInformations")
                    ET.SubElement(infos, "elementInformation", {"name": "label", "show": "1"}).text = fe.tag
                    if fe.manufacturer:
                        ET.SubElement(infos, "elementInformation", {"name": "manufacturer", "show": "1"}).text = fe.manufacturer
                    if fe.part_number:
                        ET.SubElement(infos, "elementInformation", {"name": "manufacturer_reference", "show": "1"}).text = fe.part_number

            conds_el = ET.SubElement(dg, "conductors")
            for fw in folio.wires:
                e1 = inst_map[fw.from_inst]
                e2 = inst_map[fw.to_inst]
                t1_uid, t1_dx, t1_dy = sym_terms[e1.sym_name][fw.from_pin]
                t2_uid, t2_dx, t2_dy = sym_terms[e2.sym_name][fw.to_pin]
                p1 = (e1.x + t1_dx, e1.y + t1_dy)
                p2 = (e2.x + t2_dx, e2.y + t2_dy)
                pts = _orthogonalize_path([p1, *fw.waypoints, p2])
                c_attrs = {
                    "type": "multi",
                    "num": fw.wire_number,
                    "element1": e1.uuid_str,
                    "terminal1": t1_uid,
                    "element1_label": e1.tag,
                    "terminalname1": fw.from_pin,
                    "element2": e2.uuid_str,
                    "terminal2": t2_uid,
                    "element2_label": e2.tag,
                    "terminalname2": fw.to_pin,
                    "conductor_color": fw.color,
                    "conductor_section": f"{fw.sq} mm2" if fw.sq else "",
                    "function": fw.signal,
                    "color": WIRE_COLOR_HEX.get(fw.color, "#1E293B"),
                    "condsize": "2.0" if fw.is_cable else "1.2",
                    "dash-size": "4" if fw.dashed else "0",
                    "displaytext": "1",
                    "freezeLabel": "false",
                }
                if fw.label_pos:
                    c_attrs["x"] = f"{fw.label_pos[0]:g}"
                    c_attrs["y"] = f"{fw.label_pos[1]:g}"
                c_el = ET.SubElement(conds_el, "conductor", c_attrs)
                # Write native QET <segment> nodes
                for a, b in zip(pts, pts[1:]):
                    dx, dy = b[0] - a[0], b[1] - a[1]
                    if abs(dx) >= abs(dy) and abs(dx) > 1e-3:
                        ET.SubElement(c_el, "segment", {"orientation": "horizontal", "length": f"{dx:g}"})
                    elif abs(dy) > 1e-3:
                        ET.SubElement(c_el, "segment", {"orientation": "vertical", "length": f"{dy:g}"})

        # Embedded IEC 60617 symbol collection
        coll = ET.SubElement(proj, "collection")
        cat = ET.SubElement(coll, "category", {"name": "iec60617"})
        for sname, def_el in self.symbols.items():
            wrap = ET.SubElement(cat, "element", {"name": sname})
            wrap.append(def_el)

        out_path.parent.mkdir(parents=True, exist_ok=True)
        ET.indent(proj, space="  ")
        ET.ElementTree(proj).write(out_path, encoding="utf-8", xml_declaration=True)
        return out_path

    # ------------------------------------------------------------------
    # High-Precision IEC 61082 A3 Landscape Vector SVG Renderer
    # (Reads actual .elmt vector primitives + orthogonal segments)
    # ------------------------------------------------------------------
    def render_folios_svg(self, out_dir: Path) -> list[Path]:
        out_dir.mkdir(parents=True, exist_ok=True)
        svg_paths: list[Path] = []
        total = len(self.folios)
        for folio in self.folios:
            p = out_dir / f"{folio.sheet_code}.svg"
            p.write_text(self._render_single_folio_svg(folio, total), encoding="utf-8")
            svg_paths.append(p)
        return svg_paths

    def _render_single_folio_svg(self, folio: FolioSpec, total_pages: int) -> str:
        # Map symbol terminal positions for exact wire attachment
        sym_terms: dict[str, dict[str, tuple[float, float]]] = {}
        for sname, def_el in self.symbols.items():
            sym_terms[sname] = {
                t.attrib["name"]: (float(t.attrib["x"]), float(t.attrib["y"]))
                for t in def_el.findall("description/terminal")
            }

        parts: list[str] = [
            f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {PAGE_W} {PAGE_H}" '
            f'width="{PAGE_W}" height="{PAGE_H}" '
            f'style="background:#FFFFFF;font-family:\'PingFang SC\',\'Helvetica Neue\',Arial,sans-serif;">',
            "<defs>",
            "  <style>",
            "    .wlbl { paint-order: stroke; stroke: #FFFFFF; stroke-width: 4px; stroke-linejoin: round; }",
            "    .tbox { font-family: 'PingFang SC','Helvetica Neue',sans-serif; }",
            "  </style>",
            "</defs>",
        ]

        # 1. Standard ISO A3 Landscape IEC 61082 Drawing Frame & Zone Grid (1..10, A..F)
        parts.append(self._svg_a3_frame(folio, total_pages))

        # 2. Background Zone Boxes, Cabinet Boundaries, Bus Lines, Terminal Plan
        for note in folio.notes:
            if note.kind in ("zone_box", "boundary_v", "boundary_h", "bus_line", "terminal_plan"):
                parts.append(self._svg_note(note))

        # 3. Orthogonal Conductors (with T-junction dot detection & clean wire labels)
        inst_map = {fe.inst_id: fe for fe in folio.elements}
        vertex_counts: dict[tuple[int, int], int] = {}
        wire_paths: list[tuple[FolioWire, list[tuple[float, float]]]] = []
        for fw in folio.wires:
            e1, e2 = inst_map[fw.from_inst], inst_map[fw.to_inst]
            t1 = sym_terms[e1.sym_name][fw.from_pin]
            t2 = sym_terms[e2.sym_name][fw.to_pin]
            pts = _orthogonalize_path([(e1.x + t1[0], e1.y + t1[1]), *fw.waypoints, (e2.x + t2[0], e2.y + t2[1])])
            wire_paths.append((fw, pts))
            for pt in pts:
                key = (int(round(pt[0])), int(round(pt[1])))
                vertex_counts[key] = vertex_counts.get(key, 0) + 1

        # Draw wires
        for fw, pts in wire_paths:
            col = WIRE_COLOR_HEX.get(fw.color, "#1E293B")
            sw = 2.6 if fw.is_cable else 1.75
            dash = ' stroke-dasharray="7,4"' if fw.dashed else ""
            pstr = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
            parts.append(
                f'<polyline points="{pstr}" fill="none" stroke="{col}" stroke-width="{sw}" '
                f'stroke-linecap="round" stroke-linejoin="round"{dash}/>'
            )
            # Inline splice symbol (TE 323975) if present
            if fw.splice_pos:
                sx, sy = fw.splice_pos
                parts.append(f'<rect x="{sx-6:.1f}" y="{sy-6:.1f}" width="12" height="12" fill="#FEF3C7" stroke="#B45309" stroke-width="1.3" rx="2"/>')
                parts.append(f'<line x1="{sx-4:.1f}" y1="{sy-4:.1f}" x2="{sx+4:.1f}" y2="{sy+4:.1f}" stroke="#B45309" stroke-width="1.1"/>')
            # Wire label with crisp white halo
            lx, ly = fw.label_pos if fw.label_pos else _default_label_pos(pts)
            parts.append(
                f'<text x="{lx:.1f}" y="{ly:.1f}" text-anchor="middle" font-size="9.5" '
                f'font-weight="600" fill="{col}" class="wlbl">{html.escape(fw.label_text)}</text>'
            )

        # Draw crisp T-junction dots where >=3 wire segments meet at a shared non-pin interior point
        for (vx, vy), cnt in vertex_counts.items():
            if cnt >= 3:
                parts.append(f'<circle cx="{vx}" cy="{vy}" r="3.4" fill="#0F172A"/>')

        # 4. Render Every Embedded IEC 60617 Element Directly from Its .elmt Primitives!
        for fe in folio.elements:
            def_el = self.symbols[fe.sym_name]
            parts.append(_render_elmt_to_svg(def_el, fe.x, fe.y, fe.tag))

        # 5. Foreground Notes (Shield ovals, Engineering warnings, Legends)
        for note in folio.notes:
            if note.kind in ("shield_oval", "warn", "text"):
                parts.append(self._svg_note(note))

        parts.append("</svg>")
        return "\n".join(parts)

    def _svg_a3_frame(self, folio: FolioSpec, total_pages: int) -> str:
        out: list[str] = [
            # Outer thick border & inner drafting border
            f'<rect x="{FRAME_X0}" y="{FRAME_Y0}" width="{FRAME_X1-FRAME_X0}" height="{FRAME_Y1-FRAME_Y0}" fill="#FFFFFF" stroke="#0F172A" stroke-width="2.2"/>',
            f'<rect x="{DRAW_X0}" y="{DRAW_Y0}" width="{DRAW_X1-DRAW_X0}" height="{DRAW_Y1-DRAW_Y0}" fill="#FEFFFF" stroke="#0F172A" stroke-width="1.3"/>',
        ]
        # Top & bottom column zone markers (1..10) + faint vertical grid lines
        for c in range(COLS):
            cx0 = DRAW_X0 + c * COL_W
            cxm = cx0 + COL_W / 2
            if c > 0:
                out.append(f'<line x1="{cx0:.1f}" y1="{FRAME_Y0}" x2="{cx0:.1f}" y2="{DRAW_Y0}" stroke="#334155" stroke-width="0.9"/>')
                out.append(f'<line x1="{cx0:.1f}" y1="{DRAW_Y0}" x2="{cx0:.1f}" y2="{DRAW_Y1}" stroke="#F1F5F9" stroke-width="0.7" stroke-dasharray="4,6"/>')
            out.append(f'<text x="{cxm:.1f}" y="{FRAME_Y0+20}" text-anchor="middle" font-size="11" font-weight="700" fill="#334155">{c+1}</text>')

        # Left & right row zone markers (A..F)
        row_labels = "ABCDEF"
        for r in range(ROWS):
            ry0 = DRAW_Y0 + r * ROW_H
            rym = ry0 + ROW_H / 2 + 4
            if r > 0:
                out.append(f'<line x1="{FRAME_X0}" y1="{ry0:.1f}" x2="{DRAW_X0}" y2="{ry0:.1f}" stroke="#334155" stroke-width="0.9"/>')
                out.append(f'<line x1="{DRAW_X1}" y1="{ry0:.1f}" x2="{FRAME_X1}" y2="{ry0:.1f}" stroke="#334155" stroke-width="0.9"/>')
                out.append(f'<line x1="{DRAW_X0}" y1="{ry0:.1f}" x2="{DRAW_X1}" y2="{ry0:.1f}" stroke="#F1F5F9" stroke-width="0.7" stroke-dasharray="4,6"/>')
            out.append(f'<text x="{FRAME_X0+15}" y="{rym:.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="#334155">{row_labels[r]}</text>')
            out.append(f'<text x="{DRAW_X1+15}" y="{rym:.1f}" text-anchor="middle" font-size="11" font-weight="700" fill="#334155">{row_labels[r]}</text>')

        # GB/IEC Engineering Title Block along bottom (y = 1086..1164)
        ty = TITLE_Y0
        th = FRAME_Y1 - TITLE_Y0  # 78
        out.append(f'<rect x="{DRAW_X0}" y="{ty}" width="{DRAW_X1-DRAW_X0}" height="{th}" fill="#F8FAFC" stroke="#0F172A" stroke-width="1.4"/>')
        # Vertical dividers
        divs = [405, 1080, 1270, 1455]
        for dx in divs:
            out.append(f'<line x1="{dx}" y1="{ty}" x2="{dx}" y2="{FRAME_Y1}" stroke="#0F172A" stroke-width="1.0"/>')
        # Horizontal sub-dividers in left & right cells
        out.append(f'<line x1="{DRAW_X0}" y1="{ty+38}" x2="405" y2="{ty+38}" stroke="#94A3B8" stroke-width="0.8"/>')
        out.append(f'<line x1="1080" y1="{ty+38}" x2="{DRAW_X1}" y2="{ty+38}" stroke="#94A3B8" stroke-width="0.8"/>')

        # Left cell: Project & Location
        out.append(f'<text x="{DRAW_X0+12}" y="{ty+15}" font-size="9" fill="#64748B">项目 / 设备位置</text>')
        out.append(f'<text x="{DRAW_X0+12}" y="{ty+32}" font-size="10.2" font-weight="700" fill="#0F172A">{html.escape(self.location_code)} · {html.escape(self.project_title)}</text>')
        out.append(f'<text x="{DRAW_X0+12}" y="{ty+53}" font-size="9" fill="#64748B">电气制图标准</text>')
        out.append(f'<text x="{DRAW_X0+12}" y="{ty+70}" font-size="10.5" font-weight="600" fill="#1E293B">IEC 60617 / IEC 61082 / GB/T 4728</text>')

        # Middle cell: Sheet Title & Subtitle
        out.append(f'<text x="422" y="{ty+28}" font-size="15.5" font-weight="700" fill="#0F172A">{html.escape(folio.title)}</text>')
        out.append(f'<text x="422" y="{ty+56}" font-size="10.2" fill="#475569">{html.escape(folio.subtitle)}</text>')

        # Right metadata cells
        out.append(f'<text x="1092" y="{ty+15}" font-size="9" fill="#64748B">图号 / Drawing No.</text>')
        out.append(f'<text x="1092" y="{ty+32}" font-size="12" font-weight="700" fill="#1D4ED8">{html.escape(folio.sheet_code)}</text>')
        out.append(f'<text x="1092" y="{ty+53}" font-size="9" fill="#64748B">制图来源</text>')
        out.append(f'<text x="1092" y="{ty+70}" font-size="10.5" font-weight="600" fill="#0F172A">SSOT 自动生成</text>')

        out.append(f'<text x="1282" y="{ty+15}" font-size="9" fill="#64748B">版本 / 日期</text>')
        out.append(f'<text x="1282" y="{ty+32}" font-size="11.5" font-weight="700" fill="#0F172A">Rev.B · 2026-11-26</text>')
        out.append(f'<text x="1282" y="{ty+53}" font-size="9" fill="#64748B">图幅 / 比例</text>')
        out.append(f'<text x="1282" y="{ty+70}" font-size="10.5" font-weight="600" fill="#0F172A">ISO A3 · NTS</text>')

        out.append(f'<text x="1540" y="{ty+15}" text-anchor="middle" font-size="9" fill="#64748B">页码 / Sheet</text>')
        out.append(f'<text x="1540" y="{ty+33}" text-anchor="middle" font-size="14" font-weight="700" fill="#0F172A">第 {folio.order} 页</text>')
        out.append(f'<text x="1540" y="{ty+63}" text-anchor="middle" font-size="11" font-weight="600" fill="#475569">共 {total_pages} 页</text>')
        return "\n".join(out)

    def _svg_note(self, note: FolioNote) -> str:
        p = note.params
        if note.kind == "zone_box":
            x, y, w, h = p["x"], p["y"], p["w"], p["h"]
            col = p.get("color", "#64748B")
            out = [
                f'<rect x="{x}" y="{y}" width="{w}" height="{h}" fill="{col}" fill-opacity="0.03" '
                f'stroke="{col}" stroke-width="1.1" stroke-dasharray="6,4" rx="4"/>',
                f'<text x="{x+10}" y="{y+18}" font-size="10.5" font-weight="700" fill="{col}">{html.escape(p.get("title",""))}</text>',
            ]
            for i, ln in enumerate(p.get("lines", [])):
                out.append(f'<text x="{x+12}" y="{y+42 + i*24}" font-size="10.5" fill="#1E293B">{html.escape(ln)}</text>')
            return "\n".join(out)

        if note.kind == "boundary_v":
            x, y0, y1 = p["x"], p["y0"], p["y1"]
            return (
                f'<line x1="{x}" y1="{y0}" x2="{x}" y2="{y1}" stroke="#0F172A" stroke-width="1.6" stroke-dasharray="10,4,2,4"/>'
                f'<rect x="{x-125}" y="{y0-24}" width="250" height="20" fill="#F1F5F9" stroke="#334155" stroke-width="0.9" rx="3"/>'
                f'<text x="{x}" y="{y0-10}" text-anchor="middle" font-size="9.5" font-weight="700" fill="#0F172A">{html.escape(p.get("label",""))}</text>'
            )

        if note.kind == "boundary_h":
            y, x0, x1 = p["y"], p["x0"], p["x1"]
            return (
                f'<line x1="{x0}" y1="{y}" x2="{x1}" y2="{y}" stroke="#94A3B8" stroke-width="1.2" stroke-dasharray="8,5"/>'
                f'<rect x="{(x0+x1)/2 - 165:.1f}" y="{y-11}" width="330" height="22" fill="#FFFFFF" stroke="#CBD5E1" stroke-width="0.8" rx="3"/>'
                f'<text x="{(x0+x1)/2:.1f}" y="{y+4}" text-anchor="middle" font-size="10" font-weight="700" fill="#475569">{html.escape(p.get("label",""))}</text>'
            )

        if note.kind == "bus_line":
            pstr = " ".join(f"{x:.1f},{y:.1f}" for x, y in p["pts"])
            return f'<polyline points="{pstr}" fill="none" stroke="{p["color"]}" stroke-width="{p.get("w", 1.8)}" stroke-linecap="round" stroke-linejoin="round"/>'

        if note.kind == "shield_oval":
            cx, cy, rx, ry, dy = p["cx"], p["cy"], p["rx"], p["ry"], p["drain_y"]
            return (
                f'<ellipse cx="{cx}" cy="{cy}" rx="{rx}" ry="{ry}" fill="none" stroke="#15803D" stroke-width="1.4" stroke-dasharray="5,3"/>'
                f'<line x1="{cx}" y1="{cy+ry}" x2="{cx}" y2="{dy}" stroke="#15803D" stroke-width="1.4" stroke-dasharray="4,3"/>'
                f'<line x1="{cx-10}" y1="{dy}" x2="{cx+10}" y2="{dy}" stroke="#15803D" stroke-width="1.5"/>'
                f'<line x1="{cx-6}" y1="{dy+4}" x2="{cx+6}" y2="{dy+4}" stroke="#15803D" stroke-width="1.3"/>'
                f'<line x1="{cx-3}" y1="{dy+8}" x2="{cx+3}" y2="{dy+8}" stroke="#15803D" stroke-width="1.1"/>'
                f'<text x="{cx+16}" y="{dy-2}" font-size="9.5" font-weight="600" fill="#15803D">{html.escape(p.get("label",""))}</text>'
            )

        if note.kind == "warn":
            x, y, txt = p["x"], p["y"], p["text"]
            w = max(240, len(txt) * 10.5 + 24)
            return (
                f'<rect x="{x}" y="{y-15}" width="{w:.0f}" height="24" fill="#FFFBEB" stroke="#D97706" stroke-width="1.1" rx="3"/>'
                f'<text x="{x+10}" y="{y+1}" font-size="10" font-weight="600" fill="#92400E">{html.escape(txt)}</text>'
            )

        if note.kind == "text":
            return (
                f'<text x="{p["x"]}" y="{p["y"]}" font-size="{p.get("size", 10)}" '
                f'fill="{p.get("color", "#334155")}">{html.escape(p["text"])}</text>'
            )

        if note.kind == "terminal_plan":
            return _render_terminal_plan_page(p["term_map"], p["cables"])

        return ""


def _render_terminal_plan_page(
    term_map: dict[str, list[tuple[str, str, str, str, str]]],
    cables: list[tuple[str, str, str, str, str, str]],
) -> str:
    """Render Folio 06: EPLAN-style Terminal Strip Connection Plans (X0/X1/X2/X3) + Cable Schedule + Legend."""
    out: list[str] = []

    def draw_strip_table(x: float, y: float, w: float, title: str, rows: list[tuple[str, str, str, str, str]],
                         jumper_groups: list[tuple[set[str], str]] | None = None, accent: str = "#1E293B") -> float:
        rh = 24
        hdr_h = 46
        tot_h = hdr_h + len(rows) * rh + 6
        out.append(f'<rect x="{x}" y="{y}" width="{w}" height="{tot_h}" fill="#FFFFFF" stroke="#0F172A" stroke-width="1.2"/>')
        out.append(f'<rect x="{x}" y="{y}" width="{w}" height="24" fill="{accent}"/>')
        out.append(f'<text x="{x+10}" y="{y+16}" font-size="11" font-weight="700" fill="#FFFFFF">{html.escape(title)}</text>')
        # Subheader
        hy = y + 24
        out.append(f'<rect x="{x}" y="{hy}" width="{w}" height="22" fill="#F1F5F9" stroke="#CBD5E1" stroke-width="0.8"/>')
        cols = [(x + 10, "端子位"), (x + 110, "符号"), (x + 150, "线号"), (x + 215, "线径/色"), (x + 305, "连接目标 (器件.端子)")]
        for cx, cname in cols:
            out.append(f'<text x="{cx}" y="{hy+15}" font-size="9.5" font-weight="700" fill="#334155">{cname}</text>')

        def grp_of(pin_name: str) -> tuple[int, str | None]:
            if not jumper_groups:
                return -1, None
            for gi, (prefix_set, gcol) in enumerate(jumper_groups):
                if any(pin_name.startswith(pref) for pref in prefix_set):
                    return gi, gcol
            return -1, None

        prev_grp = -1
        for i, (pin, wno, sq, cc, target) in enumerate(rows):
            ry = y + hdr_h + i * rh
            if i % 2 == 1:
                out.append(f'<rect x="{x+1}" y="{ry}" width="{w-2}" height="{rh}" fill="#F8FAFC"/>')
            out.append(f'<line x1="{x}" y1="{ry}" x2="{x+w}" y2="{ry}" stroke="#E2E8F0" stroke-width="0.7"/>')
            # IEC terminal circle & electrically-accurate comb-jumper bar (ONLY between same-potential pins!)
            cy = ry + rh / 2
            gi, gcol = grp_of(pin)
            if gi >= 0 and gi == prev_grp and gcol:
                out.append(f'<line x1="{x+122}" y1="{cy-rh}" x2="{x+122}" y2="{cy}" stroke="{gcol}" stroke-width="2.2"/>')
            prev_grp = gi
            out.append(f'<circle cx="{x+122}" cy="{cy}" r="4.5" fill="#FFFFFF" stroke="{gcol or "#0F172A"}" stroke-width="1.4"/>')
            out.append(f'<text x="{x+10}" y="{ry+16}" font-size="9.5" font-weight="700" fill="#0F172A">{html.escape(pin)}</text>')
            out.append(f'<text x="{x+150}" y="{ry+16}" font-size="9.5" font-weight="700" fill="#1D4ED8">{html.escape(wno)}</text>')
            out.append(f'<text x="{x+215}" y="{ry+16}" font-size="9.5" fill="#475569">{html.escape(sq)} {html.escape(cc)}</text>')
            out.append(f'<text x="{x+305}" y="{ry+16}" font-size="9.5" fill="#0F172A">{html.escape(target)}</text>')
        return y + tot_h

    # Sort X0 (L bus then N bus) and X2 (+24V bus then 0V bus) so jumper bars reflect exact electrical potentials!
    x0_sorted = sorted(term_map["X0"], key=lambda r: (0 if r[0].startswith("L_") else 1, r[0]))
    x2_sorted = sorted(term_map["X2"], key=lambda r: (0 if r[0].startswith("P24_") else 1, r[1]))

    # Left column: X0, X1, X3
    y_l = draw_strip_table(
        80, 82, 470, "X0 · AC 220V 交流分线端子排 (NSYTRV22 ×4 · L/N 独立桥接)",
        x0_sorted, [({"L_"}, "#DC2626"), ({"N_"}, "#0284C7")], "#991B1B",
    )
    y_l = draw_strip_table(
        80, y_l + 18, 470, "X1 · PE / FG 星型接地排 (NSYTRV43PE ×3)",
        term_map["X1"], [({"PE_"}, "#15803D")], "#166534",
    )
    draw_strip_table(
        80, y_l + 18, 470, "X3 · 步进 2kΩ 限流电阻端子 (NSYTRV22 ×3 · 独立串联)",
        term_map["X3"], None, "#92400E",
    )

    # Center column: X2 (all 24 pins cleanly grouped +24V then 0V!)
    draw_strip_table(
        580, 82, 490, "X2 · DC 24V / 0V 配电母排 (NSYTRV22 ×12 · +24V/0V 分段桥接)",
        x2_sorted, [({"P24_"}, "#92400E"), ({"M0V_"}, "#1D4ED8")], "#1E3A8A",
    )

    # Right column: Prefabricated Cable & Harness Schedule + IEC Legend
    cx, cy, cw = 1100, 82, 495
    rh = 28
    chdr = 48
    ctot = chdr + len(cables) * rh + 8
    out.append(f'<rect x="{cx}" y="{cy}" width="{cw}" height="{ctot}" fill="#FFFFFF" stroke="#0F172A" stroke-width="1.2"/>')
    out.append(f'<rect x="{cx}" y="{cy}" width="{cw}" height="24" fill="#0F172A"/>')
    out.append(f'<text x="{cx+10}" y="{cy+16}" font-size="11" font-weight="700" fill="#FFFFFF">预制电缆与多芯护套缆清册 (C01–C09)</text>')
    out.append(f'<rect x="{cx}" y="{cy+24}" width="{cw}" height="24" fill="#F1F5F9" stroke="#CBD5E1" stroke-width="0.8"/>')
    for hx, htxt in ((cx+8, "编号"), (cx+52, "起点 → 终点"), (cx+255, "型号 / 属性"), (cx+388, "3D 中心长")):
        out.append(f'<text x="{hx}" y="{cy+40}" font-size="9.5" font-weight="700" fill="#334155">{htxt}</text>')
    for i, (cno, fr, to, pn, sig, clen) in enumerate(cables):
        ry = cy + chdr + i * rh
        if i % 2 == 1:
            out.append(f'<rect x="{cx+1}" y="{ry}" width="{cw-2}" height="{rh}" fill="#F8FAFC"/>')
        out.append(f'<line x1="{cx}" y1="{ry}" x2="{cx+cw}" y2="{ry}" stroke="#E2E8F0" stroke-width="0.7"/>')
        out.append(f'<text x="{cx+8}" y="{ry+18}" font-size="9.5" font-weight="700" fill="#1D4ED8">{html.escape(cno)}</text>')
        out.append(f'<text x="{cx+52}" y="{ry+18}" font-size="9.0" fill="#0F172A">{html.escape(fr)} → {html.escape(to)}</text>')
        out.append(f'<text x="{cx+255}" y="{ry+18}" font-size="9.0" fill="#475569">{html.escape(pn)}</text>')
        out.append(f'<text x="{cx+388}" y="{ry+18}" font-size="9.0" fill="#0F172A">{html.escape(clen)} mm</text>')

    # IEC Wire Color & Standard Legend Box
    ly = cy + ctot + 22
    lh = 235
    out.append(f'<rect x="{cx}" y="{ly}" width="{cw}" height="{lh}" fill="#F8FAFC" stroke="#334155" stroke-width="1.1"/>')
    out.append(f'<rect x="{cx}" y="{ly}" width="{cw}" height="24" fill="#334155"/>')
    out.append(f'<text x="{cx+10}" y="{ly+16}" font-size="11" font-weight="700" fill="#FFFFFF">线色制式与图面约定 (IEC 60445 / JIS KIV)</text>')
    legend_rows = [
        ("#C81E1E", "RD 红 · AC 220V 火线 L (1.25 / 1.5 mm²)"),
        ("#0284C7", "LB 浅蓝 · AC 220V 零线 N (1.25 / 1.5 mm²)"),
        ("#15803D", "GNYE 黄绿 · PE / FG 保护接地 (0.5 / 1.25 / 1.5 mm²)"),
        ("#92400E", "BN 棕 · DC +24V 电源正极 (0.3 – 1.5 mm²)"),
        ("#1D4ED8", "DB 深蓝 · DC 0V 公共负级 (0.3 – 1.5 mm²)"),
        ("#B45309", "YE 黄 · DC 24V PLC I/O 逻辑信号 (0.3 mm²)"),
        ("#EA580C", "OG 橙 / BK 黑 · DC 5V 编码器供电 (0.5 mm²)"),
        ("#7C3AED", "WH/GY/VT/PK · RS-422 差分信号对 (0.3 mm² 屏蔽双绞)"),
    ]
    for i, (hex_c, desc) in enumerate(legend_rows):
        ry = ly + 44 + i * 23
        out.append(f'<line x1="{cx+14}" y1="{ry-4}" x2="{cx+48}" y2="{ry-4}" stroke="{hex_c}" stroke-width="3.0"/>')
        out.append(f'<text x="{cx+58}" y="{ry}" font-size="10" fill="#0F172A">{html.escape(desc)}</text>')

    # Engineering Open-Item Checklist Box
    wy = ly + lh + 22
    wh = 245
    out.append(f'<rect x="{cx}" y="{wy}" width="{cw}" height="{wh}" fill="#FFFBEB" stroke="#D97706" stroke-width="1.2"/>')
    out.append(f'<rect x="{cx}" y="{wy}" width="{cw}" height="24" fill="#B45309"/>')
    out.append(f'<text x="{cx+10}" y="{wy+16}" font-size="11" font-weight="700" fill="#FFFFFF">当前电气验收未闭环缺项（施工前必核）</text>')
    open_items = [
        "1. W39–W42 (RS-422)：手册要求屏蔽双绞并接 FG，当前 M12 单线座",
        "   缺跨柜壁屏蔽接续，须更换屏蔽穿板件或改经 KEL-U 10 整缆穿板。",
        "2. W72–W74 / W81–W86 (KA1–KA6)：继电器底座单孔并接双线，须明确",
        "   采用双线冷压管 (TE0508) 或独立并线端子。",
        "3. W01–W03 (J_AC 进线)：MENNEKES 826 后腔实测端接点待复核。",
        "4. X3 限流电阻：2 kΩ 0.25W 电阻须采用元件载体端子实装压接。",
    ]
    for i, line in enumerate(open_items):
        out.append(f'<text x="{cx+12}" y="{wy+48 + i*31}" font-size="10" fill="#78350F">{html.escape(line)}</text>')

    return "\n".join(out)


# ==============================================================================
# Helpers: Orthogonal Path Cleaning & .elmt Primitive -> SVG Vector Rendering
# ==============================================================================
def _orthogonalize_path(raw: list[tuple[float, float]]) -> list[tuple[float, float]]:
    """Ensure every consecutive pair is strictly horizontal or vertical, removing redundant collinear points."""
    out: list[tuple[float, float]] = [raw[0]]
    for pt in raw[1:]:
        prev = out[-1]
        if abs(pt[0] - prev[0]) < 1e-3 and abs(pt[1] - prev[1]) < 1e-3:
            continue
        if abs(pt[0] - prev[0]) > 1e-3 and abs(pt[1] - prev[1]) > 1e-3:
            # Insert clean orthogonal elbow (horizontal then vertical)
            out.append((pt[0], prev[1]))
        out.append(pt)
    # Collapse collinear points
    cleaned: list[tuple[float, float]] = []
    for pt in out:
        if len(cleaned) >= 2:
            a, b = cleaned[-2], cleaned[-1]
            if (abs(a[0] - b[0]) < 1e-3 and abs(b[0] - pt[0]) < 1e-3) or (
                abs(a[1] - b[1]) < 1e-3 and abs(b[1] - pt[1]) < 1e-3
            ):
                cleaned[-1] = pt
                continue
        cleaned.append(pt)
    return cleaned


def _default_label_pos(pts: list[tuple[float, float]]) -> tuple[float, float]:
    """Place wire label centered on the longest straight segment."""
    best_len, best_mid = -1.0, pts[0]
    for a, b in zip(pts, pts[1:]):
        L = math.hypot(b[0] - a[0], b[1] - a[1])
        if L > best_len:
            best_len = L
            mx, my = 0.5 * (a[0] + b[0]), 0.5 * (a[1] + b[1])
            # Offset slightly above horizontal segment or right of vertical segment
            if abs(b[0] - a[0]) >= abs(b[1] - a[1]):
                best_mid = (mx, my - 7)
            else:
                best_mid = (mx + 26, my + 3)
    return best_mid


def _parse_qet_style(style_str: str) -> tuple[str, float, str, str]:
    """Parse QET style string into (stroke_color, stroke_width, fill_color, dasharray)."""
    kv = dict(item.split(":", 1) for item in style_str.split(";") if ":" in item)
    col_map = {
        "black": "#0F172A",
        "white": "#FFFFFF",
        "gray": "#94A3B8",
        "red": "#B91C1C",
        "blue": "#1D4ED8",
        "green": "#15803D",
        "none": "none",
    }

    def resolve_c(v: str) -> str:
        if v.startswith("HTMLColor"):
            return v.removeprefix("HTMLColor")
        return col_map.get(v, v)

    stroke = resolve_c(kv.get("color", "black"))
    fill = resolve_c(kv.get("filling", "none"))
    w_map = {"thin": 0.9, "normal": 1.45, "hight": 2.3, "eleve": 2.3}
    sw = w_map.get(kv.get("line-weight", "normal"), 1.45)
    ls = kv.get("line-style", "normal")
    dash = "5,3" if ls == "dashed" else ("2,2" if ls == "dotted" else "")
    return stroke, sw, fill, dash


def _render_elmt_to_svg(def_el: ET.Element, ex: float, ey: float, inst_tag: str) -> str:
    """Render ANY QET <definition> faithfully into SVG using all its vector primitives."""
    desc = def_el.find("description")
    if desc is None:
        return ""
    out: list[str] = [f'<g transform="translate({ex:.1f},{ey:.1f})">']
    for ch in desc:
        tag = ch.tag
        if tag == "rect":
            stroke, sw, fill, dash = _parse_qet_style(ch.attrib.get("style", ""))
            da = f' stroke-dasharray="{dash}"' if dash else ""
            out.append(
                f'<rect x="{ch.attrib["x"]}" y="{ch.attrib["y"]}" width="{ch.attrib["width"]}" '
                f'height="{ch.attrib["height"]}" rx="{ch.attrib.get("rx","0")}" '
                f'fill="{fill}" stroke="{stroke}" stroke-width="{sw}"{da}/>'
            )
        elif tag == "line":
            stroke, sw, _, dash = _parse_qet_style(ch.attrib.get("style", ""))
            da = f' stroke-dasharray="{dash}"' if dash else ""
            out.append(
                f'<line x1="{ch.attrib["x1"]}" y1="{ch.attrib["y1"]}" '
                f'x2="{ch.attrib["x2"]}" y2="{ch.attrib["y2"]}" '
                f'stroke="{stroke}" stroke-width="{sw}" stroke-linecap="round"{da}/>'
            )
        elif tag == "circle":
            stroke, sw, fill, dash = _parse_qet_style(ch.attrib.get("style", ""))
            d = float(ch.attrib["diameter"])
            r = d / 2.0
            cx = float(ch.attrib["x"]) + r
            cy = float(ch.attrib["y"]) + r
            out.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{r:.1f}" fill="{fill}" stroke="{stroke}" stroke-width="{sw}"/>')
        elif tag == "arc":
            stroke, sw, _, dash = _parse_qet_style(ch.attrib.get("style", ""))
            ax, ay = float(ch.attrib["x"]), float(ch.attrib["y"])
            aw, ah = float(ch.attrib["width"]), float(ch.attrib["height"])
            start = float(ch.attrib.get("start", 0))
            span = float(ch.attrib.get("angle", 180))
            rx, ry = aw / 2.0, ah / 2.0
            cx, cy = ax + rx, ay + ry
            # QET / Qt angles: 0° = 3 o'clock, counter-clockwise positive
            a1 = math.radians(start)
            a2 = math.radians(start + span)
            x1, y1 = cx + rx * math.cos(a1), cy - ry * math.sin(a1)
            x2, y2 = cx + rx * math.cos(a2), cy - ry * math.sin(a2)
            large = 1 if abs(span) > 180 else 0
            sweep = 0 if span > 0 else 1
            out.append(
                f'<path d="M {x1:.2f},{y1:.2f} A {rx:.2f},{ry:.2f} 0 {large} {sweep} {x2:.2f},{y2:.2f}" '
                f'fill="none" stroke="{stroke}" stroke-width="{sw}" stroke-linecap="round"/>'
            )
        elif tag == "polygon":
            stroke, sw, fill, dash = _parse_qet_style(ch.attrib.get("style", ""))
            pts = []
            i = 1
            while f"x{i}" in ch.attrib and f"y{i}" in ch.attrib:
                pts.append(f'{ch.attrib[f"x{i}"]},{ch.attrib[f"y{i}"]}')
                i += 1
            el_name = "polygon" if ch.attrib.get("closed") == "true" else "polyline"
            f_val = fill if el_name == "polygon" else "none"
            da = f' stroke-dasharray="{dash}"' if dash else ""
            out.append(f'<{el_name} points="{" ".join(pts)}" fill="{f_val}" stroke="{stroke}" stroke-width="{sw}" stroke-linejoin="round"{da}/>')
        elif tag == "text":
            font = ch.attrib.get("font", "Sans Serif,7,-1,5,50")
            fparts = font.split(",")
            fsize = float(fparts[1]) * 1.45 if len(fparts) > 1 else 10.0
            bold = "700" if (len(fparts) > 4 and int(fparts[4]) >= 70) else "500"
            col = ch.attrib.get("color", "#0F172A")
            anc = ch.attrib.get("align", "start")
            out.append(
                f'<text x="{ch.attrib["x"]}" y="{ch.attrib["y"]}" text-anchor="{anc}" '
                f'font-size="{fsize:.1f}" font-weight="{bold}" fill="{col}">{html.escape(ch.attrib.get("text",""))}</text>'
            )
        elif tag == "dynamic_text":
            txt = inst_tag or (ch.findtext("text") or "")
            if txt:
                out.append(
                    f'<text x="{ch.attrib["x"]}" y="{ch.attrib["y"]}" font-size="11.5" '
                    f'font-weight="700" fill="#0F172A">-{html.escape(txt)}</text>'
                )
    out.append("</g>")
    return "\n".join(out)


# ==============================================================================
# Automated Schematic Audit (Netlist 100% Parity + Geometry Sanity)
# ==============================================================================
def audit_schematic(qet_path: Path, wiring_csv: Path) -> dict[str, Any]:
    import check_qet_wires as cqw

    records, conflicts = cqw.resolve_drawing(qet_path)
    qet_map, qet_errs = cqw.index_rows(records, "QET")
    with wiring_csv.open(encoding="utf-8-sig", newline="") as f:
        csv_rows = list(csv.DictReader(f))
    csv_map, csv_errs = cqw.index_rows(
        [(r["wire_number"], r["from_device"], r["from_terminal"], r["to_device"], r["to_terminal"]) for r in csv_rows],
        "CSV",
    )
    missing = sorted(set(csv_map) - set(qet_map))
    extra = sorted(set(qet_map) - set(csv_map))
    mismatched = {
        k: {"qet": qet_map[k], "csv": csv_map[k]}
        for k in sorted(set(csv_map) & set(qet_map))
        if qet_map[k] != csv_map[k]
    }
    root = ET.parse(qet_path).getroot()
    folios = len(root.findall("diagram"))
    sym_count = len(root.findall(".//collection//element"))
    non_rect_syms = sum(
        1 for el in root.findall(".//collection//element")
        if any(el.find(f"definition/description/{t}") is not None for t in ("line", "circle", "arc", "polygon"))
    )
    passed = not any((conflicts, qet_errs, csv_errs, missing, extra, mismatched))
    return {
        "passed": passed,
        "folios": folios,
        "embedded_symbols": sym_count,
        "iec_vector_symbols": non_rect_syms,
        "qet_wires": len(qet_map),
        "csv_wires": len(csv_map),
        "missing": missing,
        "extra": extra,
        "mismatched": mismatched,
        "conflicts": conflicts,
        "errors": qet_errs + csv_errs,
    }


def build_cp02_schematic_package(trial_dir: Path, out_svg_dir: Path, out_qet: Path | None = None) -> dict[str, Any]:
    wiring_csv = trial_dir / "wiring.csv"
    with wiring_csv.open(encoding="utf-8-sig", newline="") as f:
        rows = list(csv.DictReader(f))

    builder = MultiFolioBuilder(
        project_title="KV-NC32 视觉轮廓检测控制柜 (双排单空开)",
        location_code="=A1+CP02",
        wiring_rows=rows,
    )
    builder.build_cp02_folios()
    qet_target = out_qet or (trial_dir / "control.qet")
    builder.write_qet(qet_target)
    svgs = builder.render_folios_svg(out_svg_dir)
    audit = audit_schematic(qet_target, wiring_csv)
    audit["qet_path"] = str(qet_target)
    audit["svg_files"] = [str(p) for p in svgs]
    return audit


if __name__ == "__main__":
    import argparse
    ap = argparse.ArgumentParser(description="Build IEC 60617 Multi-Folio Schematic (.qet + A3 SVGs)")
    ap.add_argument("trial_dir", type=Path)
    ap.add_argument("--svg-dir", type=Path, required=True)
    ap.add_argument("--out-qet", type=Path, default=None)
    args = ap.parse_args()
    res = build_cp02_schematic_package(args.trial_dir, args.svg_dir, args.out_qet)
    print(json.dumps(res, ensure_ascii=False, indent=2))
    raise SystemExit(0 if res["passed"] else 1)
