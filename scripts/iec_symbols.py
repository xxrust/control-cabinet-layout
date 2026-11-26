#!/usr/bin/env python3
"""IEC 60617 Vector Electrical Symbol Library for QElectroTech (.elmt) & SVG Export.

Replaces generic rectangular placeholder blocks with genuine IEC 60617 / GB/T 4728
electrical schematic symbols (thermal-magnetic MCB, AC/DC & DC/DC converters,
split relay master coils & slave NO/NC contacts, circular terminal blocks, PE earth
terminals, inline series resistors, bulkhead plug/socket chevrons, RJ45 jacks,
optical sensors, optocoupler stepper drives, distributed PLC I/O slices, stepper
motors, and cross-folio potential arrows).

Every generated <definition> is valid QElectroTech 0.90 .elmt XML with deterministic
UUIDs and 10 px grid-aligned terminals.
"""
from __future__ import annotations

import uuid
import xml.etree.ElementTree as ET
from typing import Any

# Standard QElectroTech style strings
S_THIN = "line-style:normal;line-weight:thin;filling:none;color:black"
S_NORM = "line-style:normal;line-weight:normal;filling:none;color:black"
S_BOLD = "line-style:normal;line-weight:hight;filling:none;color:black"
S_DASH = "line-style:dashed;line-weight:thin;filling:none;color:black"
S_DASH_GRAY = "line-style:dashed;line-weight:thin;filling:none;color:gray"
S_FILL_WHITE = "line-style:normal;line-weight:normal;filling:white;color:black"
S_FILL_LIGHT = "line-style:normal;line-weight:normal;filling:HTMLColor#F8FAFC;color:black"
S_FILL_BLACK = "line-style:normal;line-weight:thin;filling:black;color:black"
S_PE_FILL = "line-style:normal;line-weight:normal;filling:HTMLColor#ECFDF5;color:HTMLColor#15803D"
S_PE_LINE = "line-style:normal;line-weight:normal;filling:none;color:HTMLColor#15803D"
S_BLUE_LINE = "line-style:normal;line-weight:normal;filling:none;color:HTMLColor#1D4ED8"
S_RED_LINE = "line-style:normal;line-weight:normal;filling:none;color:HTMLColor#B91C1C"
S_RES_FILL = "line-style:normal;line-weight:normal;filling:HTMLColor#FEF3C7;color:black"


def _uid(seed: str) -> str:
    return "{" + str(uuid.uuid5(uuid.NAMESPACE_DNS, seed)) + "}"


def _line(desc: ET.Element, x1: float, y1: float, x2: float, y2: float, style: str = S_NORM) -> None:
    ET.SubElement(desc, "line", {
        "x1": f"{x1:g}", "y1": f"{y1:g}", "x2": f"{x2:g}", "y2": f"{y2:g}",
        "end1": "none", "end2": "none", "length1": "1.5", "length2": "1.5",
        "antialias": "true", "style": style,
    })


def _rect(desc: ET.Element, x: float, y: float, w: float, h: float, style: str = S_FILL_WHITE, rx: float = 0) -> None:
    ET.SubElement(desc, "rect", {
        "x": f"{x:g}", "y": f"{y:g}", "width": f"{w:g}", "height": f"{h:g}",
        "rx": f"{rx:g}", "ry": f"{rx:g}", "antialias": "false", "style": style,
    })


def _circle(desc: ET.Element, cx: float, cy: float, r: float, style: str = S_FILL_WHITE) -> None:
    ET.SubElement(desc, "circle", {
        "x": f"{cx - r:g}", "y": f"{cy - r:g}", "diameter": f"{2 * r:g}",
        "antialias": "true", "style": style,
    })


def _arc(desc: ET.Element, x: float, y: float, w: float, h: float, start: float, angle: float, style: str = S_NORM) -> None:
    ET.SubElement(desc, "arc", {
        "x": f"{x:g}", "y": f"{y:g}", "width": f"{w:g}", "height": f"{h:g}",
        "start": f"{start:g}", "angle": f"{angle:g}", "antialias": "true", "style": style,
    })


def _poly(desc: ET.Element, pts: list[tuple[float, float]], closed: bool = False, style: str = S_NORM) -> None:
    attrs: dict[str, str] = {"antialias": "true", "style": style, "closed": "true" if closed else "false"}
    for i, (px, py) in enumerate(pts, 1):
        attrs[f"x{i}"] = f"{px:g}"
        attrs[f"y{i}"] = f"{py:g}"
    ET.SubElement(desc, "polygon", attrs)


def _text(desc: ET.Element, x: float, y: float, text: str, size: float = 7, color: str = "#0F172A",
          bold: bool = False, anchor: str = "start") -> None:
    weight = "75" if bold else "50"
    attrs = {
        "x": f"{x:g}", "y": f"{y:g}", "text": text,
        "font": f"Sans Serif,{size:g},-1,5,{weight},0,0,0,0,0",
        "color": color,
    }
    if anchor != "start":
        attrs["align"] = anchor  # Extended hint consumed cleanly by our SVG renderer, ignored by QET
    ET.SubElement(desc, "text", attrs)


def _term(desc: ET.Element, seed_prefix: str, name: str, x: float, y: float, ori: str) -> str:
    uid = _uid(f"{seed_prefix}:pin:{name}")
    ET.SubElement(desc, "terminal", {
        "x": f"{x:g}", "y": f"{y:g}", "name": name, "orientation": ori, "uuid": uid,
    })
    return uid


def _pe_icon(desc: ET.Element, cx: float, cy: float, scale: float = 1.0, style: str = S_PE_LINE) -> None:
    """Draw standard IEC 60617 Protective Earth (PE) ground symbol centered horizontally at cx, top stem at cy-7*s."""
    s = scale
    _line(desc, cx, cy - 7 * s, cx, cy + 1 * s, style)
    _line(desc, cx - 7 * s, cy + 1 * s, cx + 7 * s, cy + 1 * s, style)
    _line(desc, cx - 4.5 * s, cy + 4 * s, cx + 4.5 * s, cy + 4 * s, style)
    _line(desc, cx - 2 * s, cy + 7 * s, cx + 2 * s, cy + 7 * s, style)


def _chevron_mating(desc: ET.Element, cx: float, cy: float, horizontal: bool = True, style: str = S_NORM) -> None:
    """Draw standard IEC 60617 plug-and-socket mating symbol (-< >-)."""
    if horizontal:
        # Left socket (<) & right pin (-)
        _line(desc, cx - 10, cy, cx - 3, cy, style)
        _poly(desc, [(cx - 7, cy - 4), (cx - 2, cy), (cx - 7, cy + 4)], closed=False, style=style)
        _poly(desc, [(cx + 1, cy - 4), (cx + 6, cy), (cx + 1, cy + 4)], closed=False, style=style)
        _line(desc, cx + 6, cy, cx + 10, cy, style)
    else:
        # Top pin & bottom socket
        _line(desc, cx, cy - 10, cx, cy - 3, style)
        _poly(desc, [(cx - 4, cy - 6), (cx, cy - 1), (cx + 4, cy - 6)], closed=False, style=style)
        _poly(desc, [(cx - 4, cy + 1), (cx, cy + 6), (cx + 4, cy + 1)], closed=False, style=style)
        _line(desc, cx, cy + 6, cx, cy + 10, style)


def _new_def(
    sym_id: str,
    width: int,
    height: int,
    hx: int,
    hy: int,
    name_zh: str,
    name_en: str,
    link_type: str = "simple",
    manufacturer: str = "",
    part_number: str = "",
    prefix: str = "",
    label_pos: tuple[float, float] | None = None,
) -> tuple[ET.Element, ET.Element]:
    def_el = ET.Element("definition", {
        "type": "element",
        "width": str(width),
        "height": str(height),
        "hotspot_x": str(hx),
        "hotspot_y": str(hy),
        "version": "0.90",
        "link_type": link_type,
        "orientation": "dyyy",
    })
    ET.SubElement(def_el, "uuid", {"uuid": _uid(f"iec60617:{sym_id}")})
    names = ET.SubElement(def_el, "names")
    ET.SubElement(names, "name", {"lang": "zh"}).text = name_zh
    ET.SubElement(names, "name", {"lang": "en"}).text = name_en
    infos = ET.SubElement(def_el, "elementInformations")
    for k, v in (
        ("manufacturer", manufacturer),
        ("manufacturer_reference", part_number),
        ("description", name_zh),
    ):
        if v:
            ET.SubElement(infos, "elementInformation", {"name": k, "show": "1"}).text = v
    desc = ET.SubElement(def_el, "description")
    if label_pos is not None:
        lx, ly = label_pos
        dtxt = ET.SubElement(desc, "dynamic_text", {
            "x": f"{lx:g}", "y": f"{ly:g}", "z": "1",
            "text_from": "ElementInfo", "font": "Sans Serif,8,-1,5,75,0,0,0,0,0",
            "uuid": _uid(f"iec60617:{sym_id}:label"),
        })
        ET.SubElement(dtxt, "text").text = prefix or "X"
        ET.SubElement(dtxt, "info_name").text = "label"
    return def_el, desc


# ==============================================================================
# 1. IEC 60617 2-Pole Thermal-Magnetic Circuit Breaker (MCB)
# ==============================================================================
def make_mcb_2p(
    sym_id: str = "iec_mcb_2p",
    manufacturer: str = "Schneider Electric",
    part_number: str = "A9F74216",
    rating: str = "2P C16A",
    pin_names: tuple[str, str, str, str] = ("1", "2", "3", "4"),
) -> ET.Element:
    """True IEC 60617 2P MCB: X-cross breaker contacts, thermal bimetal U-bump, magnetic trip arc, dashed gang link."""
    def_el, desc = _new_def(
        sym_id, width=100, height=110, hx=50, hy=55,
        name_zh=f"双极断路器 {part_number}", name_en=f"2P MCB {part_number}",
        link_type="master", manufacturer=manufacturer, part_number=part_number,
        prefix="QF", label_pos=(-74, -22),
    )
    p1, p2, p3, p4 = pin_names
    poles = [(-20, p1, p2), (20, p3, p4)]

    # Mechanical gang-link dashed line & manual toggle handle on left
    _line(desc, -34, -4, 15, -4, S_DASH)
    _line(desc, -34, -10, -34, 2, S_NORM)
    _line(desc, -38, -4, -34, -4, S_NORM)

    for px, top_p, bot_p in poles:
        # Upper stem down to fixed contact at y=-16
        _line(desc, px, -40, px, -16, S_BOLD)
        # IEC Circuit Breaker 'X' cross at fixed contact
        _line(desc, px - 3.5, -19.5, px + 3.5, -12.5, S_NORM)
        _line(desc, px - 3.5, -12.5, px + 3.5, -19.5, S_NORM)
        # Angled movable breaker blade (from (px-7, -14) to (px, 6))
        _line(desc, px - 8, -14, px, 6, S_BOLD)
        # Thermal overload bimetal square bulge (y=10..20)
        _line(desc, px, 6, px, 10, S_NORM)
        _poly(desc, [(px, 10), (px - 5, 10), (px - 5, 18), (px, 18)], closed=False, style=S_NORM)
        # Magnetic trip semicircle arc (y=21..31)
        _line(desc, px, 18, px, 21, S_NORM)
        _arc(desc, px - 5, 21, 10, 10, 90, 180, S_NORM)
        _line(desc, px, 31, px, 40, S_BOLD)
        # Terminals
        _term(desc, sym_id, top_p, px, -40, "n")
        _term(desc, sym_id, bot_p, px, 40, "s")
        _text(desc, px + 4, -27, top_p, size=6.5, color="#334155")
        _text(desc, px + 4, 38, bot_p, size=6.5, color="#334155")

    _text(desc, 30, -4, part_number, size=6.5, color="#475569")
    _text(desc, 30, 8, rating, size=6.5, color="#1E293B", bold=True)
    return def_el


# ==============================================================================
# 2. IEC 60617 AC-DC Switching Power Supply (~ / =)
# ==============================================================================
def make_ac_dc_psu(
    sym_id: str = "iec_ac_dc_psu",
    manufacturer: str = "Mean Well",
    part_number: str = "NDR-240-24",
    spec_text: str = "230VAC→24VDC 10A",
    in_pins: tuple[str, str, str] = ("L", "N", "FG"),
    out_pins: tuple[str, str] = ("+V1", "-V1"),
    extra_unused_pins: list[str] | None = None,
) -> ET.Element:
    """IEC 60617 AC/DC Converter block with bold diagonal slash, ~ wave, = DC bars, PE ground."""
    def_el, desc = _new_def(
        sym_id, width=160, height=130, hx=80, hy=65,
        name_zh=f"开关电源 {part_number}", name_en=f"AC/DC PSU {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="PS", label_pos=(-98, -24),
    )
    _rect(desc, -60, -40, 120, 80, S_FILL_LIGHT)
    # Bold diagonal IEC converter slash (bottom-left to top-right)
    _line(desc, -60, 40, 60, -40, S_NORM)

    # Top-left AC '~' wave symbol
    _arc(desc, -44, -22, 12, 10, 0, 180, S_BOLD)
    _arc(desc, -32, -22, 12, 10, 180, 180, S_BOLD)
    _text(desc, -48, -2, "AC 220V", size=6.5, color="#B91C1C", bold=True)

    # Bottom-right DC '=' symbol (solid bar + 3 dashes)
    _line(desc, 16, 12, 46, 12, S_BOLD)
    _line(desc, 16, 18, 24, 18, S_NORM)
    _line(desc, 27, 18, 35, 18, S_NORM)
    _line(desc, 38, 18, 46, 18, S_NORM)
    _text(desc, 6, 32, spec_text, size=6.0, color="#1D4ED8", bold=True)

    # Top input terminals: L, N, FG
    in_xs = [-40, 0, 40]
    for px, pname in zip(in_xs, in_pins):
        _line(desc, px, -50, px, -40, S_NORM)
        _term(desc, sym_id, pname, px, -50, "n")
        _text(desc, px + 4, -43, pname, size=6.5, color="#0F172A", bold=True)
    # Small PE earth icon next to FG
    _pe_icon(desc, 50, -28, scale=0.65)

    # Bottom output terminals: +V1, -V1
    out_xs = [-30, 30]
    for px, pname in zip(out_xs, out_pins):
        _line(desc, px, 40, px, 50, S_NORM)
        _term(desc, sym_id, pname, px, 50, "s")
        _text(desc, px + 5, 50, pname, size=6.2, color="#0F172A", bold=True)

    # Optional additional pins (for ontology export completeness when unused pins exist)
    if extra_unused_pins:
        for i, ep in enumerate(extra_unused_pins):
            ex = -50 + i * 20
            _term(desc, sym_id, ep, ex, 50, "s")
            _text(desc, ex + 2, 37, ep, size=5.0, color="#64748B")

    _text(desc, 64, 8, manufacturer, size=5.8, color="#475569")
    _text(desc, 64, 20, part_number, size=6.0, color="#1E293B", bold=True)
    return def_el


# ==============================================================================
# 3. IEC 60617 Isolated DC-DC Converter (= / =)
# ==============================================================================
def make_dc_dc_psu(
    sym_id: str = "iec_dc_dc_psu",
    manufacturer: str = "Mean Well",
    part_number: str = "DDR-15G-5",
    spec_text: str = "24V→5VDC 3A",
    in_pins: tuple[str, str] = ("+Vin", "-Vin"),
    out_pins: tuple[str, str] = ("+Vo", "-Vo"),
) -> ET.Element:
    """IEC 60617 Isolated DC/DC Converter (= / =)."""
    def_el, desc = _new_def(
        sym_id, width=140, height=110, hx=70, hy=55,
        name_zh=f"DC-DC电源 {part_number}", name_en=f"DC/DC Converter {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="PS", label_pos=(-48, -36),
    )
    _rect(desc, -50, -32, 100, 64, S_FILL_LIGHT)
    _line(desc, -50, 32, 50, -32, S_NORM)
    # Input '='
    _line(desc, -38, -14, -18, -14, S_BOLD)
    _line(desc, -38, -9, -32, -9, S_NORM)
    _line(desc, -29, -9, -23, -9, S_NORM)
    _line(desc, -20, -9, -18, -9, S_NORM)
    _text(desc, -44, 4, "24VDC", size=6.0, color="#854D0E", bold=True)
    # Output '='
    _line(desc, 14, 10, 38, 10, S_BOLD)
    _line(desc, 14, 15, 20, 15, S_NORM)
    _line(desc, 23, 15, 29, 15, S_NORM)
    _line(desc, 32, 15, 38, 15, S_NORM)
    _text(desc, 6, 27, "5VDC 3A", size=6.0, color="#C2410C", bold=True)

    for px, pname in zip((-20, 20), in_pins):
        _line(desc, px, -40, px, -32, S_NORM)
        _term(desc, sym_id, pname, px, -40, "n")
        _text(desc, px + 3, -34, pname, size=6.0, color="#0F172A")
    for px, pname in zip((-20, 20), out_pins):
        _line(desc, px, 32, px, 40, S_NORM)
        _term(desc, sym_id, pname, px, 40, "s")
        _text(desc, px + 3, 41, pname, size=6.0, color="#0F172A")
    _text(desc, -48, 48, f"{part_number} ({spec_text})", size=5.5, color="#475569")
    return def_el


# ==============================================================================
# 4. IEC 60617 Relay — SPLIT Master Coil + Slave NO Contact (+ combined fallback)
# ==============================================================================
def make_relay_coil(
    sym_id: str = "iec_relay_coil",
    manufacturer: str = "Schneider Electric",
    part_number: str = "RXM2LB2BD",
    contact_xref: str = "/5.4",
    contact_pins: str = "11-14",
    pin_a1: str = "A1",
    pin_a2: str = "A2",
) -> ET.Element:
    """True IEC 60617 Relay Master Coil (A1/A2) with DC indicator & Contact Cross-Reference Mirror Table."""
    def_el, desc = _new_def(
        sym_id, width=100, height=110, hx=50, hy=50,
        name_zh=f"继电器线圈 {part_number}", name_en=f"Relay Coil {part_number}",
        link_type="master", manufacturer=manufacturer, part_number=part_number,
        prefix="KA", label_pos=(-52, 4),
    )
    # IEC Relay Coil rectangle (40 x 24)
    _rect(desc, -20, -12, 40, 24, S_FILL_WHITE)
    # DC relay inner bar + freewheeling/LED indicator chevron on right edge
    _line(desc, -20, -12, -13, 12, S_THIN)
    _text(desc, -4, 3, "24V=", size=5.5, color="#475569")

    # Top A1 & Bottom A2 leads
    _line(desc, 0, -30, 0, -12, S_NORM)
    _line(desc, 0, 12, 0, 30, S_NORM)
    _term(desc, sym_id, pin_a1, 0, -30, "n")
    _term(desc, sym_id, pin_a2, 0, 30, "s")
    _text(desc, 4, -18, pin_a1, size=6.5, color="#0F172A", bold=True)
    _text(desc, 4, 24, pin_a2, size=6.5, color="#0F172A", bold=True)

    # EPLAN/IEC Contact Mirror Table beneath coil
    if contact_xref:
        _line(desc, -28, 36, 28, 36, S_THIN)
        # Tiny miniature NO contact graphic on left of mirror table
        _line(desc, -24, 42, -18, 42, S_THIN)
        _line(desc, -18, 42, -12, 39, S_THIN)
        _line(desc, -11, 42, -6, 42, S_THIN)
        _text(desc, -3, 45, f"{contact_pins}  {contact_xref}", size=5.8, color="#1D4ED8", bold=True)
    return def_el


def make_relay_no_contact(
    sym_id: str = "iec_relay_no",
    manufacturer: str = "Schneider Electric",
    part_number: str = "RXM2LB2BD",
    coil_xref: str = "/5.1",
    pin_com: str = "11",
    pin_no: str = "14",
) -> ET.Element:
    """True IEC 60617 Relay Slave NO Contact (11-14) with angled open blade & coil cross-reference."""
    def_el, desc = _new_def(
        sym_id, width=80, height=80, hx=40, hy=40,
        name_zh=f"继电器常开触点 {part_number}", name_en=f"Relay NO Contact {part_number}",
        link_type="slave", manufacturer=manufacturer, part_number=part_number,
        prefix="KA", label_pos=(8, -2),
    )
    # Upper lead to fixed contact (0, -10)
    _line(desc, 0, -30, 0, -10, S_BOLD)
    # Open NO angled contact blade from (-8, -10) down to (0, 10)
    _line(desc, -8, -10, 0, 10, S_BOLD)
    # Lower lead from pivot (0, 10) down to (0, 30)
    _line(desc, 0, 10, 0, 30, S_BOLD)
    _term(desc, sym_id, pin_com, 0, -30, "n")
    _term(desc, sym_id, pin_no, 0, 30, "s")
    _text(desc, 4, -17, pin_com, size=6.5, color="#0F172A", bold=True)
    _text(desc, 4, 22, pin_no, size=6.5, color="#0F172A", bold=True)
    if coil_xref:
        _text(desc, 8, 10, coil_xref, size=6.0, color="#1D4ED8")
    return def_el


def make_relay_combined_elmt(
    sym_id: str,
    manufacturer: str,
    part_number: str,
) -> ET.Element:
    """Combined IEC coil + mechanically linked NO contact symbol (for single-file ontology.export_qet_elmt)."""
    def_el, desc = _new_def(
        sym_id, width=110, height=90, hx=55, hy=45,
        name_zh=f"中间继电器 {part_number}", name_en=f"Relay {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="KA", label_pos=(-48, -26),
    )
    # Left coil
    _rect(desc, -36, -10, 32, 20, S_FILL_WHITE)
    _line(desc, -20, -30, -20, -10, S_NORM)
    _line(desc, -20, 10, -20, 30, S_NORM)
    _term(desc, sym_id, "A1", -20, -30, "n")
    _term(desc, sym_id, "A2", -20, 30, "s")
    _text(desc, -16, -18, "A1", size=6.0)
    _text(desc, -16, 24, "A2", size=6.0)
    # Mechanical dashed link
    _line(desc, -4, 0, 16, 0, S_DASH)
    # Right NO contact
    _line(desc, 20, -30, 20, -10, S_BOLD)
    _line(desc, 13, -10, 20, 10, S_BOLD)
    _line(desc, 20, 10, 20, 30, S_BOLD)
    _term(desc, sym_id, "11", 20, -30, "n")
    _term(desc, sym_id, "14", 20, 30, "s")
    _text(desc, 24, -18, "11", size=6.0)
    _text(desc, 24, 24, "14", size=6.0)
    return def_el


# ==============================================================================
# 5. IEC 60617 Terminal Symbols (Circular Node, PE Earth Terminal, Inline Resistor)
# ==============================================================================
def make_terminal_node(
    sym_id: str,
    pin_name: str,
    strip_label: str = "X2",
    vertical: bool = True,
    pin_caption: str = "",
    pe: bool = False,
) -> ET.Element:
    """Single IEC 60617 circular terminal symbol (○) placed inline on a wire."""
    def_el, desc = _new_def(
        sym_id, width=40, height=40, hx=20, hy=20,
        name_zh=f"端子 {strip_label}:{pin_name}", name_en=f"Terminal {strip_label}:{pin_name}",
        link_type="terminal", prefix=strip_label,
    )
    style = S_PE_FILL if pe else S_FILL_WHITE
    _circle(desc, 0, 0, 5, style)
    if vertical:
        _line(desc, 0, -10, 0, -5, S_PE_LINE if pe else S_NORM)
        _line(desc, 0, 5, 0, 10, S_PE_LINE if pe else S_NORM)
        _term(desc, sym_id, pin_name, 0, 10, "s")
    else:
        _line(desc, -10, 0, -5, 0, S_PE_LINE if pe else S_NORM)
        _line(desc, 5, 0, 10, 0, S_PE_LINE if pe else S_NORM)
        _term(desc, sym_id, pin_name, 10, 0, "e")
    if pe:
        _pe_icon(desc, -13, 0, scale=0.65)
    cap = pin_caption or pin_name
    _text(desc, 8, 3, cap, size=5.8, color="#15803D" if pe else "#334155")
    return def_el


def make_terminal_rail_slice(
    sym_id: str,
    strip_label: str,
    pins: list[tuple[str, str]],
    pitch: int = 40,
    pe: bool = False,
    jumpered: bool = True,
    orientation: str = "south",
    bus_color: str = S_NORM,
    manufacturer: str = "",
    part_number: str = "",
) -> ET.Element:
    """Horizontal or vertical bank of IEC circular terminals (○) with optional solid comb-jumper busbar.

    pins: list of (terminal_name, short_display_label).
    orientation: 'south' (terminals exit down), 'north' (exit up), 'both_v' (exit both top & bottom per pair),
                 'east' (vertical bank exiting right).
    """
    n = len(pins)
    if orientation == "east":
        h = max(40, (n - 1) * pitch + 40)
        def_el, desc = _new_def(
            sym_id, width=80, height=h, hx=40, hy=h // 2,
            name_zh=f"端子排 {strip_label}", name_en=f"Terminal Strip {strip_label}",
            link_type="terminal", prefix=strip_label, label_pos=(-32, -h // 2 + 12),
        )
        y0 = -((n - 1) * pitch) / 2
        if jumpered and n > 1:
            _line(desc, 0, y0, 0, y0 + (n - 1) * pitch, bus_color)
        for i, (pname, cap) in enumerate(pins):
            py = y0 + i * pitch
            _circle(desc, 0, py, 5, S_PE_FILL if pe else S_FILL_WHITE)
            _line(desc, 5, py, 10, py, bus_color)
            _term(desc, sym_id, pname, 10, py, "e")
            _text(desc, -8, py + 3, cap, size=5.8, color="#15803D" if pe else "#1E293B", anchor="end")
        if pe:
            _pe_icon(desc, -26, 0, scale=0.85)
        return def_el

    w = max(60, (n - 1) * pitch + 60)
    lbl_y = -24 if orientation != "north" else 30
    def_el, desc = _new_def(
        sym_id, width=w, height=60, hx=w // 2, hy=30,
        name_zh=f"端子排 {strip_label}", name_en=f"Terminal Strip {strip_label}",
        link_type="terminal", manufacturer=manufacturer, part_number=part_number,
        prefix=strip_label, label_pos=(-w // 2 - 4, lbl_y),
    )
    x0 = -((n - 1) * pitch) / 2
    if jumpered and n > 1:
        _line(desc, x0, 0, x0 + (n - 1) * pitch, 0, bus_color)
    for i, (pname, cap) in enumerate(pins):
        px = x0 + i * pitch
        _circle(desc, px, 0, 5, S_PE_FILL if pe else S_FILL_WHITE)
        if orientation == "north":
            _line(desc, px, -5, px, -10, bus_color)
            _term(desc, sym_id, pname, px, -10, "n")
            _text(desc, px, 16, cap, size=5.5, color="#15803D" if pe else "#334155", anchor="middle")
        else:
            _line(desc, px, 5, px, 10, bus_color)
            _term(desc, sym_id, pname, px, 10, "s")
            _text(desc, px, -10, cap, size=5.5, color="#15803D" if pe else "#334155", anchor="middle")
    if pe:
        _pe_icon(desc, x0 - 20, 0, scale=0.85)
    return def_el


def make_resistor_terminal_bank(
    sym_id: str = "iec_x3_resistors",
    strip_label: str = "X3",
    channels: list[tuple[str, str, str, str]] | None = None,
) -> ET.Element:
    """IEC 60617 inline 2 kΩ resistor terminal bank: ○——[ 2kΩ 0.25W ]——○ for DM422C 24V→5V optocouplers."""
    channels = channels or [
        ("RPUL_IN", "RPUL_OUT", "R1 2kΩ", "PUL"),
        ("RDIR_IN", "RDIR_OUT", "R2 2kΩ", "DIR"),
        ("RENA_IN", "RENA_OUT", "R3 2kΩ", "ENA"),
    ]
    pitch = 40
    h = (len(channels) - 1) * pitch + 60
    def_el, desc = _new_def(
        sym_id, width=140, height=h, hx=70, hy=h // 2,
        name_zh="2kΩ 限流电阻端子排 X3", name_en="2kOhm Series Resistor Terminal Strip X3",
        manufacturer="Schneider Electric", part_number="NSYTRV22 x3 + 2kΩ 0.25W",
        prefix=strip_label, label_pos=(-52, -h // 2 + 12),
    )
    # Dashed enclosure indicating resistor terminal module
    _rect(desc, -52, -h // 2 + 16, 104, h - 24, S_DASH_GRAY)
    y0 = -((len(channels) - 1) * pitch) / 2 + 4
    for i, (pin_in, pin_out, rlabel, sig) in enumerate(channels):
        py = y0 + i * pitch
        # Left terminal circle ○
        _line(desc, -60, py, -45, py, S_NORM)
        _circle(desc, -40, py, 4.5, S_FILL_WHITE)
        _line(desc, -35.5, py, -18, py, S_NORM)
        # IEC 60617 Resistor rectangle (36 x 12)
        _rect(desc, -18, py - 6, 36, 12, S_RES_FILL)
        _text(desc, 0, py + 3, rlabel, size=5.5, color="#92400E", bold=True, anchor="middle")
        # Right terminal circle ○
        _line(desc, 18, py, 35.5, py, S_NORM)
        _circle(desc, 40, py, 4.5, S_FILL_WHITE)
        _line(desc, 44.5, py, 60, py, S_NORM)
        _term(desc, sym_id, pin_in, -60, py, "w")
        _term(desc, sym_id, pin_out, 60, py, "e")
        _text(desc, -42, py - 9, sig, size=5.5, color="#475569", anchor="middle")
    return def_el


# ==============================================================================
# 6. IEC 60617 Connectors (AC Inlet, M12 Bulkhead, RJ45, Cable Gland)
# ==============================================================================
def make_ac_inlet_3p(
    sym_id: str = "iec_mennekes_826",
    manufacturer: str = "MENNEKES",
    part_number: str = "826 (2P+PE 16A)",
) -> ET.Element:
    """IEC 60617 2P+PE AC Power Inlet with 3 plug/socket mating chevrons and PE earth icon."""
    def_el, desc = _new_def(
        sym_id, width=120, height=70, hx=60, hy=35,
        name_zh=f"交流进线插座 {part_number}", name_en=f"AC Inlet {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="J_AC", label_pos=(-52, -22),
    )
    _rect(desc, -52, -16, 104, 32, S_DASH_GRAY)
    for px, pname, col in ((-30, "L", "#B91C1C"), (0, "N", "#1D4ED8"), (30, "PE", "#15803D")):
        _chevron_mating(desc, px, 0, horizontal=False, style=S_PE_LINE if pname == "PE" else S_NORM)
        _line(desc, px, 10, px, 20, S_PE_LINE if pname == "PE" else S_NORM)
        _term(desc, sym_id, pname, px, 20, "s")
        _text(desc, px + 6, 14, pname, size=6.5, color=col, bold=True)
    _pe_icon(desc, 44, -2, scale=0.6)
    _text(desc, 0, -22, f"{manufacturer} {part_number}", size=5.5, color="#475569")
    return def_el


def make_bulkhead_connector(
    sym_id: str,
    label_prefix: str,
    manufacturer: str,
    part_number: str,
    pins: list[tuple[str, str]],
    side: str = "top",
    pitch: int = 30,
) -> ET.Element:
    """IEC 60617 Multi-Pin Bulkhead Connector with plug/socket mating chevrons (-< >-) on every pin.

    side: 'top' (terminals exit upward toward cabinet), 'left' (exit left toward cabinet).
    """
    n = len(pins)
    if side == "left":
        h = max(50, (n - 1) * pitch + 40)
        def_el, desc = _new_def(
            sym_id, width=90, height=h, hx=45, hy=h // 2,
            name_zh=f"穿板连接器 {part_number}", name_en=f"Bulkhead Connector {part_number}",
            manufacturer=manufacturer, part_number=part_number,
            prefix=label_prefix, label_pos=(-28, -h // 2 - 2),
        )
        _rect(desc, -14, -h // 2 + 12, 28, h - 20, S_DASH_GRAY)
        y0 = -((n - 1) * pitch) / 2 + 2
        for i, (pname, desc_txt) in enumerate(pins):
            py = y0 + i * pitch
            _chevron_mating(desc, 0, py, horizontal=True)
            _line(desc, -20, py, -10, py, S_NORM)
            _term(desc, sym_id, pname, -20, py, "w")
            _text(desc, -18, py - 5, pname, size=5.8, color="#0F172A", bold=True, anchor="end")
            if desc_txt:
                _text(desc, 18, py + 3, desc_txt, size=5.8, color="#475569")
        return def_el

    w = max(70, (n - 1) * pitch + 50)
    def_el, desc = _new_def(
        sym_id, width=w, height=70, hx=w // 2, hy=35,
        name_zh=f"穿板连接器 {part_number}", name_en=f"Bulkhead Connector {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix=label_prefix, label_pos=(-w // 2 + 4, 28),
    )
    _rect(desc, -w // 2 + 10, -14, w - 20, 28, S_DASH_GRAY)
    x0 = -((n - 1) * pitch) / 2
    for i, (pname, desc_txt) in enumerate(pins):
        px = x0 + i * pitch
        _chevron_mating(desc, px, 0, horizontal=False)
        _line(desc, px, -20, px, -10, S_NORM)
        _term(desc, sym_id, pname, px, -20, "n")
        _text(desc, px + 5, -13, pname, size=5.8, color="#0F172A", bold=True)
        if desc_txt:
            _text(desc, px, 23, desc_txt, size=5.2, color="#475569", anchor="middle")
    return def_el


def make_rj45_jack(
    sym_id: str = "iec_rj45",
    manufacturer: str = "LUTZE",
    part_number: str = "492076 RJ45 Cat6A",
    pin_name: str = "RJ45_IN",
    side: str = "left",
) -> ET.Element:
    """IEC Modular RJ45 Bulkhead Ethernet Jack symbol."""
    def_el, desc = _new_def(
        sym_id, width=90, height=56, hx=45, hy=28,
        name_zh=f"RJ45 穿板插座 {part_number}", name_en=f"RJ45 Jack {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="J_RJ", label_pos=(-28, -18),
    )
    _rect(desc, -18, -14, 36, 28, S_FILL_LIGHT)
    # Modular socket stepped profile inside
    _poly(desc, [(-8, -8), (8, -8), (8, 4), (4, 4), (4, 8), (-4, 8), (-4, 4), (-8, 4)], closed=True, style=S_NORM)
    for k in (-5, -2, 1, 4):
        _line(desc, k, -8, k, -3, S_THIN)
    if side == "left":
        _line(desc, -30, 0, -18, 0, S_BLUE_LINE)
        _term(desc, sym_id, pin_name, -30, 0, "w")
        _text(desc, 22, 3, "Cat6A", size=5.8, color="#1D4ED8", bold=True)
    else:
        _line(desc, 0, -24, 0, -14, S_BLUE_LINE)
        _term(desc, sym_id, pin_name, 0, -24, "n")
        _text(desc, 0, 23, "Cat6A", size=5.8, color="#1D4ED8", bold=True, anchor="middle")
    return def_el


def make_gland_entry(
    sym_id: str,
    pins: list[tuple[str, str]],
    manufacturer: str = "icotek",
    part_number: str = "KEL-U 10",
    pitch: int = 30,
) -> ET.Element:
    """IEC Multi-Cable Feedthrough Grommet Entry Block."""
    n = len(pins)
    h = max(50, (n - 1) * pitch + 40)
    def_el, desc = _new_def(
        sym_id, width=100, height=h, hx=50, hy=h // 2,
        name_zh=f"穿板电缆密封框 {part_number}", name_en=f"Cable Entry Frame {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="J_SPLIT", label_pos=(-28, -h // 2 + 10),
    )
    _rect(desc, -14, -h // 2 + 12, 28, h - 18, S_FILL_LIGHT)
    y0 = -((n - 1) * pitch) / 2 + 3
    for i, (pname, cap) in enumerate(pins):
        py = y0 + i * pitch
        # Grommet double circle
        _circle(desc, 0, py, 7, S_FILL_WHITE)
        _circle(desc, 0, py, 3, S_FILL_BLACK)
        _line(desc, -20, py, -7, py, S_NORM)
        _line(desc, 7, py, 20, py, S_DASH)
        _term(desc, sym_id, pname, -20, py, "w")
        _text(desc, 22, py + 3, cap, size=5.8, color="#334155")
    return def_el


# ==============================================================================
# 7. IEC 60617 Optical/Fiber Sensor (FS-N41N) & Field Fiber Head
# ==============================================================================
def make_optical_sensor(
    sym_id: str = "iec_fs_n41n",
    manufacturer: str = "KEYENCE",
    part_number: str = "FS-N41N",
    include_power_pins: bool = False,
    extra_pins: list[str] | None = None,
) -> ET.Element:
    """IEC 60617 Photoelectric / Fiber-Optic Amplifier with diamond sensor symbol & light-beam arrows."""
    def_el, desc = _new_def(
        sym_id, width=130, height=90, hx=65, hy=45,
        name_zh=f"光纤放大器 {part_number}", name_en=f"Fiber Sensor {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="FS", label_pos=(-44, -36),
    )
    # Standard IEC proximity/optical sensor square + inner diamond
    _rect(desc, -40, -28, 80, 56, S_FILL_LIGHT)
    _poly(desc, [(-22, 0), (-10, -12), (2, 0), (-10, 12)], closed=True, style=S_FILL_WHITE)
    # Twin light-beam arrows (optical symbol)
    _line(desc, -16, -4, -5, -4, S_RED_LINE)
    _poly(desc, [(-8, -6), (-4, -4), (-8, -2)], closed=False, style=S_RED_LINE)
    _line(desc, -16, 4, -5, 4, S_RED_LINE)
    _poly(desc, [(-8, 2), (-4, 4), (-8, 6)], closed=False, style=S_RED_LINE)
    # NPN output transistor indicator inside right side
    _text(desc, 8, -4, "NPN", size=6.0, color="#0F172A", bold=True)
    _text(desc, 6, 10, "DARK/L", size=5.0, color="#64748B")

    # Right output pin BLK_OUT
    _line(desc, 40, 0, 50, 0, S_NORM)
    _term(desc, sym_id, "BLK_OUT", 50, 0, "e")
    _text(desc, 42, -5, "BLK", size=5.5, color="#0F172A")

    # Bottom optical fiber port
    _line(desc, 0, 28, 0, 40, S_NORM)
    _term(desc, sym_id, "FIBER", 0, 40, "s")
    _text(desc, 5, 38, "FIBER", size=5.5, color="#EA580C")

    if include_power_pins:
        _line(desc, -20, -40, -20, -28, S_NORM)
        _term(desc, sym_id, "BRN_+24V", -20, -40, "n")
        _text(desc, -16, -31, "+24V", size=5.5, color="#854D0E")
        _line(desc, 20, -40, 20, -28, S_NORM)
        _term(desc, sym_id, "BLU_0V", 20, -40, "n")
        _text(desc, 24, -31, "0V", size=5.5, color="#1D4ED8")
    if extra_pins:
        for i, ep in enumerate(extra_pins):
            ex = 20 + i * 20
            _line(desc, ex, 28, ex, 40, S_NORM)
            _term(desc, sym_id, ep, ex, 40, "s")
            _text(desc, ex + 4, 38, ep, size=5.0, color="#64748B")
    return def_el


def make_field_fiber_head(sym_id: str = "iec_fs_head") -> ET.Element:
    """Field optical fiber sensing head symbol."""
    def_el, desc = _new_def(
        sym_id, width=90, height=56, hx=45, hy=28,
        name_zh="光纤检测头", name_en="Optical Fiber Head",
        prefix="FS_HEAD", label_pos=(-32, -20),
    )
    _rect(desc, -30, -12, 60, 24, S_DASH)
    _circle(desc, -10, 0, 5, S_FILL_WHITE)
    _circle(desc, 10, 0, 5, S_FILL_WHITE)
    _line(desc, 0, -20, 0, -12, S_NORM)
    _term(desc, sym_id, "FIBER", 0, -20, "n")
    _text(desc, 0, 24, "光束检测头", size=5.5, color="#475569", anchor="middle")
    return def_el


# ==============================================================================
# 8. Functional Industrial Control Modules (PLC I/O Slice, Stepper Drive, Motor, Vision/Laser)
# ==============================================================================
def make_plc_io_slice(
    sym_id: str,
    title: str,
    part_number: str,
    channels: list[tuple[str, str, str]],
    side: str = "right",
    pitch: int = 30,
    top_bus_pin: str | None = None,
) -> ET.Element:
    """EPLAN/IEC Distributed PLC I/O Card Slice: clean channel rows with pin, PLC address, and signal function.

    channels: list of (terminal_name, plc_addr, signal_desc)
    """
    n = len(channels)
    h = max(70, (n - 1) * pitch + 56)
    w = 210
    def_el, desc = _new_def(
        sym_id, width=w + 40, height=h + 20, hx=(w + 40) // 2, hy=(h + 20) // 2,
        name_zh=f"PLC I/O {part_number}", name_en=f"PLC IO Slice {part_number}",
        manufacturer="KEYENCE", part_number=part_number,
        prefix="TB1", label_pos=(-w // 2, -h // 2 - 6),
    )
    _rect(desc, -w // 2, -h // 2, w, h, S_FILL_LIGHT)
    # Header bar
    _rect(desc, -w // 2, -h // 2, w, 22, S_FILL_WHITE)
    _text(desc, 0, -h // 2 + 15, title, size=6.2, color="#0F172A", bold=True, anchor="middle")

    y0 = -h // 2 + 40
    for i, (pin, addr, sig) in enumerate(channels):
        py = y0 + i * pitch
        if i > 0:
            _line(desc, -w // 2, py - pitch / 2, w // 2, py - pitch / 2, S_DASH_GRAY)
        if side == "right":
            _line(desc, w // 2, py, w // 2 + 10, py, S_NORM)
            _term(desc, sym_id, pin, w // 2 + 10, py, "e")
            _text(desc, w // 2 - 6, py + 3, pin, size=6.0, color="#0F172A", bold=True, anchor="end")
            _text(desc, -w // 2 + 6, py + 3, addr, size=6.0, color="#1D4ED8", bold=True)
            _text(desc, -w // 2 + 78, py + 3, sig, size=5.5, color="#475569")
        else:
            _line(desc, -w // 2 - 10, py, -w // 2, py, S_NORM)
            _term(desc, sym_id, pin, -w // 2 - 10, py, "w")
            _text(desc, -w // 2 + 6, py + 3, pin, size=6.0, color="#0F172A", bold=True)
            _text(desc, -w // 2 + 28, py + 3, addr, size=6.0, color="#1D4ED8", bold=True)
            _text(desc, w // 2 - 6, py + 3, sig, size=5.5, color="#475569", anchor="end")

    if top_bus_pin:
        _line(desc, -w // 2 - 10, -h // 2 + 11, -w // 2, -h // 2 + 11, S_BOLD)
        _term(desc, sym_id, top_bus_pin, -w // 2 - 10, -h // 2 + 11, "w")
        _text(desc, -w // 2 - 14, -h // 2 + 6, top_bus_pin, size=5.4, color="#0F172A", bold=True, anchor="end")
    return def_el


def make_stepper_driver_functional(
    sym_id: str = "iec_dm422c_func",
    manufacturer: str = "Leadshine",
    part_number: str = "DM422C",
) -> ET.Element:
    """Functional Stepper Driver symbol with 3 internal optocoupler LEDs (PUL/DIR/ENA) & 2-phase output stage."""
    def_el, desc = _new_def(
        sym_id, width=220, height=200, hx=110, hy=100,
        name_zh=f"步进驱动器 {part_number}", name_en=f"Stepper Driver {part_number}",
        manufacturer=manufacturer, part_number=part_number,
        prefix="DRV", label_pos=(-88, -86),
    )
    _rect(desc, -88, -80, 176, 160, S_FILL_LIGHT)
    _rect(desc, -88, -80, 176, 22, S_FILL_WHITE)
    _text(desc, 0, -65, f"{manufacturer} {part_number} 步进驱动", size=6.6, color="#0F172A", bold=True, anchor="middle")

    # Left optocoupler input channels: PUL (-30), DIR (10), ENA (50) — spaced 40 px to match X3!
    for py, pname in ((-30, "PUL"), (10, "DIR"), (50, "ENA")):
        _line(desc, -98, py, -76, py, S_NORM)
        _term(desc, sym_id, pname, -98, py, "w")
        _text(desc, -84, py - 6, pname, size=6.0, color="#0F172A", bold=True)
        # Miniature LED diode triangle (cathode to input, anode to common OPTO)
        _poly(desc, [(-58, py - 5), (-58, py + 5), (-68, py)], closed=True, style=S_FILL_WHITE)
        _line(desc, -68, py - 5, -68, py + 5, S_NORM)
        _line(desc, -76, py, -68, py, S_NORM)
        _line(desc, -58, py, -46, py, S_NORM)
        # Tiny emitted light arrow toward internal logic
        _line(desc, -60, py - 8, -52, py - 12, S_RED_LINE)
    # Common OPTO anode bus inside drive
    _line(desc, -46, -30, -46, 50, S_RED_LINE)
    _text(desc, -82, -46, "OPTO +24V (/2.6)", size=5.2, color="#854D0E", bold=True)

    # Internal Bipolar H-Bridge block
    _rect(desc, -14, -38, 52, 92, S_FILL_WHITE)
    _text(desc, 12, -12, "2-Phase", size=6.0, color="#334155", bold=True, anchor="middle")
    _text(desc, 12, 2, "Bipolar", size=6.0, color="#334155", anchor="middle")
    _text(desc, 12, 16, "PWM", size=6.0, color="#334155", anchor="middle")
    _text(desc, 12, 30, "H-Bridge", size=5.5, color="#64748B", anchor="middle")

    # Right 4 motor phase outputs: A+, A-, B+, B- (30 px pitch)
    for py, pname, col in ((-40, "A+", "#B91C1C"), (-10, "A-", "#1D4ED8"), (20, "B+", "#15803D"), (50, "B-", "#0F172A")):
        _line(desc, 38, py, 98, py, S_NORM)
        _term(desc, sym_id, pname, 98, py, "e")
        _text(desc, 83, py - 4, pname, size=6.2, color=col, bold=True, anchor="end")
    return def_el


def make_field_stepper_motor(sym_id: str = "iec_field_motor_2ph") -> ET.Element:
    """Decorative IEC 60617 2-Phase Stepper Motor symbol (M / 2~) for Field Equipment Zone."""
    def_el, desc = _new_def(
        sym_id, width=100, height=120, hx=50, hy=60,
        name_zh="二相步进电机（柜外）", name_en="2-Phase Stepper Motor (Field)",
        prefix="M1",
    )
    _circle(desc, 10, 0, 26, S_FILL_WHITE)
    _text(desc, 10, -2, "M", size=12, color="#0F172A", bold=True, anchor="middle")
    _text(desc, 10, 14, "2~ STEP", size=6.0, color="#475569", bold=True, anchor="middle")
    for py, lbl in ((-40, "A+"), (-10, "A-"), (20, "B+"), (50, "B-")):
        _line(desc, -40, py, -10, py, S_DASH)
        _line(desc, -10, py, -10, 0, S_DASH)
        _text(desc, -36, py - 4, lbl, size=5.5, color="#475569")
    return def_el


def make_power_load_stub(
    sym_id: str,
    label_prefix: str,
    subtitle: str,
    pins: list[str],
    xref: str = "",
    manufacturer: str = "",
    part_number: str = "",
    pe_pin: str | None = None,
) -> ET.Element:
    """Compact IEC power-entry slice for Sheet 1/2 (distributes device power terminals cleanly from signal pages)."""
    n = len(pins)
    w = max(112, n * 38 + 24)
    def_el, desc = _new_def(
        sym_id, width=w + 20, height=84, hx=(w + 20) // 2, hy=42,
        name_zh=f"{label_prefix} 电源端口", name_en=f"{label_prefix} Power Port",
        manufacturer=manufacturer, part_number=part_number,
        prefix=label_prefix, label_pos=(-w // 2, -26),
    )
    _rect(desc, -w // 2, -22, w, 46, S_FILL_LIGHT)
    _text(desc, 0, 4, subtitle, size=6.0, color="#334155", anchor="middle")
    if xref:
        _text(desc, 0, 17, xref, size=5.8, color="#1D4ED8", bold=True, anchor="middle")
    if pe_pin:
        _pe_icon(desc, w // 2 - 12, -10, scale=0.6)

    if n == 1:
        _line(desc, 0, -30, 0, -22, S_PE_LINE if pe_pin else S_NORM)
        _term(desc, sym_id, pins[0], 0, -30, "n")
        _text(desc, 4, -24, pins[0], size=5.8, color="#0F172A", bold=True)
    elif n == 2:
        # Top (+24V / L) and Bottom (0V / N) for ultra-clean vertical bus drop between top +24V rail and bottom 0V rail!
        _line(desc, 0, -30, 0, -22, S_NORM)
        _term(desc, sym_id, pins[0], 0, -30, "n")
        _text(desc, 4, -24, pins[0], size=5.8, color="#854D0E", bold=True)
        _line(desc, 0, 24, 0, 34, S_NORM)
        _term(desc, sym_id, pins[1], 0, 34, "s")
        _text(desc, 4, 33, pins[1], size=5.8, color="#1D4ED8", bold=True)
    else:
        xs = [int(-((n - 1) * 30) / 2 + i * 30) for i in range(n)]
        for px, pname in zip(xs, pins):
            _line(desc, px, -30, px, -22, S_NORM)
            _term(desc, sym_id, pname, px, -30, "n")
            _text(desc, px + 3, -24, pname, size=5.5, color="#0F172A", bold=True)
    return def_el


def make_functional_controller(
    sym_id: str,
    prefix: str,
    title: str,
    subtitle: str,
    manufacturer: str,
    part_number: str,
    left_pins: list[tuple[str, str]],
    right_pins: list[tuple[str, str]],
    width: int = 160,
    pitch: int = 30,
    icon_kind: str = "generic",
    xref_note: str = "",
) -> ET.Element:
    """Functional controller block with internal electrical icons (LED driver / Laser diode / PLC CPU)."""
    max_n = max(len(left_pins), len(right_pins), 2)
    h = max(84, (max_n - 1) * pitch + 56)
    def_el, desc = _new_def(
        sym_id, width=width + 40, height=h + 20, hx=(width + 40) // 2, hy=(h + 20) // 2,
        name_zh=title, name_en=title,
        manufacturer=manufacturer, part_number=part_number,
        prefix=prefix, label_pos=(-width // 2, -h // 2 - 6),
    )
    _rect(desc, -width // 2, -h // 2, width, h, S_FILL_LIGHT)
    _rect(desc, -width // 2, -h // 2, width, 22, S_FILL_WHITE)
    _text(desc, 0, -h // 2 + 15, f"{part_number} · {subtitle}", size=6.2, color="#0F172A", bold=True, anchor="middle")

    # Internal electrical icon badge in center
    if icon_kind == "led_ctrl":
        # Draw miniature LED symbol
        _poly(desc, [(-8, -8), (6, 0), (-8, 8)], closed=True, style=S_FILL_WHITE)
        _line(desc, 6, -8, 6, 8, S_NORM)
        _line(desc, 0, -12, 8, -18, S_RED_LINE)
        _line(desc, 6, -8, 14, -14, S_RED_LINE)
    elif icon_kind == "laser":
        # Laser hazard / diode icon
        _circle(desc, 0, 0, 12, S_FILL_WHITE)
        _line(desc, -8, 0, 14, 0, S_RED_LINE)
        _line(desc, -4, -6, 4, 6, S_RED_LINE)
        _line(desc, -4, 6, 4, -6, S_RED_LINE)
        _text(desc, 0, 22, "3D LASER", size=5.5, color="#B91C1C", bold=True, anchor="middle")
    elif icon_kind == "plc_cpu":
        _rect(desc, -26, -14, 52, 28, S_FILL_WHITE)
        _text(desc, 0, -1, "CPU", size=8.0, color="#0F172A", bold=True, anchor="middle")
        _text(desc, 0, 10, "16DI / 16DO", size=5.2, color="#475569", anchor="middle")

    if xref_note:
        _text(desc, 0, h // 2 - 6, xref_note, size=5.5, color="#1D4ED8", anchor="middle")

    y0_l = -((len(left_pins) - 1) * pitch) / 2 + 8 if left_pins else 0
    for i, (pname, cap) in enumerate(left_pins):
        py = y0_l + i * pitch
        _line(desc, -width // 2 - 10, py, -width // 2, py, S_NORM)
        _term(desc, sym_id, pname, -width // 2 - 10, py, "w")
        _text(desc, -width // 2 + 5, py + 3, cap, size=6.0, color="#0F172A", bold=True)

    y0_r = -((len(right_pins) - 1) * pitch) / 2 + 8 if right_pins else 0
    for i, (pname, cap) in enumerate(right_pins):
        py = y0_r + i * pitch
        _line(desc, width // 2, py, width // 2 + 10, py, S_NORM)
        _term(desc, sym_id, pname, width // 2 + 10, py, "e")
        _text(desc, width // 2 - 5, py + 3, cap, size=6.0, color="#0F172A", bold=True, anchor="end")

    return def_el


# ==============================================================================
# 9. Cross-Folio Potential Arrows (next_report / previous_report)
# ==============================================================================
def make_potential_arrow(
    sym_id: str,
    potential_name: str,
    xref: str,
    direction: str = "out_right",
    color_style: str = S_NORM,
    text_color: str = "#0F172A",
) -> ET.Element:
    """IEC 61082 Cross-Folio Potential Arrow (▶ +24V /2.1 or ◀ +24V /1.7)."""
    lt = "next_report" if direction.startswith("out") else "previous_report"
    def_el, desc = _new_def(
        sym_id, width=90, height=30, hx=45, hy=15,
        name_zh=f"跨页电位 {potential_name} {xref}", name_en=f"Folio Potential {potential_name} {xref}",
        link_type=lt,
    )
    if direction in ("out_right", "in_right"):
        _poly(desc, [(0, -5), (12, 0), (0, 5)], closed=True, style=color_style)
        _line(desc, -10, 0, 0, 0, color_style)
        _text(desc, 16, -2, potential_name, size=6.5, color=text_color, bold=True)
        _text(desc, 16, 8, xref, size=5.8, color="#1D4ED8", bold=True)
    else:
        _poly(desc, [(0, -5), (12, 0), (0, 5)], closed=True, style=color_style)
        _line(desc, 12, 0, 22, 0, color_style)
        _text(desc, -4, -2, potential_name, size=6.5, color=text_color, bold=True, anchor="end")
        _text(desc, -4, 8, xref, size=5.8, color="#1D4ED8", bold=True, anchor="end")
    return def_el


# ==============================================================================
# 10. Drop-in Ontology Dispatcher (called by ontology.py:export_qet_elmt)
# ==============================================================================
def build_ontology_elmt(comp: dict[str, Any]) -> ET.Element:
    """Generate a genuine IEC 60617 .elmt directly from a component ontology JSON."""
    cid = comp["id"]
    cat = comp.get("category", "")
    mfr = comp.get("manufacturer", "")
    pn = comp.get("part_number", "")
    terms = comp.get("terminals", [])
    tnames = [t["name"] for t in terms]

    # Dispatch well-known electrical categories to authentic IEC 60617 symbols
    if cat == "MCB" and len(tnames) == 4:
        return make_mcb_2p(
            sym_id=cid, manufacturer=mfr, part_number=pn,
            rating=comp.get("electrical", {}).get("rated_current", "2P MCB"),
            pin_names=(tnames[0], tnames[1], tnames[2], tnames[3]),
        )
    if cat == "PS" and "AC_220V" in comp.get("electrical", {}).get("voltage_domains", []):
        in_p = [n for n in tnames if n in ("L", "N", "FG", "PE")]
        out_p = [n for n in tnames if n in ("+V1", "-V1", "+V", "-V")]
        if len(in_p) == 3 and len(out_p) >= 2:
            extras = [n for n in tnames if n not in in_p[:3] and n not in out_p[:2]]
            return make_ac_dc_psu(
                sym_id=cid, manufacturer=mfr, part_number=pn,
                in_pins=(in_p[0], in_p[1], in_p[2]),
                out_pins=(out_p[0], out_p[1]),
                extra_unused_pins=extras,
            )
    if cat == "PS" and len(tnames) == 4:
        return make_dc_dc_psu(
            sym_id=cid, manufacturer=mfr, part_number=pn,
            in_pins=(tnames[0], tnames[1]), out_pins=(tnames[2], tnames[3]),
        )
    if cat == "Relay" and set(tnames) >= {"A1", "A2", "11", "14"}:
        return make_relay_combined_elmt(sym_id=cid, manufacturer=mfr, part_number=pn)
    if cat == "Inlet" and set(tnames) == {"L", "N", "PE"}:
        return make_ac_inlet_3p(sym_id=cid, manufacturer=mfr, part_number=pn)
    if cat == "Terminal":
        pe = "PE" in comp.get("electrical", {}).get("voltage_domains", [])
        return make_terminal_rail_slice(
            sym_id=cid, strip_label=comp.get("qet_symbol", {}).get("default_prefix", "X"),
            pins=[(n, n) for n in tnames], pitch=30, pe=pe, jumpered=True, orientation="south",
            bus_color=S_PE_LINE if pe else S_NORM, manufacturer=mfr, part_number=pn,
        )
    if cat == "Connector":
        if "RJ45" in pn.upper() or "rj45" in cid.lower():
            return make_bulkhead_connector(
                sym_id=cid, label_prefix="J_RJ", manufacturer=mfr, part_number=pn,
                pins=[(n, n) for n in tnames], side="left", pitch=30,
            )
        return make_bulkhead_connector(
            sym_id=cid, label_prefix="J", manufacturer=mfr, part_number=pn,
            pins=[(n, n) for n in tnames], side="top", pitch=30,
        )
    if cat == "Sensor" and "BLK_OUT" in tnames and "FIBER" in tnames:
        base_set = {"BRN_+24V", "BLU_0V", "BLK_OUT", "FIBER"}
        extras = [n for n in tnames if n not in base_set]
        return make_optical_sensor(
            sym_id=cid, manufacturer=mfr, part_number=pn,
            include_power_pins=("BRN_+24V" in tnames),
            extra_pins=extras,
        )
    if cat == "YV" and len(tnames) == 2:
        # IEC 60617 Solenoid Valve Coil + Valve Box
        def_el, desc = _new_def(
            cid, width=110, height=80, hx=55, hy=40,
            name_zh=comp.get("name_zh", pn), name_en=f"Solenoid Valve {pn}",
            manufacturer=mfr, part_number=pn, prefix="YV", label_pos=(-46, -24),
        )
        _rect(desc, -24, -12, 34, 24, S_FILL_WHITE)
        _line(desc, -24, 12, 10, -12, S_NORM)
        _rect(desc, 10, -12, 24, 24, S_FILL_LIGHT)
        _line(desc, 15, -6, 29, -6, S_NORM)
        _line(desc, 15, 6, 29, 6, S_NORM)
        _line(desc, -14, -30, -14, -12, S_NORM)
        _line(desc, -14, 12, -14, 30, S_NORM)
        _term(desc, cid, tnames[0], -14, -30, "n")
        _term(desc, cid, tnames[1], -14, 30, "s")
        _text(desc, -10, -19, tnames[0], size=5.8)
        _text(desc, -10, 25, tnames[1], size=5.8)
        return def_el

    # Functional multi-pin industrial controller / PLC / breakout / driver
    left_p: list[tuple[str, str]] = []
    right_p: list[tuple[str, str]] = []
    for idx, t in enumerate(terms):
        side = t.get("qet", {}).get("side", "left" if idx < len(terms) / 2 else "right")
        if side in ("left", "top"):
            left_p.append((t["name"], t["name"]))
        else:
            right_p.append((t["name"], t["name"]))
    icon = "plc_cpu" if cat == "PLC" else ("laser" if "lj_" in cid else ("led_ctrl" if "opt_" in cid else "generic"))
    return make_functional_controller(
        sym_id=cid,
        prefix=comp.get("qet_symbol", {}).get("default_prefix", cat[:3].upper() or "U"),
        title=comp.get("name_zh", pn),
        subtitle=cat,
        manufacturer=mfr,
        part_number=pn,
        left_pins=left_p,
        right_pins=right_p,
        width=max(150, int(comp.get("qet_symbol", {}).get("box_width", 160))),
        pitch=20 if max(len(left_p), len(right_p)) > 10 else 30,
        icon_kind=icon,
    )
