#!/usr/bin/env python3
"""Electrical Component Ontology engine: Single Source of Truth for QElectroTech & FreeCAD.

Capabilities:
  1. Load reusable component definitions from library/components/*.json and library/terminations.json.
  2. Resolve cabinet manifests (including composite DIN terminal groups like X0/X1/X2) into
     exact world-frame contact points, entry points, exit vectors, clearances, and termination specs.
  3. Validate wiring tables and QElectroTech (.qet) schematics against electrical & mechanical rules
     (voltage domain isolation, polarity, wire gauge range, termination compatibility, pin capacity).
  4. Export standard QElectroTech (.elmt) symbol files directly from the ontology JSON.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import os
import sys
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any

from asset_locator import resolve_asset_path

SKILL_ROOT = Path(__file__).resolve().parents[1]
LIB_DIR = SKILL_ROOT / "library"
COMP_DIR = LIB_DIR / "components"
TERM_FILE = LIB_DIR / "terminations.json"
DEFAULT_ASSET_ROOT = Path(os.environ["CABINET_ASSET_ROOT"]) if os.environ.get("CABINET_ASSET_ROOT") else None

# Allowed electrical role pairs (order-independent)
ALLOWED_ROLE_PAIRS = {
    frozenset(("ac_l", "ac_l")),
    frozenset(("ac_n", "ac_n")),
    frozenset(("pe", "pe")),
    frozenset(("pe", "fg")),
    frozenset(("fg", "fg")),
    frozenset(("dc_pos", "dc_pos")),
    frozenset(("dc_neg", "dc_neg")),
    frozenset(("dc_do_pnp", "dc_coil_pos")),
    frozenset(("dc_pos", "dc_coil_pos")),
    frozenset(("dc_neg", "dc_coil_neg")),
    frozenset(("dc_do_npn", "dc_coil_neg")),
    # Vision / Motion / 5V Encoder / Isolated Handshake extensions
    frozenset(("dc_5v_pos", "dc_5v_pos")),
    frozenset(("dc_5v_neg", "dc_5v_neg")),
    frozenset(("enc_rs422", "enc_rs422")),
    frozenset(("stepper_pulse", "stepper_pulse")),
    frozenset(("stepper_dir", "stepper_dir")),
    frozenset(("stepper_ena", "stepper_ena")),
    frozenset(("stepper_motor", "stepper_motor")),
    frozenset(("light_trig", "light_trig")),
    frozenset(("light_out", "light_out")),
    frozenset(("cam_trig", "cam_trig")),
    frozenset(("sensor_npn", "sensor_npn")),
    frozenset(("plc_out_iso", "plc_out_iso")),
    frozenset(("plc_in_iso", "plc_in_iso")),
    frozenset(("peer_out_dry", "peer_out_dry")),
    frozenset(("peer_in_coil", "peer_in_coil")),
    frozenset(("ethernet_lan", "ethernet_lan")),
    frozenset(("factory_head_cable", "factory_head_cable")),
    frozenset(("factory_fiber", "factory_fiber")),
    frozenset(("mil34_bus", "mil34_bus")),
}


def load_terminations(path: Path = TERM_FILE) -> dict[str, dict[str, Any]]:
    return json.loads(path.read_text(encoding="utf-8"))


def load_library(comp_dir: Path = COMP_DIR) -> dict[str, dict[str, Any]]:
    lib = {}
    for p in sorted(comp_dir.glob("*.json")):
        data = json.loads(p.read_text(encoding="utf-8"))
        lib[data["id"]] = data
    return lib


def _vec_add(a: list[float], b: list[float]) -> list[float]:
    return [round(a[0] + b[0], 4), round(a[1] + b[1], 4), round(a[2] + b[2], 4)]


def _flip_y_vec(v: list[float]) -> list[float]:
    return [v[0], -v[1], v[2]]


def _file_sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def audit_component_provenance(
    comp: dict[str, Any],
    asset_root: Path | None = None,
    check_geometry: bool = True,
) -> list[str]:
    """Verify a component ontology is backed by a real vendor STEP file and verified datasheet pinout.

    Returns a list of provenance error strings (empty list means verified real-hardware ontology).
    """
    explicit_root = Path(asset_root) if asset_root is not None else DEFAULT_ASSET_ROOT
    cid = comp.get("id", "<unknown>")
    errs: list[str] = []

    prov = comp.get("provenance")
    if not isinstance(prov, dict):
        errs.append(f"{cid}: missing mandatory 'provenance' block")
        return errs

    geo_src = prov.get("geometry_source")
    if geo_src not in ("vendor_step", "vendor_iges", "manual_drawing_step"):
        errs.append(f"{cid}: geometry_source={geo_src!r} (must cite a vendor CAD file or an identified drawing, placeholder blocked)")
    if geo_src == "manual_drawing_step" and not str(prov.get("drawing_source", "")).strip():
        errs.append(f"{cid}: geometry_source='manual_drawing_step' requires non-empty 'drawing_source' citing official PDF")
    if not prov.get("step_verified", False):
        errs.append(f"{cid}: step_verified is False (3D STEP geometry/terminals not verified)")

    rel = str(comp.get("step", {}).get("relative_path", "")).strip()
    if not rel or rel.startswith("parametric:"):
        errs.append(f"{cid}: step.relative_path={rel!r} is parametric/empty instead of real vendor STEP")
    else:
        step_path, _ = resolve_asset_path(rel, explicit_root=explicit_root)
        if step_path is None or not step_path.is_file():
            errs.append(f"{cid}: vendor STEP file not found in execution dir or user asset libraries: {rel}")
        else:
            expected_sha = prov.get("step_sha256")
            if expected_sha:
                actual_sha = _file_sha256(step_path)
                if actual_sha.lower() != str(expected_sha).lower():
                    errs.append(
                        f"{cid}: STEP sha256 mismatch (expected {expected_sha[:12]}..., got {actual_sha[:12]}...)"
                    )

    pin_src = str(prov.get("pinout_source", "")).strip()
    if not prov.get("pinout_verified", False):
        errs.append(f"{cid}: pinout_verified is False (pinout/IO definition not verified against datasheet)")
    if not pin_src or pin_src.lower() in ("tbd", "guess", "unverified", "placeholder", "unknown"):
        errs.append(f"{cid}: pinout_source={pin_src!r} must cite an official manual/datasheet")

    if check_geometry:
        errs.extend(audit_component_3d_geometry(comp))
    return errs


def audit_component_3d_geometry(comp: dict[str, Any]) -> list[str]:
    """Verify 3D terminal exit geometry and prevent front-panel connectors from diving through the housing."""
    cid = comp.get("id", "<unknown>")
    dims = comp.get("dimensions_mm", {})
    w = float(dims.get("width", 0.0))
    h = float(dims.get("height", 0.0))
    depth = float(dims.get("depth", 0.0))
    errs: list[str] = []

    for t in comp.get("terminals", []):
        tname = t.get("name", "?")
        if t.get("port_pending"):
            errs.append(f"{cid}.{tname}: {t['port_pending']}")
            if t.get("contact_point_mm") is None:
                continue
        cp = [float(v) for v in t["contact_point_mm"]]
        ep = [float(v) for v in t["entry_point_mm"]]
        ed = [float(v) for v in t["exit_direction"]]
        wps = [[float(v) for v in wp] for wp in t.get("lead_waypoints_mm", [])]

        # 1. Prevent direct backward-Z dive from front-panel connectors through component body
        # A rear socket at the housing's back plane opens directly into negative Z.
        rear_exit = (t.get("port_face") == "rear" and (abs(cp[2]) <= 0.01 or t.get("connection_geometry") == "integral_lead" and t.get("mating_normal") == ed)
                     and ed == [0, 0, -1] and cp[:2] == ep[:2] and ep[2] < cp[2])
        if t.get("port_face") == "rear" and not wps and not rear_exit:
            errs.append(f"{cid}.{tname}: rear socket requires an outward lead from its rear plane")
        if ep[2] < cp[2] - 0.5 and not wps and not rear_exit:
            errs.append(
                f"{cid}.{tname}: entry_point Z ({ep[2]}) < contact_point Z ({cp[2]}) without lead_waypoints_mm "
                "(front-panel port must exit along +Z first and clear XY footprint before descending in Z)"
            )
        if wps:
            # First waypoint must not move backward in Z from a front-panel connector
            if cp[2] >= depth - 15.0 and wps[0][2] < cp[2] - 0.1:
                errs.append(f"{cid}.{tname}: first lead_waypoint Z ({wps[0][2]}) < contact_point Z ({cp[2]})")
            # Any segment that descends in Z must lie outside the interior XY footprint [-w/2+1, w/2-1] x [-h/2+1, h/2-1]
            pts = [cp, *wps, ep]
            for a, b in zip(pts, pts[1:]):
                if b[2] < a[2] - 0.5:
                    mx = 0.5 * (a[0] + b[0])
                    my = 0.5 * (a[1] + b[1])
                    if (-0.5 * w + 1.0 < mx < 0.5 * w - 1.0) and (-0.5 * h + 1.0 < my < 0.5 * h - 1.0):
                        errs.append(
                            f"{cid}.{tname}: Z-descending lead segment {a}->{b} is inside component XY footprint"
                        )
    return errs


def resolve_manifest(
    manifest_path: Path,
    lib: dict[str, Any] | None = None,
    asset_root: Path | None = None,
) -> dict[str, Any]:
    """Resolve a cabinet manifest JSON into world-frame device specs, terminals, and clearances."""
    lib = lib or load_library()
    manifest = json.loads(Path(manifest_path).read_text(encoding="utf-8"))
    devices: dict[str, dict[str, Any]] = {}

    for tag, spec in manifest["devices"].items():
        pos = [float(v) for v in spec["position_mm"]]
        if "component_id" in spec:
            cid = spec["component_id"]
            if cid not in lib:
                raise KeyError(f"Unknown component_id {cid!r} for device {tag}")
            comp = lib[cid]
            terminals = {}
            overrides = spec.get("terminal_overrides", {})
            for t in comp["terminals"]:
                tcopy = dict(t)
                if t["name"] in overrides:
                    tcopy.update(overrides[t["name"]])
                tcopy["contact_world_mm"] = _vec_add(pos, tcopy["contact_point_mm"]) if tcopy["contact_point_mm"] is not None else None
                tcopy["entry_world_mm"] = _vec_add(pos, tcopy["entry_point_mm"]) if tcopy["entry_point_mm"] is not None else None
                tcopy["lead_waypoints_world_mm"] = [
                    _vec_add(pos, wp) for wp in tcopy.get("lead_waypoints_mm", [])
                ]
                terminals[tcopy["name"]] = tcopy
            devices[tag] = {
                "tag": tag,
                "component_id": cid,
                "manufacturer": comp["manufacturer"],
                "part_number": comp["part_number"],
                "category": comp["category"],
                "position_mm": pos,
                "clearances_mm": comp["clearances_mm"],
                "keepout_zones": comp.get("keepout_zones", []),
                "electrical": comp["electrical"],
                "provenance_errors": audit_component_provenance(comp, asset_root=asset_root, check_geometry=False),
                "terminals": terminals,
            }
        elif "slices" in spec:
            # Composite DIN terminal rail group built from reusable ontology slices
            terminals = {}
            parts = []
            slice_prov_errors: list[str] = []
            seen_slice_cids: set[str] = set()
            max_clear = {"top": 0.0, "bottom": 0.0, "left": 0.0, "right": 0.0, "front": 0.0, "source": ""}
            for sl in spec["slices"]:
                cid = sl["component_id"]
                if cid not in lib:
                    raise KeyError(f"Unknown slice component_id {cid!r} in {tag}")
                comp = lib[cid]
                if cid not in seen_slice_cids:
                    seen_slice_cids.add(cid)
                    slice_prov_errors.extend(audit_component_provenance(comp, asset_root=asset_root, check_geometry=False))
                parts.append(comp["part_number"])
                x_off = float(sl.get("x_offset_mm", 0.0))
                flip_y = bool(sl.get("flip_y", False))
                for k in ("top", "bottom", "left", "right", "front"):
                    max_clear[k] = max(max_clear[k], float(comp["clearances_mm"].get(k, 0.0)))
                max_clear["source"] = comp["clearances_mm"].get("source", "")

                comp_terms = {t["name"]: t for t in comp["terminals"]}
                for pin_alias, pin_cfg in sl["pins"].items():
                    base_name = pin_cfg["base_terminal"]
                    if base_name not in comp_terms:
                        raise KeyError(f"Terminal {base_name!r} not in {cid} for {tag}.{pin_alias}")
                    tcopy = dict(comp_terms[base_name])
                    if tcopy.get("contact_point_mm") is None and tcopy.get("port_pending"):
                        tcopy.update(name=pin_alias, contact_world_mm=None, entry_world_mm=None)
                        for key in ("electrical_role", "voltage_class", "recommended_termination", "max_conductors"):
                            if key in pin_cfg:
                                tcopy[key] = pin_cfg[key]
                        terminals[pin_alias] = tcopy
                        continue
                    cp = list(tcopy["contact_point_mm"])
                    ep = list(tcopy["entry_point_mm"])
                    ex = list(tcopy["exit_direction"])
                    if flip_y:
                        cp = _flip_y_vec(cp)
                        ep = _flip_y_vec(ep)
                        ex = _flip_y_vec(ex)
                    cp[0] = round(cp[0] + x_off, 4)
                    ep[0] = round(ep[0] + x_off, 4)
                    tcopy["name"] = pin_alias
                    tcopy["contact_point_mm"] = cp
                    tcopy["entry_point_mm"] = ep
                    tcopy["exit_direction"] = ex
                    for ov_k in ("electrical_role", "voltage_class", "recommended_termination", "max_conductors"):
                        if ov_k in pin_cfg:
                            tcopy[ov_k] = pin_cfg[ov_k]
                    tcopy["contact_world_mm"] = _vec_add(pos, cp)
                    tcopy["entry_world_mm"] = _vec_add(pos, ep)
                    terminals[pin_alias] = tcopy

            devices[tag] = {
                "tag": tag,
                "component_id": "composite_terminal_group",
                "manufacturer": spec.get("manufacturer", "Schneider Electric"),
                "part_number": spec.get("part_number", " / ".join(parts)),
                "category": "Terminal",
                "position_mm": pos,
                "clearances_mm": max_clear,
                "keepout_zones": [],
                "electrical": {"voltage_domains": sorted({t["voltage_class"] for t in terminals.values()})},
                "provenance_errors": slice_prov_errors,
                "terminals": terminals,
            }
        else:
            raise ValueError(f"Device {tag} must specify either 'component_id' or 'slices'")

    return {"cabinet": manifest.get("cabinet", ""), "devices": devices}


def _roles_compatible(r1: str, r2: str) -> bool:
    if r1 == "pass_through" or r2 == "pass_through":
        return True
    return frozenset((r1, r2)) in ALLOWED_ROLE_PAIRS


def validate_wiring(
    resolved: dict[str, Any],
    wires: list[dict[str, Any]],
    terminations: dict[str, Any] | None = None,
    allow_draft: bool = False,
) -> dict[str, Any]:
    """Validate wiring list against ontology provenance, electrical, gauge, capacity, and termination rules."""
    terminations = terminations or load_terminations()
    devices = resolved["devices"]
    errors: list[str] = []
    warnings: list[str] = []
    unverified_devices: list[str] = []
    pin_usage: dict[tuple[str, str], list[str]] = {}
    termination_bom: list[dict[str, Any]] = []

    # 0. Strict provenance gate: block unverified/placeholder ontologies unless allow_draft=True
    for dtag, dev in sorted(devices.items()):
        p_errs = dev.get("provenance_errors", [])
        if p_errs:
            unverified_devices.append(dtag)
            for pe in p_errs:
                msg = f"UNVERIFIED_ONTOLOGY ({dtag}): {pe}"
                if allow_draft:
                    warnings.append(f"[DRAFT] {msg}")
                else:
                    errors.append(msg)

    for w in wires:
        wno = str(w["wire_number"]).strip()
        d1, p1 = str(w["from_device"]).strip(), str(w["from_terminal"]).strip()
        d2, p2 = str(w["to_device"]).strip(), str(w["to_terminal"]).strip()
        wire_sq = w.get("wire_sq")
        if wire_sq is not None:
            wire_sq = float(wire_sq)

        endpoints = []
        ok_lookup = True
        for side, dtag, pname, term_override in (
            ("from", d1, p1, w.get("from_termination")),
            ("to", d2, p2, w.get("to_termination")),
        ):
            if dtag not in devices:
                errors.append(f"{wno} ({side}): unknown device {dtag!r} not in cabinet manifest")
                ok_lookup = False
                continue
            dev = devices[dtag]
            if pname not in dev["terminals"]:
                errors.append(
                    f"{wno} ({side}): unknown terminal {dtag}.{pname} "
                    f"(valid: {sorted(dev['terminals'].keys())})"
                )
                ok_lookup = False
                continue
            tdef = dev["terminals"][pname]
            pin_usage.setdefault((dtag, pname), []).append(wno)
            endpoints.append((side, dtag, pname, tdef, term_override))

        if not ok_lookup or len(endpoints) != 2:
            continue

        (_, d_a, p_a, t_a, ov_a), (_, d_b, p_b, t_b, ov_b) = endpoints

        # A double-ended factory cable must fit the sockets at both devices.
        for port, peer in ((t_a, t_b), (t_b, t_a)):
            if port.get("connection_geometry") != "detachable_harness":
                continue
            cable = terminations.get(port["recommended_termination"], {})
            peer_spec = terminations.get(peer.get("recommended_termination"), {})
            poles = peer.get("contact_count", peer_spec.get("contact_count"))
            if peer.get("interface_category") != cable.get("interface_category") or poles != cable.get("contact_count"):
                errors.append(f"{wno}: {port['recommended_termination']} requires a mating "
                              f"{cable.get('contact_count')}-pole {cable.get('interface_category')} "
                              f"at {peer['name']} (declared {poles} poles)")
            break

        # 1. Voltage domain compatibility
        va, vb = t_a["voltage_class"], t_b["voltage_class"]
        if va != "ANY" and vb != "ANY" and va != vb:
            errors.append(
                f"{wno}: VOLTAGE DOMAIN MISMATCH {d_a}.{p_a} ({va}) <-> {d_b}.{p_b} ({vb})"
            )

        # 2. Electrical role & polarity compatibility
        ra, rb = t_a["electrical_role"], t_b["electrical_role"]
        if not _roles_compatible(ra, rb):
            errors.append(
                f"{wno}: ELECTRICAL ROLE / POLARITY ERROR {d_a}.{p_a} ({ra}) <-> {d_b}.{p_b} ({rb})"
            )

        # 3. Wire cross-section & termination checks on both ends
        for _, dtag, pname, tdef, ov in endpoints:
            tspec_name = ov or tdef["recommended_termination"]
            if tspec_name not in terminations:
                errors.append(f"{wno} ({dtag}.{pname}): unknown termination spec {tspec_name!r}")
                continue
            tspec = terminations[tspec_name]

            # Style compatibility
            if tdef["terminal_style"] not in tspec["compatible_styles"]:
                errors.append(
                    f"{wno} ({dtag}.{pname}): termination {tspec_name} ({tspec['type']}) "
                    f"incompatible with terminal style {tdef['terminal_style']}"
                )
            # PE/FG on screw terminals must use Ring lug (R_LUG), never Fork lug (Y_LUG)
            if tdef["electrical_role"] in ("pe", "fg") and tdef["terminal_style"].startswith("screw_") and tspec["type"] != "R_LUG":
                errors.append(
                    f"{wno} ({dtag}.{pname}): PE/FG screw terminal requires R_LUG (ring), got {tspec_name}"
                )

            if tdef.get("connection_geometry") == "detachable_harness" and tspec_name != tdef["recommended_termination"]:
                errors.append(f"{wno} ({dtag}.{pname}): selected harness is {tdef['recommended_termination']}")
            if (tspec["type"] == "PREFAB_HARNESS" or tdef.get("connection_geometry") == "detachable_harness") and wire_sq is not None:
                errors.append(f"{wno} ({dtag}.{pname}): {tspec_name} is supplied as a complete harness with fixed conductors")
            elif wire_sq is not None:
                lo, hi = tdef["allowed_wire_sq"]
                if not (lo - 1e-6 <= wire_sq <= hi + 1e-6):
                    errors.append(
                        f"{wno} ({dtag}.{pname}): wire_sq={wire_sq} sq out of terminal range [{lo}, {hi}] sq"
                    )
                tlo, thi = tspec["wire_sq_range"]
                if not (tlo - 1e-6 <= wire_sq <= thi + 1e-6):
                    errors.append(
                        f"{wno} ({dtag}.{pname}): wire_sq={wire_sq} sq out of termination {tspec_name} range [{tlo}, {thi}] sq"
                    )

            termination_bom.append({
                "wire": wno,
                "device": dtag,
                "terminal": pname,
                "terminal_style": tdef["terminal_style"],
                "termination_spec": tspec_name,
                "termination_type": tspec["type"],
                "standard": tspec["standard"],
                "wire_sq": wire_sq,
                "sleeve_color": tspec.get("sleeve_color_name", ""),
            })

    # 4. Physical terminal conductor capacity
    for (dtag, pname), wlist in sorted(pin_usage.items()):
        max_c = devices[dtag]["terminals"][pname]["max_conductors"]
        if len(wlist) > max_c:
            errors.append(
                f"{dtag}.{pname}: conductor count {len(wlist)} ({', '.join(wlist)}) exceeds max_conductors={max_c}"
            )

    return {
        "passed": len(errors) == 0,
        "draft_mode": bool(allow_draft and unverified_devices),
        "unverified_devices": unverified_devices,
        "wire_count": len(wires),
        "termination_count": len(termination_bom),
        "errors": errors,
        "warnings": warnings,
        "terminations": termination_bom,
    }


def validate_qet_file(
    qet_path: Path,
    manifest_path: Path,
    wiring_csv: Path | None = None,
    allow_draft: bool = False,
    asset_root: Path | None = None,
) -> dict[str, Any]:
    """Consume a QElectroTech .qet file and validate every conductor against the component ontology."""
    import check_qet_wires as cqw

    resolved = resolve_manifest(manifest_path, asset_root=asset_root)
    records, conflicts = cqw.resolve_drawing(qet_path)
    sq_map: dict[str, float] = {}
    if wiring_csv and wiring_csv.exists():
        with wiring_csv.open(encoding="utf-8-sig", newline="") as f:
            sample = f.read(1024)
            f.seek(0)
            delim = ";" if ";" in sample.splitlines()[0] else ","
            for row in csv.DictReader(f, delimiter=delim):
                wno = row.get("wire_number") or row.get("wire")
                if wno and row.get("wire_sq"):
                    sq_map[wno.strip()] = float(row["wire_sq"])

    wires = []
    for rec in records:
        wno, d1, p1, d2, p2 = rec
        # Default JIS KIV mapping if wire_sq not explicitly in CSV
        sq = sq_map.get(wno)
        wires.append({
            "wire_number": wno,
            "from_device": d1,
            "from_terminal": p1,
            "to_device": d2,
            "to_terminal": p2,
            "wire_sq": sq,
        })
    res = validate_wiring(resolved, wires, allow_draft=allow_draft)
    res["qet_label_conflicts"] = conflicts
    res["passed"] = res["passed"] and not conflicts
    return res


def export_qet_elmt(comp: dict[str, Any], out_path: Path) -> Path:
    """Generate a genuine IEC 60617 QElectroTech (.elmt) symbol directly from a component ontology JSON."""
    from iec_symbols import build_ontology_elmt

    def_el = build_ontology_elmt(comp)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    ET.indent(def_el, space="  ")
    ET.ElementTree(def_el).write(out_path, encoding="utf-8", xml_declaration=True)
    return out_path


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Electrical Component Ontology CLI (QET + FreeCAD SSOT)")
    sub = parser.add_subparsers(dest="cmd", required=True)

    sub.add_parser("list", help="List all components in the ontology library")

    p_audit = sub.add_parser("audit", help="Audit provenance (real vendor STEP + verified pinout) for all library components")
    p_audit.add_argument("--asset-root", type=Path, default=DEFAULT_ASSET_ROOT)

    p_v3d = sub.add_parser("verify-3d", help="Verify 3D terminal exit geometry, interface taxonomy, and non-piercing front-panel lead paths")
    p_v3d.add_argument("--asset-root", type=Path, default=DEFAULT_ASSET_ROOT)

    p_elmt = sub.add_parser("export-elmt", help="Export QElectroTech .elmt symbols from ontology")
    p_elmt.add_argument("--out-dir", type=Path, required=True)
    p_elmt.add_argument("--component", default="all", help="Component ID or 'all'")

    p_vqet = sub.add_parser("validate-qet", help="Validate a .qet schematic against the cabinet manifest & ontology")
    p_vqet.add_argument("qet", type=Path)
    p_vqet.add_argument("manifest", type=Path)
    p_vqet.add_argument("--wiring-csv", type=Path, default=None)
    p_vqet.add_argument("--asset-root", type=Path, default=DEFAULT_ASSET_ROOT)
    p_vqet.add_argument("--allow-draft", action="store_true", help="Allow unverified/placeholder ontologies with warnings")

    args = parser.parse_args(argv)
    lib = load_library()

    if args.cmd == "list":
        for cid, c in lib.items():
            cl = c["clearances_mm"]
            p_errs = audit_component_provenance(c)
            status = "VERIFIED" if not p_errs else "DRAFT/UNVERIFIED"
            print(
                f"{cid:24s} | {status:16s} | {c['manufacturer']:18s} {c['part_number']:16s} | "
                f"pins={len(c['terminals']):2d} | clear(T/B/L/R)={cl['top']}/{cl['bottom']}/{cl['left']}/{cl['right']} mm"
            )
        return 0

    if args.cmd in ("audit", "verify-3d"):
        bad = 0
        for cid, c in lib.items():
            errs = audit_component_provenance(c, asset_root=args.asset_root)
            if not errs:
                print(f"[VERIFIED]   {cid:26s} | {c['step']['relative_path']}")
            else:
                bad += 1
                print(f"[UNVERIFIED] {cid:26s} | {'; '.join(errs)}")
        print(f"\nSummary: {len(lib) - bad}/{len(lib)} verified, {bad} unverified/placeholder.")
        return 0 if bad == 0 else 1

    if args.cmd == "export-elmt":
        targets = list(lib.values()) if args.component == "all" else [lib[args.component]]
        for c in targets:
            out = export_qet_elmt(c, args.out_dir / f"{c['id']}.elmt")
            print(f"Exported {out}")
        return 0

    if args.cmd == "validate-qet":
        res = validate_qet_file(
            args.qet,
            args.manifest,
            args.wiring_csv,
            allow_draft=args.allow_draft,
            asset_root=args.asset_root,
        )
        print(json.dumps({k: v for k, v in res.items() if k != "terminations"}, ensure_ascii=False, indent=2))
        return 0 if res["passed"] else 1

    return 0


if __name__ == "__main__":
    sys.exit(main())
