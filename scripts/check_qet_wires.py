#!/usr/bin/env python3
"""Compare named end pairs in a QElectroTech drawing with a CAD wire export."""
import argparse
import csv
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

FIELDS = ("wire", "from_device", "from_terminal", "to_device", "to_terminal")


def index_rows(rows, source):
    wires = {}
    errors = []
    for number, values in enumerate(rows, 1):
        label, dev_a, pin_a, dev_b, pin_b = (str(value or "").strip() for value in values)
        if not all((label, dev_a, pin_a, dev_b, pin_b)) or label == "_":
            errors.append(f"{source} record {number}: missing wire or endpoint identifier")
            continue
        if label in wires:
            errors.append(f"{source} record {number}: ambiguous duplicate {label}")
            continue
        wires[label] = sorted(((dev_a, pin_a), (dev_b, pin_b)))
    if not wires:
        errors.append(f"{source}: no comparable named wires")
    return wires, errors


def embedded_pins(collection, prefix="embed://"):
    """Index the full library path; symbol basenames can recur in other categories."""
    symbols = {}
    for entry in collection:
        path = prefix + entry.get("name", "")
        if entry.tag == "category":
            children = embedded_pins(entry, path + "/")
            if symbols.keys() & children.keys():
                raise ValueError("Duplicate embedded component path")
            symbols.update(children)
        elif entry.tag == "element":
            pins = {}
            for pin in entry.findall("definition/description/terminal"):
                uid = pin.get("uuid")
                if uid in pins:
                    raise ValueError(f"Ambiguous terminal UUID in {path}: {uid}")
                pins[uid] = pin.get("name")
            if path in symbols:
                raise ValueError(f"Duplicate embedded symbol: {path}")
            symbols[path] = pins
    return symbols


def resolve_drawing(drawing):
    root = ET.parse(drawing)
    library = embedded_pins(root.getroot().findall("collection/*"))
    records, problems = [], []
    for diagram in root.findall(".//diagram"):
        devices = {}
        for device in diagram.findall("elements/element"):
            uid = device.get("uuid")
            if uid in devices:
                raise ValueError(f"Ambiguous device UUID: {uid}")
            devices[uid] = device
        for wire in diagram.findall("conductors/conductor"):
            label = wire.get("num")
            row = [label]
            for end in ("1", "2"):
                device = devices.get(wire.get("element" + end))
                if device is None:
                    raise ValueError(f"{label}: unresolved element at end {end}")
                tag = device.findtext('elementInformations/elementInformation[@name="label"]')
                pin = library.get(device.get("type"), {}).get(wire.get("terminal" + end))
                if not tag or not pin:
                    raise ValueError(f"{label}: unresolved device label or embedded terminal UUID at end {end}")
                cached = (wire.get("element" + end + "_label"), wire.get("terminalname" + end))
                for stored, resolved in zip(cached, (tag, pin)):
                    if stored and stored != resolved:
                        problems.append(f"{label} end {end}: label {stored!r} disagrees with linked {resolved!r}")
                row.extend((tag, pin))
            records.append(row)
    return records, problems


def compare(drawing, wire_csv):
    records, conflicts = resolve_drawing(drawing)
    source, errors = index_rows(records, "QET")
    with wire_csv.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        header = reader.fieldnames or []
        invalid = [field for field in FIELDS if header.count(field) != 1]
        if invalid:
            raise ValueError("CSV header must contain exactly one of: " + ", ".join(invalid))
        exported, export_errors = index_rows(([row[key] for key in FIELDS] for row in reader), "CAD")
    errors.extend(export_errors)
    mismatch = {
        label: {"qet": source[label], "cad": exported[label]}
        for label in sorted(source.keys() & exported.keys()) if source[label] != exported[label]
    }
    missing = sorted(source.keys() - exported.keys())
    extra = sorted(exported.keys() - source.keys())
    connections_match = not any((errors, mismatch, missing, extra))
    return dict(passed=connections_match and not conflicts, connections_match=connections_match,
                drawing_label_conflicts=conflicts, qet_count=len(source),
                cad_count=len(exported), missing=missing, extra=extra, mismatched=mismatch, errors=errors)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("drawing", type=Path)
    parser.add_argument("wire_csv", type=Path)
    args = parser.parse_args()
    try:
        report = compare(args.drawing, args.wire_csv)
    except (OSError, ValueError, ET.ParseError, csv.Error) as exc:
        parser.exit(2, f"Could not compare: {exc}\n")
    print(json.dumps(report, ensure_ascii=False, indent=2))
    sys.exit(0 if report["passed"] else 1)
