"""Measure the finished duct and rail with OpenCASCADE solid/box intersections.

Run with freecadcmd scan_duct_profile.py. On FreeCAD 1.1, insert --
before script options, e.g. freecadcmd scan_duct_profile.py -- --output out.json.
Inside FreeCAD Python, scan_profiles(duct_stp, rail_stp) returns the same data.
"""

import argparse
import json
import math
import os
from pathlib import Path
from statistics import median
import sys

import FreeCAD as App
import Part

if __package__:
    from .brep_cache import DEFAULT_DUCT, horizontal_duct
else:
    from brep_cache import DEFAULT_DUCT, horizontal_duct

DEFAULT_RAIL = Path(os.environ.get("CABINET_RAIL_STEP", "Weidmuller/导轨/0514500000/0514500000.stp"))
DEFAULT_OUTPUT = Path(__file__).resolve().parents[1] / "references" / "duct_profiles.json"
PLATE_Z = 12.6
# Finite transverse thickness for the longitudinal centreline probes (mm).
PROBE = 0.002
TOL = 0.0001


def mm(value):
    return round(float(value), 4) or 0.0


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, App.Vector(x0, y0, z0))


def spans(shape, probe, axis):
    """Union of occupied intervals after projecting intersected solids."""
    bounds = [s.BoundBox for s in shape.common(probe).Solids]
    intervals = sorted((getattr(b, axis + "Min"), getattr(b, axis + "Max")) for b in bounds)
    merged = []
    for start, end in intervals:
        if merged and start <= merged[-1][1] + TOL:
            merged[-1][1] = max(merged[-1][1], end)
        else:
            merged.append([start, end])
    return merged


def gaps(occupied, start, end):
    if not occupied:
        raise ValueError("Probe missed all stock")
    result = []
    for lo, hi in occupied:
        if lo > start + TOL:
            result.append([mm(start), mm(lo)])
        start = max(start, hi)
    if end > start + TOL:
        result.append([mm(start), mm(end)])
    return result


def uniform(values, name):
    if not values or max(values) - min(values) > TOL:
        raise ValueError(f"Expected a uniform {name}, measured {values}")
    return mm(median(values))


def through_slots(shape, start, end, y, bottom, top):
    probe = box(start, end, y - PROBE / 2, y + PROBE / 2, bottom, top)
    return gaps(spans(shape, probe, "X"), start, end)


def full_slots(slots, start, end):
    return [(a, b) for a, b in slots if a > start + TOL and b < end - TOL]


def duct_profile(shape):
    shape = horizontal_duct(shape)
    b = shape.BoundBox
    length, width, height = map(mm, (b.XLength, b.YLength, b.ZLength))
    if max(abs(b.XMin), abs(b.ZMin), abs(b.Center.y), abs(length - 100)) > TOL:
        raise ValueError(f"Expected the horizontal 100 mm factory repeat at the origin, got {b}")

    floor_lid = spans(shape, box(0, length, -PROBE / 2, PROBE / 2, -1, height + 1), "Z")
    if len(floor_lid) != 2:
        raise ValueError(f"Expected a floor and a lid at the duct centreline, got {floor_lid}")
    floor, lid = floor_lid[0][1], floor_lid[1][0]
    mid = (floor + lid) / 2
    # Spanning the entire width tests both sides simultaneously.
    teeth = spans(shape, box(0, length, -width, width, mid, mid + PROBE), "X")
    slots = gaps(teeth, 0, length)
    full = full_slots(slots, 0, length)
    centers = [(a + b) / 2 for a, b in full]
    pitch = uniform([b - a for a, b in zip(centers, centers[1:])], "comb pitch")
    slot_width = uniform([b - a for a, b in full], "comb slot width")

    # Recover nominal centres even where the stock end bisects an opening.
    nominal = []
    for start, end in slots:
        center = end - slot_width / 2 if start == 0 else start + slot_width / 2
        expected_start = max(0, center - slot_width / 2)
        expected_end = min(length, center + slot_width / 2)
        if max(abs(expected_start - start), abs(expected_end - end)) > TOL:
            raise ValueError(f"Non-repeating comb slot at {[start, end]}")
        nominal.append(mm(center))
    uniform([b - a for a, b in zip(nominal, nominal[1:])] + [pitch], "end slot pitch")
    if abs(length / pitch - round(length / pitch)) > TOL:
        raise ValueError("Comb pitch does not tile the stock repeat")

    # Include the full aperture of each slot. The common Z interval containing
    # mid must pass through both walls and clear any bridges or lid skirts.
    windows = []
    for a, end in slots:
        probe = box(a, end, -width, width, -1, height + 1)
        free = gaps(spans(shape, probe, "Z"), 0, height)
        windows.append(next((r for r in free if r[0] < mid < r[1]), None))
    if not all(windows):
        raise ValueError(f"No through-opening at the working height: {windows}")
    low = max(r[0] for r in windows)
    high = min(r[1] for r in windows)
    # Across all teeth and all open heights the innermost lip governs clearance.
    material = spans(shape, box(0, length, -width, width, low, high), "Y")
    inner = next(((a, b) for a, b in gaps(material, -width, width) if a < 0 < b), None)
    if inner is None:
        raise ValueError("No continuous centre channel across the comb opening")

    # Cabinet layers on a 5 mm grid, strictly inside the shared open band.
    layers = [float(z) for z in range(5 * math.ceil((low + PLATE_Z + TOL) / 5),
                                       math.ceil(high + PLATE_Z - TOL), 5)]
    return {
        "model": "WDN-1015G-1",
        "frame": "Horizontal repeat, X from the cut end, Y from the centreline, Z above the mounting plane.",
        "width_mm": width,
        "total_height_mm": height,
        "repeat_pitch_mm": length,
        "comb_pitch_mm": pitch,
        "comb_slot_width_mm": slot_width,
        "comb_centers_0_100_mm": nominal,
        "comb_slot_ranges_0_100_mm": slots,
        "comb_open_z_min_mm": low,
        "comb_open_z_max_mm": high,
        "safe_z_layers_mm": [mm(z - PLATE_Z) for z in layers],
        "channel_half_width_mm": math.floor(min(-inner[0], inner[1]) * 1000) / 1000,
        "floor_top_z_offset_mm": mm(floor),
        "lid_bottom_z_offset_mm": mm(lid),
        "floor_slot_ranges_mm": through_slots(shape, 0, length, 0, -PROBE, floor),
        "at_plate_z_12_6_mm": {
            "plate_z_mm": PLATE_Z,
            "comb_open_z_min_mm": mm(low + PLATE_Z),
            "comb_open_z_max_mm": mm(high + PLATE_Z),
            "safe_z_layers_mm": layers,
            "floor_top_z_mm": mm(floor + PLATE_Z),
            "lid_bottom_z_mm": mm(lid + PLATE_Z),
        },
    }


def rail_profile(shape):
    b = shape.BoundBox
    if b.XMin > TOL or b.XMax < 220 - TOL:
        raise ValueError(f"Rail stock must cover factory X=0..220 mm, got {b}")

    def scan(start):
        slots = through_slots(shape, start, start + 200, b.Center.y, b.ZMin - PROBE, b.ZMax + PROBE)
        return [[mm(lo - start), mm(hi - start)] for lo, hi in slots]

    slots = scan(0)
    centres = [(a + b) / 2 for a, b in full_slots(slots, 0, 200)]
    return {
        "model": "0514500000",
        "frame": "Factory +X. Ranges are through-openings on the mounting centreline, clipped at both ends.",
        "width_mm": mm(b.YLength),
        "height_mm": mm(b.ZLength),
        "slot_pitch_mm": uniform([b - a for a, b in zip(centres, centres[1:])], "rail slot pitch"),
        "slot_ranges_0_200_mm": slots,
        "panel_cut": {"factory_start_x_mm": 20, "slot_ranges_0_200_mm": scan(20)},
    }


def scan_profiles(duct_stp=DEFAULT_DUCT, rail_stp=DEFAULT_RAIL):
    """Read both factory STEPs without creating persistent cache files."""
    result = {}
    for name, path, measure in (("duct", duct_stp, duct_profile), ("rail", rail_stp, rail_profile)):
        path = Path(path).expanduser().resolve(strict=True)
        shape = Part.read(str(path))
        if shape.isNull() or not shape.Solids or not shape.isValid():
            raise ValueError(f"No valid stock solids in {path}")
        result[name] = measure(shape)
        result[name]["source_step"] = str(path)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duct-stp", type=Path, default=DEFAULT_DUCT)
    parser.add_argument("--rail-stp", type=Path, default=DEFAULT_RAIL)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args(argv)
    result = scan_profiles(args.duct_stp, args.rail_stp)
    args.output.write_text(json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    print(f"Wrote {args.output} (duct and rail)", flush=True)


if __name__ == "__main__":
    main()
elif len(sys.argv) > 1 and Path(sys.argv[1]).resolve() == Path(__file__).resolve():
    # FreeCAD imports .py files by basename rather than setting __main__.
    args = sys.argv[2:]
    try:
        main(args[1:] if args[:1] in (["--"], ["--pass"]) else args)
    except Exception as exc:
        raise SystemExit(f"Profile scan failed: {exc}") from exc
    if args:
        # FreeCAD otherwise opens each forwarded path again as a document.
        raise SystemExit(0)
