#!/usr/bin/env python3
"""Static front-view cabinet audit, in mm. See references/skeleton_rules.md for the spec."""
import argparse
import json
import math
import sys
from itertools import combinations, product
from pathlib import Path
from typing import NamedTuple

EPS = 1e-7  # Arithmetic noise in mm, not a manufacturing allowance.
JUNCTION_MM = 15
SIDES = ("left", "right", "bottom", "top")


class Box(NamedTuple):
    x0: float
    y0: float
    x1: float
    y1: float

    def gaps(self, other):
        """Signed separations: negative means the projections overlap on that axis."""
        return (max(other.x0 - self.x1, self.x0 - other.x1),
                max(other.y0 - self.y1, self.y0 - other.y1))

    def distance(self, other):
        dx, dy = self.gaps(other)
        return math.hypot(max(0, dx), max(0, dy))

    def swap_axes(self):
        return Box(self.y0, self.x0, self.y1, self.x1)


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"expected a finite number in mm, got {value!r}")
    return value


def vector(values, length):
    if not isinstance(values, (list, tuple)) or len(values) != length:
        raise ValueError(f"expected {length} coordinates, got {values!r}")
    return tuple(map(number, values))


def box(values):
    b = Box(*vector(values, 4))
    if b.x0 >= b.x1 or b.y0 >= b.y1:
        raise ValueError(f"expected positive-area [xmin, ymin, xmax, ymax], got {values}")
    return b


def nonnegative(value):
    if number(value) < 0:
        raise ValueError(f"expected a nonnegative clearance, got {value}")
    return value


def records(spec, key):
    rows = spec[key]
    if not isinstance(rows, list):
        raise ValueError(f"{key} must be an array")
    result = {}
    for row in rows:
        tag = row["id"]
        if not isinstance(tag, str) or not tag or tag in result:
            raise ValueError(f"invalid or repeated id in {key}: {tag!r}")
        result[tag] = dict(row, box=box(row["box"]))
    return result


def junctions(ducts, vents, report):
    # In local coordinates the branch runs along X and meets the side of a trunk.
    contacts = []
    for (aid, a), (bid, b) in combinations(ducts.items(), 2):
        ab, bb = a["box"], b["box"]
        pair = frozenset((aid, bid))
        dx, dy = ab.gaps(bb)
        if max(dx, dy) < -EPS:
            width = min(ab.x1, bb.x1) - max(ab.x0, bb.x0)
            height = min(ab.y1, bb.y1) - max(ab.y0, bb.y0)
            report("duct_overlap", [aid, bid], f"overlapping stock {width:g} × {height:g} mm")
            continue
        if min(dx, dy) >= -EPS:
            if a["axis"] != b["axis"]:
                gap = ab.distance(bb)
                if gap <= EPS:
                    report("duct_step", [aid, bid], "corner contact has zero opening")
                elif gap < JUNCTION_MM and pair not in vents:
                    report("duct_gap", [aid, bid], f"corners {gap:g} mm apart with no facing opening")
            continue

        # Orient facing edges vertically so gap and mouth width use the same
        # arithmetic for horizontal/vertical splices and side entries.
        normal = "x" if dx >= -EPS else "y"
        gap = max(dx, dy)
        inline = a["axis"] == b["axis"]
        if gap >= JUNCTION_MM or (inline and normal != a["axis"]):
            continue
        if normal == "y":
            ab, bb = ab.swap_axes(), bb.swap_axes()
        if gap > EPS:
            # Opposite branches of a cross can be <15 mm apart when a narrow
            # continuous trunk fills the interval. Only report empty space.
            left, right = sorted((ab, bb), key=lambda rect: rect.x0)
            mouth = Box(left.x1, max(ab.y0, bb.y0), right.x0, min(ab.y1, bb.y1))
            bridged = False
            for cid, c in ducts.items():
                if cid in pair:
                    continue
                stock = c["box"] if normal == "x" else c["box"].swap_axes()
                if (stock.x0 <= mouth.x0+EPS and stock.x1 >= mouth.x1-EPS
                        and stock.y0 <= mouth.y0+EPS and stock.y1 >= mouth.y1-EPS):
                    bridged = True
                    break
            if not bridged and pair not in vents:
                report("duct_gap", [aid, bid], f"facing edges separated by {gap:g} mm")
            continue
        if inline:
            if max(abs(ab.y0-bb.y0), abs(ab.y1-bb.y1)) > EPS:
                report("duct_step", [aid, bid], "offset edges at inline splice")
            continue
        branch, trunk, arm, main = aid, bid, ab, bb
        if a["axis"] != normal:
            branch, trunk, arm, main = bid, aid, bb, ab
        side = "low" if arm.x0 < main.x0 else "high"
        contacts.append((trunk, side, branch, arm.y0, arm.y1))
        # A through trunk extends past both arm edges. Near an end, the two
        # outside edges must finish flush, including when the trunk is short.
        for end, margin in (("low", arm.y0-main.y0), ("high", main.y1-arm.y1)):
            if margin < -EPS or EPS < margin < JUNCTION_MM:
                report("duct_step", [branch, trunk],
                       f"{end} outer edge: trunk {'short' if margin < 0 else 'stub'} {abs(margin):g} mm")

    # Opposite T arms with overlapping mouths form one cross junction.
    for a, b in combinations(contacts, 2):
        if a[0] == b[0] and a[1] != b[1] and min(a[4], b[4])-max(a[3], b[3]) > EPS:
            offset = max(abs(a[3]-b[3]), abs(a[4]-b[4]))
            if offset > EPS:
                report("duct_step", [a[2], a[0], b[2]], f"opposite branch edges offset {offset:g} mm")


def device_checks(devices, ducts, rails, rules, walls, report):
    for tag, dev in devices.items():
        kind, body = dev["kind"], dev["box"]
        rule = rules.get(kind, 0)
        if kind == "YV":
            active = dev["active_sides"]
            if not isinstance(active, (list, tuple)) or not active or set(active) - set(SIDES):
                raise ValueError(f"{tag}: provide active_sides using {SIDES}")
            rule = {s: rule.get(s, 0) if isinstance(rule, dict) else rule for s in active}
        others = {k: d["box"] for k, d in {**ducts, **devices}.items() if k != tag}
        if kind == "YV":
            for rid, rail in rails.items():
                others[rid] = rail["box"]
                dx, dy = body.gaps(rail["box"])
                if max(dx, dy) < -EPS:
                    report("valve_rail", [tag, rid], f"rail under manifold at X={max(body.x0,rail['box'].x0):g}, "
                           f"Y={max(body.y0,rail['box'].y0):g}")
        for oid, obstacle in others.items():
            dx, dy = body.gaps(obstacle)
            if max(dx, dy) < -EPS and oid not in rails:
                # Check occupied footprints even when a directional allowance is zero.
                if oid not in devices or tag < oid:
                    report("footprint_overlap", [tag, oid], "device footprint overlaps obstacle")
            if not isinstance(rule, dict):
                gap = body.distance(obstacle)
                if gap + EPS < rule:
                    report("clearance", [tag, oid], f"perimeter {gap:g} mm < {rule:g} mm")
                continue
            projected = {}
            if dy < -EPS:
                if obstacle.x0 <= body.x0:
                    projected["left"] = max(0, body.x0-obstacle.x1)
                if obstacle.x1 >= body.x1:
                    projected["right"] = max(0, obstacle.x0-body.x1)
            if dx < -EPS:
                if obstacle.y0 <= body.y0:
                    projected["bottom"] = max(0, body.y0-obstacle.y1)
                if obstacle.y1 >= body.y1:
                    projected["top"] = max(0, obstacle.y0-body.y1)
            for side, gap in projected.items():
                if gap + EPS < rule.get(side, 0):
                    report("clearance", [tag, oid], f"{side} {gap:g} mm < {rule[side]:g} mm")
        if walls:
            distances = (body.x0-walls.x0, walls.x1-body.x1, body.y0-walls.y0, walls.y1-body.y1)
            for side, gap in zip(SIDES, distances):
                limit = rule.get(side, 0) if isinstance(rule, dict) else rule
                if gap + EPS < limit:
                    report("clearance", [tag, "walls"], f"{side} {gap:g} mm < {limit:g} mm")


def rail_checks(rails, devices, report):
    for tag, rail in rails.items():
        body = rail["box"]
        cy = (body.y0 + body.y1) / 2
        pitch = number(rail.get("slot_pitch", 36))
        low, high = vector(rail.get("slot_range", [5, 27]), 2)
        origin = number(rail.get("slot_origin_x", body.x0))
        width = nonnegative(rail.get("slot_width", 0))
        if not 0 <= low < high < pitch or width > min(high-low, body.y1-body.y0):
            raise ValueError(f"{tag}: invalid slot range, width or pitch")
        if not isinstance(rail["holes"], list) or not rail["holes"]:
            raise ValueError(f"{tag}: supply mounting hole coordinates")
        for hole in rail["holes"]:
            x, y = vector(hole, 2)
            phase = (x - origin) % pitch
            # Rounded slot with extremes [low,high]. Width zero models a
            # centreline-only drilling template when no slot width is supplied.
            r = width / 2
            axial = max(low+r-phase, phase-(high-r), 0)
            if (not body.x0-EPS <= x <= body.x1+EPS or
                    math.hypot(axial, y-cy) > r+EPS):
                report("rail_slot", [tag], f"hole ({x:g}, {y:g}), phase {phase:g} mm, axis Y={cy:g}")
            point = Box(x, y, x, y)
            for did, dev in devices.items():
                gap = point.distance(dev["box"])
                if gap <= 5+EPS:
                    report("tool_access", [tag, did], f"hole ({x:g}, {y:g}), axis clearance {gap:g} mm, tool r=5 mm")
        mounted = [d["box"] for d in devices.values() if d.get("rail") == tag]
        if mounted:
            ends = [(body.x0, min(b.x0 for b in mounted)), (max(b.x1 for b in mounted), body.x1)]
        else:
            ends = [(body.x0, body.x1)]
        for start, end in ends:
            if end - start <= 30+EPS:
                continue
            extension = Box(start, body.y0, end, body.y1)
            for did, dev in devices.items():
                if dev.get("rail") is None:
                    gap = extension.distance(dev["box"])
                    if gap <= 10+EPS:
                        report("redundant_rail", [tag, did], f"unused X=[{start:g}, {end:g}] "
                               f"({end-start:g} mm), distance {gap:g} mm")


def audit_layout(spec):
    """Audit one layout dict; return a list of {code, objects, detail}. Invalid input raises ValueError."""
    try:
        return _audit_layout(spec)
    except (KeyError, TypeError, AttributeError) as error:
        raise ValueError(f"invalid layout input: {error}") from error


def _audit_layout(spec):
    ducts, rails, devices = (records(spec, key) for key in ("ducts", "rails", "devices"))
    parts = {**ducts, **rails, **devices}
    if not parts or len(parts) != len(ducts)+len(rails)+len(devices):
        raise ValueError("supply a nonempty layout with globally unique part ids")
    for tag, duct in ducts.items():
        if duct["axis"] not in ("x", "y"):
            raise ValueError(f"{tag}: duct axis must be x or y")
    for tag, dev in devices.items():
        if not isinstance(dev["kind"], str) or not dev["kind"]:
            raise ValueError(f"{tag}: supply device kind")
        if dev.get("rail") is not None and dev["rail"] not in rails:
            raise ValueError(f"{tag}: unknown mounting rail {dev['rail']!r}")
    vents = set()
    for vent in spec.get("vent_gaps", []):
        a, b = vent["ducts"]
        if a == b or a not in ducts or b not in ducts or devices[vent["device"]]["kind"] != "PS":
            raise ValueError("vent_gaps must identify two distinct ducts and a PS device")
        vents.add(frozenset((a, b)))

    keepouts = records(spec, "keepouts") if "keepouts" in spec else {}
    if spec.get("cabinet") == "NSYS3D4420P":
        for x, y in product((30.5, 355.5), repeat=2):
            keepouts[f"NSYS stud ({x:g}, {y:g})"] = {"box": Box(x, y, x+14, y+14)}
    rules = {"PLC": 30, "PS": dict(zip(SIDES, (10, 10, 50, 50))), "YV": 30}
    rules.update(spec.get("clearances", {}))
    for rule in rules.values():
        if isinstance(rule, dict):
            if set(rule) - set(SIDES):
                raise ValueError(f"unknown clearance side in {rule}")
            for value in rule.values():
                nonnegative(value)
        else:
            nonnegative(rule)
    issues = []

    def report(code, objects, detail):
        issues.append(dict(code=code, objects=objects, detail=detail))

    junctions(ducts, vents, report)
    device_checks(devices, ducts, rails, rules, box(spec["walls"]) if "walls" in spec else None, report)
    for kid, keepout in keepouts.items():
        for tag, part in parts.items():
            if max(part["box"].gaps(keepout["box"])) <= EPS:
                report("keepout", [tag, kid], f"contact with keepout {list(keepout['box'])}")
    rail_checks(rails, devices, report)
    return issues


def example_layout(split):
    """Backplate footprints from CP-01 panel_{parts,ducts,ac,dc} and the two layout reports."""
    if split:
        cuts = [("AC-B", "x", [45, 40, 158, 65]), ("MID-L", "x", [45, 256, 203, 281]),
                ("V-MID", "y", [203, 40, 228, 360]), ("DC-T", "x", [228, 335, 355, 360]),
                ("DC-B", "x", [228, 40, 300, 65])]
        stock = [("AC", 30, 200, 140, [39, 159]), ("DC", 235, 305, 115, [244, 285]),
                 ("CTRL", 236, 370, 250, [246, 360])]
        placements = [("X0", 62, 140, "AC"), ("QF1", 99, 140, "AC"), ("X1", 137, 140, "AC"),
                      ("PS1", 179, 140, "AC"), ("X2", 264, 115, "DC"), ("PLC1", 305, 250, "CTRL"),
                      ("YV1", 85, 330, None)]
    else:
        cuts = [("AC2", "x", [90, 47.5, 230, 72.5]), ("MID", "x", [90, 203.5, 335, 228.5]),
                ("DC-T", "x", [155, 334.5, 335, 359.5]), ("DC-V", "y", [335, 200, 360, 358])]
        stock = [("lower", 40, 290, 140, [83, 272]), ("upper", 80, 330, 281, [96, 312])]
        placements = [("X0", 104, 140, "lower"), ("QF1", 140, 140, "lower"), ("X1", 202, 140, "lower"),
                      ("PS1", 62, 140, "lower"), ("X2", 196, 281, "upper"), ("PLC1", 284, 281, "upper"),
                      ("YV1", 75, 330, None)]
    local = {"X0": [-15.15, -33.3, 16.1, 24.921], "QF1": [-18.595, -47.7, 18.596, 46.235],
             "X1": [-15.425, -45.0998, 15.425, 24.921], "PS1": [-13.5, -61, 13.5, 65.6],
             "X2": [-12.35, -23.944, 10.15, 45.1], "PLC1": [-45, -48.55, 45, 45.25],
             "YV1": [-32.3, -30, 68.5, 30]}
    devices = []
    for tag, x, y, rail in placements:
        l, b, r, t = local[tag]
        dev = dict(id=tag, kind=tag.rstrip("0123456789"), box=[x+l, y+b, x+r, y+t], rail=rail)
        if tag == "YV1":
            dev["active_sides"] = ["top"]
        devices.append(dev)
    return dict(cabinet="NSYS3D4420P", walls=[1, 1, 399, 399], devices=devices,
                ducts=[dict(id=i, axis=a, box=b) for i, a, b in cuts],
                rails=[dict(id=i, box=[l, y-17.5, r, y+17.5], holes=[[x, y] for x in xs])
                       for i, l, r, y, xs in stock])


def show(title, findings):
    print(f"{title}: {'FAIL' if findings else 'PASS'} ({len(findings)} findings)")
    for f in findings:
        print(f"  {f['code']}  {' / '.join(f['objects'])}: {f['detail']}")


def self_test():
    shared, split = example_layout(False), example_layout(True)
    old, new = audit_layout(shared), audit_layout(split)
    show("共槽去隔板版", old)
    show("左右分槽优化版", new)
    expected = {
        ("duct_step", "MID", "DC-V"): "stub 3.5 mm",
        ("duct_step", "DC-T", "DC-V"): "short 1.5 mm",
        ("clearance", "PLC1", "MID"): "3.95 mm",
        ("clearance", "PLC1", "DC-T"): "8.25 mm",
        ("clearance", "PLC1", "DC-V"): "6 mm",
        ("tool_access", "upper", "PLC1"): "(312, 281)",
        ("redundant_rail", "upper", "YV1"): "1.5 mm",
        ("keepout", "DC-V", "NSYS stud (355.5, 355.5)"): "contact",
        ("keepout", "YV1", "NSYS stud (30.5, 355.5)"): "contact",
    }
    observed = {(f["code"], *f["objects"]): f["detail"] for f in old}
    for key, evidence in expected.items():
        if evidence not in observed.get(key, ""):
            raise AssertionError(f"missing {key} with evidence {evidence!r}")
    if len(old) != len(expected):
        raise AssertionError("unexpected additional findings in the shared layout")
    if new:
        raise AssertionError("unexpected findings in the split layout")

    # Exercise rules absent from the old layout without changing either fixture.
    def check(code, spec, ids, wanted=True):
        found = any(f["code"] == code and set(f["objects"]) == set(ids) for f in audit_layout(spec))
        if found != wanted:
            raise AssertionError(f"{code} for {ids}: expected {wanted}, got {found}")

    split["ducts"][1]["box"][2] -= 2
    check("duct_gap", split, ("MID-L", "V-MID"))
    split["vent_gaps"] = [dict(ducts=["MID-L", "V-MID"], device="PS1")]
    check("duct_gap", split, ("MID-L", "V-MID"), False)
    split["ducts"][1]["box"][2] += 3
    check("duct_overlap", split, ("MID-L", "V-MID"))
    split["rails"][0]["holes"].append([58, 140])
    check("rail_slot", split, ["AC"])
    split["ducts"][0]["box"][2] = 180
    check("clearance", split, ("PS1", "AC-B"))
    shared["devices"][-1]["box"][1] = 298
    check("valve_rail", shared, ("YV1", "upper"))
    shared["devices"][-1]["active_sides"] = ["bottom"]
    check("clearance", shared, ("YV1", "upper"))

    cross = dict(rails=[], devices=[], ducts=[
        dict(id="trunk", axis="y", box=[0, 0, 10, 100]),
        dict(id="west", axis="x", box=[-30, 30, 0, 45]),
        dict(id="east", axis="x", box=[10, 30, 40, 45]),
    ])
    if audit_layout(cross):
        raise AssertionError("aligned cross with a narrow through duct should pass")
    cross["ducts"][2]["box"][1] += 1
    check("duct_step", cross, ("west", "trunk", "east"))
    print("Self-test PASS")
    return 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("spec", nargs="?", help="UTF-8 JSON file, or - for stdin (default: self-test)")
    parser.add_argument("--self-test", action="store_true", help="run the two cabinet regressions")
    args = parser.parse_args()
    if args.self_test and args.spec:
        parser.error("choose a spec or --self-test")
    if not args.spec:
        return self_test()
    try:
        data = sys.stdin.read() if args.spec == "-" else Path(args.spec).read_text(encoding="utf-8-sig")
        findings = audit_layout(json.loads(data))
    except (ValueError, OSError) as error:
        parser.exit(2, f"invalid spec: {error}\n")
    show(args.spec, findings)
    return int(bool(findings))


if __name__ == "__main__":
    sys.exit(main())
