"""Rank exposed front-panel approaches independently of distance inside the duct."""

from itertools import product

import capsule_check as cc
import harness_search as search


def preferred_row(wire, side, ducts):
    """A front-facing field wire can drop to the nearest overlapping horizontal comb."""
    if wire[side + "_direction"][2] < 0.99:
        return None
    pin = wire[side]
    allowed = wire.get("allowed_ducts")
    itinerary = wire.get("duct_path")
    if itinerary:
        allowed = [itinerary[0 if side == "start" else -1]]
    return min(
        (
            d
            for d in ducts
            if d.axis == 0
            and d.start <= pin[0] <= d.end
            and wire["diameter"] <= d.slot_width - 0.2
            and (not allowed or d.name in allowed)
        ),
        key=lambda d: abs(d.center - pin[1]),
        default=None,
    )


def access_tier(row, hit, wire=None, side=None):
    """Distinguish straight drops, nearby slots, and cross-front detours."""
    if row is None or not hit:
        return 0
    duct, _, travel = hit
    closest = 0.0
    if duct.axis == 0 and wire is not None:
        pin = wire[side]
        bank = 1 if pin[1] >= duct.center else -1
        stations = duct.entry_stations(pin[0], wire["diameter"] / 2, bank)
        if stations:
            closest = abs(stations[0] - pin[0])
    if travel[0] <= closest + 0.05:
        return 0
    if travel[0] <= duct.pitch and duct.axis == 0:
        return 1
    if travel[0] <= 2 * duct.pitch and duct.axis == 0:
        return 2
    return 1 if travel[0] <= row.pitch else 3


def visible_leads(w, side, duct, box, ducts, boxes, occ, ceiling):
    """Use depth to fan out while keeping the front view within nearby tooth positions."""
    p = w[side]
    f = w["fillet_radius"]
    r = w["diameter"] / 2
    sign = 1 if p[1] > duct.center else -1
    bank = duct.box[4 if sign > 0 else 1]
    edge = box[1 if sign > 0 else 4]
    gap = sign * (edge - bank)
    if gap <= r:
        return
    stations = duct.entry_stations(p[0], r, sign)
    pin_stub = dict(
        w,
        start=p,
        end=p,
        from_device=w["from_device" if side == "start" else "to_device"],
        to_device=w["from_device" if side == "start" else "to_device"],
        start_direction=w[side + "_direction"],
        end_direction=w[side + "_direction"],
    )
    pitch = 2 * r + 0.5
    # The three sample positions of one physical slot share its centre. Include
    # alternative teeth and vary depth before crossing neighbouring plug tails.
    stations = sorted(stations, key=lambda u: abs(u - p[0]))
    for u in (u for u in stations if abs(u - p[0]) <= 2 * duct.pitch):
        count = 0
        for fraction, height in product(
            (0.5, 0.25, 0.75, 0.9), (26, 30, 33, 37, 22, 40, 19)
        ):
            z = duct.shift + height
            y = bank + sign * gap * fraction
            for stem, side_offset in product(
                (0.4, 0, 1, 2, 6, 12, 22, 34), (0, 1, -1, 3, -3)
            ):
                high = p[2] + f + r + stem * pitch
                if high + r > ceiling:
                    continue
                nose = (*p[:2], high)
                x = p[0] + side_offset * pitch
                lip = bank + sign * (f + r)
                for lane in (0, 6, -6):
                    inside = duct.point(u, lane, z)
                    heads = (
                        [(x, y, high), (u, y, z)],
                        [(x, p[1] - sign * f, high), (x, y, high), (u, lip, z)],
                        [(u, p[1], high), (u, y, high), (u, y, z)],
                        [(x, edge, high), (u, y, high), (u, lip, z)],
                        [(x, p[1], high), (x, y, high), (u, lip, z)],
                    )
                    for head in heads:
                        pts = cc.clean([p, nose, *head, inside])
                        try:
                            seg = list(cc.pieces(pts, f))
                        except ValueError:
                            continue
                        if occ.hits(seg, r, 0, first=True) or any(
                            cc.geometry(pts, pin_stub, ducts, boxes, f, segments=seg)[
                                1:
                            ]
                        ):
                            continue
                        hit = search.ar.first_entry(seg, ducts)
                        if (
                            not hit
                            or hit[0] is not duct
                            or search.crossed_covers(seg, ducts)
                        ):
                            continue
                        yield duct.name, pts
                        count += 1
                        break
                    if count >= 12:
                        break
                if count >= 12:
                    break
            if count >= 12:
                break


def check_exposure(wires, records, ducts, *, check_receivers=False):
    """Measure both exposed ends of every modeled run, including large stock cables."""
    by_name = {w["wire_number"]: w for w in wires}
    measurements = []
    violations = []
    rejected = []
    checked = 0
    for name, record in records.items():
        if not record.get("points"):
            continue
        segments = list(cc.pieces(cc.clean(record["points"]), record["fillet_radius"]))
        wire = by_name.get(name)
        for side in ("start", "end"):
            hit = search.ar.first_entry(segments, ducts, reverse=side == "end")
            entry = {
                "wire": name,
                "side": side,
                "duct": hit[0].name if hit else None,
                "outside_x_mm": round(hit[2][0], 2) if hit else None,
            }
            if (check_receivers and wire and ducts and
                    wire["diameter"] <= max(d.slot_width for d in ducts) - .2):
                from lateral_access import lateral_entry

                # Only the original design can prescribe a receiver. The route's
                # inferred duct_path cannot authorize crossing the cabinet face.
                ordinary = search.receiving_ducts(wire, side, ducts)
                checked += 1
                if not hit or (hit[0] not in ordinary and not lateral_entry(wire, side, segments, ducts)):
                    rejected.append(dict(entry, outside_y_mm=round(hit[2][1], 2) if hit else None,
                                         expected=[d.name for d in ordinary]))
            row = preferred_row(wire, side, ducts) if wire else None
            if row is not None:
                entry.update(row=row.name, local_range_mm=2 * row.pitch)
                if not hit or access_tier(row, hit) > 2:
                    violations.append(entry)
            measurements.append(entry)
    missing = [
        {"wire": name, "side": side}
        for name, wire in by_name.items()
        if not records.get(name, {}).get("points")
        for side in ("start", "end")
        if preferred_row(wire, side, ducts) is not None
    ]
    status = "FAIL" if violations or rejected else "PASS"
    if missing and not (violations or rejected):
        status = "UNKNOWN"
    return {
        "status": status,
        "unmeasured_front_ends": missing,
        "checked_receivers": checked,
        "receiver_violations": rejected,
        "modeled_ends": len(measurements),
        "measurements": measurements,
        "violations": violations,
    }


def solution_rank(records, wires, ducts):
    """Keep circuit coverage, then minimize front detours, worst and total exposure."""
    losses = []
    violations = 0
    for w in wires:
        rec = records.get(w["wire_number"])
        if not rec or not rec.get("points"):
            continue
        segments = None
        for side in ("start", "end"):
            row = preferred_row(w, side, ducts)
            if row is None:
                continue
            if segments is None:
                segments = list(cc.pieces(cc.clean(rec["points"]), w["fillet_radius"]))
            hit = search.ar.first_entry(segments, ducts, reverse=side == "end")
            violations += not hit or access_tier(row, hit) > 2
            losses.append(hit[2][0] / row.pitch if hit else float("inf"))
    return (
        -sum(bool(r.get("points")) for r in records.values()),
        violations,
        round(max(losses, default=0.0), 4),
        round(sum(losses), 4),
    )
