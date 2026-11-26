"""Reconcile exposed terminal paths with a fully occupied duct network."""

import capsule_check as cc
import harness_pack as pack
import harness_search as search
import front_approach
import inline_fitting
from terminal_network import (
    connect_record,
    occupied_blockers,
    prepare,
    refit_front_socket,
)


def refit_occupied_leads(wires, ducts, boxes, rows):
    """Find local entries with actual neighbors in place and reuse the clear trunk."""
    definitions = {w["wire_number"]: w for w in wires}
    boxes_by_tag = dict(boxes)
    by_duct = {d.name: d for d in ducts}
    measurements = front_approach.check_exposure(wires, rows, ducts)["measurements"]
    jobs = []
    for end in measurements:
        if not end.get("row") or end["outside_x_mm"] is None:
            continue
        name, side = end["wire"], end["side"]
        wire, duct = definitions[name], by_duct[end["row"]]
        record = rows[name]
        has_fitting = record.get("fittings") or record.get("splice_center_mm")
        if (
            end["outside_x_mm"] > duct.pitch
            and (not has_fitting or wire.get("inline_fitting"))
            and not wire.get("nominal_mm")
            and not record.get("nominal_mm")
            and wire.get("routing_ceiling_mm") is not None
        ):
            jobs.append((-end["outside_x_mm"], name, side, duct))
    for neg, name, side, d in sorted(
        jobs, key=lambda j: (j[0], definitions[j[1]][j[2]], j[2])
    ):
        w = definitions[name]
        old = rows[name]
        pin = w[side]
        box = boxes_by_tag.get(w["from_device" if side == "start" else "to_device"])
        if box is None:
            continue
        hard = {n: r for n, r in rows.items() if n != name and r.get("points")}
        occ = pack.make_occupancy(hard)
        leads = list(
            front_approach.visible_leads(
                w, side, d, box, ducts, boxes, occ, w["routing_ceiling_mm"]
            )
        )
        if not leads:
            continue
        other = "start" if side == "end" else "end"
        pts = cc.clean(old["points"])
        if other == "end":
            pts.reverse()
        # Preserve the opposite approach from the physical terminal into the channel.
        hit = search.ar.first_entry(list(cc.pieces(pts, w["fillet_radius"])), ducts)
        if not hit:
            continue
        opp = hit[0]
        j = next(
            (
                i
                for i, v in enumerate(pts)
                if all(opp.box[k] <= v[k] <= opp.box[k + 3] for k in range(3))
            ),
            None,
        )
        if j is None:
            continue
        bank = {other: [(opp.name, pts[: j + 1])], side: leads}
        fittings = {}

        def assembly_fits(points):
            key = tuple(points)
            if key not in fittings:
                fittings[key] = inline_fitting.place(w, points, ducts, boxes, occ)
            return fittings[key] is not None

        path = refit_front_socket(
            w,
            old,
            side,
            ducts,
            boxes,
            occ,
            leads,
            max_outside=abs(pin[1] - d.center) + 2 * d.pitch,
            accept=assembly_fits if w.get("inline_fitting") else None,
        )
        fitting = fittings.get(tuple(path)) if path else None
        if not path:
            # Retain arbitrary prefixes ending in the duct network. The new
            # approach can join the existing trunk at any reachable station.
            for i in range(j + 1, len(pts) - 1):
                pt = pts[i]
                for duct in ducts:
                    if all(duct.box[k] < pt[k] < duct.box[k + 3] for k in range(3)):
                        bank[other].append((duct.name, pts[: i + 1]))
            record = connect_record(
                w, ducts, boxes, occ, bank, {}, {v.name: v for v in ducts}, fine=True
            )
            if record:
                path = record["points"]
                fitting = next(iter(record.get("fittings", ())), None)
        if not path:
            continue
        seg = list(cc.pieces(path, w["fillet_radius"]))
        newhit = search.ar.first_entry(seg, ducts, side == "end")
        if not newhit or newhit[0] is not d or newhit[2][0] >= -neg - 0.1:
            continue
        if search.crossed_covers(seg, ducts) or not search.stays_in_ducts(seg, ducts):
            continue
        visited = search.visited_ducts(seg, ducts)
        if (w.get("duct_path") and visited != list(w["duct_path"])) or (
            w.get("allowed_ducts") and set(visited) - set(w["allowed_ducts"])
        ):
            continue
        old.update(
            points=path,
            length_mm=cc.filleted_length(path, w["fillet_radius"]),
            resolved_ends=[w["start"], w["end"]],
            duct_path=visited,
        )
        if fitting:
            old.update(fittings=[fitting], splice_center_mm=fitting["center"])


def repair_exposed(wires, ducts, boxes, rows, *, fill_missing=False):
    """Replan a visible detour and restore displaced conductors as one transaction."""
    review = front_approach.check_exposure(wires, rows, ducts)
    if not ducts:
        return rows
    definitions = {w["wire_number"]: w for w in wires}
    occupied_rows = {n: r for n, r in rows.items() if r.get("points")}
    movable = {
        n
        for n in definitions
        if not rows.get(n, {}).get("nominal_mm")
        and not definitions[n].get("nominal_mm")
        and definitions[n]["diameter"] <= min(d.slot_width for d in ducts) - 0.2
    }
    fixed = {n: r for n, r in occupied_rows.items() if n not in movable}
    tags = {d.name: d for d in ducts}
    banks = {}

    def make_route(name, occupied, penalty=None):
        wire = definitions[name]
        if name not in banks:
            pack.initialize(ducts, boxes, fixed)
            _, bank = prepare(wire)
            current = occupied_rows.get(name, {}).get("points", [])
            for side in ("start", "end"):
                # Preserve usable approaches from this solve when moving a
                # displaced trunk. Newly generated alternatives remain available.
                line = cc.clean(current) if current else []
                if side == "end":
                    line.reverse()
                if line:
                    segments = list(cc.pieces(line, wire["fillet_radius"]))
                    hit = search.ar.first_entry(segments, ducts)
                    if hit:
                        duct = hit[0]
                        for index, pt in enumerate(line[1:], 1):
                            if all(
                                duct.box[k] < pt[k] < duct.box[k + 3] for k in range(3)
                            ):
                                bank[side].insert(0, (duct.name, line[: index + 1]))
                                break
                row = front_approach.preferred_row(wire, side, ducts)
                if row is None:
                    continue
                options = []
                for tag, pts in bank[side]:
                    segments = list(cc.pieces(pts, wire["fillet_radius"]))
                    hit = search.ar.first_entry(segments, ducts)
                    if hit and front_approach.access_tier(row, hit, wire, side) <= 2:
                        options.append((tag, pts))
                bank[side] = options
            banks[name] = bank
        record = connect_record(
            wire,
            ducts,
            boxes,
            occupied,
            banks[name],
            {},
            tags,
            congestion=penalty,
            fine=True,
        )
        if not record:
            return None
        pts = record["points"]
        f = wire["fillet_radius"]
        seg = list(cc.pieces(pts, f))
        return dict(
            rows.get(name, {}),
            **record,
            length_mm=cc.filleted_length(pts, f),
            duct_path=search.visited_ducts(seg, ducts),
        )

    ordered = sorted(review["violations"], key=lambda v: -(v["outside_x_mm"] or 0))
    jobs = list(dict.fromkeys(v["wire"] for v in ordered))
    if fill_missing:
        jobs.extend(
            sorted(
                movable - occupied_rows.keys(),
                key=lambda n: (definitions[n]["start"], definitions[n]["end"]),
            )
        )
    for name in jobs:
        if name not in movable:
            continue
        others = {n: r for n, r in occupied_rows.items() if n != name}
        direct = make_route(name, pack.make_occupancy(others))
        replacements = {name: direct} if direct else {}
        if not direct:
            # If a displaced circuit cannot be restored, pin it for the next
            # search. Repeating the same soft-cost optimum would fail forever.
            pinned = dict(fixed)
            while True:
                soft = pack.make_occupancy(
                    {n: r for n, r in others.items() if n not in pinned}
                )
                candidate = make_route(
                    name,
                    pack.make_occupancy(pinned),
                    lambda seg, radius: 100 * len(soft.hits(seg, radius, 0)),
                )
                if not candidate:
                    break
                blockers = occupied_blockers(candidate, soft)
                keep = {n: r for n, r in others.items() if n not in blockers}
                trial = {name: candidate}
                for other in sorted(
                    blockers,
                    key=lambda n: (definitions[n]["start"], definitions[n]["end"]),
                ):
                    result = make_route(other, pack.make_occupancy({**keep, **trial}))
                    if result is None:
                        pinned[other] = others[other]
                        break
                    trial[other] = result
                else:
                    replacements = trial
                    break
        if replacements:
            old = {n: occupied_rows[n] for n in replacements if n in occupied_rows}
            group = [definitions[n] for n in replacements]
            if front_approach.solution_rank(
                replacements, group, ducts
            ) < front_approach.solution_rank(old, group, ducts):
                rows.update(replacements)
                occupied_rows.update(replacements)
    return rows
