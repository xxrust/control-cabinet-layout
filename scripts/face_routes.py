"""Pack front-facing terminal leads in depth while preserving their order on the cabinet face."""

from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from itertools import product
from pathlib import Path
from tempfile import TemporaryDirectory
import subprocess

import capsule_check as cc
import harness_pack as pack
import harness_search as search
import inline_fitting
import terminal_network as network


def groups(wires, rows, ducts):
    grouped = defaultdict(list)
    for wire in wires:
        name = wire["wire_number"]
        if name not in rows or not rows[name].get("points"):
            continue
        sections = list(
            cc.pieces(cc.clean(rows[name]["points"]), wire["fillet_radius"])
        )
        for side, key in (("start", "from_device"), ("end", "to_device")):
            direction = wire[side + "_direction"]
            if not direction or direction[2] < 0.99:
                continue
            hit = search.ar.first_entry(sections, ducts, reverse=side == "end")
            if not hit:
                continue
            duct, point, _ = hit
            sign = 1 if wire[side][duct.side] > duct.center else -1
            if (
                wire["diameter"] <= duct.slot_width - 0.2
                and abs(point[duct.side] - duct.center - sign * 12.5) < 0.001
            ):
                grouped[wire[key], duct, sign].append((wire, side))
    result = {}
    for key, items in grouped.items():
        counts = Counter(w["wire_number"] for w, _ in items)
        # Keep both ends of a loop on the same device fixed during this pass.
        independent = [(w, s) for w, s in items if counts[w["wire_number"]] == 1]
        if len(independent) > 1:
            result[key] = independent
    return result


def measure(w, side, row, duct, ducts, boxes):
    points = cc.clean(row["points"])
    if side == "end":
        points.reverse()
    seg = list(cc.pieces(points, w["fillet_radius"]))
    device = w["from_device" if side == "start" else "to_device"]
    box = search.ar.terminal_box(w[side], device, boxes, w["diameter"] / 2)
    if box is None:
        return None
    sign = 1 if w[side][duct.side] > duct.center else -1
    edge = box[duct.side if sign > 0 else duct.side + 3]
    wander = 0.0
    for _, a, b, _ in seg:
        start = sign * (a[duct.side] - edge)
        end = sign * (b[duct.side] - edge)
        if start <= 0:
            break
        fraction = 1 if end >= 0 else start / (start - end)
        wander += fraction * abs(b[duct.axis] - a[duct.axis])
        if fraction < 1:
            break
    _, point, travel = search.ar.first_entry(seg, ducts)
    return round(wander, 3), round(travel[duct.axis], 3), round(point[duct.axis], 3)


def _options(job):
    w, side, device, duct, sign, members, ducts, boxes, fixed, rows = job
    n = w["wire_number"]
    old = rows[n]
    pin = w[side]
    radius = w["diameter"] / 2
    bend = w["fillet_radius"]
    u = pin[duct.axis]
    box = search.ar.terminal_box(pin, device, boxes, radius)
    wall = duct.center + sign * 12.5
    if box is None:
        return [old]
    edge = box[duct.side if sign > 0 else duct.side + 3]
    gap = sign * (edge - wall)
    if gap < 2 * bend + radius:
        return [old]
    names = {peer["wire_number"] for peer, _ in members}
    hard = {**fixed, **{k: v for k, v in rows.items() if k not in names}}
    for peer, other_side in members:
        m = peer["wire_number"]
        if m == n:
            continue
        points = cc.clean(rows[m]["points"])
        if other_side == "end":
            points.reverse()
        j = next(
            (
                i
                for i, pt in enumerate(points)
                if all(duct.box[k] <= pt[k] <= duct.box[k + 3] for k in range(3))
            ),
            None,
        )
        if j is not None and j + 3 < len(points):
            hard[m] = dict(rows[m], points=points[j + 2 :])
    occ = pack.make_occupancy(hard)
    between = [
        peer[s]
        for peer, s in members
        if abs(peer[s][duct.axis] - u) < duct.pitch
        and (pin[duct.side] - peer[s][duct.side]) * sign > 0
    ]
    pitch = w["diameter"] + 0.45
    front = max([pin[2]] + [p[2] for p in between]) + bend + radius
    level = len({round(p[duct.side], 2) for p in between})
    stem = (*pin[:2], front + level * pitch)
    wall_dist = abs(pin[duct.side] - wall)
    current = measure(w, side, old, duct, ducts, boxes)
    stations = list(
        dict.fromkeys(
            [
                *(
                    x
                    for x in duct.entry_stations(u, radius, sign)
                    if abs(x - u) < 1.55 * duct.pitch
                ),
                current[2],
            ]
        )
    )
    budget = wall_dist + max(2 * duct.pitch, current[1] + bend)
    original_score = network.opening_score(w, old["points"], ducts)[:2]
    options = [old]
    seen = {tuple(cc.clean(old["points"]))}
    for station, h, rate in product(stations, network.LEVELS, (0.85, 0.63, 0.4, 0.22)):
        z = h + duct.shift
        setback = max(bend + radius, gap * rate)
        drop = sign * (12.5 + setback)
        lip = sign * (12.5 + max(bend, 0.35 * setback))
        for track in (0.0, sign * 6.8, -sign * 6.8):
            inside = duct.point(station, track, z)
            # Keep the projected pin column over the device. Change station within
            # the gap, either near the comb or before descending to its depth.
            heads = (
                [
                    duct.point(u, drop, stem[2]),
                    duct.point(u, drop, z),
                    duct.point(station, lip, z),
                ],
                [duct.point(u, drop, stem[2]), duct.point(station, lip, z)],
                [
                    duct.point(u, edge - duct.center, stem[2]),
                    duct.point(station, drop, stem[2]),
                    duct.point(station, drop, z),
                ],
                [
                    duct.point(u, edge - duct.center, stem[2]),
                    duct.point(station, drop, stem[2]),
                    duct.point(station, lip, z),
                ],
            )
            for head in heads:
                lead = cc.clean([pin, stem, *head, inside])
                try:
                    seg = list(cc.pieces(lead, bend))
                except ValueError:
                    continue
                if occ.hits(seg, radius, 0.0, first=True, ignore=n):
                    continue
                path = network.refit_front_socket(
                    w,
                    old,
                    side,
                    ducts,
                    boxes,
                    occ,
                    [(duct.name, lead)],
                    max_outside=budget,
                )
                if not path or tuple(path) in seen:
                    continue
                seen.add(tuple(path))
                if network.opening_score(w, path, ducts)[:2] > original_score:
                    continue
                rec = pack.records_for([w], {n: path})[n]
                if w.get("inline_fitting"):
                    sleeve = inline_fitting.place(w, path, ducts, boxes, occ)
                    if not sleeve:
                        continue
                    rec.update(fittings=[sleeve], splice_center_mm=sleeve["center"])
                options.append(rec)
    return options


def _select(members, banks, d, ducts, boxes, exe, folder):
    options = folder / "options"
    answer = folder / "result"
    rows = {}
    with options.open("w") as out:
        print(len(members), file=out)
        for (w, side), bank in zip(members, banks):
            pin = w[side]
            row = rows.setdefault((round(pin[d.side], 2), round(pin[2], 2)), len(rows))
            print(1, len(bank), file=out)
            for candidate in bank:
                face, lateral, slot = measure(w, side, candidate, d, ducts, boxes)
                seg = []
                for item in [candidate, *candidate.get("fittings", ())]:
                    seg.extend(
                        (item["diameter"] / 2 + e, a, b)
                        for _, a, b, e in cc.pieces(
                            cc.clean(item["points"]), item["fillet_radius"]
                        )
                    )
                print(
                    round(face / 0.05),
                    lateral,
                    lateral,
                    0,
                    row,
                    pin[d.axis],
                    slot,
                    len(seg),
                    file=out,
                )
                for radius, a, b in seg:
                    print(radius, *a, *b, file=out)
    subprocess.run([exe, options, answer, "--front"], check=True)
    picks = list(map(int, answer.read_text().split()))
    if len(picks) != len(members) or min(picks) < 0:
        return {}
    return {w["wire_number"]: bank[i] for (w, _), bank, i in zip(members, banks, picks)}


def align(wires, ducts, boxes, fixed, rows):
    grouped = groups(wires, rows, ducts)
    if not grouped:
        return rows
    with TemporaryDirectory() as temp:
        folder = Path(temp)
        exe = pack.build_selector(folder)
        for (device, d, sign), members in grouped.items():
            if any(
                measure(w, s, rows[w["wire_number"]], d, ducts, boxes) is None
                for w, s in members
            ):
                continue
            jobs = [
                (w, side, device, d, sign, members, ducts, boxes, fixed, rows)
                for w, side in members
            ]
            with ProcessPoolExecutor(min(7, len(jobs))) as pool:
                banks = list(pool.map(_options, jobs))
            chosen = _select(members, banks, d, ducts, boxes, exe, folder)
            if chosen:

                def quality(layout):
                    costs = [
                        measure(w, s, layout[w["wire_number"]], d, ducts, boxes)
                        for w, s in members
                    ]
                    return (
                        max(round(x / 0.05) for x, _, _ in costs),
                        max(y for _, y, _ in costs),
                        sum(y for _, y, _ in costs),
                    )

                if quality(chosen) < quality(rows):
                    rows.update(chosen)
    return rows
