"""Reserve all terminal approaches before assigning the remaining space in each duct."""

from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import os
import tempfile

import capsule_check as cc
import duct_walk
import front_approach
import harness_pack as pack
import harness_search as search
import inline_fitting

LANES = (-6.8, -3.4, 0.0, 3.4, 6.8)
LEVELS = (25.0, 28.0, 31.0, 34.0, 37.0, 40.0)
DEPTHS = (18.0, 21.0, *LEVELS)


def prepare(w):
    ducts, boxes, occ = pack.worker_ducts, pack.worker_boxes, pack.occupancy
    ends = search.terminal_approaches(w, ducts, boxes, occ, LANES, LEVELS)
    result = {}
    for side in ("start", "end"):
        choices = []
        for d in search.receiving_ducts(w, side, ducts):
            for p in ends(side, d):
                seg = list(cc.pieces(p, w["fillet_radius"]))
                hit = search.ar.first_entry(seg, ducts)
                if not hit or hit[0] is not d or search.crossed_covers(seg, ducts):
                    continue
                pin = w[side]
                if search.ar.faces_bank(pin, w[side + "_direction"], d):
                    sign = 1 if pin[d.side] > d.center else -1
                    if abs(sign * (hit[1][d.side] - d.center) - 12.5) > 1e-5:
                        continue
                    stations = d.entry_stations(pin[d.axis], w["diameter"] / 2, sign)
                    if (
                        stations
                        and hit[2][d.axis]
                        > abs(stations[0] - pin[d.axis]) + 2 * d.pitch
                    ):
                        continue
                choices.append((search.lead_rank(w, side, p, seg, ducts), d.name, p))
        row = front_approach.preferred_row(w, side, ducts)
        box = dict(boxes).get(w["from_device" if side == "start" else "to_device"])
        if row and box and w.get("routing_ceiling_mm") is not None:
            for tag, pts in front_approach.visible_leads(
                w, side, row, box, ducts, boxes, occ, w["routing_ceiling_mm"]
            ):
                seg = list(cc.pieces(pts, w["fillet_radius"]))
                choices.append((search.lead_rank(w, side, pts, seg, ducts), tag, pts))
        choices.sort(key=lambda x: x[0])
        result[side] = [(tag, p) for _, tag, p in choices]
    return w["wire_number"], result


def terminal_bank(wires, ducts, boxes, fixed):
    if not wires:
        return {}
    with ProcessPoolExecutor(
        min(7, len(wires)), initializer=pack.initialize, initargs=(ducts, boxes, fixed)
    ) as pool:
        return dict(pool.map(prepare, wires))


def allocate(wires, leads, ducts, fixed):
    groups = []
    opts = {}
    for w in wires:
        name = w["wire_number"]
        for side in ("start", "end"):
            key = name + "/" + side
            groups.append(dict(w, wire_number=key, lead_side=side))
            opts[key] = [p for _, p in leads[name][side]]
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        exe = pack.build_selector(tmp)
        return pack.select(groups, opts, fixed, exe, tmp, ducts)


def connect(
    w,
    ducts,
    boxes,
    occ,
    bank,
    pref,
    tagmap,
    congestion=None,
    fine=False,
    *,
    route_cost=None,
    continuous=False,
    half_pitch=False,
):
    name = w["wire_number"]
    options = {}
    for side in ("start", "end"):
        grouped = defaultdict(list)
        first = pref.get(name + "/" + side)
        row = front_approach.preferred_row(w, side, ducts)
        available = []
        for tag, path in bank[side]:
            seg = list(cc.pieces(path, w["fillet_radius"]))
            if not occ.hits(seg, w["diameter"] / 2, 0.0, first=True, ignore=name):
                hit = search.ar.first_entry(seg, ducts)
                available.append(
                    (
                        0 if first and tuple(path) == tuple(first) else 1,
                        tag,
                        path,
                        (
                            front_approach.access_tier(row, hit, w, side),
                            (search.opening_choice(w, side, hit) or (0, None))[0],
                        ),
                    )
                )
        for _, tag, p, tier in sorted(available, key=lambda item: item[0]):
            grouped[tier].append((tagmap[tag], p))
        options[side] = (
            {(0, 0): [choice for choices in grouped.values() for choice in choices]}
            if continuous else grouped
        )

    def validate(pts):
        try:
            seg = list(cc.pieces(pts, w["fillet_radius"]))
        except ValueError:
            return False
        if (occ.hits(seg, w["diameter"] / 2, 0.0, first=True, ignore=name)
                or not search.stays_in_ducts(seg, ducts)
                or not search.local_entries(w, seg, ducts)):
            return False
        _, walls, obstacles = cc.geometry(
            pts, w, ducts, boxes, w["fillet_radius"], segments=seg, check_self=True
        )
        if not obstacles and len(walls) == 1 and walls[0].get("reason") == "wire self-intersection":
            looped.add(tuple(map(tuple, pts)))
        return not walls and not obstacles


    lanes = tuple(-7.5 + i * 2.5 for i in range(7)) if fine else LANES
    edge = min(d.channel_half_width(w["diameter"] / 2) for d in ducts)
    if edge > 8.0:
        lanes = (-edge, *lanes, edge)
    # Retain the closest aperture at both ends before widening either end.
    # A full in-duct search runs at each level with the other jackets in place.
    pairs = sorted(
        ((i, j) for i in options["start"] for j in options["end"]),
        key=lambda ij: (
            max(t[0] for t in ij),
            sum(t[0] for t in ij),
            sum(t[1] != 0 for t in ij),
            sum(t[1] for t in ij),
            ij,
        ),
    )
    for i, j in pairs:
        looped = set()
        ends = []
        for side, tier in (("start", i), ("end", j)):
            grouped = defaultdict(list)
            for d, path in options[side][tier]:
                grouped[d].append(path)
            ends.append(grouped)
        route = duct_walk.join(
            w,
            ducts,
            boxes,
            occ,
            *ends,
            lanes,
            tuple(17.5 + i * 2.35 for i in range(11)) if fine else DEPTHS,
            validate,
            congestion,
            route_cost,
            **({"continuous": True, "half_pitch": half_pitch} if continuous else {}),
        )
        if route:
            return route
        if looped:
            from route_unwind import remove_self_intersections

            # Keep the existing pair of tooth openings. A legal in-duct
            # shortcut can resolve a loop before we widen the terminal access.
            for path in sorted(looped, key=lambda p: (len(p), p))[:4]:
                adjusted = remove_self_intersections(w, path, ducts, boxes, occ)
                if adjusted and validate(adjusted) and (
                    route_cost is None or route_cost(adjusted) is not None
                ):
                    return adjusted
    return None


def connect_record(w, ducts, boxes, occ, bank, pref, tagmap, congestion=None, fine=False,
                   *, continuous=False, half_pitch=False):
    """Route the jacket and its required inline fitting into one assembly record.

    congestion, when supplied, scores a list of capsule segments and its radius.
    """
    fittings = {}
    name = w["wire_number"]

    def assess(points):
        key = tuple(points)
        if key not in fittings:
            fitting = inline_fitting.place(w, points, ducts, boxes, occ, congestion)
            cost = None
            if fitting:
                cost = 0.0
                if congestion:
                    segments = list(cc.pieces(fitting["points"], 0.0))
                    cost = congestion(segments, fitting["diameter"] / 2)
            fittings[key] = (fitting, cost)
        return fittings[key][1]

    points = connect(
        w,
        ducts,
        boxes,
        occ,
        bank,
        pref,
        tagmap,
        (lambda seg: congestion(seg, w["diameter"] / 2)) if congestion else None,
        fine=fine,
        route_cost=assess if w.get("inline_fitting") else None,
        continuous=continuous,
        half_pitch=half_pitch,
    )
    if points is None:
        return None
    record = pack.records_for([w], {name: points})[name]
    if w.get("inline_fitting"):
        if assess(points) is None:
            return None
        fitting, _ = fittings[tuple(points)]
        record.update(fittings=[fitting], splice_center_mm=fitting["center"])
    return record


def routed_records(wires, ducts, boxes, fixed, bank, preferred, order):
    occ = pack.make_occupancy(fixed)
    reservations = defaultdict(set)

    def add(name, pts, w):
        seg = list(cc.pieces(pts, w["fillet_radius"]))
        r = w["diameter"] / 2
        occ.add(name, seg, r)
        return {key for b, _, _, e in seg for key in occ.keys(b, r + e)}

    for w in wires:
        n = w["wire_number"]
        for side in ("start", "end"):
            pts = preferred.get(n + "/" + side)
            if pts:
                reservations[n].update(add(n, pts, w))
    records = {}
    tagmap = {d.name: d for d in ducts}
    for w in order:
        n = w["wire_number"]
        record = connect_record(w, ducts, boxes, occ, bank[n], preferred, tagmap)
        if record:
            occ.release(n, reservations[n])
            for component in (record, *record.get("fittings", ())):
                add(n, component["points"], component)
            records[n] = record
    return {
        w["wire_number"]: records[w["wire_number"]]
        for w in wires
        if w["wire_number"] in records
    }


def negotiate(task):
    """Displace and rebuild routes, optionally returning proposals before selection."""
    from collections import Counter
    from random import Random

    seed, initial, rounds, *options = task
    collect = bool(options and options[0])
    candidates = []
    wires, ducts, boxes, fixed, bank, preferred = network
    by_name = {w["wire_number"]: w for w in wires}
    tagmap = {d.name: d for d in ducts}
    hard = pack.make_occupancy(fixed)
    rng = Random(seed)
    paths = dict(initial)
    history = Counter()
    best = dict(paths)
    stagnant = 0
    best_rank = front_approach.solution_rank(paths, wires, ducts)
    for epoch in range(rounds):
        pending = [n for n in by_name if n not in paths]
        if not pending:
            break
        rng.shuffle(pending)
        previous = len(best)
        for n in pending:
            w = by_name[n]
            occupied = pack.make_occupancy({**fixed, **paths})
            record = connect_record(
                w,
                ducts,
                boxes,
                occupied,
                bank[n],
                preferred,
                tagmap,
                fine=(epoch + seed) % 2 == 0,
            )
            if not record:
                # Explore different displacement chains even when only one net
                # is missing. A fixed subset keeps past winners in their lanes.
                pinned = set()
                if epoch or seed % 3:
                    protected = rng.uniform(0.12, 0.76)
                    pinned = {k for k in paths if rng.random() < protected}
                available = {k: v for k, v in paths.items() if k not in pinned}
                locked = (
                    pack.make_occupancy({**fixed, **{k: paths[k] for k in pinned}})
                    if pinned
                    else hard
                )
                soft = pack.make_occupancy(available)

                def penalty(segments, radius):
                    return sum(
                        80.0 + 35.0 * history[hit["other"]]
                        for hit in soft.hits(segments, radius, 0.0)
                    )

                record = connect_record(
                    w,
                    ducts,
                    boxes,
                    locked,
                    bank[n],
                    preferred,
                    tagmap,
                    penalty,
                    fine=(epoch + seed) % 2 == 1,
                )
                if not record:
                    continue
                if collect:
                    candidates.append({n: record})
                hits = occupied_blockers(record, soft)
                if len(hits) > 2 and epoch % 5:
                    continue
                for other in hits:
                    paths.pop(other)
            elif collect:
                candidates.append({n: record})
            history[n] += 1
            paths[n] = record
            if len(paths) >= len(best):
                rank = front_approach.solution_rank(paths, wires, ducts)
                if rank < best_rank:
                    best = dict(paths)
                    best_rank = rank
        stagnant = 0 if len(best) > previous else stagnant + 1
        if stagnant >= 4:
            paths = dict(best)
            stagnant = 0
    return (best, candidates) if collect else best


def occupied_blockers(record, occupied):
    """Return installed circuit names that block any part of an assembly."""
    return list(
        dict.fromkeys(
            hit["other"]
            for part in (record, *record.get("fittings", ()))
            for hit in occupied.hits(
                list(cc.pieces(cc.clean(part["points"]), part["fillet_radius"])),
                part["diameter"] / 2,
                0.0,
            )
        )
    )


def init_network(*args):
    global network
    network = args


def initial_pass(seed):
    from random import Random

    wires, ducts, boxes, fixed, bank, preferred = network
    order = list(wires)
    Random(seed).shuffle(order)
    if seed % 2:
        order.sort(key=lambda w: -w["fillet_radius"])
    return routed_records(
        wires, ducts, boxes, fixed, bank, preferred if seed % 3 else {}, order
    )


def recover_one(task):
    """Try one congested net, then restore every displaced conductor before committing."""
    from random import Random

    name, base, seed = task
    wires, ducts, boxes, fixed, bank, preferred = network
    by_name = {w["wire_number"]: w for w in wires}
    w = by_name[name]
    tags = {d.name: d for d in ducts}
    rng = Random(seed)
    pinned = {
        n: v
        for n, v in base.items()
        if v.get("fittings") or rng.random() < rng.uniform(0.48, 0.98)
    }
    locked = pack.make_occupancy({**fixed, **pinned})
    others = pack.make_occupancy({n: v for n, v in base.items() if n not in pinned})
    record = connect_record(
        w,
        ducts,
        boxes,
        locked,
        bank[name],
        preferred,
        tags,
        lambda seg, radius: 100.0 * len(others.hits(seg, radius, 0.0)),
        fine=bool(seed % 2),
    )
    if not record:
        return {}
    moved = occupied_blockers(record, others)
    if len(moved) > 4:
        return {}
    result = {n: v for n, v in base.items() if n not in moved}
    result[name] = record
    rng.shuffle(moved)
    for n in moved:
        w = by_name[n]
        occupied = pack.make_occupancy({**fixed, **result})
        record = connect_record(
            w, ducts, boxes, occupied, bank[n], preferred, tags, fine=True
        )
        if not record:
            return {}
        result[n] = record
    return result


def plan(wires, ducts, boxes, fixed):
    """Assign local leads jointly and resolve contention inside the ducts."""
    wires = sorted(wires, key=lambda w: (w["start"], w["end"]))
    if not wires:
        return {}
    search.terminal_spreads(wires)
    bank = terminal_bank(wires, ducts, boxes, fixed)
    preferred = allocate(wires, bank, ducts, fixed)
    options = {w["wire_number"]: [] for w in wires}
    workers = min(6, len(wires), os.cpu_count() or 1)

    def quality(rows):
        return front_approach.solution_rank(rows, wires, ducts)

    best = {}
    stagnant = 0
    with (
        tempfile.TemporaryDirectory() as tmp,
        ProcessPoolExecutor(
            workers,
            initializer=init_network,
            initargs=(wires, ducts, boxes, fixed, bank, preferred),
        ) as pool,
    ):
        folder = Path(tmp)
        selector = pack.build_selector(folder)
        solutions = list(pool.map(initial_pass, range(workers)))
        for generation in range(7):
            previous = len(best)
            for result in solutions:
                if quality(result) < quality(best):
                    best = result
                for n, row in result.items():
                    options[n].append(row["points"])
            if len(best) < len(wires):
                fittings = {n: row for n, row in best.items() if row.get("fittings")}
                plain = [w for w in wires if not w.get("inline_fitting")]
                selection = pack.select(
                    plain, options, {**fixed, **fittings}, selector, folder, ducts
                )
                combined = {**fittings, **pack.records_for(plain, selection)}
                if quality(combined) < quality(best):
                    best = combined
                fill_missing(wires, ducts, boxes, fixed, best, bank, preferred)
            pending = sorted(options.keys() - best.keys())
            print("Verified local routes", len(best), "/", len(wires), flush=True)
            if not pending:
                return best
            if len(pending) <= 6:
                tasks = [
                    (n, best, 17 * generation + i)
                    for n in pending
                    for i in range(workers)
                ]
                repairs = list(pool.map(recover_one, tasks))
                for result in repairs:
                    if quality(result) < quality(best):
                        best = result
                if len(best) == len(wires):
                    return best
            stagnant = stagnant + 1 if len(best) == previous else 0
            if stagnant >= 2:
                break
            solutions = list(
                pool.map(
                    negotiate,
                    [(6143 * generation + i, best, 4) for i in range(workers)],
                )
            )
    return best


def complete_with_fittings(wires, ducts, boxes, fixed, records, bank, preferred):
    """Release both trunk routes and inline fittings when a local reservation blocks a circuit."""
    if len(records) == len(wires):
        return records
    best = records
    workers = min(6, len(wires), os.cpu_count() or 1)
    results = [records] * workers
    with ProcessPoolExecutor(
        workers,
        initializer=init_network,
        initargs=(wires, ducts, boxes, fixed, bank, preferred),
    ) as pool:
        stagnant = 0
        for cycle in range(12):
            if len(best) == len(wires):
                break
            tasks = [
                (
                    cycle * 997 + i,
                    result if len(result) >= len(best) - 1 and i % 3 else best,
                    5,
                )
                for i, result in enumerate(results)
            ]
            results = list(pool.map(negotiate, tasks))
            candidate = max(results, key=len)
            stagnant = stagnant + 1 if len(candidate) <= len(best) else 0
            if len(candidate) > len(best):
                best = candidate
            if stagnant >= 3:
                break
    return best


def fill_missing(wires, ducts, boxes, fixed, rows, bank, preferred):
    """Fill free peripheral lanes and shorten the most exposed front-facing branches."""
    tags = {d.name: d for d in ducts}
    pending = [w for w in wires if w["wire_number"] not in rows]
    pending.sort(
        key=lambda w: min(len(bank[w["wire_number"]][s]) for s in ("start", "end"))
    )
    for w in pending:
        n = w["wire_number"]
        occ = pack.make_occupancy({**fixed, **rows})
        for fine in (False, True):
            record = connect_record(
                w, ducts, boxes, occ, bank[n], preferred, tags, fine=fine
            )
            if record:
                rows[n] = record
                break
    return rows


def finish_local(wires, ducts, boxes, fixed, rows, bank, preferred):
    """Shorten front-facing exits against the complete installed harness."""
    fill_missing(wires, ducts, boxes, fixed, rows, bank, preferred)
    tags = {d.name: d for d in ducts}

    def shape_cost(w, row):
        points = cc.clean(row["points"])
        return search.merit(w, list(cc.pieces(points, w["fillet_radius"])), ducts)

    exposed = []
    for w in wires:
        n = w["wire_number"]
        if n not in rows or rows[n].get("fittings") or w.get("inline_fitting"):
            continue
        score = shape_cost(w, rows[n])
        if any(abs(w[s + "_direction"][2]) > 0.9 for s in ("start", "end")):
            exposed.append((score, w))
    for old, w in sorted(exposed, key=lambda item: item[0], reverse=True):
        n = w["wire_number"]
        occ = pack.make_occupancy(
            {**fixed, **{k: v for k, v in rows.items() if k != n}}
        )
        for side in ("start", "end"):
            if abs(w[side + "_direction"][2]) > 0.9:
                adjusted = refit_front_socket(
                    w, rows[n], side, ducts, boxes, occ, bank[n][side]
                )
                if adjusted:
                    rows[n] = pack.records_for([w], {n: adjusted})[n]
        old = shape_cost(w, rows[n])
        choices = dict(bank[n])
        for side in ("start", "end"):
            if abs(w[side + "_direction"][2]) <= 0.9:
                continue
            costs = []
            for tag, p in choices[side]:
                segments = list(cc.pieces(p, w["fillet_radius"]))
                d, point, travel = search.ar.first_entry(segments, ducts)
                costs.append((sum(travel), travel[d.axis], tag, p))
            if costs:
                nearest = min(costs)[0]
                lateral = min(item[1] for item in costs if item[0] <= nearest + 10.0)
                choices[side] = [
                    (tag, p)
                    for cost, sideways, tag, p in costs
                    if cost <= nearest + 2 * tags[tag].pitch
                    and sideways <= lateral + tags[tag].pitch
                ]
        for fine in (False, True):
            pts = connect(w, ducts, boxes, occ, choices, preferred, tags, fine=fine)
            if pts:
                row = pack.records_for([w], {n: pts})[n]
                if shape_cost(w, row) < old:
                    rows[n] = row
                break
    return rows


def refit_front_socket(
    w, row, side, ducts, boxes, occ, leads, *, max_outside=None, accept=None
):
    """Reconnect a shorter front-socket lead to a clear interior section of its own run."""
    from math import dist

    reverse = side == "end"
    f = w["fillet_radius"]
    radius = w["diameter"] / 2
    line = cc.clean(row["points"])
    if reverse:
        line.reverse()
    segments = list(cc.pieces(line, f))
    _, _, travel = search.ar.first_entry(segments, ducts)
    old = sum(travel) if max_outside is None else max_outside
    best = None
    anchors = defaultdict(list)
    for j, (a, b) in enumerate(zip(line, line[1:])):
        for d in ducts:
            limits = cc.clip(a, b, d.box)
            if not limits:
                continue
            lo, hi = limits
            for fraction in (0.1, 0.4, 0.75):
                p = cc.along(a, cc.sub(b, a), lo + (hi - lo) * fraction)
                if (
                    abs(p[d.side] - d.center) <= d.channel_half_width(radius)
                    and dist(p, b) > f
                ):
                    anchors[d.name].append((p, j))
    by_tag = {d.name: d for d in ducts}
    seen = set()
    for tag, lead in leads:
        if tag not in anchors:
            continue
        partial = list(cc.pieces(lead, f))
        hit = search.ar.first_entry(partial, ducts)
        if not hit or sum(hit[2]) >= old - 0.15:
            continue
        if occ.hits(partial, radius, 0.0, first=True, ignore=w["wire_number"]):
            continue
        d = by_tag[tag]
        for anchor, j in anchors[tag]:
            p = lead[-1]
            halfway = d.point(
                (p[d.axis] + anchor[d.axis]) / 2, p[d.side] - d.center, anchor[2]
            )
            for bridge in ((), (halfway,)):
                points = cc.clean([*lead, *bridge, anchor, *line[j + 1 :]])
                key = tuple(points)
                if key in seen:
                    continue
                seen.add(key)
                try:
                    segments = list(cc.pieces(points, f))
                except ValueError:
                    continue
                hit = search.ar.first_entry(segments, ducts)
                if not hit or sum(hit[2]) >= old - 0.15:
                    continue
                if occ.hits(segments, radius, 0.0, first=True, ignore=w["wire_number"]):
                    continue
                full = list(reversed(points)) if reverse else points
                seg = list(cc.pieces(full, f)) if reverse else segments
                if not search.stays_in_ducts(seg, ducts) or not search.local_entries(
                    w, seg, ducts
                ):
                    continue
                if w.get("duct_path") and search.visited_ducts(seg, ducts) != list(
                    w["duct_path"]
                ):
                    continue
                if w.get("allowed_ducts") and set(
                    search.visited_ducts(seg, ducts)
                ) - set(w["allowed_ducts"]):
                    continue
                if any(
                    cc.geometry(full, w, ducts, boxes, f, segments=seg, check_self=True)[
                        1:
                    ]
                ):
                    continue
                if accept is not None and not accept(full):
                    continue
                old = sum(hit[2])
                best = full
                break
    return best


def shorten_detours(wires, ducts, boxes, fixed, rows, bank, preferred):
    tags = {d.name: d for d in ducts}
    links = search.ar.connections(ducts)
    for w in wires:
        name = w["wire_number"]
        if name not in rows or w.get("inline_fitting") or w.get("duct_path"):
            continue
        row = rows[name]
        points = cc.clean(row["points"])
        f = w["fillet_radius"]
        seg = list(cc.pieces(points, f))
        visited = search.visited_ducts(seg, ducts)
        start, end = visited[0], visited[-1]
        chains = [
            seq
            for seq in search.ar.itineraries(w, ducts, links, boxes=boxes)
            if seq[0] == start and seq[-1] == end and len(seq) < len(visited)
        ]
        if not chains:
            continue
        length = cc.filleted_length(points, f)
        old = search.merit(w, seg, ducts)
        cost = {
            s: search.ar.first_entry(seg, ducts, s == "end")[2]
            for s in ("start", "end")
        }
        occ = pack.make_occupancy(
            {**fixed, **{k: v for k, v in rows.items() if k != name}}
        )
        leads = {}
        for side, tag in (("start", start), ("end", end)):
            d = tags[tag]
            leads[side] = [
                (t, p)
                for t, p in bank[name][side]
                if t == tag
                and (hit := search.ar.first_entry(list(cc.pieces(p, f)), ducts))
                and hit[2][d.axis] <= cost[side][d.axis] + 0.1
            ]
            oriented = points if side == "start" else list(reversed(points))
            for i, p in enumerate(oriented[1:], 1):
                if (
                    d.start <= p[d.axis] <= d.end
                    and abs(p[d.side] - d.center)
                    <= d.channel_half_width(w["diameter"] / 2)
                    and d.box[2] < p[2] < d.box[5]
                ):
                    leads[side].insert(0, (tag, oriented[: i + 1]))
                    break
        for chain in sorted(chains, key=len):
            for fine in (False, True):
                path = connect(
                    dict(w, duct_path=chain),
                    ducts,
                    boxes,
                    occ,
                    leads,
                    preferred,
                    tags,
                    fine=fine,
                )
                if not path:
                    continue
                new = list(cc.pieces(path, f))
                if (
                    search.merit(w, new, ducts) <= old
                    and cc.filleted_length(path, f) < length
                ):
                    rows[name] = pack.records_for([w], {name: path})[name]
                    length = cc.filleted_length(path, f)
                break
    return rows


def opening_score(w, path, ducts):
    seg = list(cc.pieces(cc.clean(path), w["fillet_radius"]))
    choices = [
        search.opening_choice(w, s, search.ar.first_entry(seg, ducts, s == "end"))
        for s in ("start", "end")
    ]
    ranks = [choice[0] if choice else 0 for choice in choices]
    return (sum(k > 0 for k in ranks), sum(ranks), search.merit(w, seg, ducts))


def prefer_openings(wires, ducts, boxes, fixed, rows, bank, preferred):
    """Retry skipped combs with all other jackets and sleeve envelopes installed."""
    import inline_fitting

    tags = {d.name: d for d in ducts}

    for _ in range(3):
        skipped = [
            (opening_score(w, rows[w["wire_number"]]["points"], ducts), w)
            for w in wires
            if w["wire_number"] in rows
        ]
        changed = False
        for old, w in sorted(skipped, key=lambda item: item[0], reverse=True):
            if not old[0]:
                break
            n = w["wire_number"]
            occ = pack.make_occupancy(
                {**fixed, **{k: v for k, v in rows.items() if k != n}}
            )
            # Only search endpoint combinations that improve the accepted solution.
            permitted = {}
            for side in ("start", "end"):
                groups = defaultdict(list)
                for tag, p in bank[n][side]:
                    seg = list(cc.pieces(p, w["fillet_radius"]))
                    hit = search.ar.first_entry(seg, ducts)
                    choice = search.opening_choice(w, side, hit)
                    groups[choice[0] if choice else 0].append((tag, p))
                permitted[side] = groups
            pairs = sorted(
                (
                    (i, j)
                    for i in permitted["start"]
                    for j in permitted["end"]
                    if (int(i > 0) + int(j > 0), i + j) < old[:2]
                ),
                key=lambda ij: (sum(k > 0 for k in ij), sum(ij), ij),
            )
            best = old
            for i, j in pairs:
                target = (int(i > 0) + int(j > 0), i + j)
                if target >= best[:2]:
                    break
                limits = {"start": permitted["start"][i], "end": permitted["end"][j]}
                for fine in (False, True):
                    points = connect(
                        w, ducts, boxes, occ, limits, preferred, tags, fine=fine
                    )
                    if not points:
                        continue
                    cost = opening_score(w, points, ducts)
                    if cost[:2] >= best[:2]:
                        continue
                    row = pack.records_for([w], {n: points})[n]
                    if w.get("inline_fitting"):
                        sleeve = inline_fitting.place(w, points, ducts, boxes, occ)
                        if not sleeve:
                            continue
                        row.update(fittings=[sleeve], splice_center_mm=sleeve["center"])
                    rows[n] = row
                    best = cost
                    changed = True
                    break
        if not changed:
            break
    return rows


def exchange_openings(wires, ducts, boxes, fixed, rows, bank, preferred):
    """Release conductors obstructing a projected aperture, then restore the whole group."""
    import inline_fitting

    by_name = {w["wire_number"]: w for w in wires}
    tags = {d.name: d for d in ducts}

    def route(n, choices, occupied):
        w = by_name[n]
        for fine in (False, True):
            path = connect(
                w, ducts, boxes, occupied, choices, preferred, tags, fine=fine
            )
            if not path:
                continue
            row = pack.records_for([w], {n: path})[n]
            if w.get("inline_fitting"):
                sleeve = inline_fitting.place(w, path, ducts, boxes, occupied)
                if not sleeve:
                    continue
                row.update(fittings=[sleeve], splice_center_mm=sleeve["center"])
            return row
        return None

    for _ in range(3):
        scores = {
            n: opening_score(by_name[n], v["points"], ducts)[:2]
            for n, v in rows.items()
        }
        improved = False
        for n in sorted(scores, key=scores.get, reverse=True):
            if not scores[n][0]:
                continue
            w = by_name[n]
            occupied = pack.make_occupancy({**fixed, **rows})
            levels = {}
            blockers = set()
            for side in ("start", "end"):
                local = defaultdict(list)
                for tag, path in bank[n][side]:
                    seg = list(cc.pieces(path, w["fillet_radius"]))
                    choice = search.opening_choice(
                        w, side, search.ar.first_entry(seg, ducts)
                    )
                    tier = choice[0] if choice else 0
                    local[tier].append((tag, path))
                    if tier != 0 or choice is None:
                        continue
                    hits = frozenset(
                        h["other"]
                        for h in occupied.hits(seg, w["diameter"] / 2, 0.0, ignore=n)
                    )
                    if 0 < len(hits) <= 2 and hits <= rows.keys():
                        blockers.add(hits)
                levels[side] = local
            # Displacements are provisional. Commit only when every circuit and
            # its inline fitting can be restored and the group's score improves.
            accepted = False
            for release in sorted(blockers, key=lambda hits: (len(hits), sorted(hits))):
                keep = {k: v for k, v in rows.items() if k != n and k not in release}
                old_total = tuple(map(sum, zip(*(scores[k] for k in (n, *release)))))
                for i, j in sorted(
                    (
                        (i, j)
                        for i in levels["start"]
                        for j in levels["end"]
                        if (int(i > 0) + int(j > 0), i + j) < scores[n]
                    ),
                    key=lambda ij: (sum(k > 0 for k in ij), sum(ij)),
                ):
                    group = {}
                    for k in (n, *sorted(release)):
                        leads = (
                            {"start": levels["start"][i], "end": levels["end"][j]}
                            if k == n
                            else bank[k]
                        )
                        candidate = route(
                            k, leads, pack.make_occupancy({**fixed, **keep, **group})
                        )
                        if not candidate:
                            break
                        group[k] = candidate
                    if len(group) != 1 + len(release):
                        continue
                    updated = {
                        k: opening_score(by_name[k], v["points"], ducts)[:2]
                        for k, v in group.items()
                    }
                    if tuple(map(sum, zip(*updated.values()))) >= old_total:
                        continue
                    rows.update(group)
                    scores.update(updated)
                    accepted = improved = True
                    break
                if accepted:
                    break
        if not improved:
            break
    return rows


def projected_leads(w, side, duct, ducts, boxes, occupied):
    """Vary the fore/aft descent before a shared aperture, keeping the front projection monotone."""
    from itertools import product

    pin, axis = w[side], w[side + "_direction"]
    device = w["from_device" if side == "start" else "to_device"]
    radius, bend = w["diameter"] / 2, w["fillet_radius"]
    box = search.ar.terminal_box(pin, device, boxes, radius)
    tip = search.ar.terminal_stem(pin, device, box, axis, bend, radius, boxes, ducts)
    bank = 1 if pin[duct.side] > duct.center else -1
    stations = [
        u
        for u in duct.entry_stations(pin[duct.axis], radius, bank)
        if duct.opening_details(pin[duct.axis], radius, bank, u)[0] == 0
    ]
    wall = duct.center + bank * 12.5
    room = bank * (tip[duct.side] - wall)
    if room <= bend:
        return []
    stub = dict(
        w,
        start=pin,
        end=pin,
        start_direction=axis,
        end_direction=axis,
        from_device=device,
        to_device=device,
    )
    heights = [h + duct.shift for h in LEVELS]
    results = []
    for u, z in product(stations, heights):
        found = []
        for a, b, lateral in product(
            (0.0, 0.18, 0.4, 0.6), (0.48, 0.68, 0.86), (0.0, 0.5, 1.0)
        ):
            if b <= a or (b - a) * room < bend:
                continue
            before = cc.along(tip, axis, a * room)
            after = list(tip)
            after[duct.side] -= b * room * bank
            after[duct.axis] += (u - tip[duct.axis]) * lateral
            after[2] = z
            lip = duct.point(u, bank * (12.5 + min(bend, room * (1 - b) / 2)), z)
            for lane in (0.0, 6.8 * bank, -6.8 * bank):
                path = cc.clean(
                    [pin, before, tuple(after), lip, duct.point(u, lane, z)]
                )
                try:
                    seg = list(cc.pieces(path, bend))
                except ValueError:
                    continue
                if occupied.hits(seg, radius, 0.0, first=True, ignore=w["wire_number"]):
                    continue
                if any(cc.geometry(path, stub, ducts, boxes, bend, segments=seg)[1:]):
                    continue
                hit = search.ar.first_entry(seg, ducts)
                choice = search.opening_choice(w, side, hit)
                if (
                    hit
                    and hit[0] is duct
                    and choice
                    and choice[0] == 0
                    and not search.crossed_covers(seg, ducts)
                ):
                    found.append((duct.name, path))
            if len(found) >= 6:
                break
        results.extend(found)
    return results


def refine_projected_leads(wires, ducts, boxes, fixed, rows, bank, preferred):
    """Keep the installed trunk where possible and stagger crowded terminal descents in depth."""
    import inline_fitting

    tags = {d.name: d for d in ducts}
    for w in wires:
        n = w["wire_number"]
        if n not in rows:
            continue
        for side in ("start", "end"):
            row = rows[n]
            segments = list(cc.pieces(cc.clean(row["points"]), w["fillet_radius"]))
            hit = search.ar.first_entry(segments, ducts, side == "end")
            choice = search.opening_choice(w, side, hit)
            if not choice or not choice[0]:
                continue
            occ = pack.make_occupancy(
                {**fixed, **{k: v for k, v in rows.items() if k != n}}
            )
            leads = projected_leads(w, side, hit[0], ducts, boxes, occ)
            if not leads:
                continue
            limits = {**bank[n], side: leads}
            old = opening_score(w, row["points"], ducts)[:2]
            for method in ("refit", "coarse", "fine"):
                path = (
                    refit_front_socket(w, row, side, ducts, boxes, occ, leads)
                    if method == "refit"
                    else connect(
                        w,
                        ducts,
                        boxes,
                        occ,
                        limits,
                        preferred,
                        tags,
                        fine=method == "fine",
                    )
                )
                if not path or opening_score(w, path, ducts)[:2] >= old:
                    continue
                rec = pack.records_for([w], {n: path})[n]
                if w.get("inline_fitting"):
                    sleeve = inline_fitting.place(w, path, ducts, boxes, occ)
                    if not sleeve:
                        continue
                    rec.update(fittings=[sleeve], splice_center_mm=sleeve["center"])
                rows[n] = rec
                break
    return rows


def preserve_alternative(wires, ducts, rows, alternative):
    """Restore compatible complete runs from a second packing of the same conductors."""
    if rows.keys() != alternative.keys():
        raise ValueError("Both layouts must contain the same complete conductors")
    by_name = {w["wire_number"]: w for w in wires}
    changed = {
        n
        for n in rows.keys() & alternative.keys()
        if rows[n]["points"] != alternative[n]["points"]
        or rows[n].get("fittings") != alternative[n].get("fittings")
        or rows[n].get("splice_center_mm") != alternative[n].get("splice_center_mm")
    }
    current = {n: rows[n] for n in changed}
    occ = pack.make_occupancy(current)
    dependencies, gains = {}, {}
    for n in changed:
        w = by_name[n]
        hits = set()
        other = alternative[n]
        for item in [other, *other.get("fittings", ())]:
            seg = list(cc.pieces(cc.clean(item["points"]), item["fillet_radius"]))
            hits.update(
                hit["other"]
                for hit in occ.hits(seg, item["diameter"] / 2, 0.0, ignore=n)
            )
        dependencies[n] = hits
        a = opening_score(w, current[n]["points"], ducts)[:2]
        b = opening_score(w, other["points"], ducts)[:2]
        gains[n] = tuple(i - j for i, j in zip(a, b))
    while changed:
        best, best_gain = set(), (0, 0)
        for n in sorted(changed):
            if gains[n] <= (0, 0):
                continue
            group, pending = set(), [n]
            while pending:
                m = pending.pop()
                if m in group:
                    continue
                group.add(m)
                pending.extend((dependencies[m] & changed) - group)
            gain = tuple(map(sum, zip(*(gains[m] for m in group))))
            if gain > best_gain:
                best, best_gain = group, gain
        if not best:
            break
        for n in best:
            rows[n] = alternative[n]
        changed -= best
    return rows
