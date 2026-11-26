"""Repair colliding proposals from the current solve using spatial conflict prices.

Resource-local history follows the PathFinder/VPR idea. Here the resource is
a short piece of a physical wire envelope and acceptance uses actual clearance.
https://github.com/verilog-to-routing/vtr-verilog-to-routing/blob/master/vpr/src/route/route_common.cpp

Local shortcuts vary the coordinates of an existing interior path and recheck
each rounded bend, related to the path optimization of Geraerts and Overmars.
https://doi.org/10.1177/0278364907079280
"""

from collections import Counter, defaultdict
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from math import ceil, dist, floor
import os

import capsule_check as cc
import harness_pack as pack
import harness_search as search
import inline_fitting
import terminal_network as net


def parts(row):
    for part in (row, *row.get("fittings", ())):
        yield list(cc.pieces(cc.clean(part["points"]), part["fillet_radius"])), part[
            "diameter"
        ] / 2


def spatial_pieces(segments, pitch):
    """Label short physical capsules so a long trunk is not priced at its endpoint."""
    for _, start, end, error in segments:
        direction = cc.sub(end, start)
        count = max(1, ceil(dist(start, end) / pitch))
        a = start
        for j in range(1, count + 1):
            b = cc.along(start, direction, j / count)
            cell = tuple(floor((u + v) / (2 * pitch)) for u, v in zip(a, b))
            yield cell, (cc.bounds(a, b), a, b, error)
            a = b


class Contacts:
    def __init__(self, rows, pitch):
        self.occupied = cc.Occupancy()
        self.pieces = defaultdict(list)
        for owner, row in rows.items():
            for segments, radius in parts(row):
                for cell, piece in spatial_pieces(segments, pitch):
                    key = (owner, cell)
                    self.pieces[key].append((piece, radius))
                    self.occupied.add(key, (piece,), radius)

    def locations(self, segments, radius):
        return {h["other"] for h in self.occupied.hits(segments, radius, 0.0)}

    def conflicts(self, row):
        return set().union(*(self.locations(seg, radius) for seg, radius in parts(row)))


class ConflictHistory:
    """Carry physical resource costs across rounds, including vacated locations."""

    def __init__(self):
        self.weight = Counter()
        self.seen = set()
        self.envelopes = cc.Occupancy()

    def record(self, other, hits):
        self.weight.update({cell for _, cell in hits})
        for key in hits:
            for piece, radius in other.pieces[key]:
                physical = (key[1], piece, radius)
                if physical not in self.seen:
                    self.envelopes.add(key[1], (piece,), radius)
                    self.seen.add(physical)

    def cost(self, segments, radius):
        return sum(
            self.weight[hit["other"]]
            for hit in self.envelopes.hits(segments, radius, 0.0)
        )


def displacements(points, centers, pitch, wire):
    """Offer both a local bypass on a long chord and a shift of existing bends."""
    step = wire["diameter"] + 0.15
    f = wire["fillet_radius"]
    near = sorted(
        range(1, len(points) - 2),
        key=lambda i: min(
            cc.segment_distance2(points[i], points[i + 1], c, c) for c in centers
        ),
    )[:4]
    for i in near:
        a, b = points[i : i + 2]
        length = dist(a, b)
        along = tuple(v / length for v in cc.sub(b, a))
        stations = sorted(
            {
                round(cc.dot(cc.sub(c, a), along), 1)
                for c in centers
                if cc.segment_distance2(a, b, c, c) <= 3 * pitch**2
            }
        )
        if not stations:
            continue
        # A collision may be halfway along a long straight with no nearby knot.
        # Add a flat bypass with sloping ends, retaining the same terminal leads.
        for mag in (1, 2, 4):
            offset = step * mag
            ramp = max(2 * f, offset * 1.5)
            left, right = stations[0] - pitch, stations[-1] + pitch
            if left - ramp <= f or right + ramp >= length - f:
                continue
            for axis in (2, 1, 0):
                if abs(along[axis]) > 0.85:
                    continue
                for sign in (-1, 1):
                    bridge = []
                    for t, h in (
                        (left - ramp, 0),
                        (left, offset),
                        (right, offset),
                        (right + ramp, 0),
                    ):
                        pt = list(cc.along(a, along, t))
                        pt[axis] += sign * h
                        bridge.append(tuple(pt))
                    yield points[: i + 1] + bridge + points[i + 1 :]
    # Reconnect both sides of an obstructed run. This can remove a redundant
    # turn through a junction instead of shifting one of its corners in place.
    windows = {
        (lo, hi)
        for i in near
        for lo in range(max(1, i - 5), i + 1)
        for hi in range(i + 2, min(len(points) - 1, i + 8))
    }
    for lo, hi in sorted(windows, key=lambda pair: (pair[0] - pair[1], pair)):
        a, b = points[lo], points[hi]
        head, tail = points[: lo + 1], points[hi:]
        yield head + tail
        for x, y in ((a[0], b[1]), (b[0], a[1])):
            for z in (a[2], b[2], (a[2] + b[2]) / 2):
                yield head + [(x, y, z)] + tail
        # Interpolating one coordinate can move several successive bends to a
        # common depth without disturbing their lateral through-aperture path.
        old = points[lo : hi + 1]
        lengths = [0.0]
        for u, v in zip(old, old[1:]):
            lengths.append(lengths[-1] + dist(u, v))
        for axis in (2, 0, 1):
            mid = []
            for pt, station in zip(old[1:-1], lengths[1:-1]):
                coord = list(pt)
                coord[axis] = a[axis] + (b[axis] - a[axis]) * station / lengths[-1]
                mid.append(tuple(coord))
            yield head + mid + tail
    for mag in (1, 2, 4, 6):
        for i in near:
            for first, last in (
                (i, i + 1),
                (i, i),
                (i + 1, i + 1),
                (i - 1, i + 1),
                (i, i + 2),
            ):
                if first < 2 or last > len(points) - 3:
                    continue
                for axis in (2, 1, 0):
                    for sign in (-1, 1):
                        moved = list(points)
                        for k in range(first, last + 1):
                            p = list(moved[k])
                            p[axis] += sign * mag * step
                            moved[k] = tuple(p)
                        yield moved


def local_variants(wire, seed, locations, pitch, ducts, boxes, hard):
    """Check an interior repair against the same build constraints as a full route."""
    points = cc.clean(seed["points"])
    centers = [tuple((v + 0.5) * pitch for v in cell) for cell in sorted(locations)]
    if not centers:
        return
    f = wire["fillet_radius"]
    r = wire["diameter"] / 2
    ceiling = wire.get("routing_ceiling_mm", float("inf"))
    original = list(cc.pieces(points, f))
    entries = [search.ar.first_entry(original, ducts, rev) for rev in (False, True)]
    itinerary = wire.get("duct_path")
    if isinstance(itinerary, str):
        itinerary = itinerary.split("+")
    if not all(entries):
        return
    seen = set()
    for moved in displacements(points, centers, pitch, wire):
        moved = cc.clean(moved)
        key = tuple(moved)
        if key in seen or max(p[2] for p in moved) + r > ceiling:
            continue
        seen.add(key)
        try:
            seg = list(cc.pieces(moved, f))
        except ValueError:
            continue
        if hard.hits(seg, r, 0, first=True):
            continue
        if not search.stays_in_ducts(seg, ducts) or not search.local_entries(
            wire, seg, ducts
        ):
            continue
        hits = [search.ar.first_entry(seg, ducts, rev) for rev in (False, True)]
        if any(
            not new
            or new[0] is not old[0]
            or dist(new[1], old[1]) > 1e-6
            or dist(new[2], old[2]) > 1e-6
            for new, old in zip(hits, entries)
        ):
            continue
        if itinerary and search.visited_ducts(seg, ducts) != list(itinerary):
            continue
        if any(
            cc.geometry(moved, wire, ducts, boxes, f, segments=seg, check_self=True)[1:]
        ):
            continue
        record = pack.records_for([wire], {wire["wire_number"]: moved})[
            wire["wire_number"]
        ]
        if wire.get("inline_fitting"):
            fitting = inline_fitting.place(wire, moved, ducts, boxes, hard)
            if not fitting:
                continue
            record.update(fittings=[fitting], splice_center_mm=fitting["center"])
        yield record


def repair(task):
    """Temporarily keep conflicting proposals on both sides of the same junction."""
    target, candidate, blockers, installed, variant = task
    wires, ducts, boxes, fixed, banks, preferred = net.network
    definitions = {w["wire_number"]: w for w in wires}
    pitch = min(d.pitch for d in ducts)
    tags = {d.name: d for d in ducts}
    active = {n: installed[n] for n in blockers}
    active[target] = candidate
    locked = {**fixed, **{n: row for n, row in installed.items() if n not in active}}
    hard = pack.make_occupancy(locked)
    history = ConflictHistory()
    proposals = []
    for epoch in range(3):
        progress = False
        order = sorted(
            active, key=lambda n: (n == target, n), reverse=bool((epoch + variant) % 2)
        )
        for name in order:
            row = active[name]
            other = Contacts({n: r for n, r in active.items() if n != name}, pitch)
            hits = other.conflicts(row)
            if not hits:
                continue
            cells = {cell for _, cell in hits}
            history.record(other, hits)
            wire = definitions[name]

            def rank(locations):
                return (
                    len({owner for owner, _ in locations}),
                    sum(1 + history.weight[cell] for _, cell in locations),
                )

            old = rank(hits)
            winner, score = row, old
            for alt in local_variants(wire, row, cells, pitch, ducts, boxes, hard):
                score_alt = rank(other.conflicts(alt))
                if score_alt < score:
                    winner, score = alt, score_alt
                    if not score[0]:
                        break
            if score[0]:
                # Force a change at the most disputed physical contact, allowing
                # the remainder of both routes to move on subsequent rounds.
                constraint = pack.make_occupancy(locked)
                hottest = sorted(hits, key=lambda k: (-history.weight[k[1]], k))[0]
                for piece, radius in other.pieces[hottest]:
                    constraint.add(hottest, (piece,), radius)

                @lru_cache(maxsize=8192)
                def price_for(segments, radius):
                    contacts = other.locations(segments, radius)
                    return 80 * len(contacts) + 35 * history.cost(segments, radius)

                def price(segments, radius):
                    return price_for(tuple(segments), radius)

                alt = net.connect_record(
                    wire,
                    ducts,
                    boxes,
                    constraint,
                    banks[name],
                    preferred,
                    tags,
                    price,
                    fine=True,
                )
                if alt:
                    proposals.append({name: alt})
                    cost = rank(other.conflicts(alt))
                    if cost < score:
                        winner, score = alt, cost
            if score < old:
                active[name] = winner
                proposals.append({name: winner})
                progress = True
        if not progress:
            break
    return proposals


def pin_groups(wires, installed, tasks):
    """Try adjacent pins that have competed for either end of a pending circuit."""
    by_name = {w["wire_number"]: w for w in wires}
    neighbors = defaultdict(set)
    for name, _, blockers, *_ in tasks:
        neighbors[name].update(blockers)
    for name, blockers in sorted(neighbors.items()):
        w = by_name[name]
        adjacent = []
        for n in installed:
            v = by_name[n]
            distance = min(
                (
                    dist(w[a], v[b])
                    for a, dev in (("start", "from_device"), ("end", "to_device"))
                    for b, other_dev in (("start", "from_device"), ("end", "to_device"))
                    if w[dev] == v[other_dev]
                    and w[a + "_direction"] == v[b + "_direction"]
                ),
                default=float("inf"),
            )
            if distance <= w["diameter"] + v["diameter"]:
                adjacent.append((distance, n))
        adjacent.sort(key=lambda pair: (pair[1] not in blockers, pair[0], pair[1]))
        if any(n in blockers for _, n in adjacent):
            group = [n for _, n in adjacent[:3]]
            yield [name, *group], installed


def repair_pins(task):
    from pin_access import route_group

    names, installed = task
    wires, ducts, boxes, fixed, banks, preferred = net.network
    definitions = {w["wire_number"]: w for w in wires}
    hard = {**fixed, **{n: r for n, r in installed.items() if n not in names}}
    return route_group(
        [definitions[n] for n in names], ducts, boxes, hard, banks, preferred
    )


def repair_junctions(task):
    from continuous_recovery import recover

    target, installed, *prepare = task
    wires, ducts, boxes, fixed, banks, preferred = net.network
    if prepare and prepare[0]:
        from front_repair import refit_occupied_leads

        # Unclaimed short approaches can be lost when the last trunks are
        # installed. Also search with the exposed detours already corrected.
        assembly = {n: dict(r) for n, r in {**fixed, **installed}.items()}
        refit_occupied_leads(wires, ducts, boxes, assembly)
        installed = {n: assembly[n] for n in installed}
    diagnostics = {}
    result = recover(
        wires,
        ducts,
        boxes,
        fixed,
        banks,
        preferred,
        installed,
        report=diagnostics,
        targets=None if target is None else {target},
    )
    added = result.keys() - installed.keys()
    if added:
        from front_repair import refit_occupied_leads

        changed = added | {
            n
            for n in result.keys() & installed.keys()
            if result[n]["points"] != installed[n]["points"]
        }
        movable = [w for w in wires if w["wire_number"] in changed]
        assembly = {n: dict(r) for n, r in {**fixed, **result}.items()}
        refit_occupied_leads(movable, ducts, boxes, assembly)
        result = {n: assembly[n] for n in result}
    return result, diagnostics.get("continuous_recovery", [])


def select_checked(incumbent, proposals, selector):
    """Use the worker's geometry and banks to evaluate a candidate portfolio."""
    from route_portfolio import merge

    wires, ducts, _, fixed, _, _ = net.network
    return merge(
        wires, ducts, fixed, incumbent, proposals, selector=selector, check_entries=True
    )


def independent_candidate(name):
    """Build a proposal for a pending circuit from the current mounted geometry."""
    wires, ducts, boxes, fixed, banks, preferred = net.network
    wire = next(w for w in wires if w["wire_number"] == name)
    row = net.connect_record(
        wire,
        ducts,
        boxes,
        pack.make_occupancy(fixed),
        banks[name],
        preferred,
        {d.name: d for d in ducts},
        fine=True,
    )
    return {name: row} if row else {}


def refine_layout(wires, ducts, boxes, fixed, installed, *, report=None):
    """Finish a layout whose stock cables and terminal leads have been seated."""
    import tempfile
    from pathlib import Path

    audit = net.front_approach.check_exposure(
        wires, installed, ducts, check_receivers=True
    )
    defects = {
        row["wire"] for row in audit["violations"] + audit["receiver_violations"]
    }
    if len(installed) == len(wires) and not defects:
        return installed
    kept = {n: r for n, r in installed.items() if n not in defects}
    if report is not None:
        report["reopened_terminal_access"] = sorted(defects)
    search.terminal_spreads(wires)
    banks = net.terminal_bank(wires, ducts, boxes, fixed)
    pref = net.allocate(wires, banks, ducts, fixed)
    with tempfile.TemporaryDirectory() as tmp:
        selector = pack.build_selector(Path(tmp))
        result = improve(
            wires,
            ducts,
            boxes,
            fixed,
            banks,
            pref,
            kept,
            [],
            selector,
            report=report,
        )

    return result if installed.keys() <= result.keys() else installed


def improve(
    wires,
    ducts,
    boxes,
    fixed,
    banks,
    preferred,
    best,
    archive,
    selector,
    *,
    report=None,
):
    from network_search import conflict_jobs

    requested = {w["wire_number"] for w in wires}
    if requested <= best.keys() or not ducts:
        return best
    with ProcessPoolExecutor(
        min(4, len(requested), os.cpu_count() or 1),
        initializer=net.init_network,
        initargs=(wires, ducts, boxes, fixed, banks, preferred),
    ) as pool:
        alternatives = []
        junction_log = []
        # A complete pass can choose mutually compatible branch topologies
        # before any individual missing circuit has fixed a scarce junction.
        passes = [(None, best)]
        if net.front_approach.check_exposure(wires, best, ducts)["violations"]:
            passes.append((None, best, True))
        for group, messages in pool.map(repair_junctions, passes):
            if messages:
                alternatives.append(group)
                junction_log.extend(messages)
        if alternatives:
            best = pool.submit(select_checked, best, alternatives, selector).result()
        while missing := sorted(requested - best.keys()):
            combined = []
            for group, messages in pool.map(
                repair_junctions, [(n, best) for n in missing]
            ):
                if messages:
                    combined.append(group)
                    junction_log.extend(messages)
            if not combined:
                break
            previous = len(best)
            alternatives.extend(combined)
            best = pool.submit(select_checked, best, combined, selector).result()
            if len(best) <= previous:
                break
        if len(best) < len(wires):
            if not archive:
                archive.extend(
                    pool.map(independent_candidate, sorted(requested - best.keys()))
                )
            tasks = [t for t in conflict_jobs(wires, best, archive) if t[0] not in best]
            pin_futures = [
                pool.submit(repair_pins, group)
                for group in pin_groups(wires, best, tasks)
            ]
            jobs = [(*task, i % 2) for i, task in enumerate(tasks)]
            alternatives.extend(
                p for proposals in pool.map(repair, jobs) for p in proposals
            )
            alternatives.extend(group for f in pin_futures if (group := f.result()))
        if report is not None:
            report["junction_trials"] = junction_log
        archive.extend(alternatives)
        selected = pool.submit(select_checked, best, archive, selector).result()
    print(
        "Spatial conflict repair:",
        len(alternatives),
        "proposals;",
        len(selected),
        "/",
        len(wires),
        "installed",
        flush=True,
    )
    if report is not None:
        report.setdefault("stages", []).append(
            dict(
                stage="spatial_repair",
                candidates=len(alternatives),
                connected=sorted(selected),
            )
        )
    return selected
