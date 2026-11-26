"""Restore a missing circuit through a clear or locally obstructed duct itinerary.

Direction-sensitive search and visibility-tested turns are adapted to physical
cable geometry. For a reference implementation of visibility routing with
corner radii, see Microsoft MSAGL's RectilinearEdgeRouter:
https://github.com/microsoft/automatic-graph-layout/blob/master/GraphLayout/MSAGL/Routing/Rectilinear/RectilinearEdgeRouter.cs
"""

from collections import Counter
from itertools import product

import capsule_check as cc
import facing_access
import front_approach
import harness_pack as pack
import harness_search as search
import lateral_access
import terminal_network as net


def _itineraries(wire, ducts, boxes, bank, links):
    starts = {name for name, _ in bank["start"]}
    goals = {name for name, _ in bank["end"]}
    return [
        tuple(chain)
        for chain in search.ar.itineraries(wire, ducts, links, boxes=boxes)
        if chain[0] in starts and chain[-1] in goals
    ]


def _nearest_station(duct, center, direction, setback):
    return min(
        (u for u in duct.slots if (u - center) * direction >= setback),
        key=lambda u: abs(u - center),
        default=None,
    )


def _junction(wire, left, right, approach, departure, ducts, boxes, occupied):
    """Sample tangent-compatible elbow sweeps and identify single blockers."""
    if left.axis == right.axis:
        return True, Counter()
    radius, bend = wire["diameter"] / 2, wire["fillet_radius"]
    edge = min(d.channel_half_width(radius) for d in ducts)
    lanes = tuple(v for v in (-7.5, -5.0, -2.5, 0.0, 2.5, 5.0, 7.5) if abs(v) <= edge)
    if edge > 8:
        lanes = (-edge, *lanes, edge)
    heights = tuple(17.5 + i * 2.35 for i in range(11) if 17.5 + i * 2.35 >= 24.5)
    setback = max(16.0, 2 * bend + 8)
    u = _nearest_station(left, right.center, approach, setback)
    v = _nearest_station(right, left.center, departure, setback)
    if u is None or v is None:
        # A slot end can still admit a short tangential transfer in the
        # finer search. This probe supplies no evidence for moving a wire.
        return True, Counter()
    blockers = Counter()
    for a_lane, b_lane, (z, other_z) in product(
        lanes,
        lanes,
        [(z, v) for i, z in enumerate(heights) for v in heights[max(0, i - 1) : i + 2]],
    ):
        a = left.point(u, a_lane, z + left.shift)
        b = right.point(v, b_lane, other_z + right.shift)
        turn = list(a)
        turn[left.axis] = b[left.axis]
        points = cc.clean([a, tuple(turn), b])
        try:
            pieces = list(cc.pieces(points, bend))
        except ValueError:
            continue
        if any(cc.geometry(points, wire, ducts, boxes, bend, segments=pieces)[1:]):
            continue
        hits = occupied.hits(pieces, radius, 0.0)
        if not hits:
            return True, Counter()
        if len(hits) == 1:
            blockers[hits[0]["other"]] += 1
    return False, blockers


def _jobs(wire, chains, ducts, boxes, occupied, movable):
    tags = {d.name: d for d in ducts}
    junctions = {}
    jobs = []
    for chain in chains:
        constraints = []
        for i, (name, after) in enumerate(zip(chain, chain[1:])):
            left, right = tags[name], tags[after]
            head = tags[chain[i - 1]].center if i else wire["start"][left.axis]
            tail = (
                tags[chain[i + 2]].center
                if i + 2 < len(chain)
                else wire["end"][right.axis]
            )
            approach = 1 if head >= right.center else -1
            departure = 1 if tail >= left.center else -1
            key = (name, after, approach, departure)
            if key not in junctions:
                junctions[key] = _junction(
                    wire, left, right, approach, departure, ducts, boxes, occupied
                )
            clear, blockers = junctions[key]
            if not clear:
                constraints.append(blockers)
        if not constraints:
            jobs.append((len(chain), 0, 0, chain, None))
            continue
        shared = set(movable).intersection(*constraints)
        for name in shared:
            score = sum(c[name] for c in constraints)
            jobs.append((len(chain), len(constraints), -score, chain, name))
    return [(chain, name) for _, _, _, chain, name in sorted(jobs)]


def _bank(wire, original, ducts, boxes, occupied):
    bank = {side: list(options) for side, options in original.items()}
    for side in ("start", "end"):
        existing = {name for name, _ in bank[side]}
        receiving = search.receiving_ducts(wire, side, ducts)
        for duct in receiving:
            bank[side].extend(
                facing_access.facing_leads(wire, side, duct, ducts, boxes, occupied)
            )
        for duct in lateral_access.lateral_receivers(wire, side, ducts):
            if duct.name not in existing:
                bank[side].extend(
                    lateral_access.lateral_leads(
                        wire, side, duct, ducts, boxes, occupied
                    )
                )
    return bank


def _valid_receivers(wire, record, ducts):
    segments = list(cc.pieces(cc.clean(record["points"]), wire["fillet_radius"]))
    for side in ("start", "end"):
        hit = search.ar.first_entry(segments, ducts, reverse=side == "end")
        if not hit:
            return False
        row = front_approach.preferred_row(wire, side, ducts)
        if row is not None and front_approach.access_tier(row, hit) > 2:
            return False
        receiving = search.receiving_ducts(wire, side, ducts)
        if hit[0] not in receiving and not lateral_access.lateral_entry(
            wire, side, segments, ducts
        ):
            return False
    return True


def _preserves_approaches(wire, original, replacement, ducts):
    name = wire["wire_number"]

    def violations(record):
        audit = front_approach.check_exposure([wire], {name: record}, ducts)
        return {row["side"] for row in audit["violations"]}

    if violations(replacement) - violations(original):
        return False
    bend = wire["fillet_radius"]
    old = list(cc.pieces(cc.clean(original["points"]), bend))
    new = list(cc.pieces(cc.clean(replacement["points"]), bend))
    for side in ("start", "end"):
        before = search.ar.first_entry(old, ducts, reverse=side == "end")
        if search.opening_choice(wire, side, before):
            after = search.ar.first_entry(new, ducts, reverse=side == "end")
            if (
                not search.opening_choice(wire, side, after)
                or after[0] is not before[0]
            ):
                return False
    return True


def _visited(wire, row, ducts):
    pieces = list(cc.pieces(cc.clean(row["points"]), wire["fillet_radius"]))
    return tuple(search.visited_ducts(pieces, ducts))


def _ordered_banks(wire, chain, bank, ducts, occupied):
    """Keep the closest usable teeth at the head of the combined bank."""
    radius, bend = wire["diameter"] / 2, wire["fillet_radius"]
    ranked = {}
    facing = False
    for side, tag in (("start", chain[0]), ("end", chain[-1])):
        leads = []
        seen = set()
        for name, points in bank.get(side, ()):
            if name != tag:
                continue
            key = tuple(map(tuple, points))
            if key in seen:
                continue
            seen.add(key)
            segments = list(cc.pieces(key, bend))
            if occupied.hits(segments, radius, 0, first=True):
                continue
            hit = search.ar.first_entry(segments, ducts)
            if not hit:
                continue
            opening = search.opening_choice(wire, side, hit)
            facing |= opening is not None
            duct, _, travel = hit
            leads.append(
                (opening[0] if opening else 0, travel[duct.axis], (name, points))
            )
        leads.sort(key=lambda lead: lead[:2])
        ranked[side] = leads
    full = {side: [lead for _, _, lead in leads] for side, leads in ranked.items()}
    previous = None
    if facing:
        for limit in (0, 1):
            local = {
                side: [lead for skip, _, lead in leads if skip <= limit]
                for side, leads in ranked.items()
            }
            if all(local.values()) and local != previous:
                yield local, True
                previous = local
    if full != previous:
        yield full, False


def _connect(
    wire, chain, banks, ducts, boxes, occupied, tags, *, half_pitch, closest=True
):
    groups = (
        _ordered_banks(wire, chain, banks, ducts, occupied)
        if closest
        else ((banks, False),)
    )
    query = dict(wire, duct_path=chain)
    for ordered, local in groups:
        profiles = [(True, half_pitch)]
        if local:
            profiles = [(False, False), (True, True)]
            if not half_pitch:
                profiles.append((True, False))
        for continuous, half in profiles:
            record = net.connect_record(
                query,
                ducts,
                boxes,
                occupied,
                ordered,
                {},
                tags,
                fine=True,
                continuous=continuous,
                half_pitch=half,
            )
            if record and _valid_receivers(wire, record, ducts):
                return record
    return None


def recover(
    wires,
    ducts,
    boxes,
    fixed,
    banks,
    preferred,
    installed,
    *,
    report=None,
    max_trials=3,
    targets=None
):
    """Return the installed routes plus any recovered circuits; mutate neither input.

    Each trial holds all installed routes or releases a single selected blocker.
    The candidate and the re-routed blocker are committed together only if both
    can be installed against the unchanged remainder. Banks come from this solve.
    """
    selected = dict(installed)
    by_name = {w["wire_number"]: w for w in wires}
    links = search.ar.connections(ducts)
    tags = {d.name: d for d in ducts}
    pending = [
        w
        for name, w in by_name.items()
        if name not in selected and (targets is None or name in targets)
    ]
    pending.sort(key=lambda w: (w["start"], w["end"]))

    def add(wire):
        name = wire["wire_number"]
        occupied = pack.make_occupancy({**fixed, **selected})
        bank = _bank(wire, banks[name], ducts, boxes, occupied)
        chains = _itineraries(wire, ducts, boxes, bank, links)
        movable = selected.keys() & by_name.keys() & banks.keys()
        trials = _jobs(wire, chains[:8], ducts, boxes, occupied, movable)
        free = [(chain, drop) for chain, drop in trials if drop is None]
        releases = [(chain, drop) for chain, drop in trials if drop is not None]
        recent = movable - installed.keys()
        visited = {n: _visited(by_name[n], selected[n], ducts) for n in recent}
        exchanges = sorted(
            (-len(set(chain) & set(visited[n])), chain, n)
            for chain, _ in free
            for n in recent
            if set(chain) & set(visited[n])
        )
        retry = [(chain, n) for _, chain, n in exchanges[:max_trials]]
        confirmed = releases[:max_trials]
        moving = (
            [*retry, *confirmed] if wire.get("inline_fitting") else [*confirmed, *retry]
        )
        trials = list(dict.fromkeys([*free, *moving]))
        for chain, drop in trials:
            retained = {n: r for n, r in selected.items() if n != drop}
            hard = (
                occupied if drop is None else pack.make_occupancy({**fixed, **retained})
            )
            lead_bank = (
                _bank(wire, banks[name], ducts, boxes, hard) if drop in recent else bank
            )
            candidate = _connect(
                wire,
                chain,
                lead_bank,
                ducts,
                boxes,
                hard,
                tags,
                half_pitch=bool(wire.get("inline_fitting")),
            )
            if not candidate:
                continue
            if drop is not None:
                mover = by_name[drop]
                locked = pack.make_occupancy({**fixed, **retained, name: candidate})
                mover_bank = banks[drop]
                if drop in recent:
                    mover_bank = _bank(mover, mover_bank, ducts, boxes, locked)
                options = _itineraries(mover, ducts, boxes, mover_bank, links)
                if drop in recent and visited[drop] in options:
                    options.remove(visited[drop])
                    options.insert(0, visited[drop])
                moved = None
                for restore in options[:3]:
                    proposed = _connect(
                        mover,
                        restore,
                        mover_bank,
                        ducts,
                        boxes,
                        locked,
                        tags,
                        half_pitch=True,
                        closest=drop in recent,
                    )
                    if proposed and _preserves_approaches(
                        mover, selected[drop], proposed, ducts
                    ):
                        moved = proposed
                        break
                if not moved:
                    continue
                selected[drop] = moved
            selected[name] = candidate
            if report is not None:
                report.setdefault("continuous_recovery", []).append(
                    dict(
                        added=name,
                        moved=[] if drop is None else [drop],
                        ducts=list(chain),
                    )
                )
            print("Continuous duct recovery", name, "moved", drop, flush=True)
            return True
        return False

    for fitted in (False, True):
        phase = [w for w in pending if bool(w.get("inline_fitting")) == fitted]
        while phase:
            remaining = [w for w in phase if not add(w)]
            if len(remaining) == len(phase):
                break
            phase = remaining
    return selected
