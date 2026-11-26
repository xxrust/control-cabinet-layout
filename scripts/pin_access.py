"""Keep geometrically distinct comb entries and choose compatible terminal approaches."""

from collections import defaultdict
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count, product
from math import floor

import capsule_check as cc
import harness_search as search


@dataclass
class Approach:
    tag: str
    points: list
    segments: list
    radius: float
    rank: tuple
    gate: tuple


def _band(value, step):
    return floor(value / step + 0.5)


def _approaches(wire, side, leads, ducts, occupied):
    """Retain different usable depths and fan-out planes at each physical tooth."""
    radius = wire["diameter"] / 2
    bend = wire["fillet_radius"]
    spacing = wire["diameter"]
    options = defaultdict(dict)
    for tag, raw in leads:
        points = cc.clean(raw)
        if len(points) < 2:
            continue
        try:
            segments = list(cc.pieces(points, bend))
        except ValueError:
            continue
        hit = search.ar.first_entry(segments, ducts)
        if not hit or hit[0].name != tag or search.crossed_covers(segments, ducts):
            continue
        if occupied.hits(segments, radius, 0.0, first=True, ignore=wire["wire_number"]):
            continue
        duct, entry, _ = hit
        bank = 1 if entry[duct.side] > duct.center else -1
        tooth = _band(entry[duct.axis] - duct.start, duct.pitch)
        # A front lead can use the same slot and depth while descending at a
        # different lateral position. Retain both as separate approaches.
        descent = max(
            zip(points, points[1:]), key=lambda edge: abs(edge[1][2] - edge[0][2])
        )
        low, high = sorted(descent, key=lambda point: point[2])
        depth = _band(entry[2], spacing)
        key = (
            depth,
            _band(high[duct.axis], spacing),
            _band(high[duct.side], spacing),
            _band(high[2], spacing),
            _band(low[duct.axis], spacing),
            _band(low[duct.side], spacing),
        )
        rank = search.lead_rank(wire, side, points, segments, ducts)
        family = options[tag, bank, tooth]
        if key not in family or rank < family[key].rank:
            family[key] = Approach(
                tag, points, segments, radius, rank, (tag, bank, tooth, depth)
            )

    # Alternate between teeth so a densely sampled nearby slot cannot consume
    # the entire selection budget.
    choices = [sorted(v.values(), key=lambda a: a.rank) for v in options.values()]
    choices.sort(key=lambda family: family[0].rank)
    keep = []
    for i in range(max(map(len, choices), default=0)):
        keep.extend(family[i] for family in choices if i < len(family))
        if len(keep) >= 96:
            break
    return sorted(keep[:96], key=lambda a: a.rank)


def _combine_rank(a, b):
    return tuple(x + y for x, y in zip(a, b))


def reserve_stems(occupied, ends, ducts, boxes):
    """Keep later circuits' minimum exit tangents clear while routing a group."""
    for wire, side in ends:
        radius = wire["diameter"] / 2
        pin, axis = wire[side], wire[side + "_direction"]
        device = wire["from_device" if side == "start" else "to_device"]
        housing = search.ar.terminal_box(pin, device, boxes, radius)
        tip = search.ar.terminal_stem(
            pin, device, housing, axis, wire["fillet_radius"], radius, boxes, ducts
        )
        if tip != pin:
            occupied.add(wire["wire_number"], cc.pieces([pin, tip], 0.0), radius)


def compatible_patterns(ends, ducts, banks, occupied, *, limit=6):
    """Return up to limit joint lead choices for a small terminal neighborhood.

    Each terminal is (wire, start_or_end). A result maps the wire number and
    side to (duct name, path from terminal into duct). The bank contains
    previously validated geometry. Existing live occupancy is checked before
    selecting combinations. A pattern reserves leads only.
    """
    if not ends or limit <= 0:
        return []
    groups = []
    for wire, side in ends:
        name = wire["wire_number"]
        choices = _approaches(wire, side, banks[name][side], ducts, occupied)
        if not choices:
            return []
        groups.append(((name, side), choices))
    groups.sort(key=lambda row: len(row[1]))

    remaining = [(0, 0.0, 0.0, 0.0, 0.0)] * (len(groups) + 1)
    for i in range(len(groups) - 1, -1, -1):
        remaining[i] = _combine_rank(remaining[i + 1], groups[i][1][0].rank)
    queue = [(remaining[0], 0, remaining[-1], ())]
    sequence = count(1)
    patterns = []
    used_gates = set()
    clear = {}
    spatial = {}
    for _ in range(1500):
        if not queue or len(patterns) >= limit:
            break
        _, _, rank, indices = heappop(queue)
        i = len(indices)
        if i == len(groups):
            gate = tuple(choices[j].gate for (_, choices), j in zip(groups, indices))
            if gate in used_gates:
                continue
            used_gates.add(gate)
            patterns.append(
                {
                    key: (choices[j].tag, choices[j].points)
                    for (key, choices), j in zip(groups, indices)
                }
            )
            continue
        for j, lead in enumerate(groups[i][1]):
            for previous, other in enumerate(indices):
                if groups[previous][0][0] == groups[i][0][0]:
                    continue
                pair = previous, other, i, j
                if pair not in clear:
                    key = previous, other
                    if key not in spatial:
                        existing = groups[previous][1][other]
                        occupancy = cc.Occupancy()
                        occupancy.add(previous, existing.segments, existing.radius)
                        spatial[key] = occupancy
                    clear[pair] = not spatial[key].hits(
                        lead.segments, lead.radius, 0.0, first=True
                    )
                if not clear[pair]:
                    break
            else:
                cost = _combine_rank(rank, lead.rank)
                bound = _combine_rank(cost, remaining[i + 1])
                heappush(queue, (bound, next(sequence), cost, (*indices, j)))
    return patterns


def route_group(wires, ducts, boxes, fixed, banks, preferred, *, limit=3):
    """Reconnect a small group while protecting all not-yet-routed terminal exits.

    Callers supply fixed routes outside the group. No partial group is returned
    when a later wire cannot be restored.
    """
    import harness_pack as pack
    from terminal_network import connect_record

    if not wires:
        return {}
    tags = {d.name: d for d in ducts}
    static = pack.make_occupancy(fixed)
    by_side = []
    for side in ("start", "end"):
        ends = [(w, side) for w in wires]
        by_side.append(compatible_patterns(ends, ducts, banks, static, limit=limit))
    combinations = sorted(
        product(*(range(len(values)) for values in by_side)),
        key=lambda ij: (sum(ij), max(ij), ij),
    )
    patterns = [{**by_side[0][i], **by_side[1][j]} for i, j in combinations[:limit]]
    # First preserve room at the unavoidable initial tangents while keeping
    # the full bank. Then try the jointly chosen comb entrances.
    for pattern in ({}, *patterns):
        for order in (wires, tuple(reversed(wires))):
            result = {}
            for i, wire in enumerate(order):
                name = wire["wire_number"]
                pending = order[i + 1 :]
                occupied = pack.make_occupancy({**fixed, **result})
                reserve_stems(
                    occupied,
                    [(w, side) for w in pending for side in ("start", "end")],
                    ducts,
                    boxes,
                )
                bank = banks[name]
                if pattern:
                    bank = {side: [pattern[name, side]] for side in ("start", "end")}
                    for other in pending:
                        for side in ("start", "end"):
                            _, path = pattern[other["wire_number"], side]
                            occupied.add(
                                other["wire_number"],
                                cc.pieces(path, other["fillet_radius"]),
                                other["diameter"] / 2,
                            )
                record = connect_record(
                    wire, ducts, boxes, occupied, bank, preferred, tags, fine=True
                )
                if record is None:
                    break
                result[name] = record
            else:
                return result
    return {}
