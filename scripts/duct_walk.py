"""Join validated terminal leads on a directed routing grid inside the duct network."""

from bisect import bisect_left
from collections import Counter, defaultdict
from functools import lru_cache
from heapq import heappop, heappush
from itertools import count
from math import dist

import capsule_check as cc


def join(
    wire,
    ducts,
    boxes,
    occupied,
    starts,
    goals,
    lanes,
    heights,
    validate,
    congestion=None,
    route_cost=None,
    *,
    continuous=False,
    half_pitch=False,
):
    """Find a path accepted by validate and, when supplied, by route_cost.

    route_cost returns a nonnegative assembly penalty or None if the complete
    path cannot be assembled. Try additional prefixes and terminal approaches
    when the single best prefix at each grid node yielded no assembly.
    """
    rejected = False

    def assess(points):
        nonlocal rejected
        price = route_cost(points)
        rejected |= price is None
        return price

    args = (
        wire, ducts, boxes, occupied, starts, goals, lanes, heights, validate, congestion
    )
    result = _join(*args, assess if route_cost else None, 1, continuous, half_pitch)
    if result is None and rejected:
        result = _join(*args, route_cost, 3, continuous, half_pitch)
    return result


def _repair_fillet_overlap(points, fillet, ducts, validate):
    """Move an interior control point to give adjacent bends separate tangents."""
    prev_trim = 0.0
    for i, (a, b, c) in enumerate(zip(points, points[1:], points[2:]), 1):
        try:
            trim, _, _ = cc.corner(a, b, c, fillet)
        except ValueError:
            return None
        if prev_trim + trim > dist(a, b) + 1e-8:
            break
        prev_trim = trim
    else:
        return None
    for j in (i - 1, i):
        if not 2 <= j < len(points) - 2:
            continue
        point = points[j]
        if not any(all(d.box[k] < point[k] < d.box[k + 3] for k in range(3)) for d in ducts):
            continue
        without = cc.clean([*points[:j], *points[j + 1 :]])
        if validate(without):
            return without
        for axis in range(3):
            for delta in (0.2, -0.2, 0.5, -0.5, 1.0, -1.0):
                moved = list(point)
                moved[axis] += delta
                candidate = cc.clean([*points[:j], tuple(moved), *points[j + 1 :]])
                if validate(candidate):
                    return candidate
    return None


def _join(
    wire,
    ducts,
    boxes,
    occupied,
    starts,
    goals,
    lanes,
    heights,
    validate,
    congestion,
    route_cost,
    alternatives,
    continuous,
    half_pitch,
):
    radius = wire["diameter"] / 2
    fillet = wire["fillet_radius"]
    name = wire["wire_number"]
    if not any(starts.values()) or not any(goals.values()):
        return None
    # Ports on opposite banks can face the very same tooth station. Connecting
    # their leads directly avoids sending them down the duct to reach a grid node.
    itinerary = tuple(wire.get("duct_path") or ())
    allowed = itinerary or wire.get("allowed_ducts")
    if allowed:
        ducts = [d for d in ducts if d.name in allowed]
    direct = None
    direct_cost = float("inf")
    for duct in ducts:
        if duct not in starts or duct not in goals or len(itinerary) > 1:
            continue
        pairs = {}
        for arrivals in (starts[duct], goals[duct]):
            groups = defaultdict(list)
            for path in arrivals:
                groups[tuple(path[-1])].append(path)
            pairs[id(arrivals)] = groups
        left, right = pairs[id(starts[duct])], pairs[id(goals[duct])]
        near = sorted(((dist(a, b), a, b) for a in left for b in right))
        checked = 0
        for _, a, b in near:
            matches = (
                ((head, tail) for head in left[a][:3] for tail in right[b][:3])
                if route_cost
                else zip(left[a][:3], right[b][:3])
            )
            for head, tail in matches:
                checked += 1
                pts = cc.clean([*head, *reversed(tail)])
                if validate(pts):
                    price = route_cost(pts) if route_cost else 0.0
                    if price is None:
                        continue
                    if congestion:
                        price += congestion(list(cc.pieces(pts, fillet)))
                    if price == 0:
                        return pts
                    if price < direct_cost:
                        direct, direct_cost = pts, price
            if checked >= 800:
                break
    # Junctions include a tangent on both arms; lane changes are made on the
    # regular stations, clear of the corner and its cut opening.
    stations = [list(d.slots) for d in ducts]
    directed = continuous and bool(itinerary)
    stage = {name: i for i, name in enumerate(itinerary)}
    by_name = {d.name: d for d in ducts}
    directions = {}
    if continuous:
        edge = min(d.channel_half_width(radius) for d in ducts)
        outer = min(9.0, edge)
        lanes = tuple(sorted(set(lanes) | {-outer, outer}))
        heights = tuple(sorted(set(heights) | {38.0, 41.5}))
        for i, d in enumerate(ducts):
            if half_pitch:
                stations[i] = sorted(set(d.slots) | {
                    (a + b) / 2 for a, b in zip(d.slots, d.slots[1:])
                })
            if directed:
                k = stage[d.name]
                head = by_name[itinerary[k - 1]].center if k else wire["start"][d.axis]
                tail = by_name[itinerary[k + 1]].center if k + 1 < len(itinerary) else wire["end"][d.axis]
                directions[d.name] = (tail > head) - (tail < head)

    def approach_stations(section, center, sign):
        minimum = max(16.0, 2 * fillet + 8)
        signed = ((abs(u - center), k, (u - center) * sign) for k, u in enumerate(section))
        ordered = sorted(signed)
        if not continuous:
            return [k for _, k, distance in ordered if distance >= minimum][:1]
        # A mouth may end nearer the other slot's centre than the fixture's
        # nominal station setback. Test the tangent against the actual elbow.
        inner = fillet + 0.2 - max(map(abs, lanes))
        far = [k for _, k, distance in ordered if distance >= minimum][:2]
        near = [k for _, k, distance in ordered if inner <= distance < minimum][:3]
        return [*far, *near]

    joins = defaultdict(list)
    for i, d in enumerate(ducts):
        for j, e in enumerate(ducts):
            if itinerary and (d.name, e.name) not in zip(itinerary, itinerary[1:]):
                continue
            if i == j or d.axis == e.axis:
                continue
            if not (
                d.start - 12.5 <= e.center <= d.end + 12.5
                and e.start - 12.5 <= d.center <= e.end + 12.5
            ):
                continue
            for sign in (-1, 1):
                if directed and directions[d.name] not in (0, -sign):
                    continue
                first = approach_stations(stations[i], e.center, sign)
                for other in (-1, 1):
                    if directed and directions[e.name] not in (0, other):
                        continue
                    second = approach_stations(stations[j], d.center, other)
                    for k in first:
                        joins[i, k, -sign].extend((j, k2, other) for k2 in second)

    @lru_cache(None)
    def xyz(node):
        i, k, l, h, _ = node
        return ducts[i].point(stations[i][k], lanes[l], heights[h] + ducts[i].shift)

    def clear(path):
        try:
            path = cc.clean(path)
            pieces = list(cc.pieces(path, fillet))
            return (
                pieces
                and not occupied.hits(pieces, radius, 0.0, first=True, ignore=name)
                and not any(
                    cc.geometry(path, wire, ducts, boxes, fillet, segments=pieces)[1:]
                )
            )
        except ValueError:
            return False

    @lru_cache(None)
    def lead_cost(path):
        return congestion(list(cc.pieces(path, fillet)))

    def attach(leads, reverse):
        result = defaultdict(dict)
        lead_ids = count()
        for d, paths in leads.items():
            if d not in ducts:
                continue
            i = ducts.index(d)
            for path in paths:
                origin = next(lead_ids)
                p = path[-1]
                idx = bisect_left(stations[i], p[d.axis])
                nearest_lane = min(
                    range(len(lanes)),
                    key=lambda x: abs(lanes[x] - (p[d.side] - d.center)),
                )
                nearest_height = min(
                    range(len(heights)), key=lambda x: abs(heights[x] + d.shift - p[2])
                )
                for k in range(max(0, idx - 3), min(len(stations[i]), idx + 3)):
                    du = stations[i][k] - p[d.axis]
                    if abs(du) < fillet + 1.0:
                        continue
                    sign = 1 if du > 0 else -1
                    direction = -sign if reverse else sign
                    if directed and directions[d.name] not in (0, direction):
                        continue
                    node = (i, k, nearest_lane, nearest_height, direction)
                    approaches = [(node, ())]
                    for h2 in {0, 1, nearest_height // 2, len(heights) - 1}:
                        if h2 == nearest_height:
                            continue
                        for l2 in {nearest_lane, 0, len(lanes) - 1}:
                            approaches.append(((i, k, l2, h2, node[-1]), ()))
                    for h2 in (0, 1, len(heights) - 1):
                        level = heights[h2] + d.shift
                        if abs(level - p[2]) < 2 * fillet + 0.5:
                            continue
                        approaches.append(
                            ((i, k, nearest_lane, h2, node[-1]), ((*p[:2], level),))
                        )
                    for entry, bends in approaches:
                        pts = cc.clean([*path, *bends, xyz(entry)])
                        cost = sum(dist(a, b) for a, b in zip(pts, pts[1:])) + 10 * abs(
                            path[0][d.axis] - p[d.axis]
                        )
                        if congestion:
                            cost += lead_cost(tuple(map(tuple, path)))
                            extension = cc.clean([path[-1], *bends, xyz(entry)])
                            cost += congestion(list(cc.pieces(extension, 0.0)))
                        options = result.get(entry)
                        drop = None
                        if options:
                            if alternatives == 1:
                                drop = next(iter(options))
                            elif origin in options:
                                drop = origin
                            elif len(options) >= alternatives:
                                drop = max(options, key=lambda key: options[key][0])
                            if drop is not None and cost >= options[drop][0]:
                                continue
                        if clear(pts):
                            options = result[entry]
                            if drop is not None:
                                del options[drop]
                            options[origin] = cost, pts
        return {
            entry: sorted(
                ((cost, pts, origin) for origin, (cost, pts) in options.items()),
                key=lambda option: option[0],
            )
            for entry, options in result.items()
        }

    source = attach(starts, False)
    targets = attach(goals, True)
    if not source or not targets:
        return direct
    total = count()
    queue = []
    active = defaultdict(dict)
    points = [xyz(node) for node in targets]
    lo = tuple(map(min, zip(*points)))
    hi = tuple(map(max, zip(*points)))
    minimum_tail = min(rows[0][0] for rows in targets.values())

    @lru_cache(None)
    def estimate(node):
        p = xyz(node)
        end_distance = dist(p, tuple(max(a, min(x, b)) for a, x, b in zip(lo, p, hi)))
        if directed:
            d = ducts[node[0]]
            remaining = [by_name[n] for n in itinerary[stage[d.name] + 1 :]]
            if remaining:
                via = max(0.0, abs(p[d.axis] - remaining[0].center) - 12.5)
                for previous, following in zip((d, *remaining), remaining[1:]):
                    via += max(0.0, abs(previous.center - following.center) - 25.0)
                end_distance = max(via, end_distance)
        return end_distance + minimum_tail

    def state(node, previous):
        if not continuous:
            return node
        # The next bend depends on how the wire arrived at the grid point.
        p = xyz(node)
        length = dist(p, previous)
        arrival = tuple(round((a - b) * 5 / length) for a, b in zip(p, previous)) if length else (0, 0, 0)
        return node, arrival

    def entry_point(lead, parent, mid):
        return mid[-1] if mid else xyz(parent[0]) if parent else lead[-2]

    def offer(node, cost, lead, origin, parent=None, mid=(), drop=None):
        serial = next(total)
        label = node, lead, origin, parent, mid
        options = active[state(node, entry_point(lead, parent, mid))]
        if drop is not None:
            del options[drop]
        options[serial] = cost, origin
        heappush(queue, (cost + estimate(node), serial, cost, label))

    for node, choices in source.items():
        for cost, lead, origin in choices:
            offer(node, cost, lead, origin)
    edge_cache = {}
    penalties = {}

    def replacement(options, origin):
        if not options or len(options) < alternatives:
            return None, float("inf")
        if alternatives == 1:
            key, (cost, _) = next(iter(options.items()))
            return key, cost
        same = [key for key, (_, root) in options.items() if root == origin]
        if same:
            drop = max(same, key=lambda key: options[key][0])
            return drop, options[drop][0]
        # Keep a different terminal approach even if several cheaper
        # prefixes inherited a single incompatible factory-tail lead.
        counts = Counter(root for _, root in options.values())
        repeated = [key for key, (_, root) in options.items() if counts[root] > 1]
        if repeated:
            return max(repeated, key=lambda key: options[key][0]), float("inf")
        drop = max(options, key=lambda key: options[key][0])
        return drop, options[drop][0]

    def relax(label, other, cost, mid=()):
        n, lead, origin, parent, incoming = label
        a, b = xyz(n), xyz(other)
        length = sum(dist(c, d) for c, d in zip((a, *mid), (*mid, b)))
        new = cost + length + (0.6 if other[2:4] != n[2:4] else 0.0)
        drop, cutoff = replacement(active.get(state(other, mid[-1] if mid else a)), origin)
        if new >= cutoff:
            return
        key = (min(a, b), max(a, b), mid)
        if key not in edge_cache:
            edge_cache[key] = (
                clear([a, *mid, b])
                if mid
                else not occupied.hits(
                    [(cc.bounds(a, b), a, b, 0.0)], radius, 0.0, first=True, ignore=name
                )
            )
        if not edge_cache[key]:
            return
        if congestion:
            if key not in penalties:
                penalties[key] = congestion(list(cc.pieces([a, *mid, b], fillet)))
            new += penalties[key]
            if new >= cutoff:
                return
        prev = (incoming[-1] if incoming else xyz(parent[0])) if parent else lead[-2]
        following = mid[0] if mid else b
        # Check only the rounded corner; long incoming and outgoing edges
        # have already been tested. The final candidate is checked in full.
        try:
            pa = cc.clean([prev, a, following])
            if len(pa) > 2:
                trim, arc, err = cc.corner(*pa, fillet)
                if trim >= min(dist(a, prev), dist(a, following)) - 0.001:
                    return
                chords = [(cc.bounds(c, d), c, d, err) for c, d in zip(arc, arc[1:])]
                if occupied.hits(chords, radius, 0.0, first=True, ignore=name):
                    return
        except ValueError:
            return
        if alternatives > 1:
            # Alternate labels must not consume capacity with a walk that
            # revisits a grid position.
            path = label
            while path:
                if path[0][:-1] == other[:-1]:
                    return
                path = path[3]
        offer(other, new, lead, origin, label, mid, drop)

    best = None
    best_cost = float("inf")
    best_traffic = float("inf")
    expansions = 0
    while queue:
        bound, serial, cost, label = heappop(queue)
        node, lead, _, parent, incoming = label
        expansions += 1
        if continuous and expansions > 180000:
            break
        if bound >= best_cost:
            break
        if serial not in active[state(node, entry_point(lead, parent, incoming))]:
            continue
        if best is not None and cost >= best_cost:
            continue
        if node in targets:
            tail = []
            path = label
            while path[3]:
                tail.extend([xyz(path[0]), *reversed(path[4])])
                path = path[3]
            tail.reverse()
            for suffix_cost, suffix, _ in targets[node]:
                if cost + suffix_cost >= best_cost:
                    break
                pts = cc.clean([*lead, *tail, *reversed(suffix[:-1])])
                valid = validate(pts)
                if continuous and not valid:
                    repaired = _repair_fillet_overlap(pts, fillet, ducts, validate)
                    if repaired:
                        pts, valid = repaired, True
                if valid:
                    price = route_cost(pts) if route_cost else 0.0
                    if price is None:
                        continue
                    if not congestion and price == 0:
                        return pts
                    total_cost = cost + suffix_cost + price
                    if total_cost < best_cost:
                        best, best_cost = pts, total_cost
                        best_traffic = price
                        if congestion:
                            best_traffic += congestion(list(cc.pieces(pts, fillet)))
        i, k, l, h, sg = node
        for step in ((1, 2, 3) if continuous else (1, 2)):
            k2 = k + sg * step
            if not 0 <= k2 < len(stations[i]):
                continue
            shifts = (
                ((0, 0), (-1, 0), (1, 0), (0, 1), (0, -1))
                if step == 1
                else ((-1, -1), (1, -1), (-1, 1), (1, 1), (0, 2), (0, -2))
            )
            if continuous:
                shifts = (*shifts, (-1, -1), (1, -1), (-1, 1), (1, 1), (0, 0), (-2, 0), (2, 0))
                if step == 3:
                    shifts = (*shifts, (-2, -2), (2, -2), (-2, 2), (2, 2), (0, 3), (0, -3))
                shifts = sorted(set(shifts))
            for dl, dh in shifts:
                if 0 <= l + dl < len(lanes) and 0 <= h + dh < len(heights):
                    relax(label, (i, k2, l + dl, h + dh, sg), cost)
        # A cable may turn across the channel, descend beneath a longitudinal
        # bundle and reverse inside the same duct. Without transverse edges the
        # only way to reverse used to be an entire loop through a second row.
        for l2, h2 in [(idx, h) for idx in (0, len(lanes) - 1) if idx != l] + [
            (l, idx) for idx in (0, len(heights) - 1) if idx != h
        ]:
            if dist(xyz(node), xyz((i, k, l2, h2, sg))) < 2 * fillet + 0.2:
                continue
            for outgoing in ((sg,) if directed else (-sg, sg)):
                relax(label, (i, k, l2, h2, outgoing), cost)
        if heights[h] < 24.5:
            continue
        for j, k2, direction in joins[i, k, sg]:
            d, e = ducts[i], ducts[j]
            for l2 in range(len(lanes)):
                if continuous:
                    heights_out = range(max(0, h - 2), min(len(heights), h + 3))
                else:
                    heights_out = (h - 1, h, h + 1) if len(heights) > 8 else (h,)
                for other_h in heights_out:
                    if not 0 <= other_h < len(heights) or heights[other_h] < 24.5:
                        continue
                    other = (j, k2, l2, other_h, direction)
                    turn = list(xyz(node))
                    target = xyz(other)
                    turn[d.axis] = target[d.axis]
                    if continuous:
                        incoming_length = (turn[d.axis] - xyz(node)[d.axis]) * sg
                        outgoing_length = (target[e.axis] - turn[e.axis]) * direction
                        if min(incoming_length, outgoing_length) < fillet + 0.2:
                            continue
                    relax(label, other, cost, (tuple(turn),))
                    if continuous and other_h != h and incoming_length >= 3 * fillet + 0.5:
                        early = list(turn)
                        early[d.axis] -= sg * max(2 * fillet, 0.4 * incoming_length)
                        early[2] = turn[2] = target[2]
                        relax(label, other, cost, (tuple(early), tuple(turn)))
    if direct is not None:
        if best is None or direct_cost < best_traffic:
            return direct
    return best
