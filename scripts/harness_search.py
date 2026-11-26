"""Generate cabinet routes from installed terminals, solid envelopes and duct openings."""

from functools import lru_cache
from itertools import product
from math import dist
from random import Random

import autoroute as ar
import capsule_check as cc


def crossed_covers(segments, ducts):
    crossed = []
    if not segments:
        return crossed
    ceiling = max(b[5] for b, *_ in segments)
    for duct in ducts:
        bounds = duct.box
        top = bounds[5]
        if ceiling <= top:
            continue
        above = (*bounds[:2], top, *bounds[3:5], ceiling)
        start = last = None
        k = duct.side
        for _, a, b, _ in segments:
            clip = cc.clip(a, b, above)
            if not clip or clip[1] - clip[0] <= 1e-8:
                start = last = None
                continue
            u, v = [cc.along(a, cc.sub(b, a), t) for t in clip]
            if last is None or dist(u, last) > 1e-5:
                start = u
            last = v
            if abs(v[k] - start[k]) >= bounds[k + 3] - bounds[k] - 1e-6:
                crossed.append(duct.name)
                break
    return crossed


def opening_choice(w, side, hit):
    if not hit:
        return None
    duct, point, _ = hit
    pin = w[side]
    if w["diameter"] > duct.slot_width - 0.2 or not ar.faces_bank(
        pin, w[side + "_direction"], duct
    ):
        return None
    sign = 1 if pin[duct.side] > duct.center else -1
    if abs(point[duct.side] - duct.center - sign * 12.5) > 1.0e-5:
        return None
    return duct.opening_details(
        pin[duct.axis], w["diameter"] / 2, sign, point[duct.axis]
    )


def merit(w, segments, ducts):
    """Count missed facing banks, and measure worst and total exterior lateral travel."""
    misses = 0
    lateral = []
    reverse_travel = 0.0
    for side in ("start", "end"):
        pin = w[side]
        axis = w[side + "_direction"]
        allowed = w.get("duct_path") or w.get("allowed_ducts")
        facing = [
            d
            for d in ducts
            if (not allowed or d.name in allowed) and ar.faces_bank(pin, axis, d)
        ]
        hit = ar.first_entry(segments, ducts, side == "end")
        if not hit:
            misses += 1
            continue
        d, point, travel = hit
        if facing:
            target = min(facing, key=lambda ch: abs(pin[ch.side] - ch.center))
            bank = 1 if pin[target.side] > target.center else -1
            misses += (
                d is not target
                or abs((point[target.side] - target.center) * bank - 12.5) > 1e-6
            )
            choice = opening_choice(w, side, hit)
            if choice:
                misses += int(choice[0] > 0)
            lateral.append(travel[target.axis])
            reverse_travel += max(
                0.0, travel[target.side] - abs(pin[target.side] - point[target.side])
            )
        else:
            lateral.append(sum(travel))
    return (
        misses,
        round(max(lateral, default=0.0), 4),
        round(sum(lateral), 4),
        round(reverse_travel, 4),
    )


def stays_in_ducts(segments, ducts):
    """The rounded centreline may enter and leave the union of ducts only once."""
    entered = False
    exited = False
    for box, a, b, _ in segments:
        clips = sorted(
            clip
            for d in ducts
            if cc.nearby(box, d.box, 0.0)
            if (clip := cc.clip(a, b, d.box)) and clip[1] - clip[0] > 1e-8
        )
        covered = 0.0
        for lo, hi in clips:
            if exited or (entered and lo - covered > 1e-7):
                return False
            covered = max(covered, hi)
            entered = True
        if entered and covered < 1.0 - 1e-7:
            exited = True
    return entered


def terminal_spreads(wires):
    """Radial escape hints based on neighbouring pins on the same connector face."""
    pins = [
        (w, side, w[side], w[side + "_direction"], w[dev])
        for w in wires
        for side, dev in (("start", "from_device"), ("end", "to_device"))
    ]
    for w, side, p, axis, tag in pins:
        nearby = [
            q
            for _, _, q, direction, dev in pins
            if dev == tag
            and direction == axis
            and abs(cc.dot(cc.sub(q, p), axis)) < 0.2
            and dist(q, p) <= 12.0
        ]
        center = tuple(sum(q[k] for q in nearby) / len(nearby) for k in range(3))
        delta = cc.sub(p, center)
        w[side + "_spread"] = cc.along(delta, axis, -cc.dot(delta, axis))


def receiving_ducts(w, side, ducts):
    """Prefer the first bank ahead of the terminal. For a front face use adjacent rows."""
    pin, axis = w[side], w[side + "_direction"]
    allowed = w.get("allowed_ducts")
    ds = [d for d in ducts if not allowed or d.name in allowed]
    if w.get("duct_path"):
        tag = w["duct_path"][0 if side == "start" else -1]
        return [d for d in ds if d.name == tag]
    inside = [
        d for d in ds if all(d.box[k] <= pin[k] <= d.box[k + 3] for k in range(3))
    ]
    if inside:
        return inside
    facing = [d for d in ds if ar.faces_bank(pin, axis, d)]
    if facing:
        return [min(facing, key=lambda d: abs(pin[d.side] - d.center))]
    adjacent = {}
    for d in ds:
        if d.start <= pin[d.axis] <= d.end:
            key = (d.axis, pin[d.side] >= d.center)
            if key not in adjacent or abs(pin[d.side] - d.center) < abs(
                pin[d.side] - adjacent[key].center
            ):
                adjacent[key] = d
    choices = sorted(adjacent.values() or ds, key=lambda d: ar.distance_to_duct(pin, d))
    from front_approach import preferred_row

    rows = choices[:2]
    projected = preferred_row(w, side, ducts)
    if projected is not None and projected not in rows:
        rows.append(projected)
    return rows


def local_entries(w, segments, ducts):
    for side in ("start", "end"):
        hit = ar.first_entry(segments, ducts, side == "end")
        if not hit or hit[0] not in receiving_ducts(w, side, ducts):
            return False
        d, pt, travel = hit
        pin = w[side]
        if ar.faces_bank(pin, w[side + "_direction"], d):
            sign = 1 if pin[d.side] > d.center else -1
            if abs(sign * (pt[d.side] - d.center) - 12.5) > 1e-5:
                return False
            # Keep sideways movement near the terminal's projected aperture.
            slots = d.entry_stations(pin[d.axis], w["diameter"] / 2, sign)
            if slots and travel[d.axis] > abs(slots[0] - pin[d.axis]) + 2 * d.pitch:
                return False
    return not crossed_covers(segments, ducts)


def lead_rank(w, side, pts, seg, ducts):
    entry = ar.first_entry(seg, ducts)
    if not entry:
        return 1, float("inf"), float("inf"), 0.0, float("inf")
    d, point, travel = entry
    exposed = sum(travel)
    from front_approach import preferred_row, access_tier

    row = preferred_row(w, side, ducts)
    if row is not None:
        return (access_tier(row, entry, w, side), travel[0], exposed, 0.0,
                cc.filleted_length(pts, w["fillet_radius"]))
    pin = w[side]
    lateral = travel[d.axis]
    if ar.faces_bank(pin, w[side + "_direction"], d):
        bank = 1 if pin[d.side] > d.center else -1
        slots = d.entry_stations(pin[d.axis], w["diameter"] / 2, bank)
        if slots:
            lateral = max(0.0, lateral - abs(slots[0] - pin[d.axis]))
    else:
        lateral = exposed
    length = cc.filleted_length(pts, w["fillet_radius"])
    choice = opening_choice(w, side, entry)
    return (int(bool(choice and choice[0])), lateral, exposed, 0.0, length)


def terminal_approaches(w, ducts, boxes, occupancy, lanes, levels):
    r, f = w["diameter"] / 2, w["fillet_radius"]

    def valid(points, stub):
        points = cc.clean(points)
        try:
            segments = list(cc.pieces(points, f))
        except ValueError:
            return None
        if not segments or occupancy.hits(
            segments, r, 0.0, first=True, ignore=w["wire_number"]
        ):
            return None
        if any(cc.geometry(points, stub, ducts, boxes, f, segments=segments)[1:]):
            return None
        return points, segments

    @lru_cache(None)
    def ends(side, d):
        p, axis = w[side], w[side + "_direction"]
        tag = w["from_device" if side == "start" else "to_device"]
        box = ar.terminal_box(p, tag, boxes, r)
        tip = ar.terminal_stem(p, tag, box, axis, f, r, boxes, ducts)
        bank = 1 if p[d.side] >= d.center else -1
        entries = d.entry_stations(p[d.axis], r, bank)
        close = [
            u
            for u in entries
            if abs(u - p[d.axis])
            <= min((abs(entries[0] - p[d.axis]) + 3.1 * d.pitch), 4 * d.pitch)
        ]
        stub_wire = dict(
            w,
            start=p,
            end=p,
            start_direction=axis,
            end_direction=axis,
            from_device=tag,
            to_device=tag,
        )
        approaches = []
        spread = w.get(side + "_spread", (0.0, 0.0, 0.0))
        for lane, h in product(lanes, levels):
            z = h + d.shift
            leads = []
            if ar.faces_bank(p, axis, d):
                if box:
                    # A recessed contact needs enough axial travel to clear the
                    # housing before its first bend, even at an adjacent socket.
                    k = d.side
                    face = box[k + 3 if axis[k] > 0 else k]
                    clearance = max(0.0, (face - p[k]) * axis[k])
                    leave = cc.along(p, axis, clearance + f + 2 * r)
                    for u in close:
                        outer = d.point(u, bank * (12.5 + f + 5.0), z)
                        inner = d.point(u, lane, z)
                        for run in (2 * f, 4 * f):
                            corner = list(cc.along(leave, axis, run))
                            corner[d.axis] = u
                            leads.append(
                                (
                                    abs(u - p[d.axis]),
                                    [p, leave, tuple(corner), outer, inner],
                                )
                            )
                for u in close:
                    generated = list(
                        ar.direct_comb_leads(p, tip, d, u, bank, lane, z, f)
                    )
                    outer = d.point(u, bank * (12.5 + f + 4.0), z)
                    inner = d.point(u, lane, z)
                    if any(spread):
                        for gain in (1.5, 3.0, 5.0):
                            for length in (f, 3 * f):
                                fan = cc.along(
                                    cc.along(tip, axis, length), spread, gain
                                )
                                generated.append([p, tip, fan, outer, inner])
                                level = list(outer)
                                level[2] = fan[2]
                                generated.append(
                                    [p, tip, fan, tuple(level), outer, inner]
                                )
                    for pts in generated:
                        leads.append((abs(u - p[d.axis]), pts))
            for cost, pts, kind in ar.approaches(
                p, tag, axis, d, lane, z, f, ducts, boxes, r, local=False
            ):
                leads.append((abs(pts[-1][d.axis] - p[d.axis]) + cost * 0.0001, pts))
            if abs(axis[2]) > 0.9 and box:
                for u in close:
                    outer = d.point(u, bank * (12.5 + f + 4.0), z)
                    inner = d.point(u, lane, z)
                    edge = box[d.side if bank > 0 else d.side + 3] - bank * (
                        2 * f + 2 * r
                    )
                    for reach in (f + 2 * r, 3 * f, 5 * f, 8 * f):
                        high = cc.along(p, axis, reach)
                        elbow = list(high)
                        elbow[d.side] = edge
                        elbow[d.axis] = u
                        front = list(outer)
                        front[2] = high[2]
                        leads.append(
                            (abs(u - p[d.axis]), [p, high, tuple(elbow), outer, inner])
                        )
                        leads.append(
                            (abs(u - p[d.axis]), [p, high, tuple(front), outer, inner])
                        )
                        split = list(high)
                        split[d.axis] = u
                        split[d.side] -= bank * (2 * f + 2 * r)
                        leads.append(
                            (
                                abs(u - p[d.axis]),
                                [p, high, tuple(split), tuple(front), outer, inner],
                            )
                        )
            if abs(axis[2]) > 0.9 and box:
                # Front-facing sockets can fan above the housing before descending
                # past its edge. Derive every clearance plane from the housing.
                for sign in (-1, 1):
                    for extra in (f + 2 * r, 3 * f + 2 * r):
                        edge = box[d.axis + (3 if sign > 0 else 0)] + sign * extra
                        for u in d.entry_stations(edge, r, bank)[:2]:
                            high = cc.along(p, axis, 2 * f + 2 * r)
                            outer = d.point(u, bank * (12.5 + f + 5.0), z)
                            corner = list(high)
                            corner[d.axis] = u
                            elbow = list(outer)
                            elbow[2] = high[2]
                            pts = [
                                p,
                                high,
                                tuple(corner),
                                tuple(elbow),
                                outer,
                                d.point(u, lane, z),
                            ]
                            leads.append((abs(u - p[d.axis]), pts))
            if box and abs(axis[d.axis]) > 0.9:
                # Clear the plug in its insertion direction, then turn past the
                # housing edge toward the duct before dropping to tooth depth.
                near_face = box[d.side if bank > 0 else d.side + 3]
                for run in (3 * f, 6 * f, 10 * f, 14 * f):
                    out = cc.along(tip, axis, run)
                    for u in d.entry_stations(out[d.axis], r, bank)[:3]:
                        for height in (out[2], out[2] - 3 * f, out[2] + 3 * f):
                            lower = (*out[:2], height)
                            elbow = list(lower)
                            elbow[d.side] = near_face - bank * (f + 2 * r)
                            outer = d.point(u, bank * (12.5 + f + 5.0), z)
                            leads.append(
                                (
                                    abs(u - p[d.axis]),
                                    [
                                        p,
                                        out,
                                        lower,
                                        tuple(elbow),
                                        outer,
                                        d.point(u, lane, z),
                                    ],
                                )
                            )
            # Share the sample budget across actual apertures and lead shapes.
            # Contacts on a multi-row plug may use the same tooth at different
            # depths or need different axial stem lengths before fanning out.
            from collections import defaultdict

            groups = defaultdict(list)
            for cost, pts in sorted(leads, key=lambda pair: pair[0]):
                if len(pts) < 3:
                    continue
                slot = round((pts[-1][d.axis] - d.start) / d.pitch)
                stem = round(dist(pts[0], pts[1]) / max(f, 1.0))
                turn = cc.sub(pts[2], pts[1])
                sense = tuple(
                    0 if abs(turn[k]) < r else (1 if turn[k] > 0 else -1)
                    for k in (d.axis, 2)
                    if abs(axis[k]) < 0.9
                )
                groups[slot, stem, sense].append(pts)
            seen = set()
            quota = 32
            for idx in range(max(map(len, groups.values()), default=0)):
                for family in groups.values():
                    if idx >= len(family):
                        continue
                    pts = family[idx]
                    key = tuple(pts)
                    if key in seen:
                        continue
                    found = valid(pts, stub_wire)
                    if found:
                        approaches.append(found[0])
                        seen.add(key)
                        if len(seen) >= quota:
                            break
                if len(seen) >= quota:
                    break
        return approaches

    return ends


def candidates(w, ducts, boxes, occupancy, salt=0, samples=2200, limit=120, walk=False):
    """Sample independent terminal depths and internal tracks, then validate full fillets."""
    name = w["wire_number"]
    r, f = w["diameter"] / 2, w["fillet_radius"]
    rng = Random(repr((w["start"], w["end"], r, f, salt)))
    lanes = (0.0, -3.3, 3.3, -6.6, 6.6)
    levels = (24.0, 27.3, 30.6, 33.9, 37.2, 40.5)
    by_name = {d.name: d for d in ducts}
    chains = []
    start_ducts = receiving_ducts(w, "start", ducts)
    end_ducts = receiving_ducts(w, "end", ducts)
    for ids in ar.itineraries(w, ducts, ar.connections(ducts), boxes=boxes):
        chain = tuple(by_name[n] for n in ids)
        if chain[0] not in start_ducts or chain[-1] not in end_ducts:
            continue
        if len(chain) in (1, 2, 3) and all(
            a.axis != b.axis for a, b in zip(chain, chain[1:])
        ):
            chains.append(chain)
        if len(chains) >= 10:
            break
    options = {}

    def valid(points, wire):
        try:
            points = cc.clean(points)
            segments = list(cc.pieces(points, f))
            if not segments or occupancy.hits(
                segments, r, 0.0, first=True, ignore=name
            ):
                return None
            if any(cc.geometry(points, wire, ducts, boxes, f, segments=segments)[1:]):
                return None
            return points, segments
        except ValueError:
            return None

    ends = terminal_approaches(w, ducts, boxes, occupancy, lanes, levels)

    def accept(points, chain):
        found = valid(points, w)
        if found:
            pts, seg = found
            key = tuple(pts)
            if (
                key not in options
                and stays_in_ducts(seg, ducts)
                and local_entries(w, seg, ducts)
            ):
                score = (*merit(w, seg, ducts), round(cc.filleted_length(pts, f), 3))
                options[key] = score

    def arms(lead_paths, duct, trunk, turn_toward):
        paths = list(lead_paths)
        rng.shuffle(paths)
        paths.sort(key=lambda path: abs(path[0][duct.axis] - path[-1][duct.axis]))
        result = []
        for i, left in enumerate(paths):
            p = left[-1]
            for lane in lanes:
                u = trunk.center + lane
                distance = u - p[duct.axis]
                j = duct.point(u, p[duct.side] - duct.center, p[2])
                turn = trunk.point(
                    j[trunk.axis] + turn_toward * (2 * f + 2 * r), lane, j[2]
                )
                profiles = [(p[duct.side] - duct.center, p[2])]
                if abs(distance) > 8 * f:
                    for _ in range(5):
                        profiles.append(
                            (
                                rng.choice(lanes),
                                rng.choice((18.0, 21.0, *levels)) + duct.shift,
                            )
                        )
                for cruise, depth in profiles:
                    first = left
                    if (cruise, depth) != profiles[0]:
                        shift = min(22.0, abs(distance) * 0.25) * (
                            1 if distance > 0 else -1
                        )
                        first = [
                            *left,
                            duct.point(p[duct.axis] + shift, cruise, depth),
                            duct.point(u - shift, cruise, depth),
                        ]
                    candidate = [*first, j, turn]
                    if valid(candidate, w):
                        result.append((candidate, lane))
                        break
            if len(result) >= 150 or i >= 150:
                break
        return result

    for ci, chain in enumerate(chains):
        a, b = chain[0], chain[-1]
        starts, ends_ = ends("start", a), ends("end", b)
        if not starts or not ends_:
            continue
        if salt and len(chain) == 3:
            trunk = chain[1]
            direction = 1 if b.center > a.center else -1
            left_arms = arms(starts, a, trunk, direction)
            right_arms = arms(ends_, b, trunk, -direction)
            for _ in range(min(4000, len(left_arms) * len(right_arms))):
                left, la = rng.choice(left_arms)
                right, lb = rng.choice(right_arms)
                p, q = left[-1], right[-1]
                gap = q[trunk.axis] - p[trunk.axis]
                tl = rng.choice(lanes)
                tz = rng.choice((18.0, 21.0, *levels)) + trunk.shift
                mid = [
                    trunk.point(p[trunk.axis] + gap * 0.24, tl, tz),
                    trunk.point(q[trunk.axis] - gap * 0.24, tl, tz),
                ]
                accept([*left, *mid, *reversed(right)], chain)

        # Sample both branches independently. Sharing a comb does not require
        # sharing an interior track, nor an identical depth at the opposite end.
        def row_leg(d, p, q, fraction):
            if fraction == 0.0 or abs(q[d.axis] - p[d.axis]) < max(32.0, 6 * f):
                return []
            dz = rng.choice((19.0, 22.0, *levels)) + d.shift
            lane = rng.choice(lanes)
            span = (q[d.axis] - p[d.axis]) * fraction
            return [
                d.point(p[d.axis] + span, lane, dz),
                d.point(q[d.axis] - span, lane, dz),
            ]

        # Reserve candidates that keep their lane and depth for the entire
        # journey. Parallel runs can share a corridor without crossing.
        end_tracks = {}
        for right in ends_:
            q = right[-1]
            end_tracks.setdefault((round(q[b.side] - b.center, 4), q[2]), []).append(
                right
            )
        for left in starts:
            p = left[-1]
            lane = round(p[a.side] - a.center, 4)
            matches = end_tracks.get((lane, p[2]), [])
            for right in matches[:1]:
                q = right[-1]
                mid = []
                if len(chain) == 2:
                    turn = list(p)
                    turn[a.axis] = q[a.axis]
                    mid = [tuple(turn)]
                elif len(chain) == 3:
                    x = chain[1].center + lane
                    mid = [a.point(x, lane, p[2]), b.point(x, lane, q[2])]
                accept([*left, *mid, *reversed(right)], chain)
        for i in range(samples if ci < 2 else samples // 4):
            left, right = rng.choice(starts), rng.choice(ends_)
            p, q = left[-1], right[-1]
            if len(chain) == 1:
                run = q[a.axis] - p[a.axis]
                middle = []
                if abs(run) > 4 * f and i % 3:
                    lane = rng.choice(lanes)
                    level = rng.choice((20.0, 23.0, *levels)) + a.shift
                    span = min(abs(run) * 0.35, 22.0)
                    delta = span if run > 0 else -span
                    middle = [
                        a.point(p[a.axis] + delta, lane, level),
                        a.point(q[a.axis] - delta, lane, level),
                    ]
            elif len(chain) == 2:
                turn = list(p)
                turn[a.axis] = q[a.axis]
                middle = [tuple(turn)]
            else:
                trunk = chain[1]
                lane = rng.choice(lanes)
                u = trunk.center + lane
                j0 = a.point(u, p[a.side] - a.center, p[2])
                j1 = b.point(u, q[b.side] - b.center, q[2])
                span = j1[trunk.axis] - j0[trunk.axis]
                middle = [
                    j0,
                    trunk.point(j0[trunk.axis] + span * 0.22, lane, p[2]),
                    trunk.point(j1[trunk.axis] - span * 0.22, lane, q[2]),
                    j1,
                ]
                if i % 3 == 1 and abs(span) > 8 * f:
                    tl = rng.choice(lanes)
                    tz = rng.choice((20.0, 23.0, *levels)) + trunk.shift
                    middle[1:3] = [
                        trunk.point(j0[trunk.axis] + span * 0.24, tl, tz),
                        trunk.point(j1[trunk.axis] - span * 0.24, tl, tz),
                    ]
                if i % 4:
                    middle = [
                        *row_leg(a, p, j0, 0.18 if i % 3 else 0.0),
                        *middle,
                        *row_leg(b, j1, q, 0.18 if i % 2 else 0.0),
                    ]
            accept([*left, *middle, *reversed(right)], chain)
    if len(options) < 8:
        for chain in chains[:4]:
            for lane, z in product(lanes, levels):
                result = ar.route_one(
                    w,
                    chain,
                    ducts,
                    boxes,
                    occupancy,
                    dict(
                        cut_junctions=True,
                        clearance_mm=0.0,
                        single_track_search=True,
                        lanes=[lane],
                        layers=[z],
                    ),
                    0,
                )
                if result:
                    accept(result[0], chain)
    if walk and not options:
        import duct_walk

        starts = {d: ends("start", d) for d in start_ducts}
        goals = {d: ends("end", d) for d in end_ducts}

        def fits(path):
            found = valid(path, w)
            return (
                found
                and stays_in_ducts(found[1], ducts)
                and local_entries(w, found[1], ducts)
            )

        route = duct_walk.join(
            w,
            ducts,
            boxes,
            occupancy,
            starts,
            goals,
            sorted(lanes),
            (18.0, 21.0, *levels),
            fits,
        )
        if route:
            accept(route, ())
    ordered = sorted(options, key=options.get)
    # Retain alternative trunks/depths as well as the lowest exterior costs.
    keep = ordered[: limit // 2]
    alternatives = ordered[limit // 2 :]
    keep.extend(rng.sample(alternatives, min(len(alternatives), limit - len(keep))))
    return [list(p) for p in sorted(keep, key=options.get)]


def refit_terminal(w, path, side, ducts, boxes, occupied):
    """Try the facing comb while retaining the validated downstream run."""
    reverse = side == "end"
    lead = list(reversed(path)) if reverse else list(path)
    p = w[side]
    axis = w[side + "_direction"]
    f = w["fillet_radius"]
    r = w["diameter"] / 2
    facing = [d for d in ducts if ar.faces_bank(p, axis, d)]
    if not facing:
        return
    target = min(facing, key=lambda d: abs(d.center - p[d.side]))
    bank = 1 if p[target.side] >= target.center else -1
    stations = target.entry_stations(p[target.axis], r, bank)
    if not stations:
        return
    old = list(cc.pieces(lead, f))
    hit = ar.first_entry(old, ducts)
    if not hit:
        return
    oldcost = hit[2][target.axis] if hit[0] is target else float("inf")
    if oldcost <= abs(p[target.axis] - stations[0]) + 0.001:
        return
    # Rejoin a straight inside the receiving row or a directly connected riser.
    # Sample intermediate points too; long straight segments often have no vertices.
    joined = [target] + [
        d
        for d in ducts
        if d.axis != target.axis and d.name in ar.connections(ducts)[target.name]
    ]
    anchors = []
    span = 0.0
    for i, (a, b) in enumerate(zip(lead, lead[1:])):
        length = dist(a, b)
        if not length:
            continue
        for d in joined:
            clip = cc.clip(a, b, d.box)
            if not clip or clip[1] - clip[0] < 0.001:
                continue
            lo, hi = clip
            for t in (0.0, 0.18, 0.5, 0.82):
                frac = lo + (hi - lo) * t
                anchor = cc.along(a, cc.sub(b, a), frac)
                if (
                    abs(anchor[d.side] - d.center) > 8.1
                    or (1 - frac) * length < f * 1.2
                ):
                    continue
                anchors.append(
                    (d is not target, span + frac * length, d, anchor, i + 1)
                )
        span += length
    anchors = sorted(anchors, key=lambda v: v[:2])[:18]
    if not anchors:
        return
    tag = w["to_device" if reverse else "from_device"]
    tip = ar.terminal_stem(
        p, tag, ar.terminal_box(p, tag, boxes, r), axis, f, r, boxes, ducts
    )
    near_levels = (26.0, 29.5, 33.0, 36.5, 40.0, 23.5)
    levels = sorted(
        (h + target.shift for h in near_levels), key=lambda z: abs(z - p[2])
    )
    for u in stations:
        if abs(p[target.axis] - u) >= min(oldcost, 2 * target.pitch) - 0.001:
            break
        for _, __, d, anchor, j in anchors:
            zbase = anchor[2]
            lanes = tuple(
                dict.fromkeys(
                    (
                        max(-7.0, min(7.0, anchor[target.side] - target.center)),
                        0.0,
                        -3.5,
                        3.5,
                        -7.0,
                        7.0,
                    )
                )
            )
            for lane, z in product(lanes, dict.fromkeys((zbase, *levels))):
                for start in ar.direct_comb_leads(p, tip, target, u, bank, lane, z, f):
                    first = start[-1]
                    destination = anchor[target.axis] if d is target else d.center
                    change = destination - first[target.axis]
                    if abs(change) < 2 * f:
                        continue
                    mid = []
                    if d is not target:
                        mid = [target.point(d.center, lane, z)]
                    options = [mid]
                    if abs(change) > 8 * f:
                        sign = 1 if change > 0 else -1
                        for cruise in (
                            zbase,
                            target.box[2] + 8.0,
                            target.box[2] + 13.0,
                            target.box[2] + 26.0,
                        ):
                            options.append(
                                [
                                    target.point(
                                        u + sign * min(15.0, abs(change) * 0.3),
                                        lane,
                                        cruise,
                                    ),
                                    target.point(
                                        destination
                                        - sign * min(15.0, abs(change) * 0.3),
                                        lane,
                                        cruise,
                                    ),
                                    *mid,
                                ]
                            )
                    for middle in options:
                        try:
                            branch = cc.clean([*start, *middle, anchor, lead[j]])
                            section = list(cc.pieces(branch, f))
                            if occupied.hits(
                                section, r, 0.0, first=True, ignore=w["wire_number"]
                            ):
                                continue
                            pts = cc.clean([*branch, *lead[j + 1 :]])
                            if reverse:
                                pts = pts[::-1]
                            seg = list(cc.pieces(pts, f))
                        except ValueError:
                            continue
                        if not stays_in_ducts(seg, ducts) or occupied.hits(
                            seg, r, 0.0, first=True, ignore=w["wire_number"]
                        ):
                            continue
                        if any(cc.geometry(pts, w, ducts, boxes, f, segments=seg)[1:]):
                            continue
                        hit = ar.first_entry(seg, ducts, reverse)
                        if (
                            hit
                            and hit[0] is target
                            and hit[2][target.axis] < oldcost - 0.001
                        ):
                            if local_entries(w, seg, ducts):
                                return pts


def visited_ducts(segments, ducts):
    """Order the actual entry intervals, including two ducts crossed by the same chord."""
    names = []
    for _, a, b, _ in segments:
        clips = sorted(
            (hit[0], hit[1], d.name)
            for d in ducts
            if (hit := cc.clip(a, b, d.box)) and hit[1] - hit[0] > 1.0e-6
        )
        for _, __, name in clips:
            if not names or names[-1] != name:
                names.append(name)
    return names
