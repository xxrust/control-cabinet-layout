"""Discrete cabinet routing in mm. Returns routes, lengths_mm and fill_ratios.

allowed_ducts is a whitelist. An optional duct_path specifies an ordered duct
itinerary from start to end. Optional start_direction/end_direction vectors
point out of the terminal. Otherwise near-face pins use an axial stem inferred
from the housing. Exposed pins facing a blocked duct gap use the closest
accessible side face. Named obstacles use the capsule_check box format.
"""
from collections import defaultdict
from heapq import heappop, heappush
from functools import lru_cache
from itertools import count, product
from math import dist, pi
from time import perf_counter

import capsule_check as cc


def connections(ducts):
    links = {d.name: {} for d in ducts}
    for a in ducts:
        for b in ducts:
            if a is b:
                continue
            if a.axis == b.axis:
                if (abs(a.center-b.center) <= 8 and
                        max(a.start, b.start) <= min(a.end, b.end)+1e-8):
                    links[a.name][b.name] = True
                continue
            # A's longitudinal lane enters B through a B comb.
            if (a.start-12.5 <= b.center <= a.end+12.5
                    and b.start-12.5 <= a.center <= b.end+12.5):
                options = [s for s in b.slots if abs(s-a.center) <= 8]
                if options:
                    links[a.name][b.name] = True
                    links[b.name][a.name] = True
    return links


def distance_to_duct(p, d):
    return cc.segment_box_distance2(p, p, d.box)**.5


def itineraries(w, ducts, links, directions=None, boxes=()):
    if w.get('duct_path'):
        yield list(w['duct_path'])
        return
    allowed = w.get('allowed_ducts')
    ds = {d.name: d for d in ducts if allowed is None or d.name in allowed}
    # A connected ordered whitelist also conveys a preferred itinerary.
    # Other feasible subsets remain available if that route is blocked.
    preferred = tuple(allowed) if isinstance(allowed, (list, tuple)) else ()
    if set(preferred)-ds.keys():
        raise ValueError('Unknown allowed duct')
    if preferred and (distance_to_duct(w['start'], ds[preferred[-1]])+distance_to_duct(w['end'], ds[preferred[0]])
                      < distance_to_duct(w['start'], ds[preferred[0]])+distance_to_duct(w['end'], ds[preferred[-1]])):
        preferred = preferred[::-1]
    if preferred and all(b in links[a] for a, b in zip(preferred, preferred[1:])):
        yield list(preferred)
    facing = {}
    for side in ('start', 'end'):
        pin = w[side]
        direction = (directions or {}).get(side) or w.get(side+'_direction')
        if direction is not None:
            targets = [d for d in ds.values() if faces_bank(pin, direction, d)]
            if targets:
                facing[side] = min(targets, key=lambda d: abs(pin[d.side]-d.center)).name
    def access(side, d):
        p = w[side]
        dev = w.get('from_device' if side == 'start' else 'to_device')
        direction = (directions or {}).get(side) or w.get(side+'_direction')
        distance = distance_to_duct(p, d)
        # Penalize ducts blocked in a straight line by another device housing (e.g. PS1 between X1 and V-MID).
        target = tuple(min(max(p[i], d.box[i]), d.box[i+3]) for i in range(3))
        blocked = any(name != dev and cc.clip(p, target, b) is not None for name, b in boxes)
        penalty = 150. if blocked else 0.
        if not direction or not any(direction):
            return distance + penalty
        a, n = d.axis, d.side
        faces_wall = (d.start <= p[a] <= d.end and direction[a] == 0
                      and direction[n]*(d.center-p[n]) > 0)
        faces_mouth = (abs(p[n]-d.center) <= 8 and direction[n] == 0 and
                       ((p[a] < d.start and direction[a] > 0) or
                        (p[a] > d.end and direction[a] < 0)))
        return distance + penalty + (0. if faces_wall or faces_mouth or distance == 0 else 8.)

    paths = []
    def extend(path, cost):
        d = ds[path[-1]]
        paths.append((cost+access('end', d), path))
        if len(path) >= 5:
            return
        for n in links[d.name]:
            if n in ds and n not in path:
                extend(path+[n], cost+1)
    for d in ds.values():
        extend([d.name], access('start', d))
    def rank(item):
        cost, path = item
        misses = sum(path[i] != facing[side] for side, i in (('start',0),('end',-1)) if side in facing)
        return misses, cost, path
    for _, path in sorted(paths, key=rank):
        if tuple(path) != preferred:
            yield path


def faces_bank(pin, direction, duct):
    axis, normal = duct.axis, duct.side
    return (direction is not None and abs(direction[axis]) < 1e-8
            and duct.start <= pin[axis] <= duct.end
            and abs(pin[normal]-duct.center) > 12.5
            and direction[normal]*(duct.center-pin[normal]) > 0)


def joins(a, b, lane, a_lanes=None, b_lanes=None):
    """Turn locations at the intersection of a longitudinal run and side slots."""
    if a.axis == b.axis:
        lo, hi = max(a.start, b.start), min(a.end, b.end)
        offset = (b.center-a.center)/2+lane
        if lo > hi+1e-8 or max(abs(offset), abs(offset+a.center-b.center)) > 8:
            return []
        return [a.point((lo+hi)/2, offset, 0)[:2]]
    # An end abuts the other duct's side. At a cross both sets of teeth exist unless cut out.
    def through_end(d, other):
        return other.center <= d.start or other.center >= d.end
    def has_cutout(d, other):
        return any(u0 <= other.center <= u1 for _, u0, u1 in getattr(d, 'cutouts', ()))
    a_end, b_end = through_end(a, b), through_end(b, a)
    def offsets(d, other, crosses_wall, explicit):
        if crosses_wall and not has_cutout(other, d):
            return sorted((s-d.center for s in other.slots if abs(s-d.center) <= 8),
                          key=lambda v: abs(v-lane))
        if explicit is not None:
            return explicit
        return [lane]
    candidates = []
    for la, lb in product(offsets(a, b, a_end or not b_end, a_lanes),
                          offsets(b, a, b_end or not a_end, b_lanes)):
        candidates.append(a.point(b.center+lb, la, 0)[:2])
    return candidates


def capped(d, u, ducts):
    p = d.point(u, 0, d.box[2]+20)
    return any(other is not d and all(other.box[i]-1e-7 <= p[i] <= other.box[i+3]+1e-7
                                      for i in range(2)) for other in ducts)


def terminal_box(pin, device, boxes, wire_radius):
    if device is not None:
        matches = [box for name, box in boxes if name == device]
        if matches:
            def _key(b):
                in_x = b[0] - 1e-6 <= pin[0] <= b[3] + 1e-6
                in_y = b[1] - 1e-6 <= pin[1] <= b[4] + 1e-6
                in_z = b[2] - 1e-6 <= pin[2] <= b[5] + 1e-6
                # For thin terminal slices (width < height), prefer the slice whose narrow axis
                # actually contains the pin rather than an adjacent longer slice's side wall.
                long_y = (b[4] - b[1]) > (b[3] - b[0])
                primary = in_x if long_y else in_y
                tier = 0 if (in_z and primary) else (1 if (in_z and (in_x or in_y)) else 2)
                return (tier, cc.segment_box_distance2(pin, pin, b))
            return min(matches, key=_key)
    return next((box for name, box in boxes if (name is None or device is None)
                 and cc.segment_box_distance2(pin, pin, box) <= wire_radius**2), None)


def terminal_stem(p, device, box, direction, radius, wire_radius, boxes, ducts):
    if direction is None and box is None and device == 'XP1':
        direction = (0, 1, 0)
    unit, depth = cc.terminal_exit(p, box, direction, radius, wire_radius, tuple(d.box for d in ducts))
    if unit is None:
        return p
    pad_rem = max(0.5, wire_radius - cc.segment_box_distance2(p, p, box)**0.5 + 0.15) if (depth <= 0 and box is not None) else (wire_radius + 0.2)
    clear_stem = radius + (pad_rem if depth <= 0 else depth + wire_radius + 0.2)
    if direction is not None:
        # Respect explicit direction, keeping enough straight stem to clear box after filleting.
        preferred = max(clear_stem, depth + radius + wire_radius + 0.5)
        tip = cc.along(p, unit, preferred)
        others = [b for _, b in boxes if b is not box] + [d.box for d in ducts]
        length = preferred
        for other in others:
            span = cc.clip(p, tip, cc.padded_box(other, wire_radius+1))
            if span and (span[0] > 0 or cc.segment_box_distance2(tip, tip, other) < cc.segment_box_distance2(p, p, other)):
                length = min(length, preferred*span[0])
        return cc.along(p, unit, max(clear_stem, min(length, radius+5)) if depth <= 0 else length)
    preferred = clear_stem if depth <= 0 else max(clear_stem, depth+max(6., radius+4))
    # Keep stem compact at clear_stem when facing a nearby duct (25..40 mm) or running
    # parallel to a nearby duct whose side comb lies within 90 mm (prevents overshooting
    # the nearest slot and reversing back).
    axis = 0 if abs(unit[0]) > 0.5 else 1
    for d in ducts:
        if d.axis != axis and d.start <= p[d.axis] <= d.end and unit[d.side]*(d.center - p[d.side]) > 0:
            wall_gap = abs(d.center - p[d.side]) - 12.5
            if 25 < wall_gap <= 40 or (wall_gap <= 25 and depth <= 0):
                preferred = min(preferred, clear_stem)
        elif d.axis == axis and d.start <= p[d.axis] <= d.end and abs(p[d.side] - d.center) <= 90:
            preferred = min(preferred, clear_stem)
    tip = cc.along(p, unit, preferred)
    length = preferred
    # Leave room for the insulation at the next housing or duct wall.
    others = [b for _, b in boxes if b is not box] + [d.box for d in ducts]
    margin = wire_radius+1
    for other in others:
        span = cc.clip(p, tip, cc.padded_box(other, margin))
        if span and (span[0] > 0 or cc.segment_box_distance2(tip, tip, other) < cc.segment_box_distance2(p, p, other)):
            length = min(length, preferred*span[0])
    if length-depth < 6.-1e-8:
        raise ValueError(f'Insufficient terminal clearance at {device} {p}')
    return cc.along(p, unit, length)


def facing_slots(stems, ducts):
    """Neighboring terminals can share a preferred opening at different depths."""
    banks = defaultdict(set)
    for p, tip, device, allowed, radius in stems:
        for d in ducts:
            if allowed is not None and d.name not in allowed:
                continue
            if (d.slots and faces_bank(p, cc.sub(tip, p), d)
                    and (d.center-tip[d.side])*(tip[d.side]-p[d.side]) > 0
                    and abs(tip[d.side]-d.center) >= 12.5+radius+12):
                banks[d,device,p[d.side]>d.center].add(p[d.axis])
    hints = {}
    for (d,device,side),pins in banks.items():
        nearest = {pin:min(d.slots,key=lambda u:abs(u-pin)) for pin in pins}
        if len(set(nearest.values())) < len(pins):
            hints.update({(d.name,device,side,pin):u for pin,u in nearest.items()})
    return hints


def approaches(p, device, direction, d, lane, z, radius, ducts, boxes,
               wire_radius=0., target=None, local=False, no_hump=False, project_openings=True):
    """Sorted terminal-to-grid edges, including perpendicular comb stems,
    axial mouth access, and clearance around a tight device/duct gap."""
    A, N = d.axis, d.side
    result = []
    seen = set()
    def add(points, kind, offset=0.):
        points = cc.clean(points)
        key = kind, tuple(points)
        if key in seen:
            return
        seen.add(key)
        length = sum(dist(a, b) for a, b in zip(points, points[1:]))
        # Pay for forming the external lead and for missing the pin's station.
        # Travel inside the duct should be cheaper than moving across its face.
        cost = length + 12*offset + 8*max(0, len(points)-2)
        result.append((cost, points, kind))

    stem = radius+1
    prefix = [p]
    box = terminal_box(p, device, boxes, wire_radius)
    pin = terminal_stem(p, device, box, direction, radius, wire_radius, boxes, ducts)
    if pin != p:
        prefix.append(pin)
    if (d.start <= pin[A] <= d.end and abs(pin[N]-d.center) <= 8
            and 16 <= pin[2]-d.shift <= 42):
        for u in sorted(d.slots, key=lambda slot: abs(slot-pin[A]))[:5]:
            add(prefix+[d.point(u, lane, z)], 'channel')
        return sorted(result, key=lambda option: option[0])
    for s in (-1, 1):
        if local and s*(p[N]-d.center) < 0:
            continue
        if (12.5-s*lane) < stem:
            continue
        outside = 12.5+stem+1
        entry = outside+5.0
        pin_offset = pin[N]-d.center
        gap = s*pin_offset
        if (gap < 12.5 and pin[2] < d.box[5]+wire_radius) or (s*pin_offset < -12.5 and (local or d.start <= p[A] <= d.end)):
            continue
        cross_bank = 200. if s*pin_offset < -12.5 else 0.
        slots = sorted(d.slots, key=lambda x: abs(x-pin[A]))[:7 if local else 11]
        if target is not None and target not in slots:
            slots.append(target)
        direct_stations = ()
        if project_openings and faces_bank(p, cc.sub(pin,p), d) and gap > 0:
            stations = d.entry_stations(p[A], wire_radius, s)
            direct_stations = stations[:1]
            slots = list(dict.fromkeys([*direct_stations, *slots]))
        for u in slots:
            nearby_slot = (u in direct_stations or u == target) if target is not None else abs(u-pin[A]) <= 20
            if local and not nearby_slot:
                continue
            inner = d.point(u, lane, z)
            outer = d.point(u, s*outside, z)
            offset = abs(u-pin[A])
            alignment = offset + (abs(u-target) if target is not None else 0.)
            def side(lead, station, extra=0.):
                knee = d.point(u, station, z)
                add(prefix+lead+[knee, outer, inner], 'side', alignment + extra + cross_bank)

            bank = outside + 7.5
            crank_pen = 4. if (pin[A] == p[A] and offset > 0) else (2. if (pin[A] != p[A] and 0 < offset <= 9.0) else 0.)
            pin_crank_pen = crank_pen + (1.5 if (pin[A] == p[A] and offset > 0 and gap > bank + 5.) else 0.)
            if gap >= bank or (gap >= outside + 5.5 and offset <= 9.0) or (gap >= outside + 3.0 and offset <= 5.0 and abs(pin[2]-z) >= 20.):
                side([], pin_offset, pin_crank_pen)
            # Direct non-reversing vertical drop for elevated/recessed pins right beside a duct
            # (e.g., panel-mount bulkhead connectors facing a nearby duct where outside <= gap < bank).
            if outside - 0.5 <= gap < bank and abs(pin[2] - z) >= 2*stem:
                drop_sts = [s * max(outside + 3., gap)]
                if not local and pin[2] > d.box[5] + 10.0:
                    # Staggered forward drop planes (clear of duct wall & comb teeth) separate 2-row connector curtains!
                    front_gap = 12.5 + wire_radius + 1.4
                    if front_gap < gap - 2.2:
                        drop_sts.append(s * front_gap)
                    mid_gap = 0.5 * (gap + front_gap)
                    if gap - mid_gap >= 2.2 and mid_gap - front_gap >= 2.2:
                        drop_sts.append(s * mid_gap)
                min_dz = max(2.0 * radius + 1.0, 7.5)
                for di, drop_st in enumerate(drop_sts):
                    pen_d = 2.0 if di == 0 else 3.5 + di
                    # Direct vertical or gently-slanted drop from (pin[A], drop_st, pin[2]) to (u, drop_st, z):
                    # works smoothly for ALL offset in [0, 12mm] without tiny horizontal cranks!
                    if offset <= (0.1 if local else 12.0):
                        if abs(drop_st - pin_offset) <= 0.1:
                            add(prefix + [d.point(u, drop_st, z), inner], 'side', alignment + pen_d + cross_bank)
                        else:
                            add(prefix + [d.point(pin[A], drop_st, pin[2]), d.point(u, drop_st, z), inner],
                                'side', alignment + pen_d + 0.5 + cross_bank)
                    if offset >= min_dz:
                        add(prefix + [d.point(pin[A], drop_st, pin[2]), d.point(u, drop_st, pin[2]), d.point(u, drop_st, z), inner],
                            'side', alignment + pen_d + 2.0 + crank_pen + cross_bank)
                    # Staggered overhead fanout heights (each >= 2*radius+1 so fillets NEVER overlap!).
                    if pin[2] > d.box[5] + wire_radius + 1.0:
                        dz_opts = (-min_dz, min_dz) if local else (min_dz, min_dz+3.5, min_dz+7.0, min_dz+10.5, -min_dz, -(min_dz+3.5), -(min_dz+7.0))
                        for dz in dz_opts:
                            hz = pin[2] + dz
                            if hz > d.box[5] + wire_radius + 1.0 and abs(hz - z) >= min_dz and offset >= min_dz:
                                add(prefix + [d.point(pin[A], drop_st, pin[2]), d.point(pin[A], drop_st, hz),
                                              d.point(u, drop_st, hz), d.point(u, drop_st, z), inner],
                                    'side', alignment + pen_d + 6.0 + abs(dz)*0.25 + crank_pen + cross_bank)
            if gap >= outside + 3 and pin[A] == p[A]:
                dn_out = gap - (outside + 3)
                if offset <= .15*dn_out:
                    side([], s*(outside + 3))
                elif 0 < offset <= 12.0 and dn_out > 0 and min(offset, dn_out) <= .55*max(offset, dn_out):
                    side([], s*(outside + 3), 0. if offset <= .45*dn_out else 1.0)
                # On long exposed runs (>30 mm), keep the wire dead-straight and parallel
                # across the open bay and ease smoothly into the comb tooth near the duct.
                if 0.5 < offset <= 10.0 and dn_out > 30.0:
                    trans = min(dn_out - 2*stem, max(20., offset/.25))
                    if trans >= 2*stem and offset <= .55*trans:
                        side([d.point(pin[A], s*(outside + 3 + trans), pin[2])], s*(outside + 3), -1.2)
                # Shallow-bend compact stem for facing terminals close to a duct:
                # a gentle S-curve (<= 0.55 slope) needs much less fillet tangent than a 90-deg turn,
                # letting the lead enter its exact nearest comb tooth smoothly without sideways kicks.
                if 0 < offset <= 12.0 and s*(p[N] - pin[N]) > 0 and direction is None and device != 'XP1':
                    p_gap = s*(p[N] - d.center)
                    d_face = max(0., s*(p[N] - (box[N] if s > 0 else box[N+3]))) if box is not None else 0.
                    max_stem = p_gap - (outside + 3) - offset/.54
                    if max_stem > d_face + wire_radius + 1.0:
                        # Compute minimum stem so the curved fillet starts strictly outside the housing face.
                        knee_out = d.point(u, s*(outside + 3), z)
                        l_try = min(max_stem, max(d_face + wire_radius + 1.5, d_face + 4.0))
                        for _ in range(3):
                            cand = list(p)
                            cand[N] = p[N] - s*l_try
                            seg_len = dist(cand, knee_out)
                            if seg_len <= 1e-6:
                                break
                            dn_c = abs(cand[N] - knee_out[N])
                            cos_a = max(-1., min(1., dn_c / seg_len))
                            tan_half = ((1. - cos_a) / (1. + cos_a))**0.5 if cos_a < 1. - 1e-9 else 0.
                            req = d_face + wire_radius + 0.4 + radius*tan_half
                            l_try = min(max_stem, max(req, d_face + 1.5))
                        if l_try <= max_stem + 1e-6 and l_try < abs(p[N] - pin[N]) - 0.5:
                            pin_s = list(p)
                            pin_s[N] = p[N] - s*l_try
                            pin_s = tuple(pin_s)
                            dn_s = s*(pin_s[N] - d.center) - (outside + 3)
                            if dn_s > 0 and offset <= .55*dn_s:
                                add([p, pin_s, knee_out, outer, inner], 'side', alignment + 1.5 + cross_bank)
            if gap >= bank:
                side([d.point(u, pin_offset, pin[2])], s*bank, crank_pen)
                if pin[A] == p[A] and 0 < offset <= 12.0:
                    dn, da = abs(gap - bank), offset
                    if dn > 0 and min(da, dn) <= .55*max(da, dn):
                        bevel = 0. if min(da, dn) <= .45*max(da, dn) else 1.0
                        side([], s*bank, bevel)
                elif pin[A] != p[A] and 2.5 < offset <= 9.0:
                    # Allow side-exiting terminals a smooth bevel into the nearest slot instead of a boxy step.
                    for mult in (1.3, 1.85):
                        elbow_n = pin_offset - s*(mult*radius if radius else 2.)
                        dn, da = s*elbow_n - (outside + 3), offset
                        if dn > 0 and min(da, dn) <= .55*max(da, dn):
                            side([d.point(pin[A], elbow_n, pin[2])], s*(outside + 3), 0.)
                # Slight offsets need a shallow set to preserve both fillets.
                if offset <= 6 and pin[A] == p[A]:
                    run = min(gap-bank, max(2*stem, offset/.15))
                    if offset <= .15*run:
                        side([], s*(gap-run))
                    station = s*(gap+bank)/2
                    side([d.point(pin[A], station, pin[2])], station, crank_pen)
            if gap < bank:
                # Side-facing terminal beside a tight gap: try entry and bank (further out when adjacent housing allows).
                stations = (s*entry, s*bank) if gap < entry else (s*bank,)
                for station in (*stations, s*(entry+2*stem)):
                    side([d.point(u, pin_offset, pin[2]),
                          d.point(u, station, pin[2])], station, 12.)
                    side([d.point(pin[A], station, pin[2])], station, 12.)
            if gap < bank and pin[N] != p[N]:
                forward = s*(12.5+wire_radius+1)
                for st in ((entry, bank) if gap < entry else (bank,)):
                    for depth in (max(pin[2], z)+2*stem, min(pin[2], z)-2*stem, pin[2]-2*stem):
                        if (depth < d.box[2]+wire_radius or (local and depth > d.box[5])
                                or (no_hump and depth > max(pin[2], z)+1e-6)
                                or (pin[2] > d.box[5] and depth > pin[2] + 1e-6)):
                            continue
                        lid_penalty = 55. if depth > d.box[5] else (12. if depth > max(pin[2], z)+1e-6 else 0.)
                        side([d.point(pin[A], forward, pin[2]),
                              d.point(u, forward, depth)], s*st, 25. + lid_penalty)
                        side([d.point(pin[A], forward, pin[2]),
                              d.point(u, forward, depth),
                              d.point(u, s*st, depth)], s*st, 25. + lid_penalty)
                        if gap < outside + 3 and depth < pin[2]:
                            side([d.point(pin[A], forward, pin[2]),
                                  d.point(u, forward, depth),
                                  d.point(u, s*(bank+3), depth)], s*(bank+3), 28.)
            if gap > bank:
                side([d.point(pin[A], s*bank, pin[2])], s*bank, crank_pen)
                if gap > bank + 6:
                    side([d.point(pin[A], s*(bank+6), pin[2])], s*(bank+6), 6. + crank_pen)
                if not local:
                    for extra_st in (12.0, 18.0):
                        if gap > bank + extra_st:
                            side([d.point(pin[A], s*(bank+extra_st), pin[2])], s*(bank+extra_st), extra_st + crank_pen)
                if pin[A] == p[A] and offset <= 6:
                    # Share the change in depth between both legs of the set.
                    # This accommodates the bend radius even for a 1 mm jog.
                    side([d.point(pin[A], s*bank, (pin[2]+z)/2)], s*bank, crank_pen)
            if gap < bank:
                sts = (entry, bank) if gap < entry else (outside + 3, bank) if gap >= outside + 3 else (bank,)
                lid_cap = d.box[5]-wire_radius-1.
                depths = (pin[2], lid_cap, pin[2]+2*stem, pin[2]-2*stem) if pin[2]+2*stem > d.box[5] > lid_cap > pin[2] else (pin[2], pin[2]+2*stem, pin[2]-2*stem)
                for st in sts:
                    for depth in depths:
                        if (depth < d.box[2]+wire_radius or (local and depth > d.box[5])
                                or (no_hump and depth > max(pin[2], z)+1e-6)
                                or (pin[2] > d.box[5] and depth > pin[2] + 1e-6)):
                            continue
                        lid_penalty = 55. if depth > d.box[5] else (12. if depth > max(pin[2], z)+1e-6 else 0.)
                        side([d.point(u, pin_offset, depth)], s*st, 15. + lid_penalty)
                        if st >= bank:
                            side([d.point(pin[A], s*st, depth)], s*st, 15. + lid_penalty)
    for sign, u in ((-1, d.start), (1, d.end)):
        # Do not escape out a duct's open end mouth if the terminal clearly faces the middle of the duct's side span.
        if sign*(pin[A]-u) < -10.0 and abs(pin[N]-d.center) >= 12.5:
            continue
        if local and not (0 < sign*(p[A]-u) <= 50 and abs(p[N]-d.center) <= 40):
            continue
        if capped(d, u, ducts):
            continue
        inner = d.point(u, lane, z)
        if sign*(pin[A]-u) > 0:
            landing = d.point(pin[A], lane, z)
            add(prefix+[landing, inner], 'mouth')
        # A terminal beside a closed side wall may need to go past the
        # mouth first. Keep that detour and its return axial in front view.
        if sign*(pin[A]-u) <= stem:
            for extension in (stem+1, stem*2, stem*3):
                station = u+sign*extension
                landing = d.point(station, lane, z)
                for height in (pin[2], z, (pin[2]+z)/2):
                    elbow = d.point(station, pin[N]-d.center, height)
                    add(prefix+[elbow, landing, inner], 'mouth', abs(station-pin[A]))
                # Outside a crowded bay, turn in depth before the axial entry.
                for shift in (-2*stem, 2*stem):
                    shoulder_n = lane if abs(pin[N]-d.center+shift-lane) < .05 else pin[N]-d.center+shift
                    shoulder = d.point(pin[A], shoulder_n, pin[2])
                    elbow = d.point(station, shoulder_n, z)
                    add(prefix+[shoulder, elbow, landing, inner], 'mouth', abs(station-pin[A]))
    result.sort(key=lambda x: x[0])
    return result


def bridge(a, b, d, stem):
    """Compress intermediate collinear grid nodes. Reserve axial tangents for
    lane/layer changes, including the straight passage through abutting mouths."""
    if a[d.side] == b[d.side] and a[2] == b[2]:
        return []
    span = b[d.axis]-a[d.axis]
    if abs(span) < 2*stem+6:
        raise ValueError('No room for lane change')
    direction = 1 if span > 0 else -1
    def step(p, offset):
        q = list(p)
        q[d.axis] += offset
        return tuple(q)
    return [step(a, direction*stem), step(b, -direction*stem)]


def grid_search(chain, lanes, layers, endpoint, valid, proximity, destination,
                cut_mode=False, trunk_layers=None, max_expansions=4000):
    """Expand 3D (station, lane, layer) duct grid when straight tracks cannot clear
    a blockage. Comb entries and cut-junction crossings stay in comb_layers, while
    interior trunk runs may also descend into trunk_layers (lower duct cavity).
    """
    comb_layers = sorted(layers)
    comb_set = set(comb_layers)
    all_layers = sorted(set(comb_layers) | set(trunk_layers or ()))
    stations = [set((*d.slots, d.start, d.end)) for d in chain]
    offsets = [set(lanes) for d in chain]
    junctions = [set() for d in chain]
    for i, (a, b) in enumerate(zip(chain, chain[1:])):
        if cut_mode:
            for xy in joins(a, b, lanes[0], lanes, lanes):
                junctions[i].add(xy)
                for j in (i, i+1):
                    d = chain[j]
                    stations[j].add(xy[d.axis])
                    offsets[j].add(xy[d.side]-d.center)
        else:
            for lane in lanes:
                for xy in joins(a, b, lane):
                    junctions[i].add(xy)
                    for j in (i, i+1):
                        d = chain[j]
                        stations[j].add(xy[d.axis])
                        offsets[j].add(xy[d.side]-d.center)
    offsets = [sorted(values) for values in offsets]
    ends = defaultdict(list)
    queue, best = [], {}
    serial = count()

    for lane, z in product(lanes, comb_layers):
        candidates, tested = endpoint('end', lane, z)
        kept = 0
        for i, (lead_cost, pts, _) in enumerate(candidates):
            if i not in tested:
                tested[i] = valid(pts) is not None
            if tested[i]:
                stations[-1].add(pts[-1][chain[-1].axis])
                ends[pts[-1]].append((lead_cost, pts))
                kept += 1
                if kept >= 3:
                    break
    if not ends:
        return None
    end_pts = list(ends.keys())
    end_u_vals = sorted({pt[chain[-1].axis] for pt in end_pts})
    junc_centers = []
    for i in range(len(chain) - 1):
        if not junctions[i]:
            return None
        xs = [xy[0] for xy in junctions[i]]
        ys = [xy[1] for xy in junctions[i]]
        junc_centers.append((sum(xs)/len(xs), sum(ys)/len(ys)))
    junc_u_by_stage = [sorted({xy[chain[i].axis] for xy in junctions[i]}) if i < len(chain) - 1 else end_u_vals
                       for i in range(len(chain))]
    # Precompute stage-to-end lower bound through junction centers (fixes U-turn A* trap!).
    tail_lb = [0.0] * len(chain)
    for s in range(len(chain) - 2, -1, -1):
        if s == len(chain) - 2:
            tail_lb[s] = min(abs(junc_centers[s][0]-ep[0]) + abs(junc_centers[s][1]-ep[1]) for ep in end_pts)
        else:
            tail_lb[s] = (abs(junc_centers[s][0]-junc_centers[s+1][0])
                          + abs(junc_centers[s][1]-junc_centers[s+1][1]) + tail_lb[s+1])

    def heuristic(stage, q):
        if stage == len(chain) - 1:
            return min(abs(q[0]-ep[0]) + abs(q[1]-ep[1]) + abs(q[2]-ep[2]) for ep in end_pts)
        jc = junc_centers[stage]
        return abs(q[0]-jc[0]) + abs(q[1]-jc[1]) + tail_lb[stage]

    def push(stage, path, cost):
        p, q = path[-2:] if len(path) >= 2 else (path[-1], path[-1])
        key = (stage, p, q)
        if cost < best.get(key, float('inf')):
            best[key] = cost
            heappush(queue, (cost + 1.2 * heuristic(stage, q), next(serial), cost, stage, key, path))

    for lane, z in product(lanes, comb_layers):
        candidates, tested = endpoint('start', lane, z)
        kept = 0
        for i, (cost, pts, _) in enumerate(candidates):
            if i not in tested:
                tested[i] = valid(pts) is not None
            if tested[i]:
                stations[0].add(pts[-1][chain[0].axis])
                push(0, cc.clean(pts), cost)
                kept += 1
                if kept >= 3:
                    break
    stations = [sorted(values) for values in stations]
    best_route, best_cost = None, float('inf')
    expansions = 0
    while queue and expansions < max_expansions:
        expansions += 1
        bound, _, cost, stage, key, path = heappop(queue)
        if bound >= best_cost:
            break
        if cost > best[key]:
            continue
        d, p = chain[stage], path[-1]
        if stage == len(chain)-1:
            for lead_cost, pts in ends.get(p, ()):
                if cost+lead_cost >= best_cost:
                    continue
                result = valid(path+list(reversed(pts[:-1])))
                if result:
                    return result
        if stage < len(chain)-1 and p[:2] in junctions[stage] and p[2] in comb_set:
            push(stage+1, path, cost)
        us, ls = stations[stage], offsets[stage]
        iu = us.index(p[d.axis])
        il = min(range(len(ls)), key=lambda j: abs(ls[j]+d.center-p[d.side]))
        iz = all_layers.index(p[2])
        # Build axial jump targets: local steps (+/-1, +/-2, +/-3) + direct jumps to stage portals/junctions!
        cand_js = set()
        for step in (-3, -2, -1, 1, 2, 3):
            jj = iu + step
            if 0 <= jj < len(us):
                cand_js.add(jj)
        target_us = junc_u_by_stage[stage]
        for tu in target_us:
            idx_t = us.index(tu) if tu in us else -1
            if idx_t >= 0 and idx_t != iu:
                cand_js.add(idx_t)
                for off_j in (-3, -2, 2, 3):
                    if 0 <= idx_t + off_j < len(us) and idx_t + off_j != iu:
                        cand_js.add(idx_t + off_j)
        # Allow 1-hop direct Z-descent/ascent into lower trunk layers (or lane switches) on 18..45 mm ramps!
        for j in cand_js:
            jump_dist = abs(us[j] - us[iu])
            if 18.0 <= jump_dist <= 45.0:
                neighbors = [(il, iz)]
                for h in range(len(all_layers)):
                    if h != iz:
                        neighbors.append((il, h))
                for k in range(len(ls)):
                    if k != il:
                        neighbors.append((k, iz))
            elif jump_dist < 18.0:
                neighbors = ((il, iz), (il-1, iz), (il+1, iz), (il, iz-1), (il, iz+1))
            else:
                neighbors = ((il, iz),)
            for k, h in neighbors:
                if not (0 <= k < len(ls) and 0 <= h < len(all_layers)):
                    continue
                nxt = d.point(us[j], ls[k], all_layers[h])
                if nxt in path:
                    continue
                trial = cc.clean([*path, nxt])
                turn = len(trial) > len(path)
                g = cost+dist(p, nxt)+abs(nxt[2]-p[2])+2*turn+proximity(nxt)
                if g >= best.get((stage, trial[-2], nxt), float('inf')):
                    continue
                if valid(trial):
                    push(stage, trial, g)
    return best_route


def first_entry(segments, ducts, reverse=False):
    """First actual rounded-centreline intersection and planar travel up to it."""
    dx = dy = 0.
    for box, a, b, _ in (reversed(segments) if reverse else segments):
        if reverse:
            a,b = b,a
        first = None
        for d in ducts:
            if not cc.nearby(box, d.box, 0.):
                continue
            span = cc.clip(a,b,d.box)
            if span and span[1]-span[0] > 1e-8 and (first is None or span[0]<first[0]):
                first = span[0],d
        t = first[0] if first else 1.
        dx += abs(b[0]-a[0])*t
        dy += abs(b[1]-a[1])*t
        if first:
            return first[1], cc.along(a,cc.sub(b,a),t), (dx,dy)
    return None


def direct_comb_leads(pin, tip, duct, station, bank, lane, z, radius):
    inner = duct.point(station, lane, z)
    for reach in (radius+5., 2*radius+5.):
        outer = duct.point(station, bank*(12.5+reach), z)
        forward = (tip[duct.side]-outer[duct.side])*bank
        if forward >= 0 and abs(tip[duct.axis]-station) <= .55*forward+1e-8:
            yield cc.clean([pin, tip, outer, inner])


def polish_comb_leads(w, path, segments, ducts, boxes, occupancy, clearance, directions):
    """Refit one terminal at a time against the entire committed cabinet."""
    original = path
    radius, r = w['fillet_radius'], w['diameter']/2

    def refits(lead, d, crossing, bank, stations, side):
        # Locate the actual straight segment passing through the wall, even
        # when the old path crosses both combs with no longitudinal trunk.
        for i, (a, b) in enumerate(zip(lead, lead[1:])):
            if (abs(b[d.side]-a[d.side]) > 1e-8 and a[d.axis] == b[d.axis]
                    and abs(a[d.axis]-crossing[d.axis]) < 1e-7
                    and abs(a[2]-crossing[2]) < 1e-7 and a[2] == b[2]
                    and min(a[d.side], b[d.side]) <= crossing[d.side] <= max(a[d.side], b[d.side])):
                break
        else:
            return
        pin = lead[0]
        tip = cc.along(pin, directions[side], 1.)
        if abs(b[d.side]-d.center) <= 8:
            anchors = [b]
        else:
            # Both original ends are outside. Insert an interior bend on the
            # old line, leaving the entire opposite terminal lead in place.
            anchors = [d.point(crossing[d.axis], lane, crossing[2]) for lane in (0., -3.5, 3.5)]
        for anchor in anchors:
            tail = lead[i+2:] if anchor is b else lead[i+1:]
            lane, level = anchor[d.side]-d.center, anchor[2]
            for station in stations:
                if (pin[d.side]-d.center)*bank > 0:
                    for start in direct_comb_leads(pin, tip, d, station, bank, lane, level, radius):
                        yield start + [anchor] + tail
                # Keep an already valid over-lid drop or return in its plane.
                # Shift its entry station without translating the terminal stem.
                if i >= 2 and abs(a[d.axis]-crossing[d.axis]) < 1e-7 and a[2] == level:
                    outer = list(a)
                    outer[d.axis] = station
                    yield [*lead[:i], tuple(outer), d.point(station,lane,level), anchor, *tail]

    for reverse, side in ((False, 'start'), (True, 'end')):
        hit = first_entry(segments, ducts, reverse)
        if not hit:
            continue
        d, point, travel = hit
        pin = w[side]
        bank = 1 if point[d.side] > d.center else -1
        if not faces_bank(pin, directions[side], d) or abs(bank*(point[d.side]-d.center)-12.5) > 1e-7:
            continue
        stations = d.entry_stations(pin[d.axis], r, bank)
        if not stations or travel[d.axis] <= abs(stations[0]-pin[d.axis])+1e-7:
            continue
        lead = path[::-1] if reverse else path
        # Evaluate both sides of the nearest opening and nearby alternatives.
        limit = min(travel[d.axis]-1e-7, abs(stations[0]-pin[d.axis])+d.pitch)
        closer = [u for u in stations if abs(u-pin[d.axis]) <= limit]
        for candidate in refits(lead, d, point, bank, closer, side):
            pts = cc.clean(candidate[::-1] if reverse else candidate)
            try:
                seg = list(cc.pieces(pts, radius))
            except ValueError:
                continue
            new = first_entry(seg, ducts, reverse)
            if (not new or new[0] is not d or new[2][d.axis] >= travel[d.axis]-1e-7
                    or abs(bank*(new[1][d.side]-d.center)-12.5) > 1e-7
                    or new[2][d.side]-abs(new[1][d.side]-pin[d.side]) >
                       travel[d.side]-abs(point[d.side]-pin[d.side])+1e-7):
                continue
            _, wall, obs = cc.geometry(pts, w, ducts, boxes, radius, routing=True, segments=seg)
            if not wall and not obs and not occupancy.hits(seg, r, clearance, first=True, ignore=w['wire_number']):
                path, segments = pts, seg
                break
    return (path, segments) if path is not original else None


def route_one(w, chain, ducts, boxes, occupancy, profile, index, hints=None):
    hints = hints or {}
    radius = w['fillet_radius']
    r = w['diameter']/2
    clearance = profile.get('clearance_mm', .2)
    layers = [h+chain[0].shift for h in w.get('layers', profile.get('layers', (26, 30.5, 35, 39.5)))]
    default_lanes = (0, -3.5, 3.5, -5.0, -6.5, 6) if 2*r + clearance > 3.1 else (0, -3.5, 3.5, -6, 6)
    lanes = tuple(profile.get('lanes', default_lanes))
    if not layers or not lanes or any(abs(lane)>8 for lane in lanes):
        raise ValueError('An inner-channel lane and routing layer are required')
    pack_by_layer = bool(profile.get('pack_by_layer', profile.get('cut_junctions', False)))
    if not pack_by_layer:
        layers = layers[index%len(layers):]+layers[:index%len(layers)]
    else:
        # Order lanes from the FAR wall of chain[0] toward the entry side so early wires
        # never form a barrier across the entry wall for subsequent wires on the same Z-layer!
        d0 = chain[0]
        entry_sign = 1 if w['start'][d0.side] >= d0.center else -1
        lanes = tuple(sorted(lanes, key=lambda l: entry_sign * l))
    seen_edges = {}
    @lru_cache(maxsize=8192)
    def occupied(chord):
        return bool(occupancy.hits((chord,), r, clearance, first=True, ignore=w['wire_number']))

    def valid(points):
        return checked(tuple(cc.clean(points)))

    @lru_cache(maxsize=1024)
    def checked(pts):
        try:
            seg = list(cc.pieces(pts, radius))
            if any(map(occupied, seg)):
                return None
            _, wall, obs = cc.geometry(pts, w, ducts, boxes, radius, routing=True, segments=seg)
            if wall or obs:
                return None
            return list(pts), seg
        except ValueError:
            return None

    def endpoint(side, lane, z, local=False, no_hump=False, direct=False):
        key = side, lane, z, local, no_hump, direct
        if key not in seen_edges:
            d = chain[0 if side == 'start' else -1]
            device = w.get('from_device' if side == 'start' else 'to_device')
            p = w[side]
            bank = 1 if p[d.side] > d.center else -1
            if direct and side in targets:
                _,_,tip,station = targets[side]
                opts = [(sum(dist(a,b) for a,b in zip(points,points[1:])), points, 'side')
                        for points in direct_comb_leads(p, tip, d, station, bank, lane, z, radius)]
            else:
                target = hints.get((d.name, device, bank>0, p[d.axis]))
                opts = approaches(p, device, w.get(side+'_direction'), d, lane, z,
                                  radius, ducts, boxes, r, target, local, no_hump, project_openings=False)
            seen_edges[key] = opts, {}
        return seen_edges[key]

    def near_open_mouth(point, duct):
        u = point[duct.axis]
        mouth = duct.start if u < duct.start else duct.end
        if ((u < duct.start or u > duct.end) and abs(u-mouth) <= 50
                and abs(point[duct.side]-duct.center) <= 40 and not capped(duct, mouth, ducts)):
            return mouth
        return None

    mouth_start = near_open_mouth(w['start'], chain[0])
    mouth_end = near_open_mouth(w['end'], chain[-1])

    @lru_cache(None)
    def blocked_run(a, b):
        # Aligned tracks share this straight tangent regardless of how their
        # side combs are approached. Only check the portion beyond both fillets.
        length = dist(a, b)
        if length <= 2*radius:
            return False
        delta = cc.sub(b, a)
        start = cc.along(a, delta, radius/length)
        end = cc.along(b, delta, -radius/length)
        return bool(occupancy.hits([(cc.bounds(start, end), start, end, 0.)],
                                   r, clearance, True, w['wire_number']))

    def search(lane, heights, prefer_mouth=False, local=False, end_lane=None, no_hump=False, direct=False):
        cut_mode = bool(profile.get('cut_junctions', False))
        groups = []
        for i, (a, b) in enumerate(zip(chain, chain[1:])):
            def _inter_lanes(idx):
                if lane == 0:
                    return [0]
                d_cur, d_nxt = chain[idx], chain[idx + 1]
                if d_cur.axis != d_nxt.axis:
                    nxt_side = 1 if (d_nxt.start + d_nxt.end) * 0.5 > d_cur.center else -1
                    d_prev = chain[idx - 1]
                    prev_side = (1 if (d_prev.start + d_prev.end) * 0.5 > d_cur.center else -1) if d_prev.axis != d_cur.axis else -nxt_side
                    # Edge U-turn (both doors end at the same side of d_cur, e.g. V-RIGHT/V-LEFT):
                    # enforce far-wall nesting so A* never shortcuts early wires onto the door wall!
                    edge_uturn = (prev_side == nxt_side
                                  and (abs(d_prev.start - d_cur.center) <= 13.5 or abs(d_prev.end - d_cur.center) <= 13.5)
                                  and (abs(d_nxt.start - d_cur.center) <= 13.5 or abs(d_nxt.end - d_cur.center) <= 13.5))
                    if edge_uturn:
                        d0 = chain[0]
                        entry_sign = 1 if w['start'][d0.side] >= d0.center else -1
                        return [(-nxt_side if entry_sign * lane < 0 else nxt_side) * abs(lane)]
                    return [nxt_side * abs(lane), -nxt_side * abs(lane)]
                return [lane, -lane]
            a_ls = [lane] if i == 0 else _inter_lanes(i)
            b_ls = ([end_lane] if end_lane is not None else [lane]) if i == len(chain) - 2 else _inter_lanes(i + 1)
            opts = joins(a, b, lane, a_ls if cut_mode else None, b_ls if cut_mode else None)
            if not opts:
                return
            groups.append([(*xy, heights[i]) for xy in opts])
        first_lane = groups[0][0][chain[0].side]-chain[0].center if groups else lane
        last_lane = end_lane if end_lane is not None else (groups[-1][0][chain[-1].side]-chain[-1].center if groups else lane)
        start, tested_a = endpoint('start', first_lane, heights[0], local, no_hump, direct)
        end, tested_b = endpoint('end', last_lane, heights[-1], local, no_hump, direct)
        def shortlist(options, mouth, d):
            for i, (cost, pts, kind) in enumerate(options):
                if prefer_mouth and mouth is not None and (kind != 'mouth' or pts[-1][d.axis] != mouth):
                    continue
                if local and kind == 'mouth' and mouth is None:
                    continue
                yield i, cost, pts

        starts = list(shortlist(start, mouth_start, chain[0]))
        ends = list(shortlist(end, mouth_end, chain[-1]))
        if not starts or not ends:
            return
        # A* over visibility-compressed runs. Relaxing obstacles gives a tight
        # lower bound through the remaining junctions to the destination pin.
        queue = []
        serial = count()
        exit_costs = {}
        for _, cost, pts in ends:
            exit_costs.setdefault(pts[-1], cost)

        @lru_cache(None)
        def remaining(stage, tail):
            if stage == len(groups):
                return min((dist(tail, pt)+cost for pt, cost in exit_costs.items()),
                           default=float('inf'))
            return min(dist(tail, pt)+remaining(stage+1, pt) for pt in groups[stage])

        def push(g, heuristic, start_id, chosen, exit_id=None):
            heappush(queue, (g+heuristic, next(serial), g, start_id, chosen, exit_id))

        for i, cost, pts in starts:
            pt = pts[-1]
            push(cost+proximity(pt), remaining(0, pt), i, ())
        while queue:
            _, _, cost, i, chosen, j = heappop(queue)
            if i not in tested_a:
                tested_a[i] = checked(tuple(start[i][1])) is not None
            if not tested_a[i]:
                continue
            tail = chosen[-1] if chosen else start[i][1][-1]
            stage = len(chosen)
            if j is not None:
                if j not in tested_b:
                    tested_b[j] = checked(tuple(end[j][1])) is not None
                if not tested_b[j]:
                    continue
                epts = end[j][1]
                path = list(start[i][1])
                try:
                    for d, nxt in zip(chain, (*chosen, epts[-1])):
                        path.extend(bridge(path[-1], nxt, d, max(2*radius+2, 12.5+radius+1)))
                        path.append(nxt)
                except ValueError:
                    continue
                path.extend(reversed(epts[:-1]))
                out = valid(path)
                if out:
                    return cost, out
            elif stage < len(groups):
                d_cur = chain[stage]
                for pt in groups[stage]:
                    if (tail[d_cur.side] == pt[d_cur.side] and tail[2] == pt[2]
                            and blocked_run(tail, pt)):
                        continue
                    g = cost+dist(tail, pt)+2+abs(pt[2]-tail[2])+proximity(pt)
                    push(g, remaining(stage+1, pt), i, chosen+(pt,))
            else:
                for j, lead_cost, pts in ends:
                    pt = pts[-1]
                    d = chain[-1]
                    if (tail[d.side] == pt[d.side] and tail[2] == pt[2]
                            and blocked_run(tail, pt)):
                        if len(chain) > 1 or (start[i][2] != 'channel' and end[j][2] != 'channel'):
                            continue
                    # Penalize U-turns or overshoots (>12 mm past stem/pin) inside a single duct.
                    end_pts = pts[1] if len(pts) > 1 else w['end']
                    start_pts = start[i][1][1] if len(start[i][1]) > 1 else w['start']
                    span = end_pts[d.axis] - start_pts[d.axis]
                    overshoot = 0.
                    if len(chain) == 1 and abs(span) > 20.:
                        sign_span = 1 if span > 0 else -1
                        if span * (pt[d.axis] - tail[d.axis]) < -1e-6:
                            overshoot += 250.
                        if (pt[d.axis] - end_pts[d.axis]) * sign_span > 12.:
                            overshoot += 200.
                        if (start_pts[d.axis] - tail[d.axis]) * sign_span > 12.:
                            overshoot += 200.
                    elif len(chain) > 1 and abs(end_pts[d.axis] - tail[d.axis]) > 25.:
                        target = hints.get((d.name, w.get('to_device'), w['end'][d.side] > d.center, w['end'][d.axis]))
                        sign_entry = 1 if end_pts[d.axis] > tail[d.axis] else -1
                        if target is None and (pt[d.axis] - end_pts[d.axis]) * sign_entry > 4.:
                            if local:
                                continue
                            overshoot += 450.
                    g = cost+lead_cost+dist(tail, pt)+abs(pt[2]-tail[2])+proximity(pt)+overshoot
                    push(g, 0, i, chosen, j)

    def join_tracks(configurations, prefer_mouth, direct=False):
        # In a crowded single duct the two combs may have different free
        # tracks. Rank valid terminal leads before trying their interior join.
        d = chain[0]
        edges = []
        for side, mouth in (('start', mouth_start), ('end', mouth_end)):
            choices = []
            for lane, z in configurations:
                opts, tested = endpoint(side, lane, z, direct=direct)
                for i, (cost, pts, kind) in enumerate(opts):
                    if prefer_mouth and mouth is not None and (kind != 'mouth' or pts[-1][d.axis] != mouth):
                        continue
                    if i not in tested:
                        tested[i] = valid(pts) is not None
                    if tested[i]:
                        choices.append((cost, pts))
                        break
            if not choices:
                return
            edges.append(choices)
        pairs = sorted(product(*edges), key=lambda ab:
                       ab[0][0]+ab[1][0]+dist(ab[0][1][-1], ab[1][1][-1]))
        for (_, start), (_, end) in pairs:
            a, b = start[-1], end[-1]
            span = b[d.axis]-a[d.axis]
            step = 2*radius+4
            pivots = [[]]
            if abs(span) > step:
                delta = step if span > 0 else -step
                pivots += [[d.point(a[d.axis]+delta, b[d.side]-d.center, b[2])],
                           [d.point(b[d.axis]-delta, a[d.side]-d.center, a[2])]]
            for mid in pivots:
                out = valid([*start, *mid, *reversed(end)])
                if out:
                    return out

    @lru_cache(None)
    def proximity(pt):
        # A soft cost for a portal within an extra millimetre of an existing
        # capsule. Actual filleted-wire clearance is a separate hard constraint.
        chord = (cc.bounds(pt, pt), pt, pt, 0.)
        return 3. if occupancy.hits([chord], r, clearance+1., True, w['wire_number']) else 0.

    configurations = sorted(product(lanes, layers),
                            key=lambda q: lanes.index(q[0])+layers.index(q[1]))
    # The theoretical minimum uses the full width of a physical opening.
    # Another wire using the same opening only occupies its swept volume.
    targets = {}
    for side, duct in (('start',chain[0]),('end',chain[-1])):
        p = w[side]
        device = w.get('from_device' if side=='start' else 'to_device')
        box = terminal_box(p,device,boxes,r)
        tip = terminal_stem(p,device,box,w.get(side+'_direction'),radius,r,boxes,ducts)
        if faces_bank(p,cc.sub(tip,p),duct):
            stations = duct.entry_stations(p[duct.axis],r,1 if p[duct.side]>duct.center else -1)
            if stations:
                targets[side] = duct, abs(stations[0]-p[duct.axis]), tip, stations[0]

    def entry_cost(result):
        losses = []
        for side,(duct,minimum,_,_) in targets.items():
            hit = first_entry(result[1], [duct], reverse=side=='end')
            if not hit:
                losses.append(float('inf'))
                continue
            _, q, travel = hit
            pin = w[side]
            # Crossing the nominal station earlier in the polyline (e.g. at
            # the pin itself) says nothing about where the finished wire enters.
            lateral = travel[duct.axis]
            backtrack = max(0.,travel[duct.side]-abs(q[duct.side]-pin[duct.side]))
            near_bank = (q[duct.side]-duct.center)*(pin[duct.side]-duct.center) >= 0
            # For an over-lid route the return to the far bank is inherent.
            # Compare the lateral detour between available entry stations.
            losses.append(round(max(0., lateral-minimum) + (backtrack if near_bank else 0.), 6))
        return (max(losses, default=0.), sum(losses))

    def has_direct_run(side):
        duct, offset, tip, _ = targets[side]
        run = abs(tip[duct.side]-duct.center)-12.5-radius-5.
        return run >= 0 and offset <= .55*run+1e-8

    if len(targets) == 2 and all(has_direct_run(side) for side in targets):
        # Try nearest apertures across depth tracks before looking outward.
        # A wire close to a given depth gets first use of that track. Distinct
        # pins with the same face projection can thus use one physical comb.
        direct_configs = sorted(configurations, key=lambda pair:
            sum(abs(pair[1]-w[side][2]) for side in targets))
        for lane,z in direct_configs:
            found = search(lane,[z]*(len(chain)+1),prefer_mouth=True,local=True,direct=True)
            if found and entry_cost(found[1])[0] == 0.:
                return found[1]
        if len(chain)==1 and len(targets)==2:
            result = join_tracks(direct_configs,False,direct=True)
            if result and entry_cost(result)[0] == 0.:
                return result

    if profile.get('single_track_search'):
        # The harness packer enumerates these independently so it can try
        # another depth before sacrificing a facing aperture.
        for lane, z in configurations:
            for local in (True, False):
                found = search(lane, [z]*(len(chain)+1), local=local)
                if found:
                    return found[1]
        return None

    def distant_return(result):
        for side, (duct, _, _, _) in targets.items():
            hit = first_entry(result[1], [duct], reverse=side == 'end')
            if not hit:
                continue
            _, point, travel = hit
            opposite = (point[duct.side]-duct.center)*(w[side][duct.side]-duct.center) < 0
            if opposite and travel[duct.axis] > duct.pitch:
                return True
        return False

    def find_fast(allow_hump):
        half_pitch = max((duct.pitch/2 for duct, _, _, _ in targets.values()), default=0.)
        tracks = (list(product(layers, lanes)) if pack_by_layer
                  else [(z, lane) for lane in lanes for z in layers])
        for local, prefer_mouth in ((True, True), (False, True), (False, False)):
            if not local and prefer_mouth and mouth_start is None and mouth_end is None:
                continue
            best = None
            for z, lane in tracks:
                found = search(lane, [z]*(len(chain)+1), prefer_mouth, local, no_hump=not allow_hump)
                if found:
                    cost, result = found
                    if local:
                        return result
                    score = (*entry_cost(result), cost)
                    if best is None or score < best[0]:
                        best = score, result
                    if score[0] <= half_pitch:
                        return best[1]
                # A lead returning over the lid may be feasible in this lane
                # only at a remote opening. Try further lanes before accepting it.
                if (best and not pack_by_layer and z == layers[-1]
                        and not distant_return(best[1])):
                    break
            if best:
                return best[1]
            if not local and len(chain) == 1:
                joined = join_tracks(configurations, prefer_mouth)
                if joined:
                    return joined
        return None

    if len(chain) > 1:
        ans = find_fast(False)
        if ans:
            return ans
        for z, h in product(layers, layers):
            if z != h:
                for end_lane in (None, *lanes[1:]):
                    found = search(lanes[0], [z]*len(chain)+[h], end_lane=end_lane, no_hump=True)
                    if found:
                        return found[1]
    ans = find_fast(True)
    if ans:
        return ans
    fb_lanes = lanes[:3] if profile.get('cut_junctions', False) else lanes
    fb_ends = (None, *lanes[1:]) if profile.get('cut_junctions', False) else (None, *lanes[1:3])
    for lane, z, h in product(fb_lanes, layers, layers):
        if z != h:
            for heights in ([z]+[h]*len(chain), [z]*len(chain)+[h]):
                for end_lane in fb_ends:
                    found = search(lane, heights, end_lane=end_lane)
                    if found:
                        return found[1]
    trunk_ref = profile.get('trunk_layers')
    if trunk_ref is None and profile.get('use_lower_trunk', False):
        # Lower interior cavity below comb skirt (ref-Z in [16.4..23.5]) safe for interior runs.
        min_z = 14.6 + r + clearance + 0.2
        step_z = max(2*r + clearance + 0.3, 3.0)
        z_cur = min(w.get('layers', profile.get('layers', (26, 30.5, 35, 39.5)))) - step_z
        trunk_ref = []
        while z_cur >= min_z:
            trunk_ref.append(round(z_cur, 2))
            z_cur -= step_z
    trunk_layers = [h + chain[0].shift for h in (trunk_ref or ())]
    return grid_search(chain, lanes, sorted(layers), endpoint, valid, proximity, w['end'],
                       cut_mode=bool(profile.get('cut_junctions', False)),
                       trunk_layers=trunk_layers,
                       max_expansions=int(profile.get('grid_expansions', 4000)))


def fill_ratios(ducts, routed):
    result = {}
    for d in ducts:
        events = []
        for segments, diameter in routed:
            # Count each physical pass through a section. Consecutive chords
            # on one pass count once, even when an arc ends at that station.
            passes = []
            previous = None
            direction = 0
            for box, a, b, _ in segments:
                inside = cc.clip(a, b, d.box) if cc.nearby(box, d.box, 0) else None
                if inside is None:
                    previous = None
                    continue
                delta = b[d.axis]-a[d.axis]
                u, v = (a[d.axis]+delta*t for t in inside)
                step = 1 if v > u+1e-8 else -1 if u > v+1e-8 else 0
                if previous is None or abs(previous-u) > 1e-7 or (step and step == -direction):
                    passes.append([u, v])
                    direction = step
                else:
                    passes[-1][1] = v
                    direction = step or direction
                previous = v if inside[1] == 1. else None
            area = pi*(diameter/2)**2
            for u, v in passes:
                events.extend(((min(u, v), -area), (max(u, v), area)))
        total = peak = 0.
        for _, delta in sorted(events):
            total -= delta
            peak = max(peak, total)
        result[d.name] = peak/(16*26)
    return result


def autoroute(ducts, wires, obstacles=(), profile=None, plate_z=12.6, fillet_radius=8.0):
    """Return routes keyed by wire_number, true filleted lengths_mm, per-duct
    peak fill_ratios (0..1 for up to 100% fill), terminal_entries, and elapsed_s.
    Each terminal entry reports the first rounded centreline crossing or None.
    Facing comb entries include cumulative lateral travel, the minimum to the
    closest usable tooth, and extra normal travel due to reversals, all in mm.
    comb_repack_retries caps local reorder attempts (default 3, 0 disables).
    comb_repack_tight_returns also considers terminals without room for a direct lead. Exhausted
    searches raise ValueError with the wire number. Profile may override
    clearance_mm, fillet_radius, plate_z, lanes, and layers (Z at plate_z=12.6).
    """
    started = perf_counter()
    profile = dict(profile or {})
    ds = [cc.Duct(d, profile.get('plate_z', plate_z)) for d in ducts]
    if profile.get('cut_junctions', False):
        cc.apply_junction_cutouts(ds)
    by_name = {d.name: d for d in ds}
    links = connections(ds)
    if len(by_name) != len(ds):
        raise ValueError('Duplicate duct name')
    cc.finite_positive(profile.get('clearance_mm', .2), True)
    boxes = cc.obstacle_boxes(obstacles)
    occupancy = cc.Occupancy()
    paths, lengths = {}, {}
    # Long constrained itineraries reserve their scarce junctions first.
    def priority(w):
        itinerary = w.get('duct_path') or next(itineraries(w, ds, links, None, boxes), ())
        # Dress the local drops before a run that spans both ends of one duct.
        through = False
        mouth_end_drop = False
        if len(itinerary) == 1:
            d = by_name[itinerary[0]]
            low, high = sorted(p[d.axis] for p in (w['start'], w['end']))
            through = ((low < d.start or high > d.end)
                       and low <= d.start+25 and high >= d.end-25)
            # Route mouth-adjacent drops whose inner pin is side-exiting or within 20 mm of an open mouth first.
            mouth_end_drop = ((high > d.end and low >= d.end-20 and not capped(d, d.end, ds))
                              or (low < d.start and high <= d.start+20 and not capped(d, d.start, ds)))
        return -len(itinerary), through, not mouth_end_drop, w['wire_number']
    records = []
    for supplied in wires:
        w = dict(supplied)
        if isinstance(w.get('allowed_ducts'), str):
            w['allowed_ducts'] = w['allowed_ducts'].split('+')
        if set(w.get('allowed_ducts') or ()) - by_name.keys():
            raise ValueError(f"Unknown allowed duct for {w['wire_number']}")
        w['start'], w['end'] = tuple(w['start']), tuple(w['end'])
        cc.finite_positive(w['diameter'])
        w.setdefault('fillet_radius', profile.get('fillet_radius', fillet_radius))
        cc.finite_positive(w['fillet_radius'], True)
        records.append(w)
    ordered = sorted(records, key=priority)
    reservations = defaultdict(set)
    stems = []
    directions = defaultdict(dict)
    for w in ordered:
        for side, dev in (('start', 'from_device'), ('end', 'to_device')):
            p = w[side]
            r = w['diameter']/2
            box = terminal_box(p, w.get(dev), boxes, r)
            q = terminal_stem(p, w.get(dev), box, w.get(side+'_direction'),
                              w['fillet_radius'], r, boxes, ds)
            directions[w['wire_number']][side] = cc.sub(q, p)
            stems.append((p, q, w.get(dev), w.get('duct_path') or w.get('allowed_ducts'), w['fillet_radius']))
            segment_box = cc.bounds(p, q)
            reservations[w['wire_number']].update(occupancy.keys(segment_box, w['diameter']/2))
            occupancy.add(w['wire_number'], [(segment_box, p, q, 0)], w['diameter']/2)
    hints = facing_slots(stems, ds)
    # On the same wiring face, commit the pin closest to its preferred opening
    # first. Keep the order of independent nets and multi-duct trunks.
    bundles = defaultdict(list)
    for i, w in enumerate(ordered):
        p = w['end']
        for d in ds:
            key = d.name, w.get('to_device'), p[d.side] > d.center
            target = hints.get((*key, p[d.axis]))
            if target is not None:
                bundles[priority(w)[0], key].append((i, abs(p[d.axis]-target)))
                break
    for bundle in bundles.values():
        if len({ordered[i].get('from_device') for i, _ in bundle}) == 1:
            continue
        ranked = [ordered[i] for i, _ in sorted(bundle, key=lambda item: item[1])]
        for (i, _), w in zip(bundle, ranked):
            ordered[i] = w
    committed = {}
    used_by_name = {}
    def wire_itineraries(w_rec):
        seen_it = set()
        for it in itineraries(w_rec, ds, links, directions[w_rec['wire_number']], boxes):
            t = tuple(it)
            if t not in seen_it:
                seen_it.add(t)
                yield list(it)
        for alt in w_rec.get('alt_duct_paths') or ():
            t = tuple(alt)
            if t not in seen_it:
                seen_it.add(t)
                yield list(alt)

    def try_route(w_rec, idx, space=occupancy):
        for itinerary in wire_itineraries(w_rec):
            found = route_one(w_rec, [by_name[n] for n in itinerary], ds, boxes, space, profile, idx, hints)
            if found:
                return found
        return None

    def commit_wire(w_rec, found):
        wname = w_rec['wire_number']
        path, segments = found
        paths[wname] = path
        if wname in reservations:
            occupancy.release(wname, reservations.pop(wname))
        keys = set()
        for box, _, _, sagitta in segments:
            keys.update(occupancy.keys(box, w_rec['diameter']/2+sagitta))
        occupancy.add(wname, segments, w_rec['diameter']/2)
        committed[wname] = (w_rec, path, segments, keys)
        used_by_name[wname] = (segments, w_rec['diameter'])
        lengths[wname] = cc.filleted_length(path, w_rec['fillet_radius'])

    def uncommit_wire(wname):
        w_rec, path, segments, keys = committed.pop(wname)
        occupancy.release(wname, keys)
        paths.pop(wname, None)
        used_by_name.pop(wname, None)
        lengths.pop(wname, None)
        return w_rec, path, segments

    clearance = profile.get('clearance_mm', .2)
    ripup_limit = int(profile.get('ripup_retries', 2))
    for i, w in enumerate(ordered):
        name = w['wire_number']
        if name in paths:
            raise ValueError(f'Duplicate wire {name}')
        found = try_route(w, i)
        if not found and ripup_limit > 0:
            # Find blocking committed wires against an empty-occupancy solo route and rip-up-and-reroute.
            empty_occ = cc.Occupancy()
            solo = None
            for itinerary in wire_itineraries(w):
                solo = route_one(w, [by_name[n] for n in itinerary], ds, boxes, empty_occ, profile, i, hints)
                if solo:
                    break
            if solo:
                hits = occupancy.hits(solo[1], w['diameter']/2, clearance, first=False, ignore=name)
                blockers = []
                for h in hits:
                    other = h['other']
                    if other in committed and other not in blockers:
                        blockers.append(other)
                if blockers and len(blockers) <= 6:
                    ripped = [uncommit_wire(b) for b in blockers]
                    found_w = try_route(w, i)
                    if found_w:
                        commit_wire(w, found_w)
                        rerouted_all = True
                        new_commits = []
                        for r_idx, (bw, _, _) in enumerate(ripped):
                            bf = try_route(bw, i + r_idx + 1)
                            if bf:
                                commit_wire(bw, bf)
                                new_commits.append(bw['wire_number'])
                            else:
                                rerouted_all = False
                                break
                        if rerouted_all:
                            continue
                        # Roll back failed rip-up attempt cleanly.
                        for nc in new_commits:
                            uncommit_wire(nc)
                        uncommit_wire(name)
                    for bw, bpath, bsegs in ripped:
                        commit_wire(bw, (bpath, bsegs))
        if not found:
            raise ValueError(f'No collision-free grid route for {name}')
        commit_wire(w, found)
    def measure_end(w, segments, side):
        hit = first_entry(segments, ds, reverse=side == 'end')
        if not hit:
            return None
        d, point, travel = hit
        station, normal = point[d.axis], point[d.side]
        bank = 1 if normal > d.center else -1
        if abs(abs(normal - d.center) - 12.5) < 1e-7:
            kind = 'side'
        elif min(abs(station - d.start), abs(station - d.end)) < 1e-7:
            kind = 'mouth'
        elif dist(w[side], point) < 1e-7:
            kind = 'inside'
        else:
            kind = 'surface'
        entry = dict(duct=d.name, kind=kind, point=point, station_mm=station,
                     planar_travel_mm=travel)
        pin = w[side]
        direction = directions[w['wire_number']][side]
        if kind != 'side' or not faces_bank(pin, direction, d):
            return entry
        facing = (pin[d.side]-d.center)*bank > 0
        entry.update(bank=bank, entered_facing_bank=facing, lateral_mm=travel[d.axis],
                     backtrack_mm=max(0., travel[d.side]-abs(normal-pin[d.side])))
        if not facing:
            return entry
        stations = d.entry_stations(pin[d.axis], w['diameter'] / 2, bank)
        if not stations:
            return entry
        minimum = abs(stations[0] - pin[d.axis])
        tied = []
        for u in stations:
            if abs(u - pin[d.axis]) > minimum + 1e-7:
                break
            tied.append(u)
        # A pin halfway between teeth can use either with equal lateral travel.
        nearest = min(tied, key=lambda u: abs(station - u))
        apertures = tuple(span for span in d.openings[bank]
                          if any(span[0] <= u <= span[1] for u in tied))
        aperture = next(span for span in apertures if span[0] <= nearest <= span[1])
        entry.update(nearest_station_mm=nearest, nearest_opening_mm=aperture,
                     nearest_openings_mm=apertures, minimum_lateral_mm=minimum)
        return entry

    def measure(w, segments):
        return {side: measure_end(w, segments, side) for side in ('start', 'end')}

    solved_order = tuple(paths)
    for w in ordered:
        name = w['wire_number']
        _, path, segments, _ = committed[name]
        polished = polish_comb_leads(w, path, segments, ds, boxes, occupancy, clearance, directions[name])
        if polished:
            uncommit_wire(name)
            commit_wire(w, polished)
    entries = {name: measure(w, seg) for name, (w, _, seg, _) in committed.items()}

    def opening_keys(entry):
        if not entry or 'nearest_openings_mm' not in entry:
            return ()
        return tuple((entry['duct'], entry['bank'], span) for span in entry['nearest_openings_mm'])

    def crosses_other_tooth(entry):
        keys = opening_keys(entry)
        return bool(keys) and not any(lo - 1e-7 <= entry['station_mm'] <= hi + 1e-7
                                      for _, _, (lo, hi) in keys)

    def room_for_direct_lead(name, side, entry):
        if profile.get('comb_repack_tight_returns', False):
            return True
        w = committed[name][0]
        d = by_name[entry['duct']]
        p = w[side]
        # directions stores the actual displacement to the surveyed stem tip.
        tip = cc.along(p, directions[name][side], 1.)
        return next(direct_comb_leads(p, tip, d, entry['nearest_station_mm'], entry['bank'],
                                      0., entry['point'][2], w['fillet_radius']), None) is not None

    def lateral_cost(all_entries):
        measured = [e for ends in all_entries.values() for e in ends.values()
                    if e and 'lateral_mm' in e]
        lateral = [e['lateral_mm'] for e in measured]
        return tuple(round(value, 6) for value in (max(lateral, default=0.), sum(lateral),
                                                    sum(e['backtrack_mm'] for e in measured)))

    shared = defaultdict(set)
    for name, ends in entries.items():
        for entry in ends.values():
            for key in opening_keys(entry):
                shared[key].add(name)
    contested = [(entry['lateral_mm'] - entry['minimum_lateral_mm'], name, side)
                 for name, ends in entries.items() for side, entry in ends.items()
                 if crosses_other_tooth(entry) and any(len(shared[k]) > 1 for k in opening_keys(entry))
                 and room_for_direct_lead(name, side, entry)]
    positions = {w['wire_number']: i for i, w in enumerate(ordered)}
    retries = max(0, int(profile.get('comb_repack_retries', 3)))
    for _, name, side in sorted(contested, key=lambda item: -item[0]):
        if retries == 0:
            break
        entry = entries[name][side]
        if not crosses_other_tooth(entry):
            continue
        retries -= 1
        w = committed[name][0]
        solo = try_route(w, positions[name], cc.Occupancy())
        if not solo:
            continue
        solo_end = measure_end(w, solo[1], side)
        if opening_keys(solo_end) != opening_keys(entry) or crosses_other_tooth(solo_end):
            continue
        # Rip only full insulation sweeps intersecting this verified direct route.
        hits = occupancy.hits(solo[1], w['diameter'] / 2, clearance, ignore=name)
        blockers = sorted({h['other'] for h in hits}, key=positions.__getitem__)
        if not 1 <= len(blockers) <= 3:
            continue
        previous = [uncommit_wire(n) for n in [name, *blockers]]
        accepted = False
        try:
            commit_wire(w, solo)
            for other, _, _ in previous[1:]:
                alternative = try_route(other, positions[other['wire_number']])
                if not alternative:
                    break
                commit_wire(other, alternative)
            else:
                proposal = entries.copy()
                for old, _, _ in previous:
                    n = old['wire_number']
                    proposal[n] = measure(old, committed[n][2])
                # Do not improve a score by losing a previously facing bank.
                keep_banks = all(not opening_keys(e) or opening_keys(proposal[n][s]) == opening_keys(e)
                                 for n in [name, *blockers] for s, e in entries[n].items())
                if keep_banks:
                    old_cost, new_cost = lateral_cost(entries), lateral_cost(proposal)
                    if (new_cost[:2] < old_cost[:2] and new_cost[1] <= old_cost[1]
                            or new_cost[:2] == old_cost[:2] and new_cost[2] < old_cost[2]):
                        entries = proposal
                        accepted = True
        finally:
            if not accepted:
                for old, old_path, old_segments in previous:
                    n = old['wire_number']
                    if n in committed:
                        uncommit_wire(n)
                    commit_wire(old, (old_path, old_segments))

    return dict(routes={n: paths[n] for n in solved_order}, lengths_mm={n: lengths[n] for n in solved_order},
                terminal_entries=entries, fill_ratios=fill_ratios(ds, [used_by_name[n] for n in solved_order]),
                elapsed_s=perf_counter()-started)
