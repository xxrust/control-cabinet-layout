"""Two-stage global duct-graph + 3D volumetric cross-section packing wire router.

Inspired by industrial ECAD 3D cabinet routing (SOLIDWORKS Electrical 3D / EPLAN Pro Panel)
combined with VLSI channel/track interval-graph coloring:
  Stage 1: Congestion-balanced global duct-graph itinerary assignment (minimizes length + peak fill).
  Stage 2: True 3D volumetric duct cross-section packing across BOTH:
             - Lower trunk cavity below the comb skirt (ref-Z in [16.4..23.2], Z=3.8..10.6 mm at plate=0)
             - Upper comb/junction band (ref-Z in [26.6..40.2], Z=14.0..27.6 mm at plate=0)
           Long multi-duct trunks automatically descend into the lower trunk cavity (just as panel
           builders lay trunk harnesses at the bottom of the wireway first), leaving the upper
           comb-slot band open for dense multi-pin fanouts and cut-junction crossings.
  Stage 3: Exact unmodified capsule_check.py validation + bounded rip-up-and-reroute.
"""
from __future__ import annotations

from collections import defaultdict
from itertools import product
from math import dist, pi
from time import perf_counter
import heapq

import autoroute as ar
import capsule_check as cc


def _all_simple_paths(start: str, end: str, links: dict[str, set[str]], max_hops: int = 4):
    """Yield simple paths between start and end ducts up to max_hops ducts."""
    if start == end:
        yield [start]
        return
    queue = [[start]]
    while queue:
        path = queue.pop(0)
        if len(path) >= max_hops:
            continue
        cur = path[-1]
        for nxt in sorted(links.get(cur, ())):
            if nxt in path:
                continue
            np = path + [nxt]
            if nxt == end:
                yield np
            else:
                queue.append(np)


def _path_manhattan_len(w, chain, by_name):
    if len(chain) == 1:
        return abs(w['start'][0] - w['end'][0]) + abs(w['start'][1] - w['end'][1])
    pts = [w['start']]
    for a_name, b_name in zip(chain, chain[1:]):
        a, b = by_name[a_name], by_name[b_name]
        if a.axis == 0 and b.axis == 1:
            pts.append((b.center, a.center, 0.0))
        elif a.axis == 1 and b.axis == 0:
            pts.append((a.center, b.center, 0.0))
    pts.append(w['end'])
    return sum(abs(p[0] - q[0]) + abs(p[1] - q[1]) for p, q in zip(pts, pts[1:]))


def _segment_u_span(d, p0, p1):
    u0, u1 = p0[d.axis], p1[d.axis]
    return (min(u0, u1), max(u0, u1))


def _interval_color_tracks(intervals: list[tuple[str, float, float, float]], tracks: list[tuple[float, float]]):
    """Assign each (wire_id, u_lo, u_hi, area) to a 3D (lane, z) track using left-edge coloring.
    Prefers tracks in the order provided (e.g. lower trunk layers first, outer lanes first).
    """
    # Sort by start coordinate u_lo, longest first for ties
    ordered = sorted(intervals, key=lambda it: (it[1], -(it[2] - it[1])))
    track_ends = [-1e9] * len(tracks)
    assigned: dict[str, tuple[float, float]] = {}
    for wid, u_lo, u_hi, _ in ordered:
        chosen = None
        for idx, end_u in enumerate(track_ends):
            if end_u + 10.0 <= u_lo:
                chosen = idx
                break
        if chosen is None:
            # Pick track with earliest end (least overlap) as hint
            chosen = min(range(len(track_ends)), key=lambda i: track_ends[i])
        track_ends[chosen] = max(track_ends[chosen], u_hi)
        assigned[wid] = tracks[chosen]
    return assigned


def _step_point(d, u, lane, z):
    return d.point(u, lane, z)


def _clamp_u(d, u, margin=14.0):
    return max(d.start + margin, min(d.end - margin, u))


def _duct_leg(d, p_in, p_out, trunk_lane, trunk_z, ramp_len=20.0,
              start_is_junc=False, end_is_junc=False):
    """Connect p_in -> p_out inside duct d, descending/shifting onto (trunk_lane, trunk_z)
    STRICTLY inside the duct body so the wire crosses any cut-junction wall plane dead-level
    at its comb/junction Z (never clipping the Z<11.4 lower wall skirt!).
    """
    u0, u1 = p_in[d.axis], p_out[d.axis]
    span = u1 - u0
    in_lane = p_in[d.side] - d.center
    out_lane = p_out[d.side] - d.center
    need_in = abs(in_lane - trunk_lane) > 0.05 or abs(p_in[2] - trunk_z) > 0.05
    need_out = abs(out_lane - trunk_lane) > 0.05 or abs(p_out[2] - trunk_z) > 0.05
    if not need_in and not need_out:
        return [p_in, p_out]
    sign = 1.0 if span > 0 else -1.0
    # Compute safe interior anchor points strictly inside [d.start+6, d.end-6] and clear of junction box!
    if start_is_junc:
        if u0 < d.start:
            u_a0 = d.start + 6.0
        elif u0 > d.end:
            u_a0 = d.end - 6.0
        else:
            u_a0 = u0 + sign * 16.0
    else:
        u_a0 = u0 + sign * 6.0
    if end_is_junc:
        if u1 > d.end:
            u_b0 = d.end - 6.0
        elif u1 < d.start:
            u_b0 = d.start + 6.0
        else:
            u_b0 = u1 - sign * 16.0
    else:
        u_b0 = u1 - sign * 6.0

    ua = u_a0 + sign * ramp_len
    ub = u_b0 - sign * ramp_len
    # Check if there is enough room for clean ramp-down -> cruise -> ramp-up inside d
    if sign * (ub - ua) < 6.0:
        # Too short for trunk descent: keep level if same Z & lane, else single interior step between u_a0 & u_b0
        if abs(in_lane - out_lane) < 0.05 and abs(p_in[2] - p_out[2]) < 0.05:
            return [p_in, p_out]
        if sign * (u_b0 - u_a0) >= 14.0:
            pts = [p_in]
            if start_is_junc and abs(u_a0 - u0) > 1.0:
                pts.append(d.point(u_a0, in_lane, p_in[2]))
            if end_is_junc and abs(u1 - u_b0) > 1.0:
                pts.append(d.point(u_b0, out_lane, p_out[2]))
            pts.append(p_out)
            return pts
        return [p_in, p_out]

    pts = [p_in]
    if need_in:
        if abs(u_a0 - u0) > 1.0:
            pts.append(d.point(u_a0, in_lane, p_in[2]))
        pts.append(d.point(ua, trunk_lane, trunk_z))
    if need_out:
        pts.append(d.point(ub, trunk_lane, trunk_z))
        if abs(u1 - u_b0) > 1.0:
            pts.append(d.point(u_b0, out_lane, p_out[2]))
    pts.append(p_out)
    return pts


def route_global_packed(ducts, wires, obstacles=(), profile=None, plate_z=12.6, fillet_radius=3.5):
    """Route all wires using two-stage global duct-graph balancing + 3D volumetric cross-section packing."""
    started = perf_counter()
    profile = dict(profile or {})
    pz = profile.get('plate_z', plate_z)
    cut_mode = bool(profile.get('cut_junctions', True))
    clearance = cc.finite_positive(profile.get('clearance_mm', 0.15), True)
    ds = [cc.Duct(d, pz) for d in ducts]
    if cut_mode:
        cc.apply_junction_cutouts(ds)
    by_name = {d.name: d for d in ds}
    links = ar.connections(ds)
    boxes = cc.obstacle_boxes(obstacles)

    # Full 3D cross-section grid (ref-Z shifted by d.shift = pz - 12.6)
    shift = ds[0].shift
    lanes = tuple(profile.get('lanes', (-6.8, -3.4, 0.0, 3.4, 6.8)))
    comb_ref = tuple(profile.get('layers', (25.8, 29.4, 33.0, 36.6, 40.2)))
    trunk_ref = tuple(profile.get('trunk_layers', (16.5, 19.6, 22.7)))
    comb_zs = [round(z + shift, 3) for z in comb_ref]
    trunk_zs = [round(z + shift, 3) for z in trunk_ref]
    all_zs = trunk_zs + comb_zs  # Lower trunk cavity prioritized first!

    records = []
    for supplied in wires:
        w = dict(supplied)
        w['start'], w['end'] = tuple(w['start']), tuple(w['end'])
        w.setdefault('fillet_radius', profile.get('fillet_radius', fillet_radius))
        records.append(w)

    # Stage 1: Global congestion-balanced duct itinerary assignment
    duct_area_load = defaultdict(float)
    wire_chains: dict[str, list[list[str]]] = {}
    for w in sorted(records, key=lambda x: (-x['diameter'], x['wire_number'])):
        dp = list(w.get('duct_path') or ())
        if not dp:
            it_list = list(ar.itineraries(w, ds, links, None, boxes))
            dp = list(it_list[0]) if it_list else []
        d0, d1 = dp[0], dp[-1]
        cands = list(_all_simple_paths(d0, d1, links, max_hops=3))
        if dp and dp not in cands:
            cands.insert(0, dp)
        for alt in w.get('alt_duct_paths') or ():
            if list(alt) not in cands:
                cands.append(list(alt))
        area = pi * (w['diameter'] / 2.0) ** 2
        # Score each candidate chain by length + congestion penalty on middle/all ducts
        scored = []
        for ch in cands:
            mlen = _path_manhattan_len(w, ch, by_name)
            cong = sum(duct_area_load[dn] for dn in ch)
            scored.append((mlen + 3.5 * cong, ch))
        scored.sort(key=lambda x: x[0])
        best_ch = scored[0][1]
        for dn in best_ch:
            duct_area_load[dn] += area
        wire_chains[w['wire_number']] = [ch for _, ch in scored]

    # Stage 2: Precompute terminal stems, stem reservations, and facing-slot hints
    occupancy = cc.Occupancy()
    reservations = defaultdict(set)
    stems = []
    for w in records:
        r = w['diameter'] / 2.0
        for side, dev in (('start', 'from_device'), ('end', 'to_device')):
            p = w[side]
            box = ar.terminal_box(p, w.get(dev), boxes, r)
            q = ar.terminal_stem(p, w.get(dev), box, w.get(side + '_direction'),
                                 w['fillet_radius'], r, boxes, ds)
            stems.append((p, q, w.get(dev), wire_chains[w['wire_number']][0], w['fillet_radius']))
            sb = cc.bounds(p, q)
            reservations[w['wire_number']].update(occupancy.keys(sb, r))
            occupancy.add(w['wire_number'], [(sb, p, q, 0.0)], r)
    hints = ar.facing_slots(stems, ds)

    # Precompute interval-graph track hints per duct (long runs get lower trunk cavity!)
    duct_intervals = defaultdict(list)
    for w in records:
        ch = wire_chains[w['wire_number']][0]
        area = pi * (w['diameter'] / 2.0) ** 2
        for idx, dn in enumerate(ch):
            d = by_name[dn]
            if idx == 0:
                p0 = w['start']
            else:
                prev_d = by_name[ch[idx - 1]]
                p0 = (prev_d.center, d.center, 0.0) if d.axis == 0 else (d.center, prev_d.center, 0.0)
            if idx == len(ch) - 1:
                p1 = w['end']
            else:
                nxt_d = by_name[ch[idx + 1]]
                p1 = (nxt_d.center, d.center, 0.0) if d.axis == 0 else (d.center, nxt_d.center, 0.0)
            u_lo, u_hi = _segment_u_span(d, p0, p1)
            duct_intervals[dn].append((w['wire_number'], u_lo, u_hi, area))

    # Build ordered track list: lower trunk cavity first (outer lanes -> center), then comb band!
    lane_pref = sorted(lanes, key=lambda l: (-abs(l), l))
    trunk_tracks = [(l, z) for z in trunk_zs for l in lane_pref] + [(l, z) for z in comb_zs for l in lane_pref]
    track_hints: dict[tuple[str, str], tuple[float, float]] = {}
    for dn, ivs in duct_intervals.items():
        colored = _interval_color_tracks(ivs, trunk_tracks)
        for wid, trk in colored.items():
            track_hints[(wid, dn)] = trk

    # Helper to validate candidate polyline cleanly via unmodified capsule_check
    def validate_pts(w, pts, occ_obj):
        cleaned = cc.clean(pts)
        r = w['diameter'] / 2.0
        fr = w['fillet_radius']
        try:
            segs = list(cc.pieces(cleaned, fr))
        except ValueError:
            return None
        if occ_obj.hits(segs, r, clearance, first=True, ignore=w['wire_number']):
            return None
        _, wall, obs = cc.geometry(cleaned, w, ds, boxes, fr, routing=True, segments=segs)
        if wall or obs:
            return None
        return cleaned, segs

    def valid_approaches(w, side, d, occ_obj, limit_per_cell=2):
        dev = w.get('from_device' if side == 'start' else 'to_device')
        p = w[side]
        r = w['diameter'] / 2.0
        fr = w['fillet_radius']
        target = hints.get((d.name, dev, p[d.side] > d.center, p[d.axis]))
        out = []
        # Prefer lanes near the wire's interval-colored track hint, and spread comb Zs
        pref_lane, _ = track_hints.get((w['wire_number'], d.name), (0.0, comb_zs[0]))
        ordered_lanes = sorted(lanes, key=lambda l: abs(l - pref_lane))
        for z in comb_zs:
            for lane in ordered_lanes:
                apps = ar.approaches(p, dev, w.get(side + '_direction'), d, lane, z,
                                     fr, ds, boxes, r, target, local=False, no_hump=False)
                kept = 0
                for cost, pts, kind in apps:
                    res = validate_pts(w, pts, occ_obj)
                    if res is not None:
                        out.append((cost, lane, z, res[0]))
                        kept += 1
                        if kept >= limit_per_cell:
                            break
        out.sort(key=lambda x: x[0])
        return out

    def route_wire_volumetric(w, chain_names, occ_obj, idx):
        chain = [by_name[n] for n in chain_names]
        starts = valid_approaches(w, 'start', chain[0], occ_obj, limit_per_cell=2)
        if not starts:
            return None
        ends = valid_approaches(w, 'end', chain[-1], occ_obj, limit_per_cell=2)
        if not ends:
            return None

        # Pre-select top unique (u, lane, z) endpoints to keep search lightning fast
        def top_unique(cands, max_n=28):
            seen_p = set()
            res = []
            for item in cands:
                pt = item[3][-1]
                if pt not in seen_p:
                    seen_p.add(pt)
                    res.append(item)
                    if len(res) >= max_n:
                        break
            return res

        starts = top_unique(starts, 28)
        ends = top_unique(ends, 28)

        # Case 1: Single duct -> try direct same-track first, then lower-trunk descent!
        if len(chain) == 1:
            d0 = chain[0]
            hint_trk = track_hints.get((w['wire_number'], d0.name))
            cand_trks = ([hint_trk] if hint_trk else []) + [t for t in trunk_tracks if t != hint_trk]
            # Fast pass: straight aligned pairs first
            for _, ls, zs, spts in starts[:14]:
                for _, le, ze, epts in ends[:14]:
                    if abs(ls - le) < 0.05 and abs(zs - ze) < 0.05:
                        res = validate_pts(w, [*spts, *reversed(epts)], occ_obj)
                        if res is not None:
                            return res
            # Volumetric pass: descend onto a free lower-trunk or upper (lane, z) track!
            for _, ls, zs, spts in starts[:12]:
                for _, le, ze, epts in ends[:12]:
                    for tl, tz in cand_trks[:24]:
                        leg = _duct_leg(d0, spts[-1], epts[-1], tl, tz, ramp_len=20.0)
                        res = validate_pts(w, [*spts[:-1], *leg, *reversed(epts[:-1])], occ_obj)
                        if res is not None:
                            return res
            # Final fallback: upgraded autoroute.route_one on this chain
            return ar.route_one(w, chain, ds, boxes, occ_obj, profile, idx, hints)

        # Case 2: 2-duct (L-turn) or 3-duct (H -> V -> H) with decoupled multi-Z trunk descent!
        # Precompute legal junction XY centers for each adjacent duct pair
        junc_xy_opts = []
        for a, b in zip(chain, chain[1:]):
            pts_xy = []
            for la in lanes:
                for lb in lanes:
                    if a.axis == 0 and b.axis == 1:
                        pts_xy.append((b.center + lb, a.center + la, la, lb))
                    else:
                        pts_xy.append((a.center + la, b.center + lb, la, lb))
            junc_xy_opts.append(pts_xy)

        def build_multiduct(spts, epts, j_nodes, mid_trks):
            pts = list(spts[:-1])
            cur = spts[-1]
            for k, d in enumerate(chain):
                nxt = j_nodes[k] if k < len(chain) - 1 else epts[-1]
                tl, tz = mid_trks[k]
                leg = _duct_leg(d, cur, nxt, tl, tz, ramp_len=20.0,
                                start_is_junc=(k > 0), end_is_junc=(k < len(chain) - 1))
                pts.extend(leg[:-1])
                cur = nxt
            pts.append(cur)
            pts.extend(reversed(epts[:-1]))
            return pts

        # Fast Pass A: Try direct constant-Z or single-step lower-trunk descent on the middle vertical duct!
        if len(chain) == 2:
            d0, d1 = chain
            h0 = track_hints.get((w['wire_number'], d0.name), (0.0, trunk_zs[0]))
            h1 = track_hints.get((w['wire_number'], d1.name), (0.0, trunk_zs[0]))
            for _, ls, zs, spts in starts[:10]:
                for _, le, ze, epts in ends[:10]:
                    # Try matching junction at (ls, le, zs/ze) first
                    for zj in dict.fromkeys((zs, ze, *comb_zs)):
                        jpt = (d1.center + le, d0.center + ls, zj) if d0.axis == 0 else (d0.center + ls, d1.center + le, zj)
                        for trks in (((ls, zs), (le, ze)), (h0, h1), ((ls, trunk_zs[0]), (le, trunk_zs[0])), ((ls, trunk_zs[1]), (le, trunk_zs[1])), ((ls, trunk_zs[2]), (le, trunk_zs[2]))):
                            cand = build_multiduct(spts, epts, [jpt], trks)
                            res = validate_pts(w, cand, occ_obj)
                            if res is not None:
                                return res
        elif len(chain) == 3:
            d0, d1, d2 = chain
            # Prioritize lower-trunk tracks for the middle vertical trunk d1!
            h0 = track_hints.get((w['wire_number'], d0.name), (0.0, trunk_zs[0]))
            h1 = track_hints.get((w['wire_number'], d1.name), (0.0, trunk_zs[0]))
            h2 = track_hints.get((w['wire_number'], d2.name), (0.0, trunk_zs[0]))
            # First test clean lower-trunk tracks on d1 (15 tracks in Z_LOW + 25 in Z_COMB)
            mid_cands = [h1] + [t for t in trunk_tracks if t != h1]
            # Validate which middle-duct trunk tracks (l1, z1) are completely clear along d1!
            y_j0, y_j1 = d0.center, d2.center
            free_mid = []
            for l1, z1 in mid_cands:
                # Check straight vertical spine along d1 from y_j0 +/- 22 to y_j1 +/- 22
                sgn = 1.0 if y_j1 > y_j0 else -1.0
                if abs(y_j1 - y_j0) > 52.0:
                    pa = d1.point(y_j0 + sgn * 24.0, l1, z1)
                    pb = d1.point(y_j1 - sgn * 24.0, l1, z1)
                    if not occ_obj.hits([(cc.bounds(pa, pb), pa, pb, 0.0)], w['diameter']/2.0, clearance, True, w['wire_number']):
                        free_mid.append((l1, z1))
                else:
                    free_mid.append((l1, z1))
                if len(free_mid) >= 18:
                    break

            # Try fast combinations: free middle trunk (preferring Z_LOW!) + clear start/end legs
            for _, ls, zs, spts in starts[:12]:
                for _, le, ze, epts in ends[:12]:
                    for l1, z1 in free_mid[:14]:
                        # Try junction Zs matching start/end comb Zs first (0 extra Z-ramps if in comb band!)
                        j0_zs = list(dict.fromkeys((zs, comb_zs[0], comb_zs[1], comb_zs[2], comb_zs[3], comb_zs[4])))
                        j1_zs = list(dict.fromkeys((ze, comb_zs[0], comb_zs[1], comb_zs[2], comb_zs[3], comb_zs[4])))
                        for zj0 in j0_zs:
                            j0 = (d1.center + l1, d0.center + ls, zj0)
                            # Quick pre-check of leg 0 (start -> j0) before checking rest!
                            leg0 = _duct_leg(d0, spts[-1], j0, ls, zs, ramp_len=20.0, start_is_junc=False, end_is_junc=True)
                            if validate_pts(w, [*spts[:-1], *leg0], occ_obj) is None:
                                # Try descending leg0 into lower trunk!
                                leg0_ok = None
                                for tl0, tz0 in (h0, (ls, trunk_zs[0]), (ls, trunk_zs[1]), (ls, trunk_zs[2]), (l1, trunk_zs[0]), (l1, trunk_zs[1]), (l1, trunk_zs[2])):
                                    cand0 = _duct_leg(d0, spts[-1], j0, tl0, tz0, ramp_len=20.0, start_is_junc=False, end_is_junc=True)
                                    if validate_pts(w, [*spts[:-1], *cand0], occ_obj) is not None:
                                        leg0_ok = (tl0, tz0)
                                        break
                                if leg0_ok is None:
                                    continue
                            else:
                                leg0_ok = (ls, zs)
                            for zj1 in j1_zs:
                                j1 = (d1.center + l1, d2.center + le, zj1)
                                # Quick check of full 3-duct path with leg2 staying on (le, ze) or descending to lower trunk!
                                for leg2_trk in ((le, ze), h2, (le, trunk_zs[0]), (le, trunk_zs[1]), (le, trunk_zs[2]), (l1, trunk_zs[0]), (l1, trunk_zs[1]), (l1, trunk_zs[2])):
                                    cand = build_multiduct(spts, epts, [j0, j1], [leg0_ok, (l1, z1), leg2_trk])
                                    res = validate_pts(w, cand, occ_obj)
                                    if res is not None:
                                        return res

        # Fallback: upgraded 3D volumetric A* grid_search in autoroute.py
        prof_fb = dict(profile, lanes=lanes, layers=comb_ref, trunk_layers=trunk_ref,
                       use_lower_trunk=True, cut_junctions=cut_mode, clearance_mm=clearance,
                       grid_expansions=int(profile.get('grid_expansions', 3500)))
        return ar.route_one(w, chain, ds, boxes, occ_obj, prof_fb, idx, hints)

    # Stage 3: Route all wires (longest multi-duct first, thickest first, lower-Z pins before upper-Z pins!)
    ordered = sorted(records, key=lambda w: (
        -len(wire_chains[w['wire_number']][0]),
        -w['diameter'],
        min(w['start'][2], w['end'][2]),
        -_path_manhattan_len(w, wire_chains[w['wire_number']][0], by_name),
        w['wire_number'],
    ))

    paths, lengths = {}, {}
    committed = {}
    used_by_name = {}

    def commit(w_rec, found):
        wname = w_rec['wire_number']
        path, segments = found
        paths[wname] = path
        if wname in reservations:
            occupancy.release(wname, reservations.pop(wname))
        keys = set()
        for box, _, _, _ in segments:
            keys.update(occupancy.keys(box, w_rec['diameter'] / 2.0))
        occupancy.add(wname, segments, w_rec['diameter'] / 2.0)
        committed[wname] = (w_rec, path, segments, keys)
        used_by_name[wname] = (segments, w_rec['diameter'])
        lengths[wname] = cc.filleted_length(path, w_rec['fillet_radius'])

    def uncommit(wname):
        w_rec, path, segments, keys = committed.pop(wname)
        occupancy.release(wname, keys)
        paths.pop(wname, None)
        used_by_name.pop(wname, None)
        lengths.pop(wname, None)
        return w_rec, path, segments

    def try_all_chains(w_rec, idx, occ_obj):
        for ch in wire_chains[w_rec['wire_number']]:
            res = route_wire_volumetric(w_rec, ch, occ_obj, idx)
            if res is not None:
                return res
        return None

    for i, w in enumerate(ordered):
        name = w['wire_number']
        found = try_all_chains(w, i, occupancy)
        if found is None:
            # Rip-up-and-reroute against empty-occupancy solo route
            empty_occ = cc.Occupancy()
            solo = try_all_chains(w, i, empty_occ)
            if solo is not None:
                hits = occupancy.hits(solo[1], w['diameter'] / 2.0, clearance, first=False, ignore=name)
                blockers = []
                for h in hits:
                    other = h['other']
                    if other in committed and other not in blockers:
                        blockers.append(other)
                if blockers and len(blockers) <= 6:
                    ripped = [uncommit(b) for b in blockers]
                    found_w = try_all_chains(w, i, occupancy)
                    if found_w is not None:
                        commit(w, found_w)
                        ok_all = True
                        new_done = []
                        for r_idx, (bw, _, _) in enumerate(ripped):
                            bf = try_all_chains(bw, i + r_idx + 1, occupancy)
                            if bf is not None:
                                commit(bw, bf)
                                new_done.append(bw['wire_number'])
                            else:
                                ok_all = False
                                break
                        if ok_all:
                            continue
                        for nc in new_done:
                            uncommit(nc)
                        uncommit(name)
                    for bw, bpath, bsegs in ripped:
                        commit(bw, (bpath, bsegs))
        if found is None:
            raise ValueError(f'Global packed router failed on {name} after {len(paths)}/{len(ordered)} wires')
        commit(w, found)

    used = list(used_by_name.values())
    return dict(
        routes=paths,
        lengths_mm=lengths,
        fill_ratios=ar.fill_ratios(ds, used),
        elapsed_s=perf_counter() - started,
    )
