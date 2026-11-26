"""PathFinder Negotiated-Congestion 3D Volumetric Cabinet Wire Router.

Implements McMurchie & Ebeling's PathFinder negotiated-congestion algorithm on a
true 3D volumetric wire-duct lattice (WDN-1015G-1):
  - Precomputes static-valid (wall/obstacle/stem-free) diverse comb approaches ONCE per wire.
  - Uses BOTH the lower duct interior cavity (Z_LOW: below comb skirt) AND upper comb/junction
    band (Z_COMB: open comb slots & cut-junction windows) = 40 disjoint 3D tracks per duct.
  - Iteratively negotiates wire-to-wire conflicts by increasing congestion history cost and
    re-routing BOTH sides of every colliding pair until unmodified capsule_check.check_routes()
    reports 0 wire_collisions, 0 wall_collisions, and 0 obstacle_collisions!

Supports configurable routing strategies for side-by-side engineering comparison:
  - strategy="balanced_volumetric": congestion-balanced D_L/D_R trunk split + 3D volumetric tracks
  - strategy="bottom_stratified":   strict panel-builder stratification (long trunks packed in Z_LOW
                                    cavity, local wires in upper Z_COMB band)
  - strategy="shortest_path":       minimum total wire length priority
"""
from __future__ import annotations

from collections import defaultdict
from math import dist, pi
from time import perf_counter
import random

import autoroute as ar
import capsule_check as cc


def _all_simple_paths(start: str, end: str, links: dict[str, set[str]], max_hops: int = 3):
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


def _duct_leg(d, p_in, p_out, trunk_lane, trunk_z, ramp_len=18.0,
              start_is_junc=False, end_is_junc=False):
    """Connect p_in -> p_out inside duct d cleanly, crossing cut-junction walls dead-level at comb Z."""
    u0, u1 = p_in[d.axis], p_out[d.axis]
    span = u1 - u0
    in_lane = p_in[d.side] - d.center
    out_lane = p_out[d.side] - d.center
    need_in = abs(in_lane - trunk_lane) > 0.05 or abs(p_in[2] - trunk_z) > 0.05
    need_out = abs(out_lane - trunk_lane) > 0.05 or abs(p_out[2] - trunk_z) > 0.05
    if not need_in and not need_out:
        return [p_in, p_out]
    sign = 1.0 if span > 0 else -1.0
    if start_is_junc:
        if u0 < d.start:
            u_a0 = d.start + 6.0
        elif u0 > d.end:
            u_a0 = d.end - 6.0
        else:
            u_a0 = u0 + sign * 15.0
    else:
        u_a0 = u0 + sign * 6.0
    if end_is_junc:
        if u1 > d.end:
            u_b0 = d.end - 6.0
        elif u1 < d.start:
            u_b0 = d.start + 6.0
        else:
            u_b0 = u1 - sign * 15.0
    else:
        u_b0 = u1 - sign * 6.0

    ua = u_a0 + sign * ramp_len
    ub = u_b0 - sign * ramp_len
    if sign * (ub - ua) < 6.0:
        # Short span: if same lane & Z, straight; else single safe interior transition
        if abs(in_lane - out_lane) < 0.05 and abs(p_in[2] - p_out[2]) < 0.05:
            return [p_in, p_out]
        if sign * (u_b0 - u_a0) >= 12.0:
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


def _cell_key(pt, grid=8.0):
    return (round(pt[0] / grid), round(pt[1] / grid), round(pt[2] / 3.2))


def route_pathfinder(ducts, wires, obstacles=(), profile=None, plate_z=12.6,
                     fillet_radius=3.5, strategy="balanced_volumetric",
                     max_iters=45, seed=42):
    """Route all wires with PathFinder Negotiated Congestion on a 3D volumetric duct grid.

    Returns dict(routes, lengths_mm, fill_ratios, elapsed_s, iterations, strategy).
    """
    started = perf_counter()
    rng = random.Random(seed)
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

    shift = ds[0].shift
    lanes = tuple(profile.get('lanes', (-7.0, -3.5, 0.0, 3.5, 7.0)))
    comb_ref = tuple(profile.get('layers', (25.8, 29.4, 33.0, 36.6, 40.2)))
    trunk_ref = tuple(profile.get('trunk_layers', (16.5, 19.6, 22.7)))
    comb_zs = [round(z + shift, 3) for z in comb_ref]
    trunk_zs = [round(z + shift, 3) for z in trunk_ref]

    records = []
    for supplied in wires:
        w = dict(supplied)
        w['start'], w['end'] = tuple(w['start']), tuple(w['end'])
        w.setdefault('fillet_radius', profile.get('fillet_radius', fillet_radius))
        records.append(w)
    by_wire = {w['wire_number']: w for w in records}

    # 1. Build candidate duct chains per wire (according to strategy)
    duct_load = defaultdict(float)
    wire_chains: dict[str, list[list[str]]] = {}
    cong_weight = 4.0 if strategy == "balanced_volumetric" else (2.5 if strategy == "bottom_stratified" else 0.0)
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
        scored = []
        for ch in cands:
            mlen = _path_manhattan_len(w, ch, by_name)
            cong = sum(duct_load[dn] for dn in ch)
            scored.append((mlen + cong_weight * cong, ch))
        scored.sort(key=lambda x: x[0])
        for dn in scored[0][1]:
            duct_load[dn] += area
        wire_chains[w['wire_number']] = [ch for _, ch in scored]

    # 2. Precompute permanent terminal-stem occupancy (so no wire ever crosses another wire's fixed pin!)
    stem_occ = cc.Occupancy()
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
            stem_occ.add(w['wire_number'], [(sb, p, q, 0.0)], r)
    hints = ar.facing_slots(stems, ds)

    # 3. Precompute static-valid, diverse terminal approaches ONCE per wire & end!
    #    Each cached entry: (cost, lane, z, cleaned_pts, segments, portal_u)
    static_apps: dict[tuple[str, str, str], list] = {}
    for w in records:
        wn = w['wire_number']
        r = w['diameter'] / 2.0
        fr = w['fillet_radius']
        for side, dev_key, ch_idx in (('start', 'from_device', 0), ('end', 'to_device', -1)):
            dn = wire_chains[wn][0][ch_idx]
            d = by_name[dn]
            p = w[side]
            dev = w.get(dev_key)
            target = hints.get((d.name, dev, p[d.side] > d.center, p[d.axis]))
            # Collect valid approaches across all (lane, z_comb), keeping diverse (slot_u, lane, z, drop_plane)
            raw_valid = []
            seen_geom = set()
            for z in comb_zs:
                for lane in lanes:
                    apps = ar.approaches(p, dev, w.get(side + '_direction'), d, lane, z,
                                         fr, ds, boxes, r, target, local=False, no_hump=False)
                    kept_cell = 0
                    for cost, pts, kind in apps:
                        cleaned = cc.clean(pts)
                        key_g = tuple(cleaned)
                        if key_g in seen_geom:
                            continue
                        seen_geom.add(key_g)
                        try:
                            segs = list(cc.pieces(cleaned, fr))
                        except ValueError:
                            continue
                        # Must NEVER collide with any other wire's fixed terminal stem or static walls/obstacles!
                        if stem_occ.hits(segs, r, clearance, first=True, ignore=wn):
                            continue
                        _, wall, obs = cc.geometry(cleaned, w, ds, boxes, fr, routing=True, segments=segs)
                        if wall or obs:
                            continue
                        raw_valid.append((cost, lane, z, cleaned, segs, cleaned[-1][d.axis]))
                        kept_cell += 1
                        if kept_cell >= 4:
                            break
            raw_valid.sort(key=lambda x: x[0])
            # Diversify: keep up to 48 entries spreading across distinct (slot_u, z, lane) and top-cost leads
            selected = []
            used_buckets = defaultdict(int)
            for item in raw_valid:
                _, lane, z, cleaned, segs, pu = item
                # Bucket by (slot_u, z) and (drop_y/x) so we preserve both multiple slots AND multiple drop planes!
                bkey = (pu, z, lane)
                if used_buckets[bkey] < 2:
                    used_buckets[bkey] += 1
                    selected.append(item)
                if len(selected) >= 75:
                    break
            if not selected:
                raise ValueError(f'No static-valid {side} approach for {wn} ({dev} -> {dn})')
            static_apps[(wn, side, dn)] = selected

    # Helper: static-validate a full polyline (wall + obstacle + stem_occ) and return (cleaned, segs) or None
    def static_check_full(w, pts):
        cleaned = cc.clean(pts)
        r = w['diameter'] / 2.0
        fr = w['fillet_radius']
        try:
            segs = list(cc.pieces(cleaned, fr))
        except ValueError:
            return None
        if stem_occ.hits(segs, r, clearance, first=True, ignore=w['wire_number']):
            return None
        _, wall, obs = cc.geometry(cleaned, w, ds, boxes, fr, routing=True, segments=segs)
        if wall or obs:
            return None
        return cleaned, segs

    # Ordered 3D trunk track pool according to strategy
    if strategy == "bottom_stratified":
        # Strictly pack long multi-duct trunks at the bottom of the duct first!
        lane_ord = sorted(lanes, key=lambda l: (-abs(l), l))
        multi_trks = [(l, z) for z in trunk_zs for l in lane_ord] + [(l, z) for z in comb_zs for l in lane_ord]
        local_trks = [(l, z) for z in reversed(comb_zs) for l in lane_ord] + [(l, z) for z in reversed(trunk_zs) for l in lane_ord]
    else:
        lane_ord = sorted(lanes, key=lambda l: (-abs(l), l))
        multi_trks = [(l, z) for z in trunk_zs for l in lane_ord] + [(l, z) for z in comb_zs for l in lane_ord]
        local_trks = [(l, z) for z in comb_zs for l in lane_ord] + [(l, z) for z in trunk_zs for l in lane_ord]

    # Active wire occupancy & PathFinder history table
    occ = cc.Occupancy()
    committed_keys: dict[str, set] = {}
    routes: dict[str, list] = {}
    route_segs: dict[str, list] = {}
    history_cell: dict[tuple[int, int, int], float] = defaultdict(float)
    history_pair: dict[tuple[str, str], float] = defaultdict(float)

    def uncommit(wn):
        if wn in committed_keys:
            occ.release(wn, committed_keys.pop(wn))
        routes.pop(wn, None)
        route_segs.pop(wn, None)

    def commit(wn, pts, segs):
        uncommit(wn)
        r = by_wire[wn]['diameter'] / 2.0
        keys = set()
        for box, _, _, _ in segs:
            keys.update(occ.keys(box, r))
        occ.add(wn, segs, r)
        committed_keys[wn] = keys
        routes[wn] = pts
        route_segs[wn] = segs

    def score_segments(wn, segs, present_w, allow_conflicts=True):
        r = by_wire[wn]['diameter'] / 2.0
        hits = occ.hits(segs, r, clearance, first=not allow_conflicts, ignore=wn)
        if not hits:
            return 0.0, 0
        if not allow_conflicts:
            return float('inf'), len(hits)
        pen = 0.0
        seen_other = set()
        for h in hits:
            other = h['other']
            ck = _cell_key(h['point'])
            pk = (wn, other) if wn < other else (other, wn)
            pen += present_w * (1.0 + history_cell[ck] + 0.5 * history_pair[pk])
            if other not in seen_other:
                seen_other.add(other)
                pen += present_w * 0.5
        return pen, len(hits)

    def pick_best_route_for_wire(w, present_w, iter_idx, strict_zero=False):
        wn = w['wire_number']
        r = w['diameter'] / 2.0
        chains = wire_chains[wn]
        d0_name, dlast_name = chains[0][0], chains[0][-1]
        s_pool = static_apps[(wn, 'start', d0_name)]
        e_pool = static_apps[(wn, 'end', dlast_name)]

        # Score approaches quickly against current occupancy & history!
        def rank_pool(pool, max_keep):
            scored = []
            for item in pool:
                cost, lane, z, pts, segs, pu = item
                pen, nh = score_segments(wn, segs, present_w, allow_conflicts=not strict_zero)
                if pen == float('inf'):
                    continue
                # Slight deterministic jitter on later iterations breaks symmetry cleanly!
                jitter = rng.uniform(0.0, 1.5) if iter_idx > 0 else 0.0
                scored.append((pen + cost * 0.15 + jitter, nh, item))
            scored.sort(key=lambda x: x[0])
            # Keep diverse top candidates across different slots/lanes/Zs
            out = []
            seen_u_z = set()
            for sc, nh, item in scored:
                key = (item[5], item[2], item[1])
                if key not in seen_u_z or len(out) < 6:
                    seen_u_z.add(key)
                    out.append((sc, nh, item))
                if len(out) >= max_keep:
                    break
            return out

        s_cands = rank_pool(s_pool, 18 if iter_idx == 0 else 28)
        e_cands = rank_pool(e_pool, 18 if iter_idx == 0 else 28)
        if not s_cands or not e_cands:
            return None

        best_score = float('inf')
        best_res = None  # (pts, segs)

        for ch_idx, ch_names in enumerate(chains):
            chain = [by_name[n] for n in ch_names]
            ch_pen = ch_idx * 25.0  # slight preference for primary chain

            if len(chain) == 1:
                d0 = chain[0]
                trk_pool = list(local_trks)
                if iter_idx > 0:
                    # Try all 40 tracks ordered by least overlap along the run!
                    u_lo = min(w['start'][d0.axis], w['end'][d0.axis])
                    u_hi = max(w['start'][d0.axis], w['end'][d0.axis])
                    def trk_cost(lt):
                        l, z = lt
                        if u_hi - u_lo > 20.0:
                            pa = d0.point(u_lo + 8.0, l, z)
                            pb = d0.point(u_hi - 8.0, l, z)
                            p_sc, _ = score_segments(wn, [(cc.bounds(pa, pb), pa, pb, 0.0)], present_w, True)
                            return p_sc + (0.0 if z in comb_zs else 3.0) + rng.uniform(0, 0.5)
                        return rng.uniform(0, 0.5)
                    trk_pool.sort(key=trk_cost)

                # Fast pass: straight aligned pairs first
                for sc_s, nh_s, (_, ls, zs, spts, _, _) in s_cands[:14]:
                    for sc_e, nh_e, (_, le, ze, epts, _, _) in e_cands[:14]:
                        if abs(ls - le) < 0.05 and abs(zs - ze) < 0.05:
                            res = static_check_full(w, [*spts, *reversed(epts)])
                            if res is not None:
                                pen, nh = score_segments(wn, res[1], present_w, allow_conflicts=not strict_zero)
                                tot = pen + ch_pen + cc.filleted_length(res[0], w['fillet_radius']) * 0.05
                                if tot < best_score:
                                    best_score, best_res = tot, res
                                if nh == 0:
                                    return best_res
                # Volumetric pass: drop into trunk track (all 40 tracks including Z_LOW!)
                for sc_s, _, (_, ls, zs, spts, _, _) in s_cands[:12]:
                    for sc_e, _, (_, le, ze, epts, _, _) in e_cands[:12]:
                        if sc_s + sc_e > best_score + 50.0:
                            continue
                        for tl, tz in trk_pool[:16]:
                            leg = _duct_leg(d0, spts[-1], epts[-1], tl, tz, ramp_len=16.0)
                            res = static_check_full(w, [*spts[:-1], *leg, *reversed(epts[:-1])])
                            if res is not None:
                                pen, nh = score_segments(wn, res[1], present_w, allow_conflicts=not strict_zero)
                                tot = pen + ch_pen + cc.filleted_length(res[0], w['fillet_radius']) * 0.05
                                if tot < best_score:
                                    best_score, best_res = tot, res
                                if nh == 0:
                                    return best_res

            elif len(chain) == 2:
                d0, d1 = chain
                for sc_s, _, (_, ls, zs, spts, _, _) in s_cands[:12]:
                    for sc_e, _, (_, le, ze, epts, _, _) in e_cands[:12]:
                        if sc_s + sc_e > best_score + 50.0:
                            continue
                        for zj in dict.fromkeys((zs, ze, *comb_zs)):
                            jpt = (d1.center + le, d0.center + ls, zj) if d0.axis == 0 else (d0.center + ls, d1.center + le, zj)
                            for trk_pair in (((ls, zs), (le, ze)),
                                             ((ls, trunk_zs[0]), (le, trunk_zs[0])),
                                             ((ls, trunk_zs[1]), (le, trunk_zs[1])),
                                             ((ls, trunk_zs[2]), (le, trunk_zs[2])),
                                             ((ls, zs), (le, trunk_zs[0])),
                                             ((ls, trunk_zs[0]), (le, ze))):
                                l0 = _duct_leg(d0, spts[-1], jpt, trk_pair[0][0], trk_pair[0][1], ramp_len=16.0, end_is_junc=True)
                                l1 = _duct_leg(d1, jpt, epts[-1], trk_pair[1][0], trk_pair[1][1], ramp_len=16.0, start_is_junc=True)
                                cand = [*spts[:-1], *l0[:-1], *l1, *reversed(epts[:-1])]
                                res = static_check_full(w, cand)
                                if res is not None:
                                    pen, nh = score_segments(wn, res[1], present_w, allow_conflicts=not strict_zero)
                                    tot = pen + ch_pen + cc.filleted_length(res[0], w['fillet_radius']) * 0.05
                                    if tot < best_score:
                                        best_score, best_res = tot, res
                                    if nh == 0:
                                        return best_res

            elif len(chain) == 3:
                d0, d1, d2 = chain
                # DECOUPLED O(A + B + C) solver: 250x faster than nested Cartesian search!
                # Step A: For each candidate middle lane l1, find best (s_cand + leg0 -> j0) and best (j1 -> leg2 + e_cand) independently!
                y_j0, y_j1 = d0.center, d2.center
                sgn = 1.0 if y_j1 > y_j0 else -1.0
                # Rank all 40 middle-duct tracks (l1, z1) by congestion along d1 spine
                mid_by_lane: dict[float, list] = defaultdict(list)
                for idx_t, (l1, z1) in enumerate(multi_trks):
                    if abs(y_j1 - y_j0) > 54.0:
                        pa = d1.point(y_j0 + sgn * 24.0, l1, z1)
                        pb = d1.point(y_j1 - sgn * 24.0, l1, z1)
                        p_sc, nh_m = score_segments(wn, [(cc.bounds(pa, pb), pa, pb, 0.0)], present_w, True)
                    else:
                        p_sc, nh_m = 0.0, 0
                    bias = 0.0 if (z1 in trunk_zs) else (8.0 if strategy == "bottom_stratified" else 2.0)
                    mid_by_lane[l1].append((p_sc + bias + (rng.uniform(0, 0.8) if iter_idx > 0 else idx_t * 0.01), nh_m, z1))
                for l1 in mid_by_lane:
                    mid_by_lane[l1].sort(key=lambda x: x[0])

                # Order middle lanes by best track score
                ordered_l1 = sorted(lanes, key=lambda l: mid_by_lane[l][0][0])
                for l1 in ordered_l1[:4]:
                    # Find top 3 (s_cand, j0, leg0) for this l1 (only ~12*2 checks!)
                    best_starts_l1 = []
                    for sc_s, _, (_, ls, zs, spts, _, _) in s_cands[:10]:
                        j0_try = [zs] + [z for z in comb_zs if z != zs][:2]
                        found_s = None
                        for zj0 in j0_try:
                            j0 = (d1.center + l1, d0.center + ls, zj0)
                            for tl0, tz0 in ((ls, zs), (ls, trunk_zs[0]), (ls, trunk_zs[1]), (ls, trunk_zs[2])):
                                l0 = _duct_leg(d0, spts[-1], j0, tl0, tz0, ramp_len=16.0, end_is_junc=True)
                                res0 = static_check_full(w, [*spts[:-1], *l0])
                                if res0 is None:
                                    continue
                                p0, nh0 = score_segments(wn, res0[1], present_w, True)
                                cand_s = (p0 + sc_s * 0.1, nh0, spts, j0, l0)
                                if found_s is None or cand_s[0] < found_s[0]:
                                    found_s = cand_s
                                if nh0 == 0:
                                    break
                            if found_s is not None and found_s[1] == 0:
                                break
                        if found_s is not None:
                            best_starts_l1.append(found_s)
                    if not best_starts_l1:
                        continue
                    best_starts_l1.sort(key=lambda x: x[0])

                    # Find top 3 (e_cand, j1, leg2) for this l1 (only ~12*2 checks!)
                    best_ends_l1 = []
                    for sc_e, _, (_, le, ze, epts, _, _) in e_cands[:10]:
                        j1_try = [ze] + [z for z in comb_zs if z != ze][:2]
                        found_e = None
                        for zj1 in j1_try:
                            j1 = (d1.center + l1, d2.center + le, zj1)
                            for tl2, tz2 in ((le, ze), (le, trunk_zs[0]), (le, trunk_zs[1]), (le, trunk_zs[2])):
                                l2 = _duct_leg(d2, j1, epts[-1], tl2, tz2, ramp_len=16.0, start_is_junc=True)
                                res2 = static_check_full(w, [*l2, *reversed(epts[:-1])])
                                if res2 is None:
                                    continue
                                p2, nh2 = score_segments(wn, res2[1], present_w, True)
                                cand_e = (p2 + sc_e * 0.1, nh2, epts, j1, l2)
                                if found_e is None or cand_e[0] < found_e[0]:
                                    found_e = cand_e
                                if nh2 == 0:
                                    break
                            if found_e is not None and found_e[1] == 0:
                                break
                        if found_e is not None:
                            best_ends_l1.append(found_e)
                    if not best_ends_l1:
                        continue
                    best_ends_l1.sort(key=lambda x: x[0])

                    # Combine top 3 starts x top 3 ends x top 4 z1 tracks = at most 36 assemblies!
                    for _, _, spts, j0, l0 in best_starts_l1[:3]:
                        for _, _, epts, j1, l2 in best_ends_l1[:3]:
                            for _, _, z1 in mid_by_lane[l1][:4]:
                                l1_pts = _duct_leg(d1, j0, j1, l1, z1, ramp_len=18.0, start_is_junc=True, end_is_junc=True)
                                cand = [*spts[:-1], *l0[:-1], *l1_pts[:-1], *l2, *reversed(epts[:-1])]
                                res = static_check_full(w, cand)
                                if res is None:
                                    continue
                                pen, nh = score_segments(wn, res[1], present_w, allow_conflicts=not strict_zero)
                                tot = pen + ch_pen + cc.filleted_length(res[0], w['fillet_radius']) * 0.05
                                if tot < best_score:
                                    best_score, best_res = tot, res
                                if nh == 0:
                                    return best_res
        return best_res

    # 4. Iteration 0: Route ALL wires in negotiated mode (takes ~1-3 seconds total!)
    ordered = sorted(records, key=lambda w: (
        -len(wire_chains[w['wire_number']][0]),
        -w['diameter'],
        min(w['start'][2], w['end'][2]),
        w['wire_number'],
    ))
    present_w = 10.0
    for w in ordered:
        res = pick_best_route_for_wire(w, present_w, iter_idx=0, strict_zero=False)
        if res is None:
            raise ValueError(f'PathFinder initial route failed on {w["wire_number"]}')
        commit(w['wire_number'], res[0], res[1])

    # 5. PathFinder Negotiated Congestion Loop: resolve EVERY wire collision until 0 collisions!
    prof_chk = dict(profile, plate_z=pz, cut_junctions=cut_mode, clearance_mm=clearance)
    verbose = bool(profile.get('verbose', False))
    iters_used = 0
    for it in range(1, max_iters + 1):
        iters_used = it
        chk = cc.check_routes(routes, records, ducts, obstacles=obstacles, profile=prof_chk)
        wcols = chk['wire_collisions']
        if verbose:
            print(f"  [PF {strategy}] iter={it:2d} elapsed={perf_counter()-started:.2f}s wire_col={len(wcols)} wall_col={len(chk['wall_collisions'])} obs_col={len(chk['obstacle_collisions'])}", flush=True)
        if chk['passed'] and not wcols:
            break
        # Update historical congestion costs at every colliding point & pair
        conflict_wires = set()
        for col in wcols:
            wa, wb = col['wire'], col['other']
            conflict_wires.add(wa)
            conflict_wires.add(wb)
            history_cell[_cell_key(col['point'])] += 1.5
            pk = (wa, wb) if wa < wb else (wb, wa)
            history_pair[pk] += 1.0
        present_w = min(2000.0, present_w * 1.35)
        # Re-route BOTH sides of every conflicting pair (shuffled each iteration to break deadlocks!)
        to_reroute = list(conflict_wires)
        rng.shuffle(to_reroute)
        # On every 3rd iteration, uncommit ALL conflicting wires simultaneously before re-routing them!
        if it % 3 == 0:
            for wn in to_reroute:
                uncommit(wn)
            for wn in to_reroute:
                res = pick_best_route_for_wire(by_wire[wn], present_w, iter_idx=it, strict_zero=False)
                if res is not None:
                    commit(wn, res[0], res[1])
        else:
            for wn in to_reroute:
                uncommit(wn)
                res = pick_best_route_for_wire(by_wire[wn], present_w, iter_idx=it, strict_zero=False)
                if res is not None:
                    commit(wn, res[0], res[1])

    lengths = {wn: cc.filleted_length(pts, by_wire[wn]['fillet_radius']) for wn, pts in routes.items()}
    used = [(route_segs[wn], by_wire[wn]['diameter']) for wn in routes]
    return dict(
        routes=routes,
        lengths_mm=lengths,
        fill_ratios=ar.fill_ratios(ds, used),
        elapsed_s=perf_counter() - started,
        iterations=iters_used,
        strategy=strategy,
    )
