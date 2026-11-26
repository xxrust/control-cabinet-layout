"""Fast C++17 3D PathFinder (negotiated congestion) + exact-capsule duct routing engine."""

from collections import defaultdict
from concurrent.futures import ProcessPoolExecutor, ThreadPoolExecutor, as_completed
import hashlib
from math import floor, isfinite
import os
from pathlib import Path
import subprocess
import tempfile
import time

import capsule_check as cc
import facing_access
import front_approach
import harness_pack as pack
import harness_search as search
import inline_fitting
import lateral_access

# Track-aligned lanes & heights matching duct_pathfinder.cpp coarse_lat!
# Generate at 3 representative lanes (near-wall, center, far-wall) for speed;
# C++ connects every lead to all 8/11 full-envelope lanes inside the duct!
LANES = (-7.375, 0.0, 7.375)
LEVELS = (25.55, 28.36, 31.17, 33.98, 36.79, 39.60)


def _diverse_visible_leads(w, side, duct, box, ducts, boxes, occ, ceiling):
    """Generate front-facing leads spanning ALL comb heights and multiple arch heights."""
    from itertools import product

    p = w[side]
    f = w["fillet_radius"]
    r = w["diameter"] / 2
    sign = 1 if p[1] > duct.center else -1
    bank = duct.box[4 if sign > 0 else 1]
    edge = box[1 if sign > 0 else 4]
    gap = sign * (edge - bank)
    if gap <= r:
        return
    stations = sorted(duct.entry_stations(p[0], r, sign), key=lambda u: abs(u - p[0]))
    pin_stub = dict(
        w,
        start=p,
        end=p,
        from_device=w["from_device" if side == "start" else "to_device"],
        to_device=w["from_device" if side == "start" else "to_device"],
        start_direction=w[side + "_direction"],
        end_direction=w[side + "_direction"],
    )
    pitch = 2 * r + 0.5
    # Pick up to 3 distinct physical teeth within 2 * duct.pitch
    chosen_u = []
    seen_tooth = set()
    for u in stations:
        if abs(u - p[0]) > 2 * duct.pitch:
            break
        tooth = round((u - duct.start) / duct.pitch)
        if tooth not in seen_tooth:
            seen_tooth.add(tooth)
            chosen_u.append(u)
        elif len(chosen_u) < 6 and abs(u - p[0]) <= duct.pitch:
            chosen_u.append(u)
    near_lane = sign * min(7.375, duct.channel_half_width(r))
    for u in chosen_u:
        for height in LEVELS:
            z = duct.shift + height
            per_hz = 0
            for stem in (0.4, 2.0, 5.0, 9.0, 14.0):
                high = p[2] + f + r + stem * pitch
                if high + r > ceiling:
                    continue
                nose = (*p[:2], high)
                lip = bank + sign * (f + r)
                for fraction, side_offset in ((0.5, 0), (0.3, 0), (0.75, 0), (0.5, 1), (0.5, -1), (0.25, 2), (0.25, -2)):
                    y = bank + sign * gap * fraction
                    x = p[0] + side_offset * pitch
                    for lane in (near_lane, 0.0, -near_lane):
                        inside = duct.point(u, lane, z)
                        heads = (
                            [(x, y, high), (u, y, z)],
                            [(u, p[1], high), (u, y, high), (u, y, z)],
                            [(x, p[1], high), (x, y, high), (u, lip, z)],
                        )
                        hit_one = False
                        for head in heads:
                            pts = cc.clean([p, nose, *head, inside])
                            try:
                                seg = list(cc.pieces(pts, f))
                            except ValueError:
                                continue
                            if occ.hits(seg, r, 0, first=True) or any(
                                cc.geometry(pts, pin_stub, ducts, boxes, f, segments=seg)[1:]
                            ):
                                continue
                            hit = search.ar.first_entry(seg, ducts)
                            if not hit or hit[0] is not duct or search.crossed_covers(seg, ducts):
                                continue
                            yield duct.name, pts
                            per_hz += 1
                            hit_one = True
                            break
                        if hit_one:
                            break
                    if per_hz >= 4:
                        break
                if per_hz >= 4:
                    break


def build_engine():
    src = Path(__file__).with_name("duct_pathfinder.cpp")
    digest = hashlib.sha256(src.read_bytes()).hexdigest()[:16]
    cache_dir = Path(tempfile.gettempdir()) / "cabinet_router_bin"
    cache_dir.mkdir(exist_ok=True)
    exe = cache_dir / f"duct_pathfinder_{digest}"
    if not exe.is_file():
        tmp = cache_dir / f"duct_pathfinder_{digest}.{os.getpid()}"
        subprocess.run(
            ["c++", "-O3", "-std=c++17", str(src), "-o", str(tmp)],
            check=True,
        )
        os.replace(tmp, exe)
    return exe


def _safe_token(text):
    if not text:
        return "__NONE__"
    return str(text).replace(" ", "_")


def _dedup_and_score_leads(w, side, raw_leads, ducts, *, max_leads=96):
    """Deduplicate leads by geometric entry signature while keeping tooth & depth diversity."""
    r = w["diameter"] / 2
    f = w["fillet_radius"]
    row = front_approach.preferred_row(w, side, ducts)
    receiving = set(search.receiving_ducts(w, side, ducts))
    lat_rec = set(lateral_access.lateral_receivers(w, side, ducts))
    by_duct = {d.name: d for d in ducts}
    spacing = max(1.8, w["diameter"])

    # Group by (duct_name, bank, tooth) -> bucket_key -> best entry
    families = defaultdict(dict)
    seen_pts = set()
    for tag, pts in raw_leads:
        if tag not in by_duct:
            continue
        pts = cc.clean(pts)
        if len(pts) < 2:
            continue
        pkey = tuple(pts)
        if pkey in seen_pts:
            continue
        seen_pts.add(pkey)
        try:
            seg = list(cc.pieces(pts, f))
        except ValueError:
            continue
        hit = search.ar.first_entry(seg, ducts)
        if not hit or hit[0].name != tag or search.crossed_covers(seg, ducts):
            continue
        d, entry, travel = hit
        if d not in receiving and not lateral_access.lateral_entry(w, side, seg, ducts, reverse=False):
            continue
        tier = front_approach.access_tier(row, hit, w, side) if row is not None else 0
        if row is not None and tier > 2:
            continue
        pin = w[side]
        skipped = 0
        if search.ar.faces_bank(pin, w[side + "_direction"], d):
            sign = 1 if pin[d.side] > d.center else -1
            if abs(sign * (entry[d.side] - d.center) - 12.5) > 1e-5:
                continue
            stations = d.entry_stations(pin[d.axis], r, sign)
            if stations and travel[d.axis] > abs(stations[0] - pin[d.axis]) + 2 * d.pitch:
                continue
            choice = search.opening_choice(w, side, hit)
            if choice:
                skipped = choice[0]
        elif d not in receiving and d not in lat_rec:
            continue

        outside_x = travel[0] if row is not None else travel[d.axis]
        exposed_len = sum(travel)
        lead_len = cc.filleted_length(pts, f)

        # Base cost prioritizes front-panel & facing-bank cleanliness over in-duct distance
        pref_z = w.get("preferred_entry_z")
        z_align_cost = 40.0 * abs(entry[2] - pref_z) if pref_z is not None else 0.0
        if row is not None:
            base_cost = (
                220.0 * tier
                + 18.0 * outside_x
                + 1.5 * exposed_len
                + 0.3 * lead_len
                + z_align_cost
            )
        else:
            lateral_excess = outside_x
            if search.ar.faces_bank(pin, w[side + "_direction"], d):
                bank_s = 1 if pin[d.side] >= d.center else -1
                sts = d.entry_stations(pin[d.axis], r, bank_s)
                if sts:
                    lateral_excess = max(0.0, travel[d.axis] - abs(sts[0] - pin[d.axis]))
            # Follow facing duct direction cleanly: up/down terminals strictly prefer horizontal
            # device-feeding ducts (axis == 0); side-facing terminals (dir=±X) follow their facing
            # duct uniformly rather than splitting across two perpendicular ducts.
            axis_v = w.get(side + "_direction") or (0.0, 0.0, 0.0)
            is_vert_detour = 1 if (abs(axis_v[1]) >= 0.9 and d.axis == 1) else 0
            is_lateral_alt = 1 if d not in receiving else 0
            base_cost = (
                140.0 * skipped
                + 280.0 * is_vert_detour
                + 120.0 * is_lateral_alt
                + 12.0 * lateral_excess
                + 1.5 * exposed_len
                + 0.3 * lead_len
                + z_align_cost
            )

        bank = 1 if entry[d.side] > d.center else -1
        tooth = floor((entry[d.axis] - d.start) / d.pitch + 0.5)
        z_bin = floor(entry[2] / spacing + 0.5)
        lane_bin = floor((pts[-1][d.side] - d.center) / 3.0 + 0.5)
        # Keep distinct fan-out planes for multi-row front/facing plugs
        mid = pts[len(pts) // 2]
        fan_bin = (
            floor(mid[d.axis] / (spacing * 1.5) + 0.5),
            floor(mid[2] / (spacing * 1.5) + 0.5),
        )
        bkey = (z_bin, lane_bin, fan_bin)
        axis_v = w.get(side + "_direction") or (0.0, 0.0, 0.0)
        is_detour = 1 if ((abs(axis_v[1]) >= 0.9 and d.axis == 1) or (abs(axis_v[0]) >= 0.9 and d not in receiving)) else 0
        rank = (is_detour, tier, skipped, round(outside_x, 3), round(base_cost, 3))
        fam = families[(d.name, bank, tooth)]
        if bkey not in fam or rank < fam[bkey][0]:
            fam[bkey] = (rank, dict(
                duct_name=d.name,
                tier=tier,
                skipped=skipped,
                outside_x=outside_x,
                exposed_len=exposed_len,
                base_cost=base_cost,
                entry_z=entry[2],
                points=pts,
            ))

    # Interleave across teeth so dense front/facing plugs keep diversity across teeth AND depths
    groups = [
        sorted(fam.values(), key=lambda x: x[0])
        for fam in families.values()
    ]
    groups.sort(key=lambda g: g[0][0])
    kept = []
    max_len = max((len(g) for g in groups), default=0)
    for i in range(max_len):
        for g in groups:
            if i < len(g):
                kept.append(g[i][1])
                if len(kept) >= max_leads:
                    break
        if len(kept) >= max_leads:
            break
    # Enforce crisp Z-band alignment on bulkhead/bundled ends when preferred_entry_z + z_band_tol are set.
    z_tol = w.get("preferred_entry_z_tol")
    pref_z = w.get("preferred_entry_z")
    dev_tag = w.get("from_device" if side == "start" else "to_device") or ""
    if pref_z is not None and z_tol is not None and dev_tag.startswith("J_"):
        tight = [
            item
            for item in kept
            if pref_z - 0.5 - 1e-6 <= item["entry_z"] <= pref_z + z_tol + 1e-6
        ]
        if tight:
            kept = tight
    # Enforce natural facing-duct entry:
    # - Up/down terminals (dir=±Y) facing a horizontal duct drop vertical-riser detours.
    # - Side-facing terminals (dir=±X) facing a duct directly keep their uniform facing-duct leads.
    axis_vec = w.get(side + "_direction") or (0.0, 0.0, 0.0)
    if abs(axis_vec[1]) >= 0.9:
        horiz = [item for item in kept if by_duct[item["duct_name"]].axis == 0]
        if horiz:
            kept = horiz
    elif abs(axis_vec[0]) >= 0.9:
        rec_names = {d.name for d in receiving}
        direct = [item for item in kept if item["duct_name"] in rec_names]
        if direct:
            kept = direct
    kept.sort(key=lambda item: (item["tier"], item["skipped"], item["base_cost"]))
    return kept


def _prepare_wire_leads(args):
    w, include_dense = args
    ducts, boxes, occ = pack.worker_ducts, pack.worker_boxes, pack.occupancy
    r = w["diameter"] / 2
    edge = min((d.channel_half_width(r) for d in ducts), default=7.375)
    outer = min(7.375, max(0.0, edge - 0.1))
    lanes = (-outer, 0.0, outer) if outer > 0.5 else (0.0,)
    ends = search.terminal_approaches(w, ducts, boxes, occ, lanes, LEVELS)
    boxes_by_tag = dict(boxes)
    result = {}
    for side in ("start", "end"):
        raw = []
        receiving = search.receiving_ducts(w, side, ducts)
        pin = w[side]
        axis = w[side + "_direction"]
        f = w["fillet_radius"]
        pin_stub = dict(
            w,
            start=pin,
            end=pin,
            start_direction=axis,
            end_direction=axis,
            from_device=w["from_device" if side == "start" else "to_device"],
            to_device=w["from_device" if side == "start" else "to_device"],
        )
        for d in receiving:
            if all(d.box[k] < pin[k] < d.box[k + 3] for k in range(3)) and any(axis):
                for stem in (3.0, 5.5, 9.0, 14.0):
                    tip = cc.along(pin, axis, stem)
                    if not all(d.box[k] < tip[k] < d.box[k + 3] for k in range(3)):
                        continue
                    pts = cc.clean([pin, tip])
                    try:
                        seg = list(cc.pieces(pts, f))
                    except ValueError:
                        continue
                    if not occ.hits(seg, r, 0.0, first=True) and not any(
                        cc.geometry(pts, pin_stub, ducts, boxes, f, segments=seg)[1:]
                    ):
                        raw.append((d.name, pts))
            for p in ends(side, d):
                raw.append((d.name, p))
        row = front_approach.preferred_row(w, side, ducts)
        box = boxes_by_tag.get(w["from_device" if side == "start" else "to_device"])
        if row and box and w.get("routing_ceiling_mm") is not None:
            for tag, pts in _diverse_visible_leads(
                w, side, row, box, ducts, boxes, occ, w["routing_ceiling_mm"]
            ):
                raw.append((tag, pts))
            if include_dense:
                for tag, pts in front_approach.visible_leads(
                    w, side, row, box, ducts, boxes, occ, w["routing_ceiling_mm"]
                ):
                    raw.append((tag, pts))
        existing_ducts = {tag for tag, _ in raw}
        by_duct_local = {d.name: d for d in ducts}
        has_horiz_lead = any(by_duct_local[t].axis == 0 for t in existing_ducts if t in by_duct_local)
        for d in lateral_access.lateral_receivers(w, side, ducts):
            if d.axis == 1 and has_horiz_lead:
                continue
            if d.name not in existing_ducts or include_dense:
                raw.extend(lateral_access.lateral_leads(w, side, d, ducts, boxes, occ))
        if include_dense:
            for d in receiving:
                raw.extend(facing_access.facing_leads(w, side, d, ducts, boxes, occ))
        result[side] = _dedup_and_score_leads(
            w, side, raw, ducts, max_leads=160 if include_dense else 108
        )
    return w["wire_number"], result


def build_lead_bank(wires, ducts, boxes, fixed, *, dense_names=()):
    if not wires:
        return {}
    dense_set = set(dense_names)
    workers = min(8, len(wires), os.cpu_count() or 1)
    jobs = [(w, w["wire_number"] in dense_set) for w in wires]
    if workers > 1 and len(wires) > 2:
        with ProcessPoolExecutor(
            workers, initializer=pack.initialize, initargs=(ducts, boxes, fixed)
        ) as pool:
            return dict(pool.map(_prepare_wire_leads, jobs))
    pack.initialize(ducts, boxes, fixed)
    return dict(_prepare_wire_leads(job) for job in jobs)


def _write_problem(path, wires, ducts, boxes, fixed, leads, warm_start=None):
    duct_idx = {d.name: i for i, d in enumerate(ducts)}
    with path.open("w") as f:
        # 1. Ducts
        print(len(ducts), file=f)
        for d in ducts:
            wt = -1.0 if d.side_wall_thickness is None else d.side_wall_thickness
            print(
                _safe_token(d.name), d.axis, d.side,
                d.start, d.end, d.center, d.shift,
                d.pitch, d.slot_width, wt,
                *d.box,
                file=f,
            )
            print(len(d.slots), *d.slots, file=f)
            print(len(d.cutouts), file=f)
            for bank, lo, hi in d.cutouts:
                print(bank, lo, hi, file=f)
            for bank in (-1, 1):
                ops = d.openings[bank]
                print(len(ops), file=f)
                for lo, hi in ops:
                    print(lo, hi, file=f)
            print(len(d.solids), file=f)
            for s in d.solids:
                print(*s, file=f)

        # 2. Boxes
        print(len(boxes), file=f)
        for name, box in boxes:
            print(_safe_token(name), *box, file=f)

        # 3. Fixed cables (including any fittings on fixed records)
        fixed_parts = []
        for name, rec in fixed.items():
            if not rec.get("points"):
                continue
            for item in (rec, *rec.get("fittings", ())):
                pts = cc.clean(item["points"])
                segs = list(cc.pieces(pts, item["fillet_radius"]))
                if segs:
                    fixed_parts.append((item["diameter"] / 2, segs))
        print(len(fixed_parts), file=f)
        for rad, segs in fixed_parts:
            print(rad, len(segs), file=f)
            for _, a, b, err in segs:
                print(*a, *b, err, file=f)

        # 4. Wires
        print(len(wires), file=f)
        for w in wires:
            name = w["wire_number"]
            ceil_z = w.get("routing_ceiling_mm")
            if ceil_z is None or not isfinite(ceil_z):
                ceil_z = 1e9
            stems = []
            for side, dev_key in (("start", "from_device"), ("end", "to_device")):
                pin = w[side]
                axis = w.get(side + "_direction")
                dev = w.get(dev_key)
                housing = search.ar.terminal_box(pin, dev, boxes, w["diameter"] / 2)
                try:
                    tip = search.ar.terminal_stem(
                        pin, dev, housing, axis, w["fillet_radius"], w["diameter"] / 2, boxes, ducts
                    )
                except ValueError:
                    tip = pin
                stems.append(tip)
            print(
                _safe_token(name),
                w["diameter"],
                w["fillet_radius"],
                ceil_z,
                *w["start"],
                *w["end"],
                *(w.get("start_direction") or (0.0, 0.0, 0.0)),
                *(w.get("end_direction") or (0.0, 0.0, 0.0)),
                *stems[0],
                *stems[1],
                _safe_token(w.get("from_device")),
                _safe_token(w.get("to_device")),
                file=f,
            )
            allowed = w.get("allowed_ducts")
            if isinstance(allowed, str):
                allowed = allowed.split("+")
            allowed_ids = [duct_idx[n] for n in (allowed or ()) if n in duct_idx]
            print(len(allowed_ids), *allowed_ids, file=f)

            dp = w.get("duct_path")
            if isinstance(dp, str):
                dp = dp.split("+")
            dp_ids = [duct_idx[n] for n in (dp or ()) if n in duct_idx]
            print(len(dp_ids), *dp_ids, file=f)

            fit = w.get("inline_fitting")
            if fit:
                side_id = 0 if fit["side"] == "start" else 1
                print(1, side_id, fit["length"], fit["radius"], fit["reach"], file=f)
            else:
                print(0, file=f)

            for side in ("start", "end"):
                side_leads = leads[name][side]
                print(len(side_leads), file=f)
                for item in side_leads:
                    pts = item["points"]
                    print(
                        duct_idx[item["duct_name"]],
                        item["tier"],
                        item["skipped"],
                        item["outside_x"],
                        item["exposed_len"],
                        item["base_cost"],
                        len(pts),
                        file=f,
                    )
                    for p in pts:
                        print(*p, file=f)

        # 5. Optional warm-start routes
        if warm_start:
            wire_idx = {w["wire_number"]: i for i, w in enumerate(wires)}
            warm_items = [
                (wire_idx[n], r)
                for n, r in warm_start.items()
                if n in wire_idx and r.get("points")
            ]
            print(len(warm_items), file=f)
            for wid, r in warm_items:
                pts = cc.clean(r["points"])
                fittings = r.get("fittings") or ()
                has_f = 1 if fittings else 0
                print(wid, len(pts), has_f, file=f)
                for p in pts:
                    print(*p, file=f)
                if has_f:
                    ft = fittings[0]
                    print(
                        *ft["points"][0],
                        *ft["points"][1],
                        *ft["center"],
                        ft["diameter"] / 2,
                        file=f,
                    )
        else:
            print(0, file=f)


def _parse_solution(path, wires, ducts, boxes, fixed):
    by_name = {w["wire_number"]: w for w in wires}
    tokens = path.read_text().split()
    it = iter(tokens)
    n_wires = int(next(it))
    raw_routes = {}
    for _ in range(n_wires):
        name = next(it)
        n_pts = int(next(it))
        has_fit = int(next(it))
        if n_pts == 0:
            continue
        pts = [(float(next(it)), float(next(it)), float(next(it))) for _ in range(n_pts)]
        fit_rec = None
        if has_fit:
            ax, ay, az = float(next(it)), float(next(it)), float(next(it))
            bx, by, bz = float(next(it)), float(next(it)), float(next(it))
            cx, cy, cz = float(next(it)), float(next(it)), float(next(it))
            frad = float(next(it))
            fit_rec = dict(
                points=[(ax, ay, az), (bx, by, bz)],
                diameter=2.0 * frad,
                fillet_radius=0.0,
                center=(cx, cy, cz),
            )
        raw_routes[name] = (pts, fit_rec)

    # Strictly verify every route against Python capsule_check & inline_fitting
    occ = pack.make_occupancy(fixed)
    verified = {}
    for w in wires:
        name = w["wire_number"]
        if name not in raw_routes:
            continue
        pts, fit_rec = raw_routes[name]
        pts = cc.clean(pts)
        f = w["fillet_radius"]
        r = w["diameter"] / 2
        try:
            seg = list(cc.pieces(pts, f))
        except ValueError:
            continue
        if occ.hits(seg, r, 0.0, first=True):
            continue
        if not search.stays_in_ducts(seg, ducts) or search.crossed_covers(seg, ducts):
            continue
        if any(cc.geometry(pts, w, ducts, boxes, f, segments=seg, check_self=True)[1:]):
            continue
        rec = dict(
            points=pts,
            diameter=w["diameter"],
            fillet_radius=f,
        )
        if w.get("inline_fitting"):
            # Re-verify sleeve with Python inline_fitting.place if needed
            if fit_rec is not None:
                fseg = list(cc.pieces(fit_rec["points"], 0.0))
                if occ.hits(fseg, fit_rec["diameter"] / 2, 0.001, first=True):
                    fit_rec = None
            if fit_rec is None:
                fit_rec = inline_fitting.place(w, pts, ducts, boxes, occ)
            if fit_rec is None:
                continue
            rec["fittings"] = [fit_rec]
            rec["splice_center_mm"] = fit_rec["center"]
            occ.add(name, list(cc.pieces(fit_rec["points"], 0.0)), fit_rec["diameter"] / 2)
        occ.add(name, seg, r)
        verified[name] = rec
    return verified


def _live_leads_worker(args):
    mw, existing = args
    ducts, boxes, live_occ = pack.worker_ducts, pack.worker_boxes, pack.occupancy
    boxes_by_tag = dict(boxes)
    r = mw["diameter"] / 2
    f = mw["fillet_radius"]
    out = {}
    for side in ("start", "end"):
        raw = [(item["duct_name"], item["points"]) for item in existing[side]]
        row = front_approach.preferred_row(mw, side, ducts)
        clear_existing = 0
        for item in existing[side]:
            pts = item["points"]
            if len(pts) < 2:
                continue
            try:
                seg = list(cc.pieces(pts[:-1] if len(pts) >= 3 else pts, f))
            except ValueError:
                continue
            if not live_occ.hits(seg, r, 0.0, first=True):
                clear_existing += 1
                if clear_existing >= 36:
                    break
        box = boxes_by_tag.get(mw["from_device" if side == "start" else "to_device"])
        if row and box and mw.get("routing_ceiling_mm") is not None:
            raw.extend(
                front_approach.visible_leads(
                    mw, side, row, box, ducts, boxes, live_occ, mw["routing_ceiling_mm"]
                )
            )
        # Always include lateral receivers (e.g. side-facing pins escaping into perpendicular duct!)
        for d in lateral_access.lateral_receivers(mw, side, ducts):
            raw.extend(lateral_access.lateral_leads(mw, side, d, ducts, boxes, live_occ))
        if clear_existing < 36:
            for d in search.receiving_ducts(mw, side, ducts):
                raw.extend(facing_access.facing_leads(mw, side, d, ducts, boxes, live_occ))
        out[side] = _dedup_and_score_leads(mw, side, raw, ducts, max_leads=200)
    return mw["wire_number"], out


def route_all(wires, ducts, boxes, fixed, *, report=None):
    """Route all small wires jointly using the C++17 3D PathFinder engine."""
    t0 = time.perf_counter()
    if not wires:
        return {}
    wires = sorted(wires, key=lambda w: (w["start"], w["end"]))
    search.terminal_spreads(wires)
    exe = build_engine()
    leads = build_lead_bank(wires, ducts, boxes, fixed)
    t1 = time.perf_counter()
    print(
        f"PathFinder lead bank: {t1 - t0:.2f}s for {len(wires)} circuits "
        f"({sum(len(v['start']) + len(v['end']) for v in leads.values())} leads)",
        flush=True,
    )

    archive = []
    refreshed_neighbors = set()

    def run_portfolio(current_leads, *, warm_starts=None, n_seeds=4, time_cap=10.5, seed_offset=0):
        n_par = max(1, min(n_seeds, os.cpu_count() or 1))
        if len(wires) <= 8:
            n_par = 1
        bases = warm_starts if warm_starts else [None]
        with tempfile.TemporaryDirectory(prefix="cabinet-pf-") as tmp:
            tmp_dir = Path(tmp)
            inps = []
            for bi, ws in enumerate(bases):
                inp = tmp_dir / f"problem_{bi}.txt"
                _write_problem(inp, wires, ducts, boxes, fixed, current_leads, warm_start=ws)
                inps.append(inp)

            def _run_seed(idx):
                seed = seed_offset + idx
                inp = inps[idx % len(inps)]
                outp = tmp_dir / f"solution_{seed}.txt"
                p = subprocess.run(
                    [str(exe), str(inp), str(outp), str(seed), str(time_cap)],
                    capture_output=True,
                    text=True,
                    check=True,
                )
                sol = _parse_solution(outp, wires, ducts, boxes, fixed)
                return seed, sol, p.stderr

            candidates = []
            if n_par == 1:
                candidates.append(_run_seed(0))
            else:
                with ThreadPoolExecutor(max_workers=n_par) as pool:
                    futs = [pool.submit(_run_seed, s) for s in range(n_par)]
                    for f in as_completed(futs):
                        candidates.append(f.result())

            for _, sol, _ in candidates:
                archive.append(sol)

            def _hairpin_score(sol):
                cnt = 0
                tot = 0.0
                for rec in sol.values():
                    pts = rec.get("points") or []
                    if len(pts) < 4:
                        continue
                    for d in ducts:
                        b, ax = d.box, d.axis
                        run = []
                        for pt in pts:
                            if b[0] <= pt[0] <= b[3] and b[1] <= pt[1] <= b[4] and b[2] <= pt[2] <= b[5]:
                                run.append(pt[ax])
                            else:
                                if len(run) >= 3:
                                    bt = sum(abs(v - u) for u, v in zip(run, run[1:])) - abs(run[-1] - run[0])
                                    if bt > 20.0:
                                        cnt += 1
                                        tot += bt
                                run = []
                        if len(run) >= 3:
                            bt = sum(abs(v - u) for u, v in zip(run, run[1:])) - abs(run[-1] - run[0])
                            if bt > 20.0:
                                cnt += 1
                                tot += bt
                return (cnt, round(tot, 1))

            ranked = sorted(
                candidates,
                key=lambda item: (
                    -len(item[1]),
                    _hairpin_score(item[1]),
                    front_approach.solution_rank(item[1], wires, ducts),
                    item[0],
                ),
            )
            best_seed, best_sol, _ = ranked[0]
            counts = sorted((s, len(sol)) for s, sol, _ in candidates)
            print(
                f"  C++ portfolio ({n_par} seeds): {counts} -> winner seed={best_seed} ({len(best_sol)}/{len(wires)})",
                flush=True,
            )
            if len(best_sol) < len(wires) and len(archive) > 1:
                from route_portfolio import merge

                selector = pack.build_selector(tmp_dir)
                merged = merge(
                    wires,
                    ducts,
                    fixed,
                    best_sol,
                    archive,
                    selector=selector,
                )
                if front_approach.solution_rank(merged, wires, ducts) < front_approach.solution_rank(
                    best_sol, wires, ducts
                ):
                    print(
                        f"  Portfolio C++ merge improved: {len(best_sol)} -> {len(merged)}/{len(wires)}",
                        flush=True,
                    )
                    best_sol = merged
                    archive.append(merged)
            # Also collect top-2 distinct solutions for multi-base warm-start
            distinct_top = [best_sol]
            best_miss = frozenset(w["wire_number"] for w in wires if w["wire_number"] not in best_sol)
            for _, sol, _ in ranked[1:]:
                if len(sol) >= len(best_sol) - 1:
                    m = frozenset(w["wire_number"] for w in wires if w["wire_number"] not in sol)
                    if m != best_miss:
                        distinct_top.append(sol)
                        break
            return best_sol, distinct_top

    def refresh_live_leads(missing_wires, base_result):
        t_live = time.perf_counter()
        target_names = {mw["wire_number"] for mw in missing_wires}
        tight_devs = set()
        for mw in missing_wires:
            for side, dkey in (("start", "from_device"), ("end", "to_device")):
                dvec = mw.get(side + "_direction") or (0, 0, 0)
                if dvec[2] > 0.9 or abs(dvec[0]) > 0.9:
                    tight_devs.add(mw[dkey])
        if tight_devs:
            for w in wires:
                wn = w["wire_number"]
                if wn in target_names or wn in refreshed_neighbors or w.get("inline_fitting"):
                    continue
                for side, dkey in (("start", "from_device"), ("end", "to_device")):
                    dvec = w.get(side + "_direction") or (0, 0, 0)
                    if w[dkey] in tight_devs and (dvec[2] > 0.9 or abs(dvec[0]) > 0.9):
                        target_names.add(wn)
                        refreshed_neighbors.add(wn)
        target_wires = [w for w in wires if w["wire_number"] in target_names]
        live_records = {**fixed, **base_result}
        jobs = [(tw, leads[tw["wire_number"]]) for tw in target_wires]
        workers = min(8, len(jobs), os.cpu_count() or 1)
        if workers > 1:
            with ProcessPoolExecutor(
                workers, initializer=pack.initialize, initargs=(ducts, boxes, live_records)
            ) as pool:
                for mn, updated in pool.map(_live_leads_worker, jobs):
                    leads[mn] = updated
        else:
            pack.initialize(ducts, boxes, live_records)
            for mn, updated in (_live_leads_worker(job) for job in jobs):
                leads[mn] = updated
        print(
            f"  Live leads built for {len(target_wires)} wires in {time.perf_counter() - t_live:.2f}s",
            flush=True,
        )

    result, top_bases = run_portfolio(leads, n_seeds=4, time_cap=10.5, seed_offset=0)
    for retry_idx in range(3):
        missing = [w for w in wires if w["wire_number"] not in result]
        if not missing:
            break
        print(
            f"PathFinder warm-start retry {retry_idx + 1} for {len(missing)} missing: "
            f"{[w['wire_number'] for w in missing]}",
            flush=True,
        )
        refresh_live_leads(missing, result)
        retry, next_bases = run_portfolio(
            leads,
            warm_starts=top_bases,
            n_seeds=4,
            time_cap=(8.5, 7.5, 6.5)[retry_idx],
            seed_offset=10 * (retry_idx + 1),
        )
        prev_n = len(result)
        if front_approach.solution_rank(retry, wires, ducts) < front_approach.solution_rank(
            result, wires, ducts
        ):
            result = retry
            top_bases = next_bases
        if len(result) <= prev_n and retry_idx >= 1:
            break

    elapsed = time.perf_counter() - t0
    print(
        f"PathFinder completed in {elapsed:.2f}s: {len(result)} / {len(wires)} installed",
        flush=True,
    )
    if report is not None:
        report.update(
            requested=len(wires),
            engine="cpp_pathfinder",
            elapsed_s=round(elapsed, 3),
            stages=[dict(stage="pathfinder", connected=sorted(result))],
            remaining={
                w["wire_number"]: [] for w in wires if w["wire_number"] not in result
            },
        )
    return result
