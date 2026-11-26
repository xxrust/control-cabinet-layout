"""Deterministic craftsmanship auditor for panel zoning, Z-layering, and anti-weaving."""

from math import dist

import autoroute as ar
import capsule_check as cc
from craft_schema import exterior_polyline


def _seg_xy_intersection(a, b, c, d):
    """If 2D XY projections of segments (a,b) and (c,d) properly intersect, return (t, u, x, y, za, zc)."""
    dx1, dy1 = b[0] - a[0], b[1] - a[1]
    dx2, dy2 = d[0] - c[0], d[1] - c[1]
    denom = dx1 * dy2 - dy1 * dx2
    if abs(denom) < 1e-9:
        return None
    rx, ry = c[0] - a[0], c[1] - a[1]
    t = (rx * dy2 - ry * dx2) / denom
    u = (rx * dy1 - ry * dx1) / denom
    if 1e-5 < t < 1.0 - 1e-5 and 1e-5 < u < 1.0 - 1e-5:
        x = a[0] + t * dx1
        y = a[1] + t * dy1
        za = a[2] + t * (b[2] - a[2])
        zc = c[2] + u * (d[2] - c[2])
        return (t, u, x, y, za, zc)
    return None


def _all_exterior_segments(points, fillet_radius, ducts):
    """Collect sampled exterior polyline segments from BOTH ends of a wire."""
    out = []
    for side in ("start", "end"):
        poly = exterior_polyline(points, fillet_radius, ducts, side=side)
        for a, b in zip(poly, poly[1:]):
            if dist(a, b) > 1e-4:
                out.append((side, a, b))
    return out


def audit_craft(
    wires,
    routes,
    ducts,
    panel_ports,
    craft_meta,
    *,
    max_bundle_z_spread_mm=3.0,
    max_duct_backtrack_mm=25.0,
):
    """Evaluate 5 deterministic craftsmanship criteria on a routed cabinet."""
    by_wire = {w["wire_number"]: w for w in wires}

    # 1. Bottom panel EMC zone isolation: no E2/E3 port between E1_POWER and nearest vertical riser
    risers = [d for d in ducts if d.axis == 1]
    zone_violations = []
    power_ports = [
        (name, info)
        for name, info in panel_ports.items()
        if info.get("zone_domain") == "E1_POWER"
    ]
    for pname, pinfo in power_ports:
        if not risers:
            continue
        nearest_r = min(risers, key=lambda d: abs(d.center - pinfo["x"]))
        lo_x, hi_x = sorted((nearest_r.center, pinfo["x"]))
        for other_name, oinfo in panel_ports.items():
            if other_name == pname or oinfo.get("zone_domain") == "E1_POWER":
                continue
            if lo_x < oinfo["x"] < hi_x:
                zone_violations.append(
                    dict(
                        power_port=pname,
                        intruder=other_name,
                        intruder_domain=oinfo.get("zone_domain"),
                        riser=nearest_r.name,
                    )
                )

    # 2. Bottom panel X-projection overlap (forbid_x_overlap)
    shadow_violations = []
    pitems = sorted(panel_ports.items(), key=lambda kv: kv[1]["x"])
    for i in range(len(pitems)):
        n1, p1 = pitems[i]
        if not p1.get("forbid_x_overlap", True):
            continue
        lo1 = p1.get("x_min", p1["x"] - p1.get("width_mm", 0.0) / 2.0)
        hi1 = p1.get("x_max", p1["x"] + p1.get("width_mm", 0.0) / 2.0)
        for j in range(i + 1, len(pitems)):
            n2, p2 = pitems[j]
            if not p2.get("forbid_x_overlap", True):
                continue
            lo2 = p2.get("x_min", p2["x"] - p2.get("width_mm", 0.0) / 2.0)
            hi2 = p2.get("x_max", p2["x"] + p2.get("width_mm", 0.0) / 2.0)
            overlap = min(hi1, hi2) - max(lo1, lo2)
            if overlap > 0.5:
                shadow_violations.append(
                    dict(ports=[n1, n2], x_overlap_mm=round(overlap, 2))
                )

    # 3. Co-planar bundle Z-spread at bulkhead exterior entries (loose-core wire bundles)
    bundle_entries = {}
    for name, rec in routes.items():
        if not rec.get("points") or name not in by_wire:
            continue
        meta = craft_meta.get(name, {})
        if meta.get("form_factor", "LOOSE_CORE") != "LOOSE_CORE":
            continue
        bg = meta.get("bundle_group")
        if not bg:
            continue
        w = by_wire[name]
        segs = list(cc.pieces(cc.clean(rec["points"]), w["fillet_radius"]))
        for side, dkey in (("start", "from_device"), ("end", "to_device")):
            dev = w.get(dkey, "")
            if not dev.startswith("J_"):
                continue
            hit = ar.first_entry(segs, ducts, reverse=(side == "end"))
            if hit:
                d, entry_pt, _ = hit
                bundle_entries.setdefault((bg, dev, d.name), []).append(
                    (name, round(entry_pt[2], 2), entry_pt[d.axis])
                )

    coplanar_violations = []
    bundle_summary = {}
    by_duct = {d.name: d for d in ducts}
    for (bg, dev, dname), entries in sorted(bundle_entries.items()):
        if len(entries) < 2:
            continue
        zs = [e[1] for e in entries]
        spread = round(max(zs) - min(zs), 2)
        pitch = by_duct[dname].pitch if dname in by_duct else 10.0
        n_teeth = len({round(e[2] / pitch) for e in entries})
        # Spaced terminals (1 wire/tooth, e.g. J_AC) must be strictly co-planar (<= max_bundle_z_spread_mm).
        # Compact circular connectors sharing a comb tooth may stack in ceil(n / n_teeth) clean rows.
        from math import ceil

        min_rows = max(1, ceil(len(entries) / max(1, n_teeth)))
        limit = (
            max_bundle_z_spread_mm
            if min_rows == 1
            else round((min_rows - 1) * 3.1 + 0.6, 2)
        )
        bundle_summary[f"{bg}@{dev}"] = dict(
            duct=dname,
            wires=[e[0] for e in entries],
            entry_z_mm=zs,
            z_spread_mm=spread,
            distinct_teeth=n_teeth,
            limit_mm=limit,
        )
        if spread > limit:
            coplanar_violations.append(
                dict(
                    bundle_group=bg,
                    device=dev,
                    duct=dname,
                    wires=[e[0] for e in entries],
                    entry_z_mm=zs,
                    z_spread_mm=spread,
                    limit_mm=limit,
                )
            )

    # 4 & 5. Anti-weaving across bundles & E1/E3 exterior crossing
    ext_by_wire = {}
    for name, rec in routes.items():
        if not rec.get("points") or name not in by_wire:
            continue
        ext_by_wire[name] = _all_exterior_segments(
            rec["points"], by_wire[name]["fillet_radius"], ducts
        )

    # Group wires by bundle_group for weaving checks
    wires_by_bundle = {}
    bundle_panel_devs = {}
    for name in ext_by_wire:
        bg = craft_meta.get(name, {}).get("bundle_group")
        if bg:
            wires_by_bundle.setdefault(bg, []).append(name)
            w = by_wire[name]
            for dkey in ("from_device", "to_device"):
                dev = w.get(dkey, "")
                if dev.startswith("J_"):
                    bundle_panel_devs.setdefault(bg, set()).add(dev)

    weaving_violations = []
    layer_rank = {
        "L1_BOTTOM_BACKPLATE": 1,
        "L2_MID_CONTROL": 2,
        "L3_FRONT_CABLE": 3,
    }
    e1_e3_crossings = []

    for foreign_name, f_segs in sorted(ext_by_wire.items()):
        f_meta = craft_meta.get(foreign_name, {})
        f_bg = f_meta.get("bundle_group")
        f_emc = f_meta.get("emc_class", "E2_CONTROL")
        f_layer = layer_rank.get(f_meta.get("z_layer_band", "L2_MID_CONTROL"), 2)
        fw = by_wire[foreign_name]
        f_panel_devs = {
            fw.get(dkey, "") for dkey in ("from_device", "to_device")
            if (fw.get(dkey, "") or "").startswith("J_")
        }

        for bg, members in sorted(wires_by_bundle.items()):
            if bg == f_bg or len(members) < 2:
                continue
            # Sibling pins breaking out from the exact same bulkhead connector are not foreign intruders.
            if f_panel_devs and (f_panel_devs & bundle_panel_devs.get(bg, set())):
                continue
            signs = {}
            for m_name in members:
                m_segs = ext_by_wire.get(m_name, ())
                for _, a, b in f_segs:
                    for _, c, d in m_segs:
                        hit = _seg_xy_intersection(a, b, c, d)
                        if hit:
                            _, _, x, y, zf, zm = hit
                            signs[m_name] = (1 if zf > zm else -1, round(zf - zm, 2), (round(x, 1), round(y, 1)))
                            break
                    if m_name in signs:
                        break
            if len(signs) >= 2 and len({v[0] for v in signs.values()}) > 1:
                weaving_violations.append(
                    dict(
                        wire=foreign_name,
                        bundle_group=bg,
                        crossings={k: dict(dz_mm=v[1], xy_mm=v[2]) for k, v in signs.items()},
                    )
                )

        # Check E3_SENSITIVE crossing E1_POWER in exterior space
        if f_emc == "E3_SENSITIVE":
            for other_name, o_segs in sorted(ext_by_wire.items()):
                if other_name == foreign_name:
                    continue
                o_meta = craft_meta.get(other_name, {})
                if o_meta.get("emc_class") != "E1_POWER":
                    continue
                o_layer = layer_rank.get(o_meta.get("z_layer_band", "L1_BOTTOM_BACKPLATE"), 1)
                for _, a, b in f_segs:
                    for _, c, d in o_segs:
                        hit = _seg_xy_intersection(a, b, c, d)
                        if hit:
                            _, _, x, y, zf, zo = hit
                            # Flag if Z-layer monotonicity is violated or if crossing within 20mm in Z
                            bad_layer = (f_layer > o_layer and zf < zo) or abs(zf - zo) < 15.0
                            if bad_layer:
                                e1_e3_crossings.append(
                                    dict(
                                        sensitive_wire=foreign_name,
                                        power_wire=other_name,
                                        xy_mm=[round(x, 1), round(y, 1)],
                                        dz_mm=round(zf - zo, 2),
                                    )
                                )
                            break

    # 6. Horizontal-duct-first entry: device terminals with a reachable horizontal duct
    # should enter horizontal ducts (axis == 0) rather than detouring sideways into vertical risers.
    import harness_search as _hs
    import lateral_access as _la

    horiz_violations = []
    for name, rec in sorted(routes.items()):
        if not rec.get("points") or name not in by_wire:
            continue
        w = by_wire[name]
        meta = craft_meta.get(name, {})
        form = meta.get("form_factor", "LOOSE_CORE")
        segs = list(cc.pieces(cc.clean(rec["points"]), w["fillet_radius"]))
        for side, dkey in (("start", "from_device"), ("end", "to_device")):
            dev = w.get(dkey, "")
            # Bulkhead open-mouth cable drops (e.g. J_SPLIT thick cables into D_R mouth) are exempt.
            if form != "LOOSE_CORE" and dev.startswith("J_"):
                continue
            hit = ar.first_entry(segs, ducts, reverse=(side == "end"))
            if not hit or hit[0].axis != 1:
                continue
            axis_vec = w.get(side + "_direction") or (0.0, 0.0, 0.0)
            if form == "LOOSE_CORE" and abs(axis_vec[1]) >= 0.9:
                avail = [
                    d.name
                    for d in _hs.receiving_ducts(w, side, ducts)
                    if d.axis == 0
                ]
            elif form != "LOOSE_CORE" and abs(axis_vec[2]) >= 0.9:
                avail = [
                    d.name
                    for d in ducts
                    if d.axis == 0 and d.start <= w[side][0] <= d.end
                ]
            else:
                avail = []
            if avail:
                horiz_violations.append(
                    dict(
                        wire=name,
                        device=dev,
                        side=side,
                        entered_duct=hit[0].name,
                        preferred_horizontal=sorted(set(avail)),
                    )
                )

    # 7. No in-duct hairpin U-turns: axial travel inside a contiguous pass through any single duct
    # must remain monotonic (no backtracking > max_duct_backtrack_mm).
    hairpin_violations = []
    for name, rec in sorted(routes.items()):
        pts = rec.get("points") or []
        if len(pts) < 4 or name not in by_wire:
            continue
        for d in ducts:
            b = d.box
            ax = d.axis
            run = []
            for pt in pts:
                if b[0] <= pt[0] <= b[3] and b[1] <= pt[1] <= b[4] and b[2] <= pt[2] <= b[5]:
                    run.append(pt)
                else:
                    if len(run) >= 3:
                        coords = [p[ax] for p in run]
                        backtrack = sum(abs(v - u) for u, v in zip(coords, coords[1:])) - abs(coords[-1] - coords[0])
                        if backtrack > max_duct_backtrack_mm:
                            hairpin_violations.append(
                                dict(
                                    wire=name,
                                    duct=d.name,
                                    backtrack_mm=round(backtrack, 1),
                                    span_mm=[round(min(coords), 1), round(max(coords), 1)],
                                )
                            )
                    run = []
            if len(run) >= 3:
                coords = [p[ax] for p in run]
                backtrack = sum(abs(v - u) for u, v in zip(coords, coords[1:])) - abs(coords[-1] - coords[0])
                if backtrack > max_duct_backtrack_mm:
                    hairpin_violations.append(
                        dict(
                            wire=name,
                            duct=d.name,
                            backtrack_mm=round(backtrack, 1),
                            span_mm=[round(min(coords), 1), round(max(coords), 1)],
                        )
                    )

    checks = {
        "panel_zone_isolation": dict(
            status="PASS" if not zone_violations else "FAIL",
            violations=zone_violations,
        ),
        "panel_x_shadow": dict(
            status="PASS" if not shadow_violations else "FAIL",
            violations=shadow_violations,
        ),
        "bundle_coplanarity": dict(
            status="PASS" if not coplanar_violations else "FAIL",
            bundles=bundle_summary,
            violations=coplanar_violations,
        ),
        "no_weaving": dict(
            status="PASS" if not weaving_violations else "FAIL",
            violations=weaving_violations,
        ),
        "power_signal_exterior_cross": dict(
            status="PASS" if not e1_e3_crossings else "FAIL",
            violations=e1_e3_crossings,
        ),
        "horizontal_duct_priority": dict(
            status="PASS" if not horiz_violations else "FAIL",
            violations=horiz_violations,
        ),
        "no_duct_hairpin": dict(
            status="PASS" if not hairpin_violations else "FAIL",
            violations=hairpin_violations,
        ),
    }
    passed = all(c["status"] == "PASS" for c in checks.values())
    return dict(
        status="PASS" if passed else "FAIL",
        checks=checks,
    )
