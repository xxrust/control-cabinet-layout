"""Explicit electrical craft metadata schema and bundle curtain geometry helpers."""

from math import dist

import autoroute as ar
import capsule_check as cc

EMC_CLASSES = ("E0_PE", "E1_POWER", "E2_CONTROL", "E3_SENSITIVE")
Z_LAYER_BANDS = ("L1_BOTTOM_BACKPLATE", "L2_MID_CONTROL", "L3_FRONT_CABLE")
FORM_FACTORS = (
    "LOOSE_CORE",
    "PREFABRICATED_HARNESS",
    "JACKETED_CABLE",
    "SHIELDED_PAIR",
)

# Default preferred duct-local height (aligned to PathFinder LEVELS lattice)
# so sibling wires in a bundle snap cleanly onto the exact same Z layer.
LAYER_PREFERRED_COMB_H = {
    "L1_BOTTOM_BACKPLATE": 28.36,  # 15.76 mm above backplate (bottom of comb)
    "L2_MID_CONTROL": 33.98,       # 21.38 mm above backplate (middle of comb)
    "L3_FRONT_CABLE": 39.60,       # 27.00 mm above backplate (front of comb)
}


def infer_wire_craft(wire, schedule_row=None, binding_wire=None, explicit=None):
    """Return validated explicit craft metadata for a wire/cable.

    Reads explicit project metadata first; fills missing fields deterministically
    from voltage_domain, diameter, and endpoints so legacy projects remain compatible.
    """
    row = schedule_row or {}
    bw = binding_wire or {}
    exp = dict(explicit or {})

    domain = exp.get("electrical_domain") or row.get("voltage_domain") or "DC_24V"
    kind = bw.get("kind") or ""
    diam = float(wire.get("diameter", 2.0))
    from_dev = wire.get("from_device") or row.get("from_device") or ""
    to_dev = wire.get("to_device") or row.get("to_device") or ""

    # 1. EMC class
    emc = exp.get("emc_class")
    if not emc:
        if domain == "PE":
            emc = "E0_PE"
        elif domain.startswith("AC_") or "MOT" in (row.get("signal") or "").upper() or "J_MOT" in (from_dev, to_dev):
            emc = "E1_POWER"
        elif domain in ("ETHERNET", "SIGNAL") or kind in ("ethernet", "factory_head_cable", "optical"):
            emc = "E3_SENSITIVE"
        else:
            emc = "E2_CONTROL"
    if emc not in EMC_CLASSES:
        raise ValueError(f"Unknown emc_class: {emc!r}")

    # 2. Form factor
    form = exp.get("form_factor")
    if not form:
        if kind == "harness":
            form = "PREFABRICATED_HARNESS"
        elif diam > 4.0 or kind in ("ethernet", "factory_head_cable", "bundle"):
            form = "JACKETED_CABLE"
        elif row.get("requires_shield") in ("true", "True", "1", True):
            form = "SHIELDED_PAIR"
        else:
            form = "LOOSE_CORE"
    if form not in FORM_FACTORS:
        raise ValueError(f"Unknown form_factor: {form!r}")

    # 3. Z-layer band & install phase
    z_band = exp.get("z_layer_band")
    if not z_band:
        if form in ("PREFABRICATED_HARNESS", "JACKETED_CABLE"):
            z_band = "L3_FRONT_CABLE"
        elif emc in ("E0_PE", "E1_POWER"):
            z_band = "L1_BOTTOM_BACKPLATE"
        else:
            z_band = "L2_MID_CONTROL"
    if z_band not in Z_LAYER_BANDS:
        raise ValueError(f"Unknown z_layer_band: {z_band!r}")

    install_phase = exp.get("install_phase")
    if install_phase is None:
        if emc == "E0_PE":
            install_phase = 1
        elif emc == "E1_POWER" and form == "LOOSE_CORE":
            install_phase = 1
        elif form == "LOOSE_CORE" and emc == "E2_CONTROL":
            install_phase = 3
        elif form in ("SHIELDED_PAIR", "LOOSE_CORE") and emc == "E3_SENSITIVE":
            install_phase = 4
        else:
            install_phase = 5

    # 4. Bundle group: wires sharing a multi-pin bulkhead or power port form a co-planar bundle.
    bundle = exp.get("bundle_group")
    if not bundle and form == "LOOSE_CORE":
        for dev in (from_dev, to_dev):
            if dev.startswith("J_"):
                bundle = f"{dev}_{emc}"
                break

    return dict(
        electrical_domain=domain,
        emc_class=emc,
        form_factor=form,
        z_layer_band=z_band,
        install_phase=int(install_phase),
        bundle_group=bundle,
        field_device_group=exp.get("field_device_group"),
    )


def exterior_polyline(points, fillet_radius, ducts, side="start"):
    """Return sampled points along the exterior lead from terminal to first duct entry."""
    pts = cc.clean(points)
    if len(pts) < 2:
        return []
    segs = list(cc.pieces(pts, fillet_radius))
    hit = ar.first_entry(segs, ducts, reverse=(side == "end"))
    if not hit:
        return []
    _, entry_pt, _ = hit
    ordered = list(reversed(segs)) if side == "end" else segs
    out = []
    for _, a, b, _ in ordered:
        if side == "end":
            a, b = b, a
        if not out:
            out.append(a)
        # Check if entry_pt lies on this segment
        seg_len = dist(a, b)
        if seg_len > 1e-9:
            da = dist(a, entry_pt)
            db = dist(b, entry_pt)
            if abs(da + db - seg_len) <= 1e-4:
                if dist(out[-1], entry_pt) > 1e-4:
                    out.append(entry_pt)
                break
        if dist(out[-1], b) > 1e-4:
            out.append(b)
    return out


def _sample_polyline(poly, fractions):
    """Sample a polyline at normalized arc-length fractions in [0, 1]."""
    if len(poly) < 2:
        return []
    cum = [0.0]
    for a, b in zip(poly, poly[1:]):
        cum.append(cum[-1] + dist(a, b))
    total = cum[-1]
    if total < 1e-6:
        return [poly[0]] * len(fractions)
    samples = []
    for frac in fractions:
        target = max(0.0, min(total, frac * total))
        for i in range(len(cum) - 1):
            if cum[i] <= target <= cum[i + 1] + 1e-9:
                span = cum[i + 1] - cum[i]
                t = (target - cum[i]) / span if span > 1e-9 else 0.0
                a, b = poly[i], poly[i + 1]
                samples.append(tuple(a[k] + t * (b[k] - a[k]) for k in range(3)))
                break
    return samples


def bundle_curtain_obstacles(wires, routes, ducts, craft_by_wire, *, pad=0.4):
    """Build non-penetrable curtain capsules between sibling exterior leads of each bundle.

    Prevents any foreign cable (e.g. Ethernet) from weaving through the middle of
    a multi-wire bundle (e.g. J_AC L/N/PE).
    """
    by_wire = {w["wire_number"]: w for w in wires}
    groups = {}
    for name, rec in routes.items():
        if not rec.get("points") or name not in by_wire:
            continue
        meta = craft_by_wire.get(name, {})
        bg = meta.get("bundle_group")
        if not bg:
            continue
        w = by_wire[name]
        for side, dkey in (("start", "from_device"), ("end", "to_device")):
            dev = w.get(dkey, "")
            if not dev.startswith("J_"):
                continue
            ext = exterior_polyline(rec["points"], w["fillet_radius"], ducts, side=side)
            if len(ext) >= 2 and dist(ext[0], ext[-1]) > 5.0:
                groups.setdefault((bg, dev), []).append((name, w["diameter"], ext))

    obstacles = {}
    fracs = (0.12, 0.28, 0.44, 0.60, 0.76, 0.90)
    for (bg, dev), members in sorted(groups.items()):
        if len(members) < 2:
            continue
        # Order members spatially along X (or primary spread axis)
        xs = [m[2][0][0] for m in members]
        ys = [m[2][0][1] for m in members]
        axis = 0 if (max(xs) - min(xs)) >= (max(ys) - min(ys)) else 1
        members.sort(key=lambda m: m[2][0][axis])
        for i in range(len(members) - 1):
            n1, d1, poly1 = members[i]
            n2, d2, poly2 = members[i + 1]
            s1 = _sample_polyline(poly1, fracs)
            s2 = _sample_polyline(poly2, fracs)
            diam = max(d1, d2) + pad
            for k, (p, q) in enumerate(zip(s1, s2)):
                if dist(p, q) < 0.5:
                    continue
                # Pull endpoints inward slightly so we don't protrude past the outer wires
                obstacles[f"CURTAIN_{bg}_{i}_{k}"] = dict(
                    points=[p, q],
                    diameter=diam,
                    fillet_radius=0.0,
                )
    return obstacles


def l3_trunk_reserve_obstacles(ducts, *, z_center=27.5, diameter=9.0, end_margin=18.0):
    """Reserve the upper front L3 duct corridor during Phase 1 (L1 backplate-layer) routing.

    Uses three parallel bars across the duct width so L1 strong-power wires stay genuinely
    seated against the backplate bottom of each duct (z <= ~16 mm) instead of drifting up
    into the L3 bulk-cable front corridor.
    """
    obstacles = {}
    for d in ducts:
        lo = d.start + end_margin
        hi = d.end - end_margin
        if hi <= lo:
            continue
        for idx, lane in enumerate((-6.0, 0.0, 6.0)):
            p0 = d.point(lo, lane, z_center)
            p1 = d.point(hi, lane, z_center)
            obstacles[f"L3_RESERVE_{d.name}_{idx}"] = dict(
                points=[p0, p1],
                diameter=diameter,
                fillet_radius=0.0,
            )
    return obstacles
