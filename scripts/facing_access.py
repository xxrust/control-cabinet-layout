"""Resolve a crowded facing comb by sampling more physical lead profiles."""

from itertools import product
from math import floor

import capsule_check as cc
import harness_search as search


def facing_leads(wire, side, duct, ducts, boxes, occupied):
    """Keep the terminal tangent and check each approach against current occupancy."""
    pin, direction = wire[side], wire[side + "_direction"]
    axis, normal = duct.axis, duct.side
    if duct not in search.receiving_ducts(
        wire, side, ducts
    ) or not search.ar.faces_bank(pin, direction, duct):
        return []
    name = wire["wire_number"]
    radius, bend = wire["diameter"] / 2, wire["fillet_radius"]
    bank = 1 if pin[normal] > duct.center else -1
    half_width = (duct.box[normal + 3] - duct.box[normal]) / 2
    gap = bank * (pin[normal] - duct.center) - half_width
    device = wire["from_device" if side == "start" else "to_device"]
    housing = search.ar.terminal_box(pin, device, boxes, radius)
    face = housing[normal + (3 if bank < 0 else 0)] if housing else pin[normal]
    clearance = max(0.0, (face - pin[normal]) * direction[normal])
    stem_min = clearance + bend + 0.55
    lip_min = bend + 0.6
    if gap <= stem_min + lip_min:
        return []
    stations = duct.entry_stations(pin[axis], radius, bank)
    if not stations:
        return []
    max_shift = abs(stations[0] - pin[axis]) + 2 * duct.pitch
    stations = [u for u in stations if abs(u - pin[axis]) <= max_shift]
    depth_step = max(0.35, min(0.6, radius / 2))
    levels = [
        duct.shift + 24.65 + i * depth_step for i in range(1 + floor(16.7 / depth_step))
    ]
    channel = duct.channel_half_width(radius)
    lanes = [bank * (channel - i * 1.5) for i in range(1 + floor(2 * channel / 1.5))]
    lanes = [lane for lane in lanes if bank * (bank * half_width - lane) >= bend + 0.55]
    ceiling = wire.get("routing_ceiling_mm", float("inf"))
    stub = dict(
        wire,
        start=pin,
        end=pin,
        start_direction=direction,
        end_direction=direction,
        from_device=device,
        to_device=device,
    )
    phases = (None, (0.0, 0.8), (0.9, 0.0), (0.25, 0.8), (0.8, 0.25))
    stems = [stem_min + add for add in (0.0, 2.0, 4.0, 7.0)]
    lips = [lip_min + add for add in (0.0, 1.6, 3.5, 5.5, 8.5)]
    leads = []
    for station, height, lane in product(stations, levels, lanes):
        if max(pin[2], height) + radius > ceiling:
            continue
        inside = duct.point(station, lane, height)
        lip = duct.point(station, bank * (half_width + lip_min), height)
        tangent = list(cc.pieces([lip, inside], 0.0))
        if occupied.hits(
            tangent, radius, 0, first=True, ignore=name
        ) or cc.wall_problem(duct, [lip, inside], tangent, radius, bend, True, False):
            continue
        accepted = 0
        for length, reach, phase in product(stems, lips, phases):
            available = gap - length - reach
            if available <= 1.0:
                continue
            nose = cc.along(pin, direction, length)
            lip = duct.point(station, bank * (half_width + reach), height)
            points = [pin, nose]
            if phase is not None:
                intermediate = list(cc.along(nose, direction, available * 0.45))
                intermediate[axis] += phase[0] * (station - pin[axis])
                intermediate[2] += phase[1] * (height - pin[2])
                points.append(tuple(intermediate))
            points = cc.clean([*points, lip, inside])
            try:
                segments = list(cc.pieces(points, bend))
            except ValueError:
                continue
            if occupied.hits(segments, radius, 0, first=True, ignore=name):
                continue
            if any(
                cc.geometry(points, stub, ducts, boxes, bend, segments=segments)[1:]
            ):
                continue
            hit = search.ar.first_entry(segments, ducts)
            if (
                not hit
                or hit[0] is not duct
                or search.crossed_covers(segments, ducts)
                or abs(hit[2][normal] - gap) > 1e-7
                or abs(hit[2][axis] - abs(station - pin[axis])) > 1e-7
            ):
                continue
            leads.append((duct.name, points))
            accepted += 1
            if accepted == 2:
                break
    return leads
