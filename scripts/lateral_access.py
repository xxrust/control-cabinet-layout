"""Validate alternate teeth reached by a side-facing terminal and a short drop."""

from itertools import product
from math import dist, floor

import capsule_check as cc
import harness_search as search


def lateral_receivers(wire, side, ducts):
    """List nearby banks parallel to the terminal's insertion direction."""
    pin, direction = wire[side], wire[side + "_direction"]
    allowed = wire.get("allowed_ducts")
    itinerary = wire.get("duct_path")
    if isinstance(allowed, str):
        allowed = allowed.split("+")
    if isinstance(itinerary, str):
        itinerary = itinerary.split("+")
    permitted = [duct for duct in ducts if allowed is None or duct.name in allowed]
    required = itinerary[0 if side == "start" else -1] if itinerary else None
    choices = [
        duct
        for duct in permitted
        if abs(direction[duct.axis]) >= 0.99
        and duct.start <= pin[duct.axis] <= duct.end
        and not duct.box[duct.side] <= pin[duct.side] <= duct.box[duct.side + 3]
        and wire["diameter"] <= duct.slot_width - 0.2
    ]

    def gap(duct):
        normal = duct.side
        return max(
            duct.box[normal] - pin[normal], pin[normal] - duct.box[normal + 3], 0
        )

    # Measure against the actual facing banks before applying the itinerary.
    # A route's recorded duct sequence can narrow the authorized receivers.
    facing = [duct for duct in permitted if search.ar.faces_bank(pin, direction, duct)]
    nearest = min(map(gap, facing or choices), default=0)
    choices = [
        duct
        for duct in choices
        if (required is None or duct.name == required)
        and gap(duct) <= nearest + 2 * duct.pitch
    ]
    return sorted(choices, key=lambda d: search.ar.distance_to_duct(pin, d))


def lateral_entry(wire, side, segments, ducts, *, reverse=None):
    """Check the rounded approach of any candidate against the local access rule."""
    if not segments:
        return False
    if reverse is None:
        reverse = side == "end"
    hit = search.ar.first_entry(segments, ducts, reverse)
    if not hit or hit[0] not in lateral_receivers(wire, side, ducts):
        return False
    duct, point, travel = hit
    axis, normal = duct.axis, duct.side
    pin, direction = wire[side], wire[side + "_direction"]
    bank = 1 if pin[normal] > duct.center else -1
    face = duct.box[normal + (3 if bank > 0 else 0)]
    port = cc.socket_segment(segments, tuple(pin), tuple(direction))
    expected = segments[-1 if reverse else 0]
    along_axis = (point[axis] - pin[axis]) * direction[axis]
    return (
        port is expected
        and abs(point[normal] - face) <= 1e-7
        and duct.admits(point[axis], wire["diameter"] / 2, bank)
        and 0 <= along_axis <= 4 * duct.pitch
        and travel[axis] <= along_axis + 1e-7
        and travel[normal] <= abs(point[normal] - pin[normal]) + 1e-7
        and not search.crossed_covers(segments, ducts)
    )


def lateral_leads(wire, side, duct, ducts, boxes, occupied):
    """Generate collision-checked approaches without extending the exterior sideways."""
    if duct not in lateral_receivers(wire, side, ducts):
        return []
    pin, direction = wire[side], wire[side + "_direction"]
    axis, normal = duct.axis, duct.side
    sign = 1 if direction[axis] > 0 else -1
    bank = 1 if pin[normal] > duct.center else -1
    radius, bend = wire["diameter"] / 2, wire["fillet_radius"]
    device = wire["from_device" if side == "start" else "to_device"]
    housing = search.ar.terminal_box(pin, device, boxes, radius)
    face = housing[axis + (3 if sign > 0 else 0)] if housing else pin[axis]
    reach = max(0.0, sign * (face - pin[axis])) + bend + radius
    station_hint = pin[axis] + sign * reach
    standoff = bend + 1.0
    half_width = (duct.box[normal + 3] - duct.box[normal]) / 2
    room = bank * (pin[normal] - duct.center) - half_width
    if room <= 2 * bend + 1.0 or reach > 4 * duct.pitch:
        return []
    stations = [
        u
        for u in duct.entry_stations(station_hint, radius, bank)
        if reach <= sign * (u - pin[axis]) <= 4 * duct.pitch
    ]
    depth_step = max(0.45, min(0.7, radius / 2))
    heights = [
        duct.shift + 24.6 + depth_step * i
        for i in range(1 + floor(16.8 / depth_step + 1e-8))
    ]
    offsets = [standoff + x for x in (0.0, 1.0, 2.0, 3.0, 4.5, 6.5, 8.5)]
    channel_edge = min(6.8, duct.channel_half_width(radius))
    lanes = [bank * channel_edge, 0.0, -bank * channel_edge]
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
    result = []
    for u, z, space, lane in product(stations, heights, offsets, lanes):
        if space + 2 * bend > room or max(pin[2], z) + radius > ceiling:
            continue
        approach = duct.point(u, pin[normal] - duct.center, pin[2])
        edge = duct.point(u, bank * (half_width + space), pin[2])
        mouth = duct.point(u, bank * (half_width + space), z)
        inside = duct.point(u, lane, z)
        path = cc.clean((pin, approach, edge, mouth, inside))
        try:
            segments = list(cc.pieces(path, bend))
        except ValueError:
            continue
        if occupied.hits(segments, radius, 0.0, first=True, ignore=wire["wire_number"]):
            continue
        if any(cc.geometry(path, stub, ducts, boxes, bend, segments=segments)[1:]):
            continue
        if lateral_entry(wire, side, segments, ducts, reverse=False):
            result.append((duct.name, path))
    return result
