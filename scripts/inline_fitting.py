"""Reserve a straight sleeve on a finite factory pigtail using its actual outside dimensions."""

from math import asin, dist

import capsule_check as cc


def place(wire, path, ducts, boxes, occupied, traffic=None):
    spec = wire["inline_fitting"]
    length = spec["length"]
    radius = spec["radius"]
    fillet = wire["fillet_radius"]
    best = None
    best_cost = None
    probe = dict(wire, diameter=2 * radius)
    points = cc.clean(path)
    if spec["side"] == "end":
        points.reverse()
    # Track arc distances so the sleeve's own wire is ignored locally, while
    # a distinct leg of the same conductor still occupies space.
    pieces = list(cc.pieces(points, fillet))
    stations = [0.0]
    for _, a, b, err in pieces:
        chord = dist(a, b)
        length_mm = 2 * fillet * asin(min(1.0, chord / (2 * fillet))) if err else chord
        stations.append(stations[-1] + length_mm)
    jacket = wire["diameter"] / 2
    for i, (_, a, b, err) in enumerate(pieces):
        distance = stations[i]
        if distance > spec["reach"]:
            break
        if err:
            continue
        chord = stations[i + 1] - distance
        direction = tuple((v - u) / chord for u, v in zip(a, b))
        margin = 1.5 + length / 2
        station = margin
        while (
            station <= chord - margin
            and distance + station + length / 2 < spec["reach"]
        ):
            center = cc.along(a, direction, station)
            ends = [cc.along(center, direction, sg * length / 2) for sg in (-1, 1)]
            segments = list(cc.pieces(ends, 0.0))
            cost = (
                traffic(segments, radius) if traffic else 0.0,
                not any(cc.clip(*ends, d.box) == (0.0, 1.0) for d in ducts),
                distance + station,
            )
            if (
                (best_cost is None or cost < best_cost)
                and not occupied.hits(
                    segments, radius, 0.001, first=True, ignore=wire["wire_number"]
                )
                and not _crosses_own_jacket(
                    segments[0],
                    radius + jacket,
                    distance + station,
                    length,
                    pieces,
                    stations,
                )
                and not any(
                    cc.geometry(ends, probe, ducts, boxes, 0.0, segments=segments)[1:]
                )
            ):
                best_cost, best = (
                    cost,
                    dict(
                        points=ends,
                        diameter=2 * radius,
                        fillet_radius=0.0,
                        center=center,
                    ),
                )
                if cost[:2] == (0.0, False):
                    return best
            station += 2.0
    return best


def _crosses_own_jacket(sleeve, clearance, center, length, pieces, stations):
    bound, a, b, _ = sleeve
    within = length / 2 + 2 * clearance
    for i, (box, c, d, error) in enumerate(pieces):
        if stations[i] <= center + within and stations[i + 1] >= center - within:
            continue
        threshold = clearance - error - 1e-8
        if threshold > 0 and cc.nearby(bound, box, threshold):
            if cc.segment_distance2(a, b, c, d) < threshold**2:
                return True
    return False
