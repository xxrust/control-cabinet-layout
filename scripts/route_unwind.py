"""Remove self-overlapping loops inside already connected wiring ducts."""

from math import dist

import capsule_check as cc
import harness_search as search


def covered_link(a, b, ducts):
    covered = 0.0
    for first, last in sorted(span for duct in ducts if (span := cc.clip(a, b, duct.box))):
        if first > covered + 1e-8:
            return False
        covered = max(covered, last)
    return covered >= 1 - 1e-8


def remove_self_intersections(wire, points, ducts, boxes, occupied):
    """Find a shorter clear duct route with the same external terminal leads."""
    original = cc.clean(points)
    if (len(original) < 4 or wire.get('nominal_mm') is not None
            or wire.get('splice_center_mm') is not None or wire.get('fittings')):
        return None
    bend, diameter = wire['fillet_radius'], wire['diameter']
    segments = list(cc.pieces(original, bend))
    length = cc.filleted_length(original, bend)
    entries = [search.ar.first_entry(segments, ducts, reverse) for reverse in (False, True)]
    if any(not entry for entry in entries):
        return None
    itinerary = wire.get('duct_path')
    allowed = wire.get('allowed_ducts')
    if isinstance(allowed, str):
        allowed = allowed.split('+')
    if isinstance(itinerary, str):
        itinerary = itinerary.split('+')
    interior = [d for d in ducts if (allowed is None or d.name in allowed)
                and (not itinerary or d.name in itinerary)]
    for i, a in enumerate(original[1:-2], 1):
        for j in range(len(original) - 2, i + 1, -1):
            b = original[j]
            if not covered_link(a, b, interior):
                continue
            candidate = cc.clean(original[:i + 1] + original[j:])
            try:
                pieces = list(cc.pieces(candidate, bend))
                shortened = cc.filleted_length(candidate, bend)
            except ValueError:
                continue
            if shortened >= length - .05 or cc.self_intersection(pieces, diameter):
                continue
            if occupied.hits(pieces, diameter / 2, 0, first=True, ignore=wire.get('wire_number')):
                continue
            if (not search.stays_in_ducts(pieces, ducts)
                    or not search.local_entries(wire, pieces, ducts)
                    or search.crossed_covers(pieces, ducts)):
                continue
            new_entries = [search.ar.first_entry(pieces, ducts, reverse) for reverse in (False, True)]
            if any(not new or new[0] is not old[0] or dist(new[1], old[1]) > 1e-6
                   or dist(new[2], old[2]) > 1e-6 for new, old in zip(new_entries, entries)):
                continue
            if itinerary and search.visited_ducts(pieces, ducts) != list(itinerary):
                continue
            if not any(cc.geometry(candidate, wire, ducts, boxes, bend, segments=pieces, check_self=False)[1:]):
                return candidate
    return None
