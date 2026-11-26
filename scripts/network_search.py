"""Choose mutually compatible fitted and ordinary routes generated within one solve."""

import os
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import capsule_check as cc
import harness_pack as pack
import harness_search as search
import terminal_network as net


def starting_routes(strategy):
    wires, ducts, boxes, fixed, banks, preferred = net.network
    tags = {d.name: d for d in ducts}

    def constraint_key(wire):
        ends = banks[wire["wire_number"]]
        scarce = min(len(v) for v in ends.values())
        fitted = bool(wire.get("inline_fitting"))
        if strategy == 1:
            return (scarce, not fitted, wire["end"], wire["start"])
        return (not fitted, scarce, wire["start"], wire["end"])

    rows = {}
    permanent = pack.make_occupancy(fixed)
    for wire in sorted(wires, key=constraint_key):
        n = wire["wire_number"]
        # The independent pass gives every circuit a candidate even if another
        # circuit will have to vacate that space. Only merge may install it.
        occupied = (
            permanent if strategy == 2 else pack.make_occupancy({**fixed, **rows})
        )
        for fine in (False, True):
            row = net.connect_record(
                wire, ducts, boxes, occupied, banks[n], preferred, tags, fine=fine
            )
            if row:
                rows[n] = row
                break
    return rows


def conflict_jobs(wires, installed, archive):
    """Try the least disruptive existing alternatives for each missing circuit."""
    occupied = pack.make_occupancy(installed)
    missing = {w["wire_number"] for w in wires} - installed.keys()
    options = {name: {} for name in missing}
    for mapping in archive:
        for n in missing.intersection(mapping):
            row = mapping[n]
            parts = (row, *row.get("fittings", ()))
            key = tuple(tuple(map(tuple, c["points"])) for c in parts)
            if key in options[n]:
                continue
            hits = set()
            for c in parts:
                segments = list(cc.pieces(cc.clean(c["points"]), c["fillet_radius"]))
                hits.update(
                    h["other"] for h in occupied.hits(segments, c["diameter"] / 2, 0.0)
                )
            options[n][key] = (tuple(sorted(hits)), row)
    jobs = []
    for n in sorted(missing):
        by_blockers = {}
        for hits, row in options[n].values():
            by_blockers.setdefault(hits, row)
        neighborhoods = sorted(by_blockers, key=lambda hits: (len(hits), hits))
        for hits in neighborhoods[:3]:
            jobs.append((n, by_blockers[hits], hits, installed))
    return jobs


def reopen_neighbors(task):
    """Hold a missing route in place and regenerate its conflicting neighbors."""
    target, proposed, blockers, installed = task
    wires, ducts, boxes, fixed, banks, preferred = net.network
    definitions = {w["wire_number"]: w for w in wires}
    tagmap = {d.name: d for d in ducts}
    kept = {n: row for n, row in installed.items() if n not in blockers}
    kept[target] = proposed
    anchors = pack.make_occupancy({**fixed, **kept})
    alternatives = []
    for n in sorted(blockers, key=lambda n: min(map(len, banks[n].values()))):
        wire = definitions[n]
        current = pack.make_occupancy({**fixed, **kept})
        row = net.connect_record(
            wire, ducts, boxes, current, banks[n], preferred, tagmap, fine=True
        )
        if row:
            kept[n] = row
        else:
            row = net.connect_record(
                wire, ducts, boxes, anchors, banks[n], preferred, tagmap, fine=True
            )
            if row:
                alternatives.append({n: row})
    return [kept, *alternatives]


def plan(wires, ducts, boxes, fixed, *, report=None, refine=True):
    if report is not None:
        report.update(requested=len(wires), stages=[], remaining={})
    if not wires:
        return {}

    # Primary fast C++17 3D PathFinder / RRR engine
    import pathfinder_engine

    best = pathfinder_engine.route_all(wires, ducts, boxes, fixed, report=report)
    if len(best) == len(wires) or not refine:
        return best

    # Rare fallback if any circuit remained unrouted after the C++ engine
    from spatial_negotiation import refine_layout

    refined = refine_layout(wires, ducts, boxes, fixed, best, report=report)
    if len(refined) > len(best):
        best = refined
    if report is not None:
        report["remaining"] = {
            w["wire_number"]: [] for w in wires if w["wire_number"] not in best
        }
    return best
