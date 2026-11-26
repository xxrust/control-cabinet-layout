"""Recombine whole, individually checked routes from one routing run."""

import subprocess
import tempfile
from dataclasses import dataclass
from itertools import chain
from math import dist, fsum, isfinite
from pathlib import Path

import capsule_check as cc
import front_approach
import harness_pack as pack


@dataclass(frozen=True)
class _Candidate:
    row: dict
    parts: tuple
    cost: tuple


def _part(item):
    points = tuple(cc.clean(item["points"]))
    if len(points) < 2:
        raise ValueError("Route part has no length")
    radius = cc.finite_positive(item["diameter"]) / 2
    bend = cc.finite_positive(item["fillet_radius"], allow_zero=True)
    return points, radius, bend


def _compatible(selection):
    """Check all selected insulation and fittings with the shared clearance rule."""
    occupied = cc.Occupancy()
    for name, candidate in selection.items():
        if any(occupied.hits(seg, r, 0, first=True) for seg, r in candidate.parts):
            return False
        for seg, r in candidate.parts:
            occupied.add(name, seg, r)
    return True


def _select(groups, selector, baseline_count):
    def attempt(folder, executable, problem, mode):
        answer = folder / f"{mode[2:]}.txt"
        subprocess.run(
            [executable, problem, answer, mode],
            check=True,
            stderr=subprocess.DEVNULL,
        )
        picks = list(map(int, answer.read_text().split()))
        if len(picks) != len(groups) or any(
            i < -1 or i >= len(choices) for i, choices in zip(picks, groups.values())
        ):
            raise ValueError("Invalid route portfolio selection")
        return {
            name: choices[i]
            for i, (name, choices) in zip(picks, groups.items())
            if i >= 0
        }

    with tempfile.TemporaryDirectory(prefix="cabinet-portfolio-") as temp:
        folder = Path(temp)
        executable = selector if selector is not None else pack.build_selector(folder)
        problem = folder / "candidates.txt"
        with problem.open("w") as stream:
            print(len(groups), file=stream)
            for choices in groups.values():
                print(1, len(choices), file=stream)
                for candidate in choices:
                    cost = (v if isfinite(v) else 1e100 for v in candidate.cost)
                    count = sum(len(segments) for segments, _ in candidate.parts)
                    print(*cost, count, file=stream)
                    for segments, radius in candidate.parts:
                        for _, a, b, error in segments:
                            print(radius + error, *a, *b, file=stream)
        selected = attempt(folder, executable, problem, "--ranked")
        if not _compatible(selected):
            selected = {}
        lower_bound = max(baseline_count, len(selected))
        if lower_bound < len(groups):
            with problem.open("a") as stream:
                print(lower_bound, file=stream)
            larger = attempt(folder, executable, problem, "--portfolio")
            if len(larger) > lower_bound and _compatible(larger):
                return larger
        return selected


def merge(wires, ducts, fixed, incumbent, alternatives, *, selector=None, check_entries=False):
    """Combine valid rows, preserving the best whole solution as a lower bound.

    Inputs are route mappings from the current run. Each candidate must already
    satisfy device, duct and termination constraints for that run. This step
    checks physical compatibility between conductors, inline fittings and fixed
    cables. Coverage takes priority over front exposure and centreline length.
    An existing harness selector executable can be reused across calls.
    """
    wires = tuple(wires)
    ducts = tuple(ducts)
    by_name = {wire["wire_number"]: wire for wire in wires}
    occupied = pack.make_occupancy({n: r for n, r in fixed.items() if r.get("points")})
    bank = {n: {} for n in by_name if not fixed.get(n, {}).get("points")}

    def rank(solution):
        rows = {n: c.row for n, c in solution.items()}
        return (
            *front_approach.solution_rank(rows, wires, ducts),
            fsum(c.cost[-1] for c in solution.values()),
        )

    best = {}
    best_rank = rank(best)
    for solution in chain((incumbent,), alternatives):
        available = {}
        for name, row in solution.items():
            if name not in bank or not row.get("points"):
                continue
            wire = by_name[name]
            fittings = row.get("fittings", ())
            if wire.get("inline_fitting") and not fittings:
                continue
            try:
                key = tuple(_part(part) for part in (row, *fittings))
                points, radius, bend = key[0]
                if (
                    2 * radius != wire["diameter"]
                    or bend != wire["fillet_radius"]
                    or dist(points[0], wire["start"]) > 1e-7
                    or dist(points[-1], wire["end"]) > 1e-7
                ):
                    continue
                choices = bank[name]
                if key not in choices:
                    parts = tuple((tuple(cc.pieces(p, b)), r) for p, r, b in key)
                    new_entry_failed = (
                        check_entries and solution is not incumbent and
                        front_approach.check_exposure([wire], {name: row}, ducts,
                                                      check_receivers=True)["status"] == "FAIL"
                    )
                    if new_entry_failed or any(occupied.hits(seg, r, 0, first=True) for seg, r in parts):
                        choices[key] = None
                    else:
                        exposure = front_approach.solution_rank(
                            {name: row}, [wire], ducts
                        )
                        length = cc.filleted_length(points, bend)
                        choices[key] = _Candidate(row, parts, (*exposure[1:], length))
                if choices[key] is not None:
                    available[name] = choices[key]
            except (KeyError, TypeError, ValueError):
                continue
        if len(available) >= len(best) and _compatible(available):
            cost = rank(available)
            if cost < best_rank:
                best, best_rank = available, cost

    groups = {
        name: sorted((c for c in choices.values() if c is not None), key=lambda c: c.cost)
        for name, choices in bank.items()
    }
    groups = {name: choices for name, choices in groups.items() if choices}
    if len(groups) > len(best) or any(len(choices) > 1 for choices in groups.values()):
        combined = _select(groups, selector, len(best))
        if rank(combined) < best_rank:
            best = combined
    return {name: candidate.row for name, candidate in best.items()}
