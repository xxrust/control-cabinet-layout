"""Pack filleted wire candidates against installed jackets and repair congested neighbourhoods."""

import os
import subprocess
import tempfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import capsule_check as cc
import harness_search as search


def make_occupancy(records):
    occupied = cc.Occupancy()
    for name, row in records.items():
        for item in [row, *row.get("fittings", ())]:
            seg = list(cc.pieces(cc.clean(item["points"]), item["fillet_radius"]))
            occupied.add(name, seg, item["diameter"] / 2)
    return occupied


def initialize(ducts, boxes, records):
    global occupancy, worker_ducts, worker_boxes
    worker_ducts, worker_boxes = ducts, boxes
    occupancy = make_occupancy(records)


def candidate_job(job):
    wire, salt, samples, limit = job
    paths = search.candidates(
        wire,
        worker_ducts,
        worker_boxes,
        occupancy,
        salt,
        samples,
        limit,
        walk=(salt > 0),
    )
    return wire["wire_number"], paths


def generate(wires, records, ducts, boxes, salt=0, samples=2000, limit=210):
    if not wires:
        return {}
    jobs = [(wire, salt, samples, limit) for wire in wires]
    workers = min(len(jobs), 7, os.cpu_count() or 1)
    with ProcessPoolExecutor(
        workers, initializer=initialize, initargs=(ducts, boxes, records)
    ) as pool:
        return dict(pool.map(candidate_job, jobs))


def records_for(wires, paths):
    return {
        w["wire_number"]: dict(
            points=paths[w["wire_number"]],
            diameter=w["diameter"],
            fillet_radius=w["fillet_radius"],
        )
        for w in wires
        if w["wire_number"] in paths
    }


def rank(wire, pts, segments, ducts):
    if "lead_side" in wire:
        return search.lead_rank(wire, wire["lead_side"], pts, segments, ducts)
    return (
        *search.merit(wire, segments, ducts),
        cc.filleted_length(pts, wire["fillet_radius"]),
    )


def select(wires, options, reserved, executable, folder, ducts):
    if not wires:
        return {}
    occupied = make_occupancy(reserved)
    bank = {}
    problem = folder / "options.txt"
    answer = folder / "selection.txt"
    with problem.open("w") as stream:
        print(len(wires), file=stream)
        for wire in wires:
            name = wire["wire_number"]
            radius = wire["diameter"] / 2
            rows = []
            for pts in dict.fromkeys(
                tuple(map(tuple, p)) for p in options.get(name, [])
            ):
                seg = list(cc.pieces(pts, wire["fillet_radius"]))
                if not occupied.hits(seg, radius, 0.0, first=True):
                    rows.append((rank(wire, pts, seg, ducts), pts, seg))
            rows.sort(key=lambda row: row[0])
            bank[name] = [row[1] for row in rows]
            print(1, len(rows), file=stream)
            for (missed, worst, lateral, backtrack, length), pts, segments in rows:
                print(missed, worst, lateral, length, len(segments), file=stream)
                for _, a, b, error in segments:
                    print(radius + error, *a, *b, file=stream)
    subprocess.run(
        [executable, problem, answer, "--ranked"], check=True, stderr=subprocess.DEVNULL
    )
    picks = list(map(int, answer.read_text().split()))
    if len(picks) != len(wires):
        raise ValueError("Incomplete conflict selector output")
    return {
        w["wire_number"]: bank[w["wire_number"]][i]
        for w, i in zip(wires, picks)
        if i >= 0
    }


def relocate(wires, options, fixed, paths, ducts):
    """Add a net if every displaced incumbent can be reassigned a clear alternative."""
    by_name = {w["wire_number"]: w for w in wires}
    records = records_for(wires, paths)
    occupied = make_occupancy({**fixed, **records})
    cache = {}

    def shape(name, points):
        key = name, tuple(map(tuple, points))
        if key not in cache:
            w = by_name[name]
            seg = list(cc.pieces(key[1], w["fillet_radius"]))
            radius = w["diameter"] / 2
            cells = {k for box, _, _, e in seg for k in occupied.keys(box, radius + e)}
            cache[key] = (seg, radius, cells)
        return cache[key]

    def install(name, points):
        seg, radius, _ = shape(name, points)
        occupied.add(name, seg, radius)

    def remove(name, points):
        occupied.release(name, shape(name, points)[2])

    for w in sorted(wires, key=lambda w: len(options.get(w["wire_number"], ()))):
        name = w["wire_number"]
        if name in paths:
            continue
        alternatives = []
        for points in options.get(name, ()):
            seg, radius, _ = shape(name, points)
            hits = [h["other"] for h in occupied.hits(seg, radius, 0.0)]
            if len(hits) <= 3 and not set(hits).intersection(fixed):
                alternatives.append(
                    (len(hits), rank(w, points, seg, ducts), points, hits)
                )
        for _, __, candidate, hits in sorted(
            alternatives, key=lambda option: option[:2]
        )[:45]:
            for other in hits:
                remove(other, paths[other])
            install(name, candidate)
            moved = {}
            for other in sorted(hits, key=lambda key: len(options[key])):
                for points in options[other]:
                    seg, radius, _ = shape(other, points)
                    if not occupied.hits(seg, radius, 0.0, first=True):
                        moved[other] = points
                        install(other, points)
                        break
                else:
                    break
            if len(moved) == len(hits):
                paths.update(moved)
                paths[name] = candidate
                break
            for other, points in moved.items():
                remove(other, points)
            remove(name, candidate)
            for other in hits:
                install(other, paths[other])


def regional_job(task):
    target, blockers, candidate, fixed, incumbent, wires, alternatives = task
    occupied = make_occupancy(
        {
            **fixed,
            **{n: r for n, r in incumbent.items() if n != target and n not in blockers},
        }
    )
    w = wires[target]
    seg = list(cc.pieces(cc.clean(candidate), w["fillet_radius"]))
    if occupied.hits(seg, w["diameter"] / 2, 0.0, first=True):
        return {}
    occupied.add(target, seg, w["diameter"] / 2)
    replacements = {target: candidate}
    for other in sorted(blockers, key=lambda n: len(alternatives[n])):
        w = wires[other]
        for phase in (0, 1):
            choices = (
                alternatives[other]
                if phase == 0
                else search.candidates(
                    w,
                    worker_ducts,
                    worker_boxes,
                    occupied,
                    salt=9,
                    samples=1300,
                    limit=30,
                    walk=True,
                )
            )
            for points in choices:
                seg = list(cc.pieces(cc.clean(points), w["fillet_radius"]))
                if not occupied.hits(seg, w["diameter"] / 2, 0.0, first=True):
                    break
            else:
                continue
            break
        else:
            return {}
        replacements[other] = points
        occupied.add(other, seg, w["diameter"] / 2)
    return replacements


def repair_regions(wires, options, fixed, paths, ducts, boxes):
    by_name = {w["wire_number"]: w for w in wires}
    for _ in range(2):
        records = records_for(wires, paths)
        occ = make_occupancy({**fixed, **records})
        tasks = []
        for w in wires:
            name = w["wire_number"]
            if name in paths:
                continue
            choices = {}
            for p in options[name]:
                seg = list(cc.pieces(cc.clean(p), w["fillet_radius"]))
                hits = tuple(
                    sorted(h["other"] for h in occ.hits(seg, w["diameter"] / 2, 0.0))
                )
                if len(hits) > 5 or set(hits).intersection(fixed):
                    continue
                score = (len(hits), rank(w, cc.clean(p), seg, ducts))
                if hits not in choices or score < choices[hits][0]:
                    choices[hits] = (score, p)
            for hits, (_, p) in sorted(choices.items(), key=lambda row: row[1][0])[:3]:
                tasks.append(
                    (
                        name,
                        hits,
                        p,
                        fixed,
                        records,
                        by_name,
                        {n: options[n] for n in hits},
                    )
                )
        if not tasks:
            break
        with ProcessPoolExecutor(
            min(7, len(tasks)), initializer=initialize, initargs=(ducts, boxes, fixed)
        ) as pool:
            proposals = list(pool.map(regional_job, tasks))
        added = 0
        for changes in proposals:
            if not changes or not (changes.keys() - paths.keys()):
                continue
            # Parallel neighbourhoods may overlap. Recheck against the latest
            # accepted set before committing the entire transaction.
            rest = {
                n: r for n, r in records_for(wires, paths).items() if n not in changes
            }
            occ = make_occupancy({**fixed, **rest})
            for n, p in changes.items():
                w = by_name[n]
                seg = list(cc.pieces(cc.clean(p), w["fillet_radius"]))
                if occ.hits(seg, w["diameter"] / 2, 0.0, first=True):
                    break
                occ.add(n, seg, w["diameter"] / 2)
            else:
                paths.update(changes)
                added += 1
        if not added:
            break


def polish(wires, paths, fixed, ducts, boxes):
    """Reconsider the most exposed routes against every other installed jacket."""
    for salt in (4, 5):
        reserved = {**fixed, **records_for(wires, paths)}
        occ = make_occupancy(reserved)
        poor = []
        for w in wires:
            name = w["wire_number"]
            if name not in paths:
                continue
            p = cc.clean(paths[name])
            seg = list(cc.pieces(p, w["fillet_radius"]))
            score = rank(w, p, seg, ducts)
            facing_excess = 0.0
            for side in ("start", "end"):
                hit = search.ar.first_entry(seg, ducts, reverse=side == "end")
                if hit:
                    duct, point, travel = hit
                    pin = w[side]
                    if search.ar.faces_bank(pin, w[side + "_direction"], duct):
                        bank = 1 if pin[duct.side] >= duct.center else -1
                        slots = duct.entry_stations(
                            pin[duct.axis], w["diameter"] / 2, bank
                        )
                        if slots:
                            facing_excess = max(
                                facing_excess,
                                travel[duct.axis] - abs(slots[0] - pin[duct.axis]),
                            )
            if score[0] or facing_excess > 0.15:
                poor.append((score, w))
        if not poor:
            break
        poor.sort(key=lambda item: item[0], reverse=True)
        alternatives = generate(
            [w for _, w in poor],
            reserved,
            ducts,
            boxes,
            salt=salt,
            samples=1800,
            limit=50,
        )
        changed = 0
        for score, w in poor:
            name = w["wire_number"]
            r = w["diameter"] / 2
            prev = list(cc.pieces(cc.clean(paths[name]), w["fillet_radius"]))
            for pts in alternatives[name]:
                seg = list(cc.pieces(pts, w["fillet_radius"]))
                if rank(w, pts, seg, ducts) >= score or occ.hits(
                    seg, r, 0.0, first=True, ignore=name
                ):
                    continue
                cells = {k for box, _, _, err in prev for k in occ.keys(box, r + err)}
                occ.release(name, cells)
                occ.add(name, seg, r)
                paths[name] = pts
                changed += 1
                break
        if not changed:
            break


def build_selector(folder):
    import hashlib

    src = Path(__file__).with_name("harness_select.cpp")
    digest = hashlib.sha256(src.read_bytes()).hexdigest()[:16]
    cache_dir = Path(tempfile.gettempdir()) / "cabinet_router_bin"
    cache_dir.mkdir(exist_ok=True)
    exe = cache_dir / f"harness_select_{digest}"
    if not exe.is_file():
        tmp = cache_dir / f"harness_select_{digest}.{os.getpid()}"
        subprocess.run(
            ["c++", "-O3", "-std=c++17", src, "-o", tmp],
            check=True,
        )
        os.replace(tmp, exe)
    return exe


def plan(wires, ducts, boxes, fixed):
    """Return verified route candidates for the supplied cabinet, starting with its fixed cables."""
    wires = sorted(wires, key=lambda w: (w["start"], w["end"]))
    if not wires:
        return {}
    if any(w.get("inline_fitting") for w in wires):
        from network_search import plan as network_plan
        from front_repair import refit_occupied_leads, repair_exposed

        rows = {**fixed, **network_plan(wires, ducts, boxes, fixed)}
        refit_occupied_leads(wires, ducts, boxes, rows)
        repair_exposed(wires, ducts, boxes, rows, fill_missing=True)
        return {
            w["wire_number"]: rows[w["wire_number"]]
            for w in wires
            if w["wire_number"] in rows
        }
    search.terminal_spreads(wires)
    print("Generating paths from terminal geometry", flush=True)
    import terminal_network

    network_records = terminal_network.plan(wires, ducts, boxes, fixed)
    if len(network_records) == len(wires):
        return finish_routes(wires, network_records, fixed, ducts, boxes)
    options = generate(wires, fixed, ducts, boxes)
    for name, row in network_records.items():
        options[name].append(row["points"])
    with tempfile.TemporaryDirectory(prefix="cabinet-route-") as temp:
        folder = Path(temp)
        exe = build_selector(folder)
        paths = select(wires, options, fixed, exe, folder, ducts)
        from front_approach import solution_rank

        if solution_rank(network_records, wires, ducts) < solution_rank(
            records_for(wires, paths), wires, ducts
        ):
            paths = {n: row["points"] for n, row in network_records.items()}
        for salt in (1, 2, 3):
            relocate(wires, options, fixed, paths, ducts)
            pending = [w for w in wires if w["wire_number"] not in paths]
            if not pending:
                break
            print("Replanning around occupied passages:", len(pending), flush=True)
            reserved = {**fixed, **records_for(wires, paths)}
            new = generate(
                pending, reserved, ducts, boxes, salt=salt, samples=2800, limit=80
            )
            extra = select(pending, new, reserved, exe, folder, ducts)
            paths.update(extra)
            for n, alts in new.items():
                options[n].extend(alts)
    repair_regions(wires, options, fixed, paths, ducts, boxes)
    polish(wires, paths, fixed, ducts, boxes)
    return finish_routes(wires, records_for(wires, paths), fixed, ducts, boxes)


def finish_routes(wires, records, fixed, ducts, boxes):
    """Keep the downstream track while straightening each visible terminal lead."""
    occ = make_occupancy({**fixed, **records})
    for w in sorted(wires, key=lambda w: (w["start"], w["end"])):
        n = w["wire_number"]
        if n not in records:
            continue
        row = records[n]
        points = cc.clean(row["points"])
        for side in ("start", "end"):
            replacement = search.refit_terminal(w, points, side, ducts, boxes, occ)
            if not replacement:
                continue
            old = list(cc.pieces(points, w["fillet_radius"]))
            r = w["diameter"] / 2
            cells = {key for box, _, _, err in old for key in occ.keys(box, r + err)}
            occ.release(n, cells)
            points = replacement
            occ.add(n, list(cc.pieces(points, w["fillet_radius"])), r)
            row["points"] = points
    pending = [
        w
        for w in sorted(wires, key=lambda w: (w["start"], w["end"]))
        if w["wire_number"] not in records
    ]
    if pending:
        alternatives = generate(
            pending, {**fixed, **records}, ducts, boxes, salt=15, samples=3000, limit=70
        )
        for w in sorted(pending, key=lambda w: len(alternatives[w["wire_number"]])):
            n = w["wire_number"]
            for points in alternatives[n]:
                seg = list(cc.pieces(points, w["fillet_radius"]))
                if not occ.hits(seg, w["diameter"] / 2, 0.0, first=True):
                    records[n] = dict(
                        points=points,
                        diameter=w["diameter"],
                        fillet_radius=w["fillet_radius"],
                    )
                    occ.add(n, seg, w["diameter"] / 2)
                    break
    from front_repair import refit_occupied_leads, repair_exposed

    all_routes = {**fixed, **records}
    refit_occupied_leads(wires, ducts, boxes, all_routes)
    repair_exposed(wires, ducts, boxes, all_routes, fill_missing=True)
    return {
        w["wire_number"]: all_routes[w["wire_number"]]
        for w in wires
        if w["wire_number"] in all_routes
    }
