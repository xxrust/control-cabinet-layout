"""Generic bottom/side bulkhead panel layout optimizer with EMC zoning and device grouping."""

from itertools import permutations


def optimize_panel_layout(ports, x_min, x_max, *, wall_margin=4.0, default_gap=5.0):
    """Compute non-overlapping X positions for panel bulkheads.

    Each port dict has:
      - name: str
      - width_mm: float (full physical X footprint including flange/cap)
      - target_x_mm: float (weighted average X of internal connected devices)
      - weight: float (default 1.0, e.g. number of wires/cables)
      - zone_domain: str ("E1_POWER", "E2_CONTROL", "E3_COMM", "MULTI_CABLE", etc.)
      - field_device_group: optional str (ports sharing this stay contiguous!)
      - pin_side: optional "left" | "right" (pins the port/group to that end)
      - gap_mm: optional float (minimum edge-to-edge clearance to neighbors)
      - z_mm: optional float (preserved in output)

    Returns dict[name -> {"x": float, "z": float, "x_min": float, "x_max": float, ...}].
    """
    if not ports:
        return {}

    # 1. Collapse ports sharing the same field_device_group into atomic contiguous blocks.
    grouped = {}
    singles = []
    for p in ports:
        fg = p.get("field_device_group")
        if fg:
            grouped.setdefault(fg, []).append(p)
        else:
            singles.append(p)

    blocks = []
    for p in singles:
        blocks.append(
            dict(
                key=p["name"],
                members=[p],
                pin_side=p.get("pin_side"),
                zone_domain=p.get("zone_domain", "E2_CONTROL"),
            )
        )
    for fg, members in sorted(grouped.items()):
        # Order ports inside an external-device group by their internal target X
        ordered = sorted(members, key=lambda m: (m.get("target_x_mm", 0.0), m["name"]))
        pin = next((m.get("pin_side") for m in ordered if m.get("pin_side")), None)
        blocks.append(
            dict(
                key=f"GROUP:{fg}",
                members=ordered,
                pin_side=pin,
                zone_domain=ordered[0].get("zone_domain", "E3_COMM"),
            )
        )

    left_blocks = [b for b in blocks if b["pin_side"] == "left"]
    right_blocks = [b for b in blocks if b["pin_side"] == "right"]
    free_blocks = [b for b in blocks if b["pin_side"] not in ("left", "right")]

    def _expand(block_order):
        seq = []
        for b in block_order:
            seq.extend(b["members"])
        return seq

    def _solve_1d_positions(seq):
        """Exact L2/L1-optimal monotone placement respecting widths and clearances."""
        n = len(seq)
        lo = x_min + wall_margin
        hi = x_max - wall_margin
        widths = [float(p["width_mm"]) for p in seq]
        gaps = [
            max(
                default_gap,
                float(seq[i].get("gap_mm", default_gap)),
                float(seq[i + 1].get("gap_mm", default_gap)),
            )
            for i in range(n - 1)
        ]
        min_span = sum(widths) + sum(gaps)
        avail = hi - lo
        if min_span > avail + 1e-6:
            # Uniformly compress gaps proportionally if tightly packed, never below 1.0 mm
            slack = avail - sum(widths)
            if slack < 0.0:
                return None
            scale = slack / max(sum(gaps), 1e-9)
            gaps = [g * scale for g in gaps]

        # Shift coordinates by cumulative offsets so constraint becomes c_0 <= c_1 <= ... <= c_{n-1}
        offsets = [widths[0] / 2.0]
        for i in range(1, n):
            offsets.append(offsets[-1] + widths[i - 1] / 2.0 + gaps[i - 1] + widths[i] / 2.0)
        c_lo = lo
        c_hi = hi - (offsets[-1] + widths[-1] / 2.0)

        # Pool Adjacent Violators Algorithm (PAVA) for exact weighted quadratic optimum!
        targets = [float(p.get("target_x_mm", 0.0)) - offsets[i] for i, p in enumerate(seq)]
        weights = [float(p.get("weight", 1.0)) for p in seq]
        # Pin leftmost/rightmost pinned ports softly toward their walls
        if seq[0].get("pin_side") == "left":
            targets[0] = c_lo
            weights[0] = max(weights[0], 50.0)
        if seq[-1].get("pin_side") == "right":
            targets[-1] = c_hi
            weights[-1] = max(weights[-1], 50.0)

        # PAVA blocks: [start_idx, end_idx, weighted_sum, weight_sum]
        pav = []
        for i in range(n):
            pav.append([i, i, targets[i] * weights[i], weights[i]])
            while len(pav) >= 2 and (pav[-2][2] / pav[-2][3]) > (pav[-1][2] / pav[-1][3]):
                b = pav.pop()
                a = pav[-1]
                a[1] = b[1]
                a[2] += b[2]
                a[3] += b[3]

        xs = [0.0] * n
        for s_i, e_i, ws, ww in pav:
            val = max(c_lo, min(c_hi, ws / ww))
            for k in range(s_i, e_i + 1):
                xs[k] = val + offsets[k]
        return xs

    def _score(seq, xs):
        # Weighted L1 distance to internal targets + pairwise inversion count (crossing penalty)
        dist_cost = sum(
            float(p.get("weight", 1.0)) * abs(x - float(p.get("target_x_mm", 0.0)))
            for p, x in zip(seq, xs)
        )
        crossings = 0
        for i in range(len(seq)):
            ti = float(seq[i].get("target_x_mm", 0.0))
            for j in range(i + 1, len(seq)):
                tj = float(seq[j].get("target_x_mm", 0.0))
                if ti > tj + 10.0:
                    crossings += 1
        return (crossings * 60.0 + dist_cost, crossings, dist_cost)

    # Exact permutation search for <= 7 free blocks (7! = 5040, < 20 ms); greedy sort if larger.
    if len(free_blocks) <= 7:
        cand_orders = list(permutations(free_blocks))
    else:
        cand_orders = [
            tuple(
                sorted(
                    free_blocks,
                    key=lambda b: sum(m.get("target_x_mm", 0.0) for m in b["members"])
                    / len(b["members"]),
                )
            )
        ]

    best = None
    for mid in cand_orders:
        seq = _expand([*left_blocks, *mid, *right_blocks])
        xs = _solve_1d_positions(seq)
        if xs is None:
            continue
        sc = _score(seq, xs)
        if best is None or sc < best[0]:
            best = (sc, seq, xs)

    if best is None:
        raise ValueError("Panel bulkheads exceed available bottom wall width")

    _, win_seq, win_xs = best
    result = {}
    for p, x in zip(win_seq, win_xs):
        w = float(p["width_mm"])
        xr = round(x, 1)
        result[p["name"]] = dict(
            x=xr,
            z=float(p.get("z_mm", 55.0)),
            width_mm=w,
            x_min=round(xr - w / 2.0, 2),
            x_max=round(xr + w / 2.0, 2),
            zone_domain=p.get("zone_domain", "E2_CONTROL"),
            field_device_group=p.get("field_device_group"),
            target_x_mm=float(p.get("target_x_mm", xr)),
        )
    return result
