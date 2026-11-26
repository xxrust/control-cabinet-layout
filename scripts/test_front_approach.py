"""End-to-end tests on independently generated, translated duct layouts."""

import unittest

import capsule_check as cc
import front_approach as front
import harness_pack as pack
import terminal_network as net


def route_layout(name, offset, gap, pitch, *, blocked=False):
    row = cc.Duct(
        dict(
            name="row", x=offset, y=0, length=120, horizontal=True, comb_pitch_mm=pitch
        ),
        0,
    )
    side = cc.Duct(("riser", offset + 132.5, -95, 160, False), 0)
    ducts = cc.apply_junction_cutouts([row, side])
    pin = (offset + 32, -gap, 53)
    other = (offset + 96, -42, 23)
    w = dict(
        wire_number=name,
        start=pin,
        end=other,
        start_direction=(0, 0, 1),
        end_direction=(0, 1, 0),
        from_device="source",
        to_device="load",
        diameter=1.8,
        fillet_radius=3.5,
        routing_ceiling_mm=110,
    )
    boxes = [("source", (pin[0] - 7, pin[1] - 8, 0, pin[0] + 7, pin[1] + 8, 50))]
    fixed = {}
    if blocked:
        fixed["occupied"] = dict(
            points=[(offset + 30, -30, 18), (offset + 30, 5, 18)],
            fillet_radius=3.5,
            diameter=2,
        )
    pack.initialize(ducts, boxes, fixed)
    _, bank = net.prepare(w)
    pts = net.connect(
        w,
        ducts,
        boxes,
        pack.make_occupancy(fixed),
        bank,
        {},
        {d.name: d for d in ducts},
        fine=True,
    )
    return w, ducts, pts


class FrontApproachTests(unittest.TestCase):
    def test_layout_variants_and_occupied_comb(self):
        for name, offset, gap, pitch, blocked in [
            ("port-a", 0, 47, 10, False),
            ("arbitrary-73", 157, 68, 8, True),
            ("another", -93, 59, 12, False),
        ]:
            with self.subTest(name=name):
                w, ducts, pts = route_layout(name, offset, gap, pitch, blocked=blocked)
                self.assertTrue(pts)
                record = dict(w, points=pts)
                check = front.check_exposure([w], {name: record}, ducts)
                self.assertEqual(check["status"], "PASS")
                start = check["measurements"][0]
                self.assertEqual(start["duct"], "row")
                self.assertLessEqual(start["outside_x_mm"], pitch)

    def test_renaming_preserves_entire_geometry(self):
        a = route_layout("x", 0, 50, 10)[2]
        b = route_layout("never-seen", 0, 50, 10)[2]
        self.assertTrue(a)
        self.assertEqual(a, b)

    def test_an_inferred_itinerary_cannot_authorize_a_cross_cabinet_lead(self):
        row = cc.Duct(("near", -50, -40, 280, True), 0)
        remote = cc.Duct(("remote", 300, -120, 140, False), 0)
        pts = [(0, 0, 18), (0, -10, 18), (300, -10, 18), (300, 35, 18)]
        wire = dict(wire_number="side-pin", start=pts[0], end=pts[-1],
                    diameter=2, fillet_radius=3.5,
                    start_direction=(0, -1, 0), end_direction=(0, -1, 0))
        record = dict(wire, points=pts, duct_path=["remote"])
        report = front.check_exposure([wire], {"side-pin": record}, [row, remote],
                                      check_receivers=True)
        self.assertEqual(report["status"], "FAIL")
        escaped = next(r for r in report["receiver_violations"] if r["side"] == "start")
        self.assertEqual(escaped["expected"], ["near"])
        self.assertGreater(escaped["outside_x_mm"], 280)

    def test_long_exposed_run_fails_even_when_connected(self):
        w, ds, _ = route_layout("example", 0, 47, 10)
        pts = [
            w["start"],
            (32, -47, 64),
            (110, -47, 64),
            (110, -47, 20),
            (110, 0, 20),
            (96, 0, 20),
            w["end"],
        ]
        result = front.check_exposure([w], {"example": dict(w, points=pts)}, ds)
        self.assertEqual(result["status"], "FAIL")
        self.assertEqual(result["violations"][0]["side"], "start")

    def test_missing_front_wire_cannot_pass_the_exposure_audit(self):
        w, ducts, _ = route_layout("pending", 0, 47, 10)
        report = front.check_exposure([w], {}, ducts)
        self.assertEqual(report["status"], "UNKNOWN")
        self.assertEqual(
            report["unmeasured_front_ends"], [{"wire": "pending", "side": "start"}]
        )

    def test_adjacent_front_pins_keep_separate_jackets_and_local_entries(self):
        template, ducts, _ = route_layout("fixture", 0, 50, 10)
        boxes = [("source", (21, -58, 0, 43, -42, 50))]
        rows, wires = {}, []
        for i in range(3):
            name = f"pin-{i}"
            w = dict(
                template,
                wire_number=name,
                start=(30 + 2.5 * i, -50, 53),
                end=(84 + 3 * i, -42, 23),
            )
            pack.initialize(ducts, boxes, rows)
            _, bank = net.prepare(w)
            occ = pack.make_occupancy(rows)
            path = net.connect(
                w, ducts, boxes, occ, bank, {}, {d.name: d for d in ducts}, fine=True
            )
            self.assertTrue(path)
            self.assertFalse(
                occ.hits(
                    list(cc.pieces(path, w["fillet_radius"])), w["diameter"] / 2, 0
                )
            )
            rows[name] = dict(w, points=path)
            wires.append(w)
        report = front.check_exposure(wires, rows, ducts)
        self.assertEqual(report["status"], "PASS")
        dx = [e["outside_x_mm"] for e in report["measurements"] if e["side"] == "start"]
        self.assertEqual(dx[0], 0)
        self.assertLessEqual(max(dx), ducts[0].pitch)

    def test_coverage_precedes_exposure_and_equal_coverage_rewards_local_routes(self):
        w, ds, path = route_layout("example", 0, 47, 10)
        local = {"example": dict(w, points=path)}
        detour = {
            "example": dict(
                w,
                points=[
                    w["start"],
                    (32, -47, 64),
                    (110, -47, 64),
                    (110, -47, 20),
                    (110, 0, 20),
                    (96, 0, 20),
                    w["end"],
                ],
            )
        }
        self.assertLess(
            front.solution_rank(local, [w], ds), front.solution_rank(detour, [w], ds)
        )
        self.assertLess(
            front.solution_rank(detour, [w], ds), front.solution_rank({}, [w], ds)
        )

    def test_side_facing_large_stock_and_mandatory_itineraries(self):
        w, ds, _ = route_layout("source", 0, 47, 10)
        for change in (
            dict(start_direction=(1, 0, 0)),
            dict(diameter=8),
            dict(duct_path=["riser"]),
            dict(allowed_ducts=["riser"]),
        ):
            self.assertIsNone(front.preferred_row(dict(w, **change), "start", ds))

    def test_repair_reroutes_a_detour_without_changing_the_circuit_set(self):
        from front_repair import repair_exposed

        w, ds, _ = route_layout("channel", 0, 47, 10)
        record = dict(
            w,
            points=[
                w["start"],
                (32, -47, 64),
                (110, -47, 64),
                (110, -47, 20),
                (110, 0, 20),
                (96, 0, 20),
                w["end"],
            ],
        )
        rows = {"channel": record}
        self.assertEqual(front.check_exposure([w], rows, ds)["status"], "FAIL")
        repair_exposed([w], ds, [("source", (25, -55, 0, 39, -39, 50))], rows)
        self.assertEqual(set(rows), {"channel"})
        self.assertEqual(front.check_exposure([w], rows, ds)["status"], "PASS")
        self.assertEqual(
            (rows["channel"]["points"][0], rows["channel"]["points"][-1]),
            (w["start"], w["end"]),
        )

    def test_late_refit_joins_a_clear_trunk_in_a_different_cabinet(self):
        from front_repair import refit_occupied_leads

        w, ducts, original = route_layout("feed", 0, 47, 10)
        detour = [
            w["start"],
            (32, -47, 64),
            (110, -47, 64),
            (110, -47, 20),
            (110, -6.8, 20),
            *original[-4:],
        ]
        rows = {"feed": dict(w, points=detour)}
        self.assertEqual(
            front.check_exposure([w], rows, ducts)["violations"][0]["outside_x_mm"], 78
        )
        refit_occupied_leads([w], ducts, [("source", (25, -55, 0, 39, -39, 50))], rows)
        review = front.check_exposure([w], rows, ducts)
        self.assertEqual(review["status"], "PASS")
        self.assertLessEqual(review["measurements"][0]["outside_x_mm"], 1.01)
        self.assertEqual(rows["feed"]["points"][-3:], original[-3:])

    def test_front_refit_only_commits_a_route_with_its_sleeve(self):
        from unittest.mock import patch

        import inline_fitting
        from front_repair import refit_occupied_leads

        name = "factory-tail"
        w, ducts, ordinary = route_layout(name, 0, 47, 10)
        w["inline_fitting"] = dict(side="end", length=6.0, radius=1.5, reach=200.0)
        boxes = [("source", (25, -55, 0, 39, -39, 50))]
        old = [
            w["start"], (32, -47, 64), (110, -47, 64), (110, -47, 20),
            (110, -6.8, 20), *ordinary[-4:],
        ]
        old_fitting = inline_fitting.place(w, old, ducts, boxes, cc.Occupancy())
        self.assertIsNotNone(old_fitting)
        record = dict(w, points=old, fittings=[old_fitting], splice_center_mm=old_fitting["center"])
        rows = {name: dict(record)}
        with patch("front_repair.inline_fitting.place", return_value=None):
            refit_occupied_leads([w], ducts, boxes, rows)
        self.assertEqual(rows[name], record)
        refit_occupied_leads([w], ducts, boxes, rows)
        report = front.check_exposure([w], rows, ducts)
        self.assertEqual(report["status"], "PASS")
        self.assertLessEqual(report["measurements"][0]["outside_x_mm"], 1.01)
        new_fitting, = rows[name]["fittings"]
        self.assertEqual(rows[name]["splice_center_mm"], new_fitting["center"])
        self.assertEqual(
            new_fitting,
            inline_fitting.place(w, rows[name]["points"], ducts, boxes, cc.Occupancy()),
        )

    def test_completion_preserves_neighbors_and_reports_an_obstructed_port(self):
        from front_repair import repair_exposed

        w, ds, path = route_layout("first", 0, 50, 10)
        boxes = [("source", (21, -58, 0, 43, -42, 50))]
        added = dict(w, wire_number="addition", start=(37, -50, 56), end=(84, -42, 23))
        rows = {"first": dict(w, points=path)}
        repair_exposed([w, added], ds, boxes, rows, fill_missing=True)
        self.assertEqual(set(rows), {"first", "addition"})
        occ = pack.make_occupancy({"first": rows["first"]})
        self.assertFalse(
            occ.hits(list(cc.pieces(rows["addition"]["points"], 3.5)), 0.9, 0)
        )
        impossible = dict(w, wire_number="obstructed", start=(16, -50, 53))
        saved = {n: r["points"] for n, r in rows.items()}
        repair_exposed(
            [w, added, impossible],
            ds,
            boxes + [("solid", (10, -56, 49, 23, -40, 72))],
            rows,
            fill_missing=True,
        )
        self.assertEqual(saved, {n: r["points"] for n, r in rows.items()})

    def test_repair_tries_another_path_when_a_neighbor_cannot_move(self):
        from unittest.mock import patch

        from front_repair import repair_exposed

        wire, ducts, path = route_layout("new", 0, 47, 10)
        start, end = (65, -10, 12.4), (65, -3, 12.4)
        neighbor = dict(
            wire,
            wire_number="existing",
            start=start,
            end=end,
            start_direction=(0, 1, 0),
        )
        record = dict(neighbor, points=[start, end])
        # The first trunk crosses the existing wire inside the row duct.
        # Another lane in that same duct clears the existing wire.
        alternate = list(path)
        alternate[4:6] = [(31, 3, 12.4), (99, 3, 12.4)]
        attempts = []

        def select(w, ds, boxes, occupied, *args, congestion=None, **kwargs):
            if w is neighbor or congestion is None:
                return None
            for candidate in [path, alternate]:
                segments = list(cc.pieces(candidate, w["fillet_radius"]))
                if not occupied.hits(segments, w["diameter"] / 2, 0):
                    attempts.append(candidate)
                    return pack.records_for([w], {w["wire_number"]: candidate})[
                        w["wire_number"]
                    ]

        rows = {"existing": record}
        with patch("front_repair.connect_record", side_effect=select):
            repair_exposed([wire, neighbor], ducts, [], rows, fill_missing=True)
        self.assertEqual(attempts, [path, alternate])
        self.assertEqual(rows["new"]["points"], alternate)
        self.assertIs(rows["existing"], record)

    def test_two_rows_and_a_riser_prefer_less_exposed_wire(self):
        ducts = cc.apply_junction_cutouts(
            [
                cc.Duct(rec, 0)
                for rec in (
                    ("upper", 0, 0, 120, True),
                    ("lower", 0, -110, 120, True),
                    ("riser", 132.5, -125, 150, False),
                )
            ]
        )
        for x in (52, 72, 92, 108):
            with self.subTest(x=x):
                w = dict(
                    wire_number="feed",
                    start=(x, -48, 58),
                    end=(98, -151, 23),
                    start_direction=(0, 0, 1),
                    end_direction=(0, 1, 0),
                    from_device="housing",
                    to_device="sensor",
                    diameter=1.8,
                    fillet_radius=3.5,
                    routing_ceiling_mm=130,
                )
                boxes = [("housing", (x - 8, -64, 0, x + 8, -36, 54))]
                pack.initialize(ducts, boxes, {})
                _, bank = net.prepare(w)
                pts = net.connect(
                    w,
                    ducts,
                    boxes,
                    cc.Occupancy(),
                    bank,
                    {},
                    {d.name: d for d in ducts},
                    fine=True,
                )
                self.assertTrue(pts)
                hit = front.search.ar.first_entry(list(cc.pieces(pts, 3.5)), ducts)
                self.assertEqual(hit[0].axis, 0)
                self.assertLessEqual(hit[2][0], 1.01)
                self.assertEqual((pts[0], pts[-1]), (w["start"], w["end"]))

    def test_complete_shared_planner_uses_the_same_front_rule(self):
        w, ds, _ = route_layout("connector-output", 0, 47, 10)
        wires = [
            w,
            dict(
                w,
                wire_number="independent-feed",
                start=(37, -47, 56),
                end=(85, -42, 23),
            ),
        ]
        rows = pack.plan(wires, ds, [("source", (22, -60, 0, 45, -39, 50))], {})
        self.assertEqual(set(rows), {v["wire_number"] for v in wires})
        self.assertEqual(front.check_exposure(wires, rows, ds)["status"], "PASS")
