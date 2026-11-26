import unittest

import capsule_check as cc
import harness_search as search


class DuctContinuityTest(unittest.TestCase):
    def setUp(self):
        self.rows = [
            cc.Duct(("upper", 0, 0, 100, True), 0),
            cc.Duct(("lower", 0, 80, 100, True), 0),
        ]

    def test_crossing_two_rows_without_a_trunk_is_exposed(self):
        points = [(30, -20, 20), (30, 100, 20)]
        self.assertFalse(search.stays_in_ducts(list(cc.pieces(points, 0)), self.rows))

    def test_renaming_a_wire_preserves_the_nearest_entry_and_all_candidates(self):
        d = self.rows[0]
        wire = dict(
            start=(33.0, -52.0, 29.0),
            end=(74.0, -57.0, 26.0),
            start_direction=(0, 1, 0),
            end_direction=(0, 1, 0),
            from_device="P",
            to_device="Q",
            diameter=1.8,
            fillet_radius=3.5,
        )
        paths = [
            search.candidates(
                dict(wire, wire_number=name),
                [d],
                [],
                cc.Occupancy(),
                samples=80,
                limit=20,
            )
            for name in ("alpha", "renamed")
        ]
        self.assertEqual(paths[0], paths[1])
        seg = list(cc.pieces(paths[0][0], 3.5))
        entry = search.ar.first_entry(seg, [d])
        self.assertAlmostEqual(entry[2][0], 2.0)
        self.assertAlmostEqual(entry[1][0], 31.0)

    def test_opening_priority_tracks_physical_gaps_and_shared_edges(self):
        d = self.rows[0]
        for sign in (-1, 1):
            self.assertEqual(d.opening_details(20.0, 1.0, sign, 20.0), (0, 20.0))
            self.assertEqual(d.opening_details(20.0, 1.0, sign, 30.0)[0], 1)
            self.assertEqual(d.opening_details(20.0, 1.0, sign, 40.0)[0], 2)
            for x in (20.0, 30.0):
                self.assertEqual(d.opening_details(25.0, 1.0, sign, x)[0], 0)
            self.assertIsNone(d.opening_details(20.0, 1.0, sign, 25.0))
        d.cutouts.append((1, 18.0, 32.0))
        d.rebuild_solids()
        self.assertEqual(d.opening_details(20.0, 1.0, 1, 30.0)[0], 0)
        self.assertEqual(d.opening_details(20.0, 1.0, -1, 30.0)[0], 1)

    def test_routing_tries_the_nearest_gap_before_an_adjacent_one(self):
        from unittest.mock import patch
        import terminal_network as network

        d = self.rows[0]
        z = 28 + d.shift
        w = dict(
            wire_number="wire",
            start=(20, -45, z),
            end=(70, -45, z),
            start_direction=(0, 1, 0),
            end_direction=(0, 1, 0),
            diameter=2,
            fillet_radius=2,
        )
        near = [w["start"], (20, 0, z)]
        next_gap = [w["start"], (20, -36, z), (30, -25, z), (30, 0, z)]
        ends = dict(
            start=[(d.name, next_gap), (d.name, near)],
            end=[(d.name, [w["end"], (70, 0, z)])],
        )
        for first_available in (True, False):
            visits = []

            def attempt(wire, ducts, boxes, occ, starts, goals, *args):
                station = starts[d][0][-1][0]
                self.assertEqual(len(starts[d]), 1)
                visits.append(station)
                return near if first_available or station == 30 else None

            with patch.object(network.duct_walk, "join", side_effect=attempt):
                self.assertIsNotNone(
                    network.connect(w, [d], [], cc.Occupancy(), ends, {}, {d.name: d})
                )
            self.assertEqual(visits, [20] if first_available else [20, 30])

    def test_projected_leads_keep_the_same_aperture_around_an_existing_jacket(self):
        import terminal_network as network

        d = self.rows[0]
        w = dict(
            wire_number="next",
            start=(30, -55, 70),
            end=(80, -55, 70),
            start_direction=(0, 1, 0),
            end_direction=(0, 1, 0),
            from_device="P",
            to_device="Q",
            diameter=2,
            fillet_radius=3,
        )
        occupied = cc.Occupancy()
        occupied.add(
            "installed", list(cc.pieces([(22, -29, 45), (38, -29, 45)], 0)), 1.2
        )
        leads = network.projected_leads(w, "start", d, [d], [], occupied)
        self.assertTrue(leads)
        for _, path in leads:
            seg = list(cc.pieces(path, 3))
            entry = search.ar.first_entry(seg, [d])
            self.assertEqual(search.opening_choice(w, "start", entry)[0], 0)
            self.assertFalse(occupied.hits(seg, 1, 0))

    def test_alternative_restores_a_blocking_wire_and_its_sleeve_together(self):
        from unittest.mock import patch
        import terminal_network as network

        def record(y):
            return dict(points=[(0, y, 0), (20, y, 0)], diameter=2, fillet_radius=0)

        wires = [dict(wire_number=n) for n in ("a", "b")]
        old = {"a": record(0), "b": dict(record(12), fittings=[record(4)])}
        alt = {"a": record(4), "b": dict(record(16), fittings=[record(10)])}

        def score(w, p, ducts):
            return int(w["wire_number"] == "a" and p[0][1] == 0), 0, ()

        with patch.object(network, "opening_score", side_effect=score):
            network.preserve_alternative(wires, [], old, alt)
        self.assertEqual(old, alt)

    def test_connected_corner_union_and_outside_leads(self):
        trunk = cc.Duct(("riser", 112.5, -12.5, 105, False), 0)
        points = [
            (30, -20, 20),
            (30, 0, 20),
            (112.5, 0, 20),
            (112.5, 80, 20),
            (50, 80, 20),
            (50, 110, 20),
        ]
        self.assertTrue(
            search.stays_in_ducts(list(cc.pieces(points, 3.5)), [*self.rows, trunk])
        )

    def test_cover_crossing_from_a_front_socket_is_rejected_in_both_axes(self):
        for horizontal in (True, False):

            def point(x, y, z):
                return (x, y, z) if horizontal else (y, x, z)

            def duct(tag, y):
                return cc.Duct((tag, *point(0, y, 0)[:2], 100, horizontal), 0)

            near, far = duct("near", 0), duct("far", 80)
            route = [
                point(30, y, z)
                for y, z in [
                    (-26, 60),
                    (-26, 70),
                    (54, 70),
                    (54, 27),
                    (80, 27),
                    (110, 27),
                ]
            ]
            w = dict(
                start=route[0],
                end=route[-1],
                start_direction=(0, 0, 1),
                end_direction=point(0, -1, 0),
                diameter=2,
            )
            segments = list(cc.pieces(route, 3))
            self.assertTrue(search.stays_in_ducts(segments, [near, far]))
            self.assertEqual(search.crossed_covers(segments, [near, far]), ["near"])
            self.assertFalse(search.local_entries(w, segments, [near, far]))
            self.assertGreaterEqual(search.merit(w, segments, [near, far])[1], 80)

    def test_grid_moves_in_depth_around_an_installed_wire(self):
        import duct_walk

        d = cc.Duct(("row", 0, 0, 200, True), 0)
        a, b = d.slots[4], d.slots[14]
        z = 28 + d.shift
        w = dict(
            wire_number="sample",
            start=(a, -45, z),
            end=(b, -45, z),
            start_direction=(0, 1, 0),
            end_direction=(0, 1, 0),
            diameter=2.0,
            fillet_radius=3.0,
        )
        occupied = cc.Occupancy()
        u = d.slots[8]
        occupied.add("installed", list(cc.pieces([(u, -3, z), (u, 3, z)], 0)), 2.0)

        def valid(pts):
            segments = list(cc.pieces(pts, 3))
            return (
                not occupied.hits(segments, 1, 0)
                and search.local_entries(w, segments, [d])
                and not any(cc.geometry(pts, w, [d], [], 3)[1:])
            )

        result = duct_walk.join(
            w,
            [d],
            [],
            occupied,
            {d: [[w["start"], (a, 0, z)]]},
            {d: [[w["end"], (b, 0, z)]]},
            [-3.4, 0.0, 3.4],
            [25.0, 28.0, 31.0, 34.0],
            valid,
        )
        self.assertTrue(valid(result))
        self.assertTrue(any(abs(p[2] - z) > 1.0 for p in result))
        self.assertTrue(search.stays_in_ducts(list(cc.pieces(result, 3)), [d]))

    def test_measured_bank_clearance_uses_jacket_radius(self):
        record = dict(
            name="row",
            x=0,
            y=0,
            length=100,
            horizontal=True,
            side_wall_thickness_mm=0.24,
        )
        d = cc.Duct(record, 0)
        self.assertAlmostEqual(d.channel_half_width(1.4), 10.78)
        for offset, clear in [(10.5, True), (11.2, False)]:
            path = [(15, offset, 20), (85, offset, 20)]
            wire = dict(start=path[0], end=path[-1], diameter=2.8)
            _, wall, _ = cc.geometry(path, wire, [d], [], 3.5)
            self.assertEqual(not wall, clear)

    def test_a_shared_aperture_is_decided_by_jacket_clearance(self):
        occ = cc.Occupancy()
        a = [(40, -20, 18), (40, 20, 18)]
        b = [(40, -20, 21), (40, 20, 21)]
        occ.add("first", list(cc.pieces(a, 0)), 1.0)
        self.assertFalse(occ.hits(list(cc.pieces(b, 0)), 1.0, 0.0))
        self.assertTrue(occ.hits(list(cc.pieces(a, 0)), 1.0, 0.0))


if __name__ == "__main__":
    unittest.main()
