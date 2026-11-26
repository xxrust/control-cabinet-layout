import unittest
from unittest.mock import patch

import capsule_check as cc
import duct_walk
import harness_pack as pack
import harness_search as search
import inline_fitting
import terminal_network as network


class InlineFittingTests(unittest.TestCase):
    def setUp(self):
        self.duct = cc.Duct(("channel", 0, 0, 200, True), 0)
        self.ducts = [self.duct]
        self.z = z = 28 + self.duct.shift
        a, b = self.duct.slots[4], self.duct.slots[14]
        self.wire = dict(
            wire_number="factory-tail",
            start=(a, -24, z),
            end=(b, -24, z),
            start_direction=(0, 1, 0),
            end_direction=(0, 1, 0),
            diameter=2.0,
            fillet_radius=3.0,
            inline_fitting=dict(side="start", length=26.29, radius=2.16, reach=150),
        )
        self.bank = {
            side: [(self.duct.name, [self.wire[side], (x, 0, z)])]
            for side, x in (("start", a), ("end", b))
        }
        blocker = dict(
            points=[(a - 9, 0, z + 2.4), (b + 9, 0, z + 2.4)],
            diameter=1.1,
            fillet_radius=0,
        )
        self.fixed = {"adjacent-conductor": blocker}
        self.tags = {self.duct.name: self.duct}

    def test_searches_for_route_with_room_for_the_actual_sleeve(self):
        occupied = pack.make_occupancy(self.fixed)
        args = self.wire, self.ducts, [], occupied, self.bank, {}, self.tags
        jacket = network.connect(*args)
        self.assertTrue(jacket)
        self.assertIsNone(
            inline_fitting.place(self.wire, jacket, self.ducts, [], occupied)
        )
        for side in ("start", "end"):
            with self.subTest(side=side):
                self.wire["inline_fitting"]["side"] = side
                record = network.connect_record(*args)
                self.assertIsNotNone(record)
                fitting, = record["fittings"]
                self.assertEqual(record["splice_center_mm"], fitting["center"])
                self.assertFalse(network.occupied_blockers(record, occupied))
                self.assertNotEqual(jacket, record["points"])
                self.assertAlmostEqual(fitting["diameter"], 4.32)

    def test_soft_conflict_counts_the_sleeve_even_when_the_jacket_is_clear(self):
        soft = pack.make_occupancy(self.fixed)
        empty = cc.Occupancy()
        args = self.wire, self.ducts, [], empty, self.bank, {}, self.tags
        single = network.connect_record(*args)
        self.assertEqual(network.occupied_blockers(single, soft), ["adjacent-conductor"])
        selected = network.connect_record(
            *args,
            congestion=lambda segments, radius: 200 * len(soft.hits(segments, radius, 0.0)),
        )
        self.assertIsNotNone(selected)
        self.assertFalse(network.occupied_blockers(selected, soft))
        reserve = pack.make_occupancy({self.wire["wire_number"]: selected})
        lo, hi = selected["fittings"][0]["points"]
        probe = [(lo[0], lo[1], lo[2] - 2.4), (hi[0], hi[1], hi[2] - 2.4)]
        segments = list(cc.pieces(probe, 0))
        self.assertTrue(reserve.hits(segments, 0.55, 0.0, first=True))
        bare = dict(selected)
        bare.pop("fittings")
        self.assertFalse(
            pack.make_occupancy({self.wire["wire_number"]: bare}).hits(
                segments, 0.55, 0.0, first=True
            )
        )

    def test_rejects_a_sleeve_that_intersects_a_separate_leg_of_its_own_wire(self):
        path = [(0, 0, 0), (100, 0, 0), (100, 3, 0), (0, 3, 0)]
        wire = dict(
            self.wire,
            start=path[0],
            end=path[-1],
            fillet_radius=1.0,
            inline_fitting=dict(side="start", length=25.0, radius=2.16, reach=50.0),
        )
        self.assertIsNone(
            cc.self_intersection(list(cc.pieces(path, wire["fillet_radius"])), 2.0)
        )
        self.assertIsNone(inline_fitting.place(wire, path, [], [], cc.Occupancy()))

    def test_grid_retains_different_terminal_leads_to_the_same_entry(self):
        z = self.z
        a, b = self.wire["start"][0], self.wire["end"][0]
        start = (a, -75, z)
        wire = dict(
            self.wire, start=start, inline_fitting=dict(self.wire["inline_fitting"], reach=65)
        )
        direct = [start, (a, 0, z)]
        alternate = [start, (a, -65, z - 4), (a, -24, z - 4), (a, -18, z), (a, 0, z)]
        starts = {self.duct: [direct, alternate]}
        goals = {self.duct: [[wire["end"], (b, 0, z)]]}
        occupied = cc.Occupancy()
        occupied.add(
            "blocks-sleeve", cc.pieces([(a, -75, z + 2.4), (a, -10, z + 2.4)], 0), 0.55
        )
        occupied.add("blocks-trunk", cc.pieces([(80, -4, z), (80, 4, z)], 0), 1.0)

        def validate(points):
            try:
                seg = list(cc.pieces(points, wire["fillet_radius"]))
            except ValueError:
                return False
            return (
                search.stays_in_ducts(seg, self.ducts)
                and not occupied.hits(seg, 1.0, 0.0)
                and not any(cc.geometry(
                    points, wire, self.ducts, [], 3.0, segments=seg, check_self=True
                )[1:])
            )

        def fitting(points):
            return inline_fitting.place(wire, points, self.ducts, [], occupied)

        args = (
            wire, self.ducts, [], occupied, starts, goals, (0.0,), (18.0, 25.0, 28.0),
            validate,
        )
        jacket = duct_walk.join(*args)
        self.assertTrue(jacket)
        self.assertIsNone(fitting(jacket))
        points = duct_walk.join(*args, route_cost=lambda pts: 0.0 if fitting(pts) else None)
        self.assertTrue(points)
        self.assertEqual(points[:len(alternate)], alternate)
        self.assertIsNotNone(fitting(points))

    def test_network_preserves_the_assembly_in_fill_and_negotiation(self):
        name = self.wire["wire_number"]
        bank = {name: self.bank}
        network.init_network([self.wire], self.ducts, [], self.fixed, bank, {})
        filled = network.fill_missing([self.wire], self.ducts, [], self.fixed, {}, bank, {})
        self.assertTrue(filled[name]["fittings"])
        best, candidates = network.negotiate((1, {}, 1, True))
        self.assertTrue(best[name]["fittings"])
        self.assertIn({name: best[name]}, candidates)
        self.assertEqual(network.negotiate((1, {}, 1)), best)

    def test_negotiation_collects_a_candidate_before_rejecting_displacement(self):
        name = self.wire["wire_number"]
        bank = {name: self.bank}
        network.init_network([self.wire], self.ducts, [], self.fixed, bank, {})
        candidate = network.connect_record(
            self.wire, self.ducts, [], pack.make_occupancy(self.fixed),
            self.bank, {}, self.tags,
        )
        with (
            patch.object(
                network, "connect_record", side_effect=[None, None, None, candidate]
            ),
            patch.object(network, "occupied_blockers", return_value=["a", "b", "c"]),
        ):
            best, candidates = network.negotiate((0, {}, 2, True))
        self.assertEqual(best, {})
        self.assertEqual(candidates, [{name: candidate}])


if __name__ == "__main__":
    unittest.main()
