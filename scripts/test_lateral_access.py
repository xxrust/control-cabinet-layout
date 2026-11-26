import unittest

import capsule_check as cc
import harness_search as search
import lateral_access as access


class LateralAccessTest(unittest.TestCase):
    def setUp(self):
        self.row = cc.Duct(("row", 0, 0, 100, True), 0)
        self.riser = cc.Duct(("riser", 112.5, -40, 140, False), 0)
        self.ducts = cc.apply_junction_cutouts([self.row, self.riser])
        self.wire = dict(
            wire_number="socket",
            start=(25, -30, 18),
            end=(65, 35, 55),
            start_direction=(0, 1, 0),
            end_direction=(1, 0, 0),
            from_device="source",
            to_device="housing",
            diameter=2.4,
            fillet_radius=3.5,
        )
        self.boxes = [("housing", (60, 20, 0, 71, 45, 75))]

    def test_side_socket_can_use_a_second_receiver_with_a_direct_terminal_tangent(self):
        open_volume = cc.Occupancy()
        self.assertEqual(
            search.receiving_ducts(self.wire, "end", self.ducts), [self.riser]
        )
        self.assertEqual(
            access.lateral_receivers(self.wire, "end", self.ducts), [self.row]
        )
        leads = access.lateral_leads(
            self.wire, "end", self.row, self.ducts, self.boxes, open_volume
        )
        self.assertTrue(leads)
        _, lead = leads[0]
        pieces = list(cc.pieces(lead, self.wire["fillet_radius"]))
        self.assertTrue(
            access.lateral_entry(self.wire, "end", pieces, self.ducts, reverse=False)
        )
        reversed_pieces = list(cc.pieces(lead[::-1], self.wire["fillet_radius"]))
        self.assertTrue(
            access.lateral_entry(self.wire, "end", reversed_pieces, self.ducts)
        )
        _, point, travel = search.ar.first_entry(pieces, self.ducts)
        self.assertAlmostEqual(travel[0], point[0] - self.wire["end"][0])
        self.assertAlmostEqual(travel[1], self.wire["end"][1] - point[1])
        altered = cc.clean([lead[0], (65, 30, 55), *lead[1:]])
        altered_pieces = list(cc.pieces(altered, self.wire["fillet_radius"]))
        self.assertFalse(
            access.lateral_entry(
                self.wire, "end", altered_pieces, self.ducts, reverse=False
            )
        )

    def test_explicit_duct_restriction_and_obstacle_are_preserved(self):
        allowed = dict(self.wire, allowed_ducts="riser")
        self.assertEqual(access.lateral_receivers(allowed, "end", self.ducts), [])
        blocked = [*self.boxes, ("barrier", (73, 20, 0, 101, 24, 75))]
        self.assertEqual(
            access.lateral_leads(
                self.wire, "end", self.row, self.ducts, blocked, cc.Occupancy()
            ),
            [],
        )

    def test_derived_itinerary_keeps_the_original_sideways_reach_limit(self):
        remote = cc.Duct(("remote", 0, 150, 100, True), 0)
        ducts = [*self.ducts, remote]
        wire = dict(self.wire, duct_path=("riser", "remote"))
        lead = [wire["end"], (80, 35, 55), (80, 132, 55), (80, 132, 20), (80, 150, 20)]
        pieces = list(cc.pieces(lead, wire["fillet_radius"]))
        self.assertIs(search.ar.first_entry(pieces, ducts)[0], remote)
        self.assertEqual(access.lateral_receivers(wire, "end", ducts), [])
        self.assertFalse(
            access.lateral_entry(wire, "end", pieces, ducts, reverse=False)
        )


if __name__ == "__main__":
    unittest.main()
