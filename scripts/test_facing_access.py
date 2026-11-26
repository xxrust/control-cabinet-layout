import unittest

import capsule_check as cc
import facing_access
import harness_search as search


class FacingAccessTest(unittest.TestCase):
    def test_preserves_the_terminal_tangent_and_samples_between_default_heights(self):
        duct = cc.Duct(
            dict(
                name="row", x=0, y=0, length=70, horizontal=True, comb_slot_width_mm=4.2
            ),
            0,
        )
        pin = (30, 41, 7)
        wire = dict(
            wire_number="tail",
            start=(30, -41, 7),
            end=pin,
            start_direction=(0, 1, 0),
            end_direction=(0, -1, 0),
            from_device="source",
            to_device="load",
            diameter=2.4,
            fillet_radius=3.5,
        )
        occupied = cc.Occupancy()
        for name, height in (("low", 10.7), ("high", 15.55)):
            occupied.add(name, cc.pieces([(0, 14, height), (70, 14, height)], 0), 0.9)
        samples = facing_access.facing_leads(wire, "end", duct, [duct], [], occupied)
        self.assertTrue(samples)
        near = []
        for _, path in samples:
            segments = list(cc.pieces(path, wire["fillet_radius"]))
            entry = search.ar.first_entry(segments, [duct])
            if entry[1][0] == 30 and 12.8 < entry[1][2] < 13.45:
                near.append((entry, segments))
        self.assertTrue(near)
        for entry, segments in near:
            self.assertEqual(entry[2], (0, 28.5))
            self.assertIs(cc.socket_segment(segments, pin, (0, -1, 0)), segments[0])
            self.assertFalse(occupied.hits(segments, 1.2, 0))
        self.assertEqual(
            facing_access.facing_leads(
                dict(wire, duct_path=["other"]), "end", duct, [duct], [], occupied
            ),
            [],
        )


if __name__ == "__main__":
    unittest.main()
