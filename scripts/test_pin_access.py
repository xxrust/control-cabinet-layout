import unittest

import capsule_check as cc
import harness_pack as pack
import terminal_network as network
from pin_access import compatible_patterns, reserve_stems, route_group
from test_front_approach import route_layout


class PinAccessPatternsTest(unittest.TestCase):
    def test_reconnects_a_group_with_a_sleeve_and_checks_all_assemblies(self):
        template, ducts, _ = route_layout("example", 0, 50, 10)
        boxes = [("source", (21, -58, 0, 46, -42, 50))]
        wires = [
            dict(template, wire_number="blue", start=(30, -50, 53), end=(84, -42, 23)),
            dict(
                template,
                wire_number="gray",
                start=(34, -50, 53),
                end=(89, -42, 23),
                inline_fitting=dict(side="end", length=6.0, radius=1.6, reach=120.0),
            ),
        ]
        pack.initialize(ducts, boxes, {})
        banks = dict(network.prepare(w) for w in wires)
        rows = route_group(wires, ducts, boxes, {}, banks, {}, limit=2)
        self.assertEqual(set(rows), {"blue", "gray"})
        self.assertEqual(len(rows["gray"]["fittings"]), 1)
        self.assertEqual(
            network.occupied_blockers(
                rows["gray"], pack.make_occupancy({"blue": rows["blue"]})
            ),
            [],
        )
        blocked = {**banks, "gray": {**banks["gray"], "start": []}}
        self.assertEqual(route_group(wires, ducts, boxes, {}, blocked, {}, limit=1), {})

    def test_reserves_the_unrouted_pins_straight_exit(self):
        wire = dict(
            wire_number="next",
            start=(10.0, 2.0, 30.0),
            start_direction=(0, 0, 1),
            from_device="block",
            diameter=2.0,
            fillet_radius=3.0,
        )
        occupied = cc.Occupancy()
        reserve_stems(occupied, [(wire, "start")], [], [])
        crosses = cc.pieces([(3.0, 2.0, 32.0), (20.0, 2.0, 32.0)], 0.0)
        self.assertEqual(
            [hit["other"] for hit in occupied.hits(crosses, 1.0, 0.0)], ["next"]
        )

    def test_shared_tooth_keeps_compatible_distinct_depths(self):
        duct = cc.Duct(("channel", 0, 0, 100, True), 0)
        pins = {"alpha": (40.0, -30.0, 14.0), "beta": (40.0, 30.0, 14.0)}
        wires = [
            dict(
                wire_number=name,
                start=pin,
                start_direction=(0, -1 if pin[1] > 0 else 1, 0),
                diameter=2.0,
                fillet_radius=2.0,
            )
            for name, pin in pins.items()
        ]
        banks = {
            "alpha": {
                "start": [
                    (duct.name, [pins["alpha"], (40.0, 2.0, 14.0)]),
                    (
                        duct.name,
                        [
                            pins["alpha"],
                            (40.0, -25.0, 14.0),
                            (40.0, -18.0, 18.0),
                            (40.0, 2.0, 18.0),
                        ],
                    ),
                ]
            },
            "beta": {
                "start": [
                    (duct.name, [pins["beta"], (40.0, -2.0, 14.0)]),
                ]
            },
        }
        occupied = cc.Occupancy()
        plans = compatible_patterns(
            [(w, "start") for w in wires], [duct], banks, occupied
        )
        self.assertTrue(plans)
        alpha = plans[0]["alpha", "start"][1]
        beta = plans[0]["beta", "start"][1]
        self.assertEqual(alpha[-1][2], 18.0)
        self.assertEqual(beta[-1][2], 14.0)
        occupied.add(
            "independent", cc.pieces([(36.0, 0.0, 18.0), (44.0, 0.0, 18.0)], 0), 1.0
        )
        self.assertFalse(
            compatible_patterns([(w, "start") for w in wires], [duct], banks, occupied)
        )


if __name__ == "__main__":
    unittest.main()
