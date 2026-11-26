"""A crowded fixture with interchangeable circuit names and a real inline fitting."""

import unittest

import capsule_check as cc
import front_approach
import harness_pack as pack
from network_search import conflict_jobs
from test_front_approach import route_layout


class NetworkSearchTests(unittest.TestCase):
    def test_complete_planner_places_sleeve_and_all_neighboring_circuits(self):
        template, ducts, _ = route_layout("fixture", 0, 50, 10)
        boxes = [("source", (21, -58, 0, 46, -42, 50))]
        wires = [
            dict(template, wire_number="amber", start=(30, -50, 53), end=(84, -42, 23)),
            dict(
                template,
                wire_number="gray",
                start=(34, -50, 53),
                end=(89, -42, 23),
                inline_fitting=dict(side="end", length=6.0, radius=1.6, reach=120.0),
            ),
            dict(template, wire_number="blue", start=(38, -50, 53), end=(94, -42, 23)),
        ]
        rows = pack.plan(wires, ducts, boxes, {})
        self.assertEqual(set(rows), {"amber", "gray", "blue"})
        self.assertEqual(len(rows["gray"]["fittings"]), 1)
        self.assertEqual(
            front_approach.check_exposure(wires, rows, ducts)["status"], "PASS"
        )
        for n, row in rows.items():
            other = pack.make_occupancy({k: v for k, v in rows.items() if k != n})
            for piece in [row, *row.get("fittings", ())]:
                seg = list(cc.pieces(piece["points"], piece["fillet_radius"]))
                self.assertFalse(other.hits(seg, piece["diameter"] / 2, 0))

    def test_reopen_only_the_wires_that_conflict_with_a_proposed_route_or_its_sleeve(
        self,
    ):
        def line(x):
            return dict(points=[(x, 0, 0), (x, 20, 0)], diameter=2, fillet_radius=1)

        installed = {"sleeve-neighbor": line(5), "clear": line(15)}
        incoming = dict(
            line(1),
            fittings=[
                dict(points=[(1, 8, 0), (1, 12, 0)], diameter=7, fillet_radius=0)
            ],
        )
        wires = [dict(wire_number=n) for n in [*installed, "missing"]]
        jobs = conflict_jobs(wires, installed, [{"missing": incoming}] * 2)
        self.assertEqual(len(jobs), 1)
        self.assertEqual(jobs[0][2], ("sleeve-neighbor",))
