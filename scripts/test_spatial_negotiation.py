import unittest
from unittest.mock import patch

import spatial_negotiation as spatial

import capsule_check as cc
from spatial_negotiation import ConflictHistory, Contacts, local_variants


def row(points):
    return dict(points=points, fillet_radius=3.5, diameter=2)


class SpatialRepairTests(unittest.TestCase):
    def test_full_wire_count_with_a_remote_entry_still_reopens_the_circuit(self):
        near = cc.Duct(("near", -50, -40, 280, True), 0)
        remote = cc.Duct(("remote", 300, -120, 140, False), 0)
        escaped = row([(0, 0, 18), (0, -10, 18), (300, -10, 18), (300, 35, 18)])
        name = "problem"
        wire = dict(
            escaped,
            wire_number=name,
            start=escaped["points"][0],
            end=escaped["points"][-1],
            start_direction=(0, -1, 0),
            end_direction=(0, -1, 0),
            from_device="source",
            to_device="load",
        )
        trace = {}
        with (
            patch.object(spatial.net, "terminal_bank", return_value={}),
            patch.object(spatial.net, "allocate", return_value={}),
            patch.object(spatial.pack, "build_selector", return_value=None),
            patch.object(spatial, "improve", return_value={}) as repair,
        ):
            result = spatial.refine_layout(
                [wire], [near, remote], [], {}, {name: escaped}, report=trace
            )
        self.assertEqual(trace["reopened_terminal_access"], [name])
        self.assertEqual(repair.call_args.args[6], {})
        self.assertEqual(result, {name: escaped})

    def test_only_local_resources_on_a_long_chord_are_contested(self):
        occupied = Contacts({"trunk": row([(0, 0, 0), (500, 0, 0)])}, 10)
        hit = occupied.conflicts(row([(252, -5, 0), (252, 5, 0)]))
        self.assertEqual(hit, {("trunk", (25, 0, 0))})
        self.assertFalse(occupied.conflicts(row([(252, -5, 2), (252, 5, 2)])))

    def test_vacated_conflict_is_remembered_only_at_its_contact(self):
        trunk = Contacts({"neighbor": row([(0, 0, 0), (100, 0, 0)])}, 10)
        crossed = list(cc.pieces([(55, -5, 0), (55, 5, 0)], 0))
        clear = list(cc.pieces([(15, -5, 0), (15, 5, 0)], 0))
        memory = ConflictHistory()
        memory.record(trunk, trunk.locations(crossed, 1))
        self.assertGreater(memory.cost(crossed, 1), 0)
        self.assertEqual(memory.cost(clear, 1), 0)

    def test_a_crossing_can_be_resolved_inside_a_duct_without_moving_its_leads(self):
        duct = cc.Duct(("comb", 0, 0, 200, True), 0)
        for delta in (0, 30):
            seed = row(
                [
                    (20 + delta, -35, 18),
                    (20 + delta, 0, 18),
                    (140 + delta, 0, 18),
                    (140 + delta, -35, 18),
                ]
            )
            wire = dict(
                seed,
                wire_number="movable",
                start=seed["points"][0],
                end=seed["points"][-1],
                start_direction=(0, 1, 0),
                end_direction=(0, 1, 0),
                from_device="a",
                to_device="b",
            )
            other = Contacts(
                {"crossing": row([(82 + delta, -8, 18), (82 + delta, 8, 18)])}, 10
            )
            conflicted = {cell for _, cell in other.conflicts(seed)}
            self.assertTrue(conflicted)
            paths = local_variants(
                wire, seed, conflicted, 10, [duct], [], cc.Occupancy()
            )
            solution = next(p for p in paths if not other.conflicts(p))
            self.assertEqual(solution["points"][:2], seed["points"][:2])
            self.assertEqual(solution["points"][-2:], seed["points"][-2:])

    def test_only_the_fitting_can_be_the_source_of_a_conflict(self):
        sleeve = dict(row([(100, 0, 0), (115, 0, 0)]), diameter=8)
        owner = dict(row([(0, 0, 0), (200, 0, 0)]), fittings=[sleeve])
        contacts = Contacts({"fitted": owner}, 10)
        self.assertTrue(contacts.conflicts(row([(105, -5, 4), (105, 5, 4)])))
        self.assertFalse(contacts.conflicts(row([(50, -5, 4), (50, 5, 4)])))
