import unittest
from collections import Counter
from unittest.mock import patch

import capsule_check as cc
import continuous_recovery as recovery
import duct_walk


class ContinuousRecoveryTest(unittest.TestCase):
    def test_overlapping_interior_bends_can_be_adjusted(self):
        duct = cc.Duct(("row", 0, 0, 100, True), 0)
        original = [
            (10, 0, 20),
            (20, 0, 20),
            (20, 6.8, 20),
            (40, 6.8, 20),
            (55, 6.8, 22),
        ]
        bend = 3.5
        wire = dict(start=original[0], end=original[-1], diameter=2)

        def validate(points):
            try:
                segments = list(cc.pieces(points, bend))
            except ValueError:
                return False
            return not any(
                cc.geometry(points, wire, [duct], [], bend, segments=segments)[1:]
            )

        self.assertFalse(validate(original))
        changed = duct_walk._repair_fillet_overlap(original, bend, [duct], validate)
        self.assertIsNotNone(changed)
        self.assertTrue(validate(changed))
        self.assertEqual(changed[:2], original[:2])
        self.assertEqual(changed[-2:], original[-2:])

    def test_full_route_in_a_permitted_duct_can_still_have_a_bad_front_lead(self):
        duct = cc.Duct(("adjacent", 0, 0, 120, True), 0)
        pts = [
            (30, -50, 53),
            (30, -50, 64),
            (110, -50, 64),
            (110, -50, 20),
            (110, 0, 20),
            (96, 0, 20),
            (96, -42, 20),
        ]
        wire = dict(
            start=pts[0],
            end=pts[-1],
            start_direction=(0, 0, 1),
            end_direction=(0, 1, 0),
            diameter=2,
            fillet_radius=3.5,
        )
        self.assertFalse(recovery._valid_receivers(wire, dict(points=pts), [duct]))

    def test_two_blocked_junctions_can_point_to_the_same_movable_wire(self):
        ducts = [
            cc.Duct(("top", 12.5, 50, 70, True), 0),
            cc.Duct(("vertical", 0, -50, 100, False), 0),
            cc.Duct(("middle", 12.5, 0, 70, True), 0),
        ]
        wires = {"neighbor", "one_side"}
        with patch.object(
            recovery,
            "_junction",
            side_effect=[
                (False, Counter(fixed=8, neighbor=3, one_side=10)),
                (False, Counter(fixed=9, neighbor=2)),
            ],
        ):
            jobs = recovery._jobs(
                {"start": (40, 40, 20), "end": (60, -10, 20)},
                [("top", "vertical", "middle")],
                ducts,
                [],
                cc.Occupancy(),
                wires,
            )
        self.assertEqual(jobs, [(("top", "vertical", "middle"), "neighbor")])

    def test_recovery_commits_the_target_and_blocker_together(self):
        def record(y):
            return dict(points=[(0, y, 20), (50, y, 20)], diameter=2, fillet_radius=0)

        duct = cc.Duct(("row", 0, 0, 100, True), 0)
        wires = [
            dict(
                row,
                wire_number=name,
                start=row["points"][0],
                end=row["points"][-1],
                start_direction=(1, 0, 0),
                end_direction=(-1, 0, 0),
            )
            for name, row in (("pending", record(0)), ("neighbor", record(4)))
        ]
        old = {"neighbor": record(4)}
        bank = {name: {} for name in ("pending", "neighbor")}
        for restored in (None, record(6)):
            with (
                patch.object(recovery, "_bank", return_value={}),
                patch.object(recovery, "_itineraries", return_value=[("row",)]),
                patch.object(recovery, "_jobs", return_value=[(("row",), "neighbor")]),
                patch.object(
                    recovery.net, "connect_record", side_effect=[record(0), restored]
                ),
            ):
                rows = recovery.recover(wires, [duct], [], {}, bank, {}, old)
            expected = {"pending": record(0), "neighbor": restored} if restored else old
            self.assertEqual(rows, expected)
            self.assertEqual(old, {"neighbor": record(4)})

    def test_a_nearer_usable_tooth_is_tried_before_other_teeth(self):
        duct = cc.Duct(("row", 0, 0, 100, True), 0)
        wire = dict(
            start=(20, -40, 20),
            end=(80, -40, 20),
            diameter=2,
            fillet_radius=0,
            start_direction=(0, 1, 0),
            end_direction=(0, 1, 0),
        )
        near = ("row", [wire["start"], (20, 0, 20)])
        far = ("row", [wire["start"], (20, -25, 20), (30, -25, 20), (30, 0, 20)])
        end = ("row", [wire["end"], (80, 0, 20)])
        options = {"start": [far, near], "end": [end]}
        banks = list(
            recovery._ordered_banks(wire, ("row",), options, [duct], cc.Occupancy())
        )
        self.assertEqual(
            banks,
            [
                ({"start": [near], "end": [end]}, True),
                ({"start": [near, far], "end": [end]}, True),
            ],
        )

    def test_ordinary_pending_wires_retry_before_a_fitted_wire(self):
        duct = cc.Duct(("row", 0, 0, 100, True), 0)
        wires = [
            dict(
                wire_number=name,
                start=(0, y, 20),
                end=(50, y, 20),
                fillet_radius=0,
                inline_fitting=fitting,
            )
            for y, name, fitting in (
                (0, "first", None),
                (4, "second", None),
                (8, "fitted", True),
            )
        ]
        calls = []

        def connect(wire, *args, **kwargs):
            name = wire["wire_number"]
            calls.append(name)
            if calls == ["first"]:
                return None
            return dict(
                points=[wire["start"], wire["end"]], diameter=2, fillet_radius=0
            )

        with (
            patch.object(recovery, "_bank", return_value={}),
            patch.object(recovery, "_itineraries", return_value=[("row",)]),
            patch.object(recovery, "_jobs", return_value=[(("row",), None)]),
            patch.object(recovery, "_connect", side_effect=connect),
        ):
            result = recovery.recover(
                wires, [duct], [], {}, {w["wire_number"]: {} for w in wires}, {}, {}
            )
        self.assertEqual(calls, ["first", "second", "first", "fitted"])
        self.assertEqual(result.keys(), {"first", "second", "fitted"})

    def test_clear_itinerary_precedes_a_shorter_displacement(self):
        duct = cc.Duct(("row", 0, 0, 100, True), 0)
        wires = [
            dict(wire_number=name, start=(10, y, 20), end=(90, y, 20))
            for name, y in (("pending", 0), ("neighbor", 4))
        ]
        old = dict(
            neighbor=dict(
                points=[(10, 4, 20), (90, 4, 20)], diameter=2, fillet_radius=0
            )
        )
        candidate = dict(points=[(10, 0, 20), (90, 0, 20)], diameter=2, fillet_radius=0)
        short, clear = ("row",), ("first", "second", "third")
        with (
            patch.object(recovery, "_bank", return_value={}),
            patch.object(recovery, "_itineraries", return_value=[short, clear]),
            patch.object(
                recovery, "_jobs", return_value=[(short, "neighbor"), (clear, None)]
            ),
            patch.object(recovery, "_connect", return_value=candidate) as connect,
        ):
            rows = recovery.recover(
                wires, [duct], [], {}, {w["wire_number"]: {} for w in wires}, {}, old
            )
        connect.assert_called_once()
        self.assertEqual(connect.call_args.args[1], clear)
        self.assertEqual(rows, {**old, "pending": candidate})

    def test_replacement_cannot_create_a_new_exposed_front_end(self):
        wire = dict(wire_number="existing", fillet_radius=0)
        with patch.object(
            recovery.front_approach,
            "check_exposure",
            side_effect=[{"violations": [{"side": "end"}]}, {"violations": []}],
        ):
            self.assertFalse(recovery._preserves_approaches(wire, {}, {}, []))


if __name__ == "__main__":
    unittest.main()
