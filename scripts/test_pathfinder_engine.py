"""Generality tests for the C++17 3D PathFinder / RRR routing engine."""

import unittest

import capsule_check as cc
import front_approach
import harness_pack as pack
import pathfinder_engine


class PathFinderEngineTests(unittest.TestCase):
    def test_translated_renamed_different_pitch_with_fitting(self):
        # Arbitrary translated frame (+137.5, -215.0, +12.0), custom names, and 12mm comb pitch
        dx, dy, dz = 137.5, -215.0, 12.0
        row_a = cc.Duct(
            dict(
                name="CUSTOM_UPPER_TRUNK",
                x=dx,
                y=dy,
                length=140.0,
                horizontal=True,
                comb_pitch_mm=12.0,
            ),
            dz,
        )
        riser = cc.Duct(
            dict(
                name="CUSTOM_SIDE_RISER",
                x=dx + 152.5,
                y=dy - 115.0,
                length=180.0,
                horizontal=False,
                comb_pitch_mm=12.0,
            ),
            dz,
        )
        ducts = cc.apply_junction_cutouts([row_a, riser])

        def sh(p):
            return (p[0] + dx, p[1] + dy, p[2] + dz)

        boxes = [("MODULE_A", (*sh((21, -58, 0)), *sh((46, -42, 50))))]
        base_wire = dict(
            start_direction=(0, 0, 1),
            end_direction=(0, 1, 0),
            from_device="MODULE_A",
            to_device="MODULE_B",
            diameter=1.8,
            fillet_radius=3.5,
            routing_ceiling_mm=110.0 + dz,
        )
        wires = [
            dict(
                base_wire,
                wire_number="NET_ALPHA",
                start=sh((30, -50, 53)),
                end=sh((84, -42, 23)),
            ),
            dict(
                base_wire,
                wire_number="NET_BETA",
                start=sh((34, -50, 53)),
                end=sh((90, -42, 23)),
                inline_fitting=dict(side="end", length=6.0, radius=1.6, reach=130.0),
            ),
            dict(
                base_wire,
                wire_number="NET_GAMMA",
                start=sh((38, -50, 53)),
                end=sh((96, -42, 23)),
            ),
            dict(
                base_wire,
                wire_number="NET_DELTA",
                start=sh((55, -42, 23)),
                start_direction=(0, 1, 0),
                end=sh((125, -75, 23)),
                end_direction=(1, 0, 0),
                from_device="MODULE_C",
                to_device="MODULE_D",
            ),
        ]
        rows = pathfinder_engine.route_all(wires, ducts, boxes, {})
        self.assertEqual(set(rows), {"NET_ALPHA", "NET_BETA", "NET_GAMMA", "NET_DELTA"})
        self.assertEqual(len(rows["NET_BETA"]["fittings"]), 1)
        audit = front_approach.check_exposure(wires, rows, ducts, check_receivers=True)
        self.assertEqual(audit["status"], "PASS")
        self.assertEqual(audit["violations"], [])
        self.assertEqual(audit["receiver_violations"], [])
        for name, row in rows.items():
            other = pack.make_occupancy({k: v for k, v in rows.items() if k != name})
            for piece in (row, *row.get("fittings", ())):
                seg = list(cc.pieces(piece["points"], piece["fillet_radius"]))
                self.assertFalse(other.hits(seg, piece["diameter"] / 2, 0.0))


if __name__ == "__main__":
    unittest.main()
