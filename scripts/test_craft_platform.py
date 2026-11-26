"""Unit tests for craft_schema, panel_layout, and craft_audit."""

import unittest

import capsule_check as cc
from craft_audit import audit_craft
from craft_schema import (
    bundle_curtain_obstacles,
    infer_wire_craft,
    l3_trunk_reserve_obstacles,
)
from panel_layout import optimize_panel_layout


class CraftPlatformTests(unittest.TestCase):
    def test_panel_layout_groups_external_device_and_eliminates_overlap(self):
        ports = [
            dict(name="J_AC", width_mm=85.7, target_x_mm=-194.0, weight=3, zone_domain="E1_POWER", pin_side="left", z_mm=75.0),
            dict(name="J_CAM", width_mm=18.0, target_x_mm=-106.0, weight=4, zone_domain="E2_CONTROL", z_mm=55.0),
            dict(name="J_PC24", width_mm=18.0, target_x_mm=-52.0, weight=3, zone_domain="E2_CONTROL", field_device_group="MINI_PC", z_mm=55.0),
            dict(name="J_RJ2", width_mm=61.1, target_x_mm=7.0, weight=2, zone_domain="E3_COMM", field_device_group="MINI_PC", z_mm=115.0),
            dict(name="J_RJ1", width_mm=61.1, target_x_mm=147.0, weight=2, zone_domain="E3_COMM", field_device_group="MINI_PC", z_mm=115.0),
            dict(name="J_PLC", width_mm=32.0, target_x_mm=24.0, weight=6, zone_domain="E2_CONTROL", z_mm=55.0),
            dict(name="J_MOT", width_mm=18.0, target_x_mm=157.0, weight=4, zone_domain="E1_MOTOR", z_mm=55.0),
            dict(name="J_ENC", width_mm=32.0, target_x_mm=100.0, weight=5, zone_domain="E3_SENSITIVE", z_mm=55.0),
            dict(name="J_SPLIT", width_mm=98.0, target_x_mm=170.0, weight=7, zone_domain="MULTI_CABLE", pin_side="right", z_mm=65.0),
        ]
        sol = optimize_panel_layout(ports, -243.0, 243.0, wall_margin=4.0, default_gap=5.0)
        ordered = [k for k, _ in sorted(sol.items(), key=lambda kv: kv[1]["x"])]
        self.assertEqual(ordered[0], "J_AC")
        self.assertEqual(ordered[-1], "J_SPLIT")
        # MINI_PC ports must be contiguous
        pc_idx = sorted(ordered.index(k) for k in ("J_PC24", "J_RJ2", "J_RJ1"))
        self.assertEqual(pc_idx, list(range(pc_idx[0], pc_idx[0] + 3)))
        # Zero X overlap across all ports
        for a, b in zip(ordered, ordered[1:]):
            self.assertLessEqual(sol[a]["x_max"], sol[b]["x_min"] + 1e-6)

    def test_craft_audit_catches_weaving_and_coplanarity_and_passes_when_fixed(self):
        ducts = [
            cc.Duct(("D_L", -227.5, -305.0, 416.0, False), 0.0),
            cc.Duct(("D_BOT", -215.0, -292.5, 430.0, True), 0.0),
        ]
        wires = [
            dict(wire_number="W01", from_device="J_AC", to_device="QF1", diameter=2.8, fillet_radius=3.5,
                 start=(-201.0, -340.0, 76.0), end=(-201.0, -75.0, 20.0), start_direction=(0, 1, 0), end_direction=(0, -1, 0)),
            dict(wire_number="W02", from_device="J_AC", to_device="QF1", diameter=2.8, fillet_radius=3.5,
                 start=(-192.0, -340.0, 76.0), end=(-192.0, -75.0, 20.0), start_direction=(0, 1, 0), end_direction=(0, -1, 0)),
            dict(wire_number="W03", from_device="J_AC", to_device="X1", diameter=2.8, fillet_radius=3.5,
                 start=(-183.0, -340.0, 76.0), end=(-60.0, -180.0, 20.0), start_direction=(0, 1, 0), end_direction=(0, -1, 0)),
            dict(wire_number="C03", from_device="OPT1", to_device="J_RJ2", diameter=6.0, fillet_radius=30.0,
                 start=(7.0, -40.0, 150.0), end=(-150.0, -344.9, 145.0), start_direction=(0, 0, 1), end_direction=(0, 1, 0)),
        ]
        craft = {
            "W01": infer_wire_craft(wires[0], {"voltage_domain": "AC_220V"}, explicit={"bundle_group": "J_AC_MAIN"}),
            "W02": infer_wire_craft(wires[1], {"voltage_domain": "AC_220V"}, explicit={"bundle_group": "J_AC_MAIN"}),
            "W03": infer_wire_craft(wires[2], {"voltage_domain": "PE"}, explicit={"bundle_group": "J_AC_MAIN", "emc_class": "E1_POWER"}),
            "C03": infer_wire_craft(wires[3], {"voltage_domain": "ETHERNET"}, {"kind": "ethernet"}),
        }
        panel_bad = {
            "J_AC": dict(x=-192.0, width_mm=85.7, zone_domain="E1_POWER"),
            "J_RJ2": dict(x=-150.0, width_mm=61.1, zone_domain="E3_COMM"),
        }
        # Weaving case: C03 goes behind W01 (z=76 until y=-325) and in front of W02/W03, and W01/W02/W03 have 14mm Z spread
        routes_bad = {
            "W01": dict(points=[(-201.0, -340.0, 76.0), (-201.0, -325.0, 76.0), (-201.0, -313.5, 21.4), (-201.0, -292.5, 21.4)], diameter=2.8, fillet_radius=3.5),
            "W02": dict(points=[(-192.0, -340.0, 76.0), (-192.0, -315.0, 12.9), (-192.0, -292.5, 12.9)], diameter=2.8, fillet_radius=3.5),
            "W03": dict(points=[(-183.0, -340.0, 76.0), (-183.0, -315.0, 27.0), (-183.0, -292.5, 27.0)], diameter=2.8, fillet_radius=3.5),
            "C03": dict(points=[(-222.0, -292.5, 6.9), (-222.0, -335.0, 6.9), (-150.0, -300.9, 145.0), (-150.0, -344.9, 145.0)], diameter=6.0, fillet_radius=30.0),
        }
        rep_bad = audit_craft(wires, routes_bad, ducts, panel_bad, craft)
        self.assertEqual(rep_bad["status"], "FAIL")
        self.assertEqual(rep_bad["checks"]["bundle_coplanarity"]["status"], "FAIL")
        self.assertEqual(rep_bad["checks"]["no_weaving"]["status"], "FAIL")

        # Curtain obstacles generated from clean co-planar W01/W02/W03 block the weaving C03!
        routes_good = {
            "W01": dict(points=[(-201.0, -340.0, 76.0), (-201.0, -315.0, 15.0), (-201.0, -292.5, 15.0)], diameter=2.8, fillet_radius=3.5),
            "W02": dict(points=[(-192.0, -340.0, 76.0), (-192.0, -315.0, 15.0), (-192.0, -292.5, 15.0)], diameter=2.8, fillet_radius=3.5),
            "W03": dict(points=[(-183.0, -340.0, 76.0), (-183.0, -315.0, 15.0), (-183.0, -292.5, 15.0)], diameter=2.8, fillet_radius=3.5),
            "C03": dict(points=[(-68.0, -292.5, 24.0), (-68.0, -315.0, 115.0), (-68.0, -344.9, 115.0)], diameter=6.0, fillet_radius=12.0),
        }
        curtains = bundle_curtain_obstacles(wires[:3], {k: routes_good[k] for k in ("W01", "W02", "W03")}, ducts, craft)
        self.assertGreater(len(curtains), 0)
        panel_good = {
            "J_AC": dict(x=-196.0, width_mm=85.7, zone_domain="E1_POWER"),
            "J_RJ2": dict(x=-68.0, width_mm=61.1, zone_domain="E3_COMM"),
        }
        rep_good = audit_craft(wires, routes_good, ducts, panel_good, craft)
        self.assertEqual(rep_good["status"], "PASS")

    def test_l3_trunk_reserve_covers_full_duct_width(self):
        ducts = [
            cc.Duct(("D_L", -227.5, -305.0, 416.0, False), 0.0),
            cc.Duct(("D_BOT", -215.0, -292.5, 430.0, True), 0.0),
        ]
        res = l3_trunk_reserve_obstacles(ducts, z_center=27.5, diameter=9.0, end_margin=18.0)
        self.assertEqual(len(res), 6)
        for rec in res.values():
            self.assertEqual(rec["points"][0][2], 27.5)
            self.assertEqual(rec["diameter"], 9.0)

    def test_horizontal_duct_priority_flags_vertical_detour(self):
        ducts = [
            cc.Duct(("D_L", -227.5, -305.0, 416.0, False), 0.0),
            cc.Duct(("D_TOP_L", -215.0, 98.5, 430.0, True), 0.0),
            cc.Duct(("D_BOT", -215.0, -292.5, 430.0, True), 0.0),
        ]
        wire = dict(
            wire_number="W01",
            from_device="J_AC",
            to_device="QF1",
            diameter=2.8,
            fillet_radius=3.5,
            start=(-203.0, -340.0, 76.0),
            end=(-203.0, 18.4, 28.9),
            start_direction=(0.0, 1.0, 0.0),
            end_direction=(0.0, 1.0, 0.0),
        )
        craft = {"W01": infer_wire_craft(wire, {"voltage_domain": "AC_220V"})}
        panel = {"J_AC": dict(x=-203.0, width_mm=85.7, zone_domain="E1_POWER")}
        # Bad route detours sideways from QF1 into vertical duct D_L instead of going up to D_TOP_L
        bad_routes = {
            "W01": dict(
                points=[
                    (-203.0, -340.0, 76.0),
                    (-203.0, -315.0, 15.0),
                    (-203.0, -292.5, 15.0),
                    (-227.5, -292.5, 15.0),
                    (-227.5, 45.0, 28.9),
                    (-203.0, 45.0, 28.9),
                    (-203.0, 18.4, 28.9),
                ],
                diameter=2.8,
                fillet_radius=3.5,
            )
        }
        rep_bad = audit_craft([wire], bad_routes, ducts, panel, craft)
        self.assertEqual(rep_bad["checks"]["horizontal_duct_priority"]["status"], "FAIL")

        # Good route enters D_TOP_L vertically from QF1
        good_routes = {
            "W01": dict(
                points=[
                    (-203.0, -340.0, 76.0),
                    (-203.0, -315.0, 15.0),
                    (-203.0, -292.5, 15.0),
                    (-227.5, -292.5, 15.0),
                    (-227.5, 98.5, 15.0),
                    (-203.0, 98.5, 15.0),
                    (-203.0, 75.0, 28.9),
                    (-203.0, 18.4, 28.9),
                ],
                diameter=2.8,
                fillet_radius=3.5,
            )
        }
        rep_good = audit_craft([wire], good_routes, ducts, panel, craft)
        self.assertEqual(rep_good["checks"]["horizontal_duct_priority"]["status"], "PASS")
        self.assertEqual(rep_good["checks"]["no_duct_hairpin"]["status"], "PASS")

    def test_no_duct_hairpin_catches_180_degree_uturn_inside_duct(self):
        ducts = [
            cc.Duct(("D_L", -227.5, -305.0, 416.0, False), 0.0),
            cc.Duct(("D_MID1", -215.0, -140.0, 430.0, True), 0.0),
            cc.Duct(("D_BOT", -215.0, -292.5, 430.0, True), 0.0),
        ]
        wire = dict(
            wire_number="W89",
            from_device="KA6",
            to_device="TB1",
            diameter=1.8,
            fillet_radius=3.5,
            start=(80.0, -170.0, 29.0),
            end=(-180.0, -225.0, 21.0),
            start_direction=(0.0, 1.0, 0.0),
            end_direction=(0.0, -1.0, 0.0),
        )
        craft = {"W89": infer_wire_craft(wire, {"voltage_domain": "DC_24V"})}
        bad = {
            "W89": dict(
                points=[
                    (80.0, -170.0, 29.0),
                    (80.0, -140.0, 20.0),
                    (-220.0, -140.0, 20.0),
                    (-220.0, -85.0, 20.0),
                    (-235.0, -85.0, 20.0),
                    (-235.0, -292.5, 20.0),
                    (-180.0, -292.5, 20.0),
                    (-180.0, -225.0, 21.0),
                ],
                diameter=1.8,
                fillet_radius=3.5,
            )
        }
        rep = audit_craft([wire], bad, ducts, {}, craft)
        self.assertEqual(rep["checks"]["no_duct_hairpin"]["status"], "FAIL")
        self.assertEqual(rep["checks"]["no_duct_hairpin"]["violations"][0]["duct"], "D_L")


if __name__ == "__main__":
    unittest.main()
