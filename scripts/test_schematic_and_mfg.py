#!/usr/bin/env python3
"""Regression unit tests for IEC 60617 multi-folio schematic engines & shop-floor manufacturing export."""
from __future__ import annotations

import csv
import sys
import tempfile
import unittest
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import auto_schematic
import iec_symbols
import manufacturing_export
import ontology as ont
import schematic_engine

import os
CP01_DIR = Path(__file__).resolve().parents[1] / "examples" / "cp01-plc-valve"
CP02_TRIAL = Path(os.environ.get("CP02_TRIAL_DIR", "")) if os.environ.get("CP02_TRIAL_DIR") else Path("__optional_cp02_not_present__")


class SchematicAndManufacturingTests(unittest.TestCase):
    def test_iec_symbols_cover_all_22_ontologies_with_vector_primitives(self):
        lib = ont.load_library()
        self.assertGreaterEqual(len(lib), 22)
        for cid, comp in lib.items():
            def_el = iec_symbols.build_ontology_elmt(comp)
            desc = def_el.find("description")
            self.assertIsNotNone(desc, cid)
            has_vector = any(desc.find(tag) is not None for tag in ("line", "circle", "arc", "polygon"))
            self.assertTrue(has_vector, f"{cid} fell back to plain rect without IEC vector geometry")
            exported_pins = {t.attrib["name"] for t in desc.findall("terminal")}
            expected_pins = {t["name"] for t in comp["terminals"]}
            self.assertEqual(exported_pins, expected_pins, f"{cid} pin mismatch")

    def test_cp01_universal_auto_schematic_passes_parity_and_ontology(self):
        if not CP01_DIR.exists():
            self.skipTest("CP-01 reference directory not present")
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            res = auto_schematic.run_auto_schematic(
                CP01_DIR / "cabinet-manifest.json",
                CP01_DIR / "wiring.csv",
                td_p / "cp01_auto.qet",
                td_p / "svgs",
            )
            self.assertTrue(res["passed"], res)
            self.assertEqual(res["qet_wires"], 19)
            self.assertEqual(res["csv_wires"], 19)
            self.assertGreaterEqual(res["folios"], 4)
            self.assertTrue((td_p / "svgs" / "AUTO-E-01.svg").is_file())

    def test_cp02_studio_schematic_passes_89_wire_parity(self):
        if not CP02_TRIAL.exists():
            self.skipTest("CP-02 trial directory not present")
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            res = schematic_engine.build_cp02_schematic_package(
                CP02_TRIAL, td_p / "svgs", td_p / "cp02.qet",
            )
            self.assertTrue(res["passed"], res)
            self.assertEqual(res["folios"], 6)
            self.assertEqual(res["qet_wires"], 89)
            self.assertEqual(res["iec_vector_symbols"], res["embedded_symbols"])

    def test_cp02_manufacturing_export_cutting_bom_and_cnc_dxf(self):
        if not CP02_TRIAL.exists():
            self.skipTest("CP-02 trial directory not present")
        with tempfile.TemporaryDirectory() as td:
            td_p = Path(td)
            res_cut = manufacturing_export.export_cutting_and_bom(CP02_TRIAL, td_p)
            self.assertEqual(res_cut["total_wires"], 89)
            self.assertGreater(res_cut["total_wire_cut_m"], res_cut["total_wire_model_m"])
            self.assertEqual(res_cut["status_counts"].get("READY"), 72)

            with (td_p / "下料与端接表.csv").open(encoding="utf-8-sig") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 89)
            self.assertIn("模型中心线长_mm", rows[0])
            self.assertIn("端头剥线理线余量_mm", rows[0])
            self.assertIn("建议下料长_mm", rows[0])

            res_dxf = manufacturing_export.export_panel_cutout_dxf(CP02_TRIAL, td_p)
            self.assertTrue(res_dxf["cnc_ligament_passed"], res_dxf)
            self.assertGreaterEqual(res_dxf["min_flange_edge_clearance_mm"], 5.0)
            dxf_text = (td_p / "底板开孔图_CNC.dxf").read_text(encoding="utf-8")
            self.assertIn("ENTITIES", dxf_text)
            self.assertIn("CUTOUT", dxf_text)
            self.assertIn("MOUNT_HOLES", dxf_text)
            self.assertIn("EOF", dxf_text)


if __name__ == "__main__":
    unittest.main()
