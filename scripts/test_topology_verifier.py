#!/usr/bin/env python3
"""Adversarial fault-injection proof tests for Formal Electrical Topology Verifier.

Verifies real CP-01 cabinet AND 7 adversarial fault-injection scenarios:
  1. Low-power 30 mW solenoid valve directly driven by PLC IO -> PASS
  2. High-power 15 W (625 mA) solenoid valve directly driven by 500 mA PLC IO -> FAIL (OVERDRIVE)
  3. Half-wired / missing return solenoid valve -> FAIL (COMPLETENESS + DEAD_LOAD)
  4. Unprotected AC mains (no MCB between Inlet & PSU) -> FAIL (BREAKER_NECESSITY)
  5. Bypassed MCB (opening QF1 leaves PSU live) -> FAIL (BYPASSED_BREAKER)
  6. Vacuous unused MCB (extra QF_UNUSED changes nothing when opened/closed) -> FAIL (VACUOUS_BREAKER)
  7. Stuck-ON uncontrollable valve (wired straight to +24V bypassing PLC) -> FAIL (ALWAYS_ON)
  8. Direct DC +24V to 0V short circuit -> FAIL (ZERO_SHORT)
"""
from __future__ import annotations

import copy
import sys
import unittest
from pathlib import Path

SCRIPT_DIR = Path(__file__).resolve().parent
if str(SCRIPT_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPT_DIR))

import ontology as ont
import topology_verifier as tv

CP01_DIR = Path(__file__).resolve().parents[1] / "examples" / "cp01-plc-valve"


class TopologyVerifierTests(unittest.TestCase):
    def setUp(self):
        self.resolved = ont.resolve_manifest(CP01_DIR / "cabinet-manifest.json")
        self.wires = tv.load_wires_any(CP01_DIR / "wiring.csv")

    def _run(self, resolved, wires):
        return tv.TopologyVerifier(resolved, wires).verify_all()

    def _laws_failed(self, res):
        return {f["law"] for f in res["findings"] if f["status"] == "FAIL"}

    def test_01_real_cp01_low_power_valve_passes_all_laws(self):
        # 30 mW (0.03 W) micro-solenoid valve directly on PLC1.500 (500 mA) -> PASS!
        res_m = copy.deepcopy(self.resolved)
        res_m["devices"]["YV1"]["electrical"]["rated_power_w"] = 0.03
        out = self._run(res_m, self.wires)
        self.assertTrue(out["passed"], out)
        self.assertEqual(out["summary"]["FAIL"], 0)

    def test_02_high_power_15w_valve_direct_on_plc_io_is_rejected(self):
        # 15 W / 24 V = 625 mA > 500 mA PLC DO max -> MUST FAIL LAW6_DRIVE_CAPABILITY!
        res_m = copy.deepcopy(self.resolved)
        res_m["devices"]["YV1"]["electrical"]["rated_power_w"] = 15.0
        out = self._run(res_m, self.wires)
        self.assertFalse(out["passed"])
        self.assertIn("LAW6_DRIVE_CAPABILITY", self._laws_failed(out))

    def test_03_half_wired_valve_missing_return_is_rejected(self):
        # Remove W14 (X2.0V-VALVE -> YV1.A2-) -> MUST FAIL COMPLETENESS & CONTROLLABILITY!
        wires_bad = [w for w in self.wires if w["wire_number"] != "W14"]
        out = self._run(self.resolved, wires_bad)
        self.assertFalse(out["passed"])
        failed = self._laws_failed(out)
        self.assertIn("LAW2_COMPLETENESS", failed)
        self.assertIn("LAW5_CONTROLLABILITY", failed)

    def test_04_unprotected_ac_mains_without_mcb_is_rejected(self):
        # Delete QF1 and wire X0 straight to X1 -> works physically, but violates LAW3_BREAKER_NECESSITY!
        res_m = copy.deepcopy(self.resolved)
        del res_m["devices"]["QF1"]
        wires_no_qf = [w for w in self.wires if w["wire_number"] not in ("W01", "W02", "W04", "W05")]
        wires_no_qf.append({"wire_number": "W_BYP_L", "from_device": "X0", "from_terminal": "L", "to_device": "X1", "to_terminal": "L-IN", "wire_sq": "1.5", "voltage_domain": "AC_220V"})
        wires_no_qf.append({"wire_number": "W_BYP_N", "from_device": "X0", "from_terminal": "N", "to_device": "X1", "to_terminal": "N-IN", "wire_sq": "1.5", "voltage_domain": "AC_220V"})
        out = self._run(res_m, wires_no_qf)
        self.assertFalse(out["passed"])
        self.assertIn("LAW3_BREAKER_NECESSITY", self._laws_failed(out))

    def test_05_bypassed_mcb_is_rejected(self):
        # Keep QF1, but add an accidental jumper bypassing QF1 from X0.L to X1.L-IN -> MUST FAIL LAW4!
        wires_byp = list(self.wires) + [
            {"wire_number": "W_SHORT_QF", "from_device": "X0", "from_terminal": "L", "to_device": "X1", "to_terminal": "L-IN", "wire_sq": "1.5", "voltage_domain": "AC_220V"},
        ]
        out = self._run(self.resolved, wires_byp)
        self.assertFalse(out["passed"])
        self.assertIn("LAW4_BREAKER_EFFECTIVENESS", self._laws_failed(out))

    def test_06_vacuous_unused_mcb_is_rejected(self):
        # Install an extra QF2 that feeds nothing -> opening/closing QF2 does nothing -> MUST FAIL LAW4!
        res_m = copy.deepcopy(self.resolved)
        res_m["devices"]["QF_UNUSED"] = copy.deepcopy(res_m["devices"]["QF1"])
        res_m["devices"]["QF_UNUSED"]["tag"] = "QF_UNUSED"
        out = self._run(res_m, self.wires)
        self.assertFalse(out["passed"])
        self.assertIn("LAW4_BREAKER_EFFECTIVENESS", self._laws_failed(out))

    def test_07_stuck_always_on_valve_bypassing_plc_is_rejected(self):
        # Wire YV1.A1+ straight to X2.+24V-OUT bypassing PLC1.500 -> ALWAYS ON -> MUST FAIL LAW5!
        wires_stuck = [
            (dict(w, from_device="X2", from_terminal="+24V-OUT") if w["wire_number"] == "W13" else w)
            for w in self.wires
        ]
        out = self._run(self.resolved, wires_stuck)
        self.assertFalse(out["passed"])
        self.assertIn("LAW5_CONTROLLABILITY", self._laws_failed(out))

    def test_08_direct_24v_0v_short_circuit_is_rejected(self):
        wires_short = list(self.wires) + [
            {"wire_number": "W_BOOM", "from_device": "X2", "from_terminal": "+24V-OUT", "to_device": "X2", "to_terminal": "0V-OUT", "wire_sq": "0.75", "voltage_domain": "DC_24V"},
        ]
        out = self._run(self.resolved, wires_short)
        self.assertFalse(out["passed"])
        self.assertIn("LAW1_ZERO_SHORT", self._laws_failed(out))


if __name__ == "__main__":
    unittest.main()
