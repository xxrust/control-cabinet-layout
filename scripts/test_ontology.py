#!/usr/bin/env python3
"""Unit tests for the Electrical Component Ontology (QET + FreeCAD SSOT validation)."""
from pathlib import Path
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ontology as ont

EXAMPLE_DIR = Path(__file__).resolve().parents[1] / "examples" / "cp01-plc-valve"
MANIFEST = EXAMPLE_DIR / "cabinet-manifest.json"
QET = EXAMPLE_DIR / "control.qet"


def main():
    lib = ont.load_library()
    assert len(lib) >= 8, f"Expected >= 8 components, got {len(lib)}"

    # 1. Positive test: real CP-01 QET schematic passes 100% of ontology checks
    res = ont.validate_qet_file(QET, MANIFEST)
    assert res["passed"], f"Expected valid QET to pass, got errors: {res['errors']}"
    assert res["wire_count"] == 19, res["wire_count"]
    assert res["termination_count"] == 38, res["termination_count"]
    print(f"[PASS] Real QET schematic validated: {res['wire_count']} wires, {res['termination_count']} terminations")

    # 2. Negative tests: ensure bad wiring is caught immediately with clear errors
    resolved = ont.resolve_manifest(MANIFEST)
    bad_cases = [
        (
            "AC_TO_DC_VOLTAGE_MISMATCH",
            [{"wire_number": "ERR1", "from_device": "QF1", "from_terminal": "2",
              "to_device": "PLC1", "to_terminal": "24V", "wire_sq": 1.25}],
            "VOLTAGE DOMAIN MISMATCH",
        ),
        (
            "SMC_VALVE_POLARITY_REVERSED",
            [{"wire_number": "ERR2", "from_device": "X2", "from_terminal": "+24V-OUT",
              "to_device": "YV1", "to_terminal": "A2-", "wire_sq": 0.75}],
            "POLARITY ERROR",
        ),
        (
            "PLC_PNP_C1_TO_0V_POLARITY",
            [{"wire_number": "ERR3", "from_device": "X2", "from_terminal": "0V-OUT",
              "to_device": "PLC1", "to_terminal": "C1", "wire_sq": 0.75}],
            "POLARITY ERROR",
        ),
        (
            "PE_MIXED_WITH_0V",
            [{"wire_number": "ERR4", "from_device": "X1", "from_terminal": "PE-PLC",
              "to_device": "PLC1", "to_terminal": "0V", "wire_sq": 0.75}],
            "VOLTAGE DOMAIN MISMATCH",
        ),
        (
            "WIRE_GAUGE_TOO_LARGE_FOR_PLC_M3",
            [{"wire_number": "ERR5", "from_device": "X2", "from_terminal": "+24V-OUT",
              "to_device": "PLC1", "to_terminal": "24V", "wire_sq": 2.5}],
            "out of terminal range",
        ),
        (
            "WRONG_TERMINATION_FERRULE_ON_M3_SCREW",
            [{"wire_number": "ERR6", "from_device": "X2", "from_terminal": "+24V-OUT",
              "to_device": "PLC1", "to_terminal": "24V", "wire_sq": 0.75, "to_termination": "E7508"}],
            "incompatible with terminal style",
        ),
        (
            "FORK_LUG_FORBIDDEN_ON_FG_SCREW",
            [{"wire_number": "ERR7", "from_device": "X1", "from_terminal": "PE-PLC",
              "to_device": "PLC1", "to_terminal": "FG", "wire_sq": 0.75, "to_termination": "Y1.25-3"}],
            "requires R_LUG",
        ),
        (
            "DOUBLE_WIRE_INTO_SINGLE_CAPACITY_PIN",
            [
                {"wire_number": "ERR8A", "from_device": "PLC1", "from_terminal": "500",
                 "to_device": "YV1", "to_terminal": "A1+", "wire_sq": 0.3},
                {"wire_number": "ERR8B", "from_device": "PLC1", "from_terminal": "500",
                 "to_device": "YV1", "to_terminal": "A1+", "wire_sq": 0.3},
            ],
            "exceeds max_conductors=1",
        ),
    ]

    for name, wires, expected_sub in bad_cases:
        r = ont.validate_wiring(resolved, wires)
        assert not r["passed"], f"{name} unexpectedly passed!"
        joined = " | ".join(r["errors"])
        assert expected_sub in joined, f"{name}: expected {expected_sub!r} in {joined!r}"
        print(f"[PASS] Caught {name}: {r['errors'][0]}")

    # 3. Provenance gate test: unverified / placeholder ontologies MUST be blocked by default
    with tempfile.TemporaryDirectory() as td:
        fake_lib = dict(lib)
        fake_lib["fake_placeholder_drv"] = {
            "id": "fake_placeholder_drv",
            "manufacturer": "Fake",
            "part_number": "FAKE-01",
            "category": "Driver",
            "provenance": {
                "geometry_source": "placeholder",
                "step_verified": False,
                "step_sha256": None,
                "pinout_source": "unverified",
                "pinout_verified": False,
            },
            "clearances_mm": {"top": 10, "bottom": 10, "left": 5, "right": 5, "front": 10, "source": "guess"},
            "electrical": {"voltage_domains": ["DC_24V"]},
            "step": {"relative_path": "parametric:fake_placeholder_drv"},
            "terminals": [],
        }
        fake_manifest = Path(td) / "fake-manifest.json"
        fake_manifest.write_text(
            '{"cabinet":"FAKE-TEST","devices":{"DRV1":{"component_id":"fake_placeholder_drv","position_mm":[0,0,0]}}}',
            encoding="utf-8",
        )
        fake_resolved = ont.resolve_manifest(fake_manifest, lib=fake_lib)
        r_strict = ont.validate_wiring(fake_resolved, [])
        assert not r_strict["passed"], "Fake placeholder ontology unexpectedly passed strict validation!"
        assert any("UNVERIFIED_ONTOLOGY" in e for e in r_strict["errors"]), r_strict["errors"]
        assert "DRV1" in r_strict["unverified_devices"], r_strict
        print(f"[PASS] Provenance gate BLOCKED unverified placeholder: {r_strict['errors'][0]}")

        r_draft = ont.validate_wiring(fake_resolved, [], allow_draft=True)
        assert r_draft["passed"] and r_draft["draft_mode"], r_draft
        assert "DRV1" in r_draft["unverified_devices"] and r_draft["warnings"], r_draft
        print(f"[PASS] Draft mode explicitly flags unverified devices: {r_draft['unverified_devices']}")

    # 4. QET .elmt symbol export test
    with tempfile.TemporaryDirectory() as td:
        for cid, comp in lib.items():
            out = ont.export_qet_elmt(comp, Path(td) / f"{cid}.elmt")
            text = out.read_text(encoding="utf-8")
            assert "<definition" in text and comp["part_number"] in text
            for t in comp["terminals"]:
                assert f'name="{t["name"]}"' in text
    print(f"[PASS] Exported and verified QET .elmt symbols for all {len(lib)} ontology components")


if __name__ == "__main__":
    main()
