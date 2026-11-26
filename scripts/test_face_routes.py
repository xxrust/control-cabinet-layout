import subprocess
import tempfile
import unittest
from pathlib import Path

import capsule_check as cc
import face_routes as face
import harness_pack


class FrontLeadTest(unittest.TestCase):
    def test_measures_wander_across_device_separately_from_the_comb_approach(self):
        d = cc.Duct(("bank", 0, 0, 100, True), 0)
        box = ("device", (10, 40, 0, 90, 90, 60))
        wire = dict(
            start=(30, 65, 65),
            end=(35, -30, 26),
            start_direction=(0, 0, 1),
            end_direction=(0, 1, 0),
            diameter=2,
            fillet_radius=2,
            from_device="device",
            to_device="sink",
        )
        points = [
            wire["start"],
            (30, 65, 72),
            (30, 35, 72),
            (35, 23, 26),
            (35, -30, 26),
        ]
        row = dict(points=points)
        self.assertEqual(face.measure(wire, "start", row, d, [d], [box]), (0, 5, 35))
        row["points"] = [*points[:2], (35, 50, 72), *points[3:]]
        self.assertEqual(face.measure(wire, "start", row, d, [d], [box]), (5, 5, 35))

    def test_joint_choice_preserves_pin_order_and_accounts_for_all_jackets(self):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            exe = harness_pack.build_selector(folder)
            options = folder / "inputs"
            # The individually cheapest options swap the pin order. The first
            # ordered alternative intersects the second wire at its sleeve.
            options.write_text("""2
1 3
0 1 0 0 0 10 15 1
1 0 0 0 10 0 0
0 2 0 0 0 10 9 2
1 0 20 0 10 20 0
2 0 31 0 10 31 0
0 3 0 0 0 10 9 1
1 0 40 0 10 40 0
1 1
0 1 0 0 0 12 11 1
1 0 30 0 10 30 0
""")
            answer = folder / "answer"
            subprocess.run([exe, options, answer, "--front"], check=True)
            self.assertEqual(answer.read_text().split(), ["2", "0"])


if __name__ == "__main__":
    unittest.main()
