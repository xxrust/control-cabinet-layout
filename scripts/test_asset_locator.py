"""Unit tests for asset_locator priority lookup and local user library persistence."""

import tempfile
import unittest
from pathlib import Path

import asset_locator as al


class AssetLocatorTests(unittest.TestCase):
    def test_priority_cwd_over_user_library_and_web_fallback_flags(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            cfg = root / "asset_library.json"
            exec_dir = root / "workspace"
            user_lib = root / "my_cad_lib"
            (exec_dir / "VendorA").mkdir(parents=True)
            (user_lib / "VendorA").mkdir(parents=True)
            (user_lib / "VendorB").mkdir(parents=True)

            cwd_step = exec_dir / "VendorA" / "KV-NC32T.stp"
            lib_step_dup = user_lib / "VendorA" / "KV-NC32T.stp"
            lib_step_only = user_lib / "VendorB" / "A9F74216.step"
            cwd_step.write_text("STEP_CWD", encoding="utf-8")
            lib_step_dup.write_text("STEP_LIB", encoding="utf-8")
            lib_step_only.write_text("STEP_ONLY_LIB", encoding="utf-8")

            # Before user library is configured: missing asset signals needs_user_library_config=True
            r_unconf = al.find_3d_assets("A9F74216", cwd=exec_dir, config_path=cfg)
            self.assertEqual(r_unconf["status"], "NOT_FOUND")
            self.assertTrue(r_unconf["needs_user_library_config"])
            self.assertFalse(r_unconf["needs_web_search"])

            # Persist user library locally
            al.save_user_libraries([user_lib], config_path=cfg)
            self.assertEqual(al.load_user_libraries(cfg), [user_lib.resolve()])

            # Priority 1: execution dir beats user library for duplicate model
            r_dup = al.find_3d_assets("KV-NC32T", cwd=exec_dir, config_path=cfg)
            self.assertEqual(r_dup["status"], "FOUND")
            self.assertEqual(r_dup["matches"][0]["source"], "cwd")
            self.assertEqual(Path(r_dup["matches"][0]["path"]), cwd_step.resolve())
            self.assertEqual(r_dup["matches"][1]["source"], "user_library")

            resolved, src = al.resolve_asset_path("VendorA/KV-NC32T.stp", cwd=exec_dir, config_path=cfg)
            self.assertEqual(src, "cwd")
            self.assertEqual(resolved, cwd_step.resolve())

            # Priority 2: falls back to user library when absent from execution dir
            r_lib = al.find_3d_assets("A9F74216", cwd=exec_dir, config_path=cfg)
            self.assertEqual(r_lib["status"], "FOUND")
            self.assertEqual(r_lib["matches"][0]["source"], "user_library")
            self.assertEqual(Path(r_lib["matches"][0]["path"]), lib_step_only.resolve())

            resolved2, src2 = al.resolve_asset_path("VendorB/A9F74216.step", cwd=exec_dir, config_path=cfg)
            self.assertEqual(src2, "user_library")
            self.assertEqual(resolved2, lib_step_only.resolve())

            # Priority 3: only when BOTH cwd and user library miss, signal needs_web_search=True
            r_miss = al.find_3d_assets("NON_EXISTENT_MODEL_999", cwd=exec_dir, config_path=cfg)
            self.assertEqual(r_miss["status"], "NOT_FOUND")
            self.assertFalse(r_miss["needs_user_library_config"])
            self.assertTrue(r_miss["needs_web_search"])

            # Add & remove library persistence check
            lib2 = root / "extra_lib"
            lib2.mkdir()
            al.add_user_libraries([lib2], config_path=cfg)
            self.assertEqual(len(al.load_user_libraries(cfg)), 2)
            al.remove_user_libraries([lib2], config_path=cfg)
            self.assertEqual(al.load_user_libraries(cfg), [user_lib.resolve()])

    def test_sibling_cpoints_cjk_query_and_quarantine_skip(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td)
            cfg = root / "asset_library.json"
            lib = root / "sw_lib"
            good_dir = lib / "Omron" / "中间继电器" / "MY4NJ"
            bad_dir = lib / "_异常配置隔离" / "MY4NJ_broken"
            good_dir.mkdir(parents=True)
            bad_dir.mkdir(parents=True)
            (good_dir / "MY4NJ.step").write_text("STEP_OK", encoding="utf-8")
            (good_dir / "cpoints.json").write_text(
                '{"cpoints": [{"name": "0_0"}, {"name": "0_1"}]}', encoding="utf-8"
            )
            (good_dir / "ontology.json").write_text('{"id": "omron_my4nj"}', encoding="utf-8")
            (bad_dir / "MY4NJ.step").write_text("STEP_BROKEN", encoding="utf-8")

            al.save_user_libraries([lib], config_path=cfg)
            res = al.find_3d_assets("MY4NJ", cwd=root, config_path=cfg)
            self.assertEqual(res["status"], "FOUND")
            self.assertEqual(len(res["matches"]), 1)
            m = res["matches"][0]
            self.assertEqual(Path(m["cpoints_path"]), (good_dir / "cpoints.json").resolve())
            self.assertEqual(m["cpoint_count"], 2)
            self.assertEqual(Path(m["ontology_path"]), (good_dir / "ontology.json").resolve())
            self.assertEqual(m["component_id"], "omron_my4nj")

            res_cjk = al.find_3d_assets("中间继电器", cwd=root, config_path=cfg)
            self.assertEqual(res_cjk["status"], "FOUND")
            self.assertEqual(len(res_cjk["matches"]), 1)


if __name__ == "__main__":
    unittest.main()
