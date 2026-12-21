from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

from prepare_traction import ROOT, load_coefficient, prepare


class PrepareTractionTest(unittest.TestCase):
    def test_both_modes_apply_coefficient_to_feet_and_decks(self):
        for mode in ("normal", "static"):
            with self.subTest(mode=mode), tempfile.TemporaryDirectory() as directory:
                world_path, model_path = prepare(mode, Path(directory), 2.0)
                world = ET.parse(world_path)
                model = ET.parse(model_path)
                feet = [
                    item for item in model.findall(".//collision")
                    if item.get("name", "").endswith("_shank_collision")
                ]
                decks = world.findall(".//model[@name='maze']//collision[@name='deck_collision']")
                self.assertEqual(len(feet), 4)
                self.assertGreater(len(decks), 0)
                for collision in feet + decks:
                    self.assertEqual(collision.findtext("surface/friction/ode/mu"), "2.0")
                    self.assertEqual(collision.findtext("surface/friction/ode/mu2"), "2.0")
                if mode == "normal":
                    self.assertTrue((model_path.parent / "meshes").is_symlink())
                source_model = ROOT / "models" / ("xgo-lite3" if mode == "normal" else "xgo-lite3-static") / "model.sdf"
                self.assertIsNone(ET.parse(source_model).find(".//collision[@name='FL_shank_collision']/surface"))

    def test_invalid_coefficient_is_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "traction.yaml"
            for content in ("coefficient: -1", "coefficient: .nan", "coefficient: true", "coefficient: 1\nextra: 2"):
                path.write_text(content, encoding="utf-8")
                with self.subTest(content=content), self.assertRaises(ValueError):
                    load_coefficient(path)


if __name__ == "__main__":
    unittest.main()
