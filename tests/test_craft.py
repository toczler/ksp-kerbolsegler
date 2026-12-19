"""The generated orbiter craft must match its own checks."""
import json
from pathlib import Path
import unittest

ROOT = Path(__file__).resolve().parents[1]
CRAFT = (ROOT / "craft" / "Kerbolsegler.craft").read_text(encoding="utf-8")
CHECKS = json.loads((ROOT / "craft" / "Kerbolsegler-checks.json").read_text(encoding="utf-8"))


def part_names():
    return [line.split("=", 1)[1].strip().rsplit("_", 1)[0]
            for line in CRAFT.splitlines() if line.strip().startswith("part =")]


class Craft(unittest.TestCase):
    def test_structure(self):
        names = part_names()
        self.assertEqual(len(names), CHECKS["part_count"])
        self.assertIn("ship = Kerbolsegler", CRAFT)
        self.assertEqual(names.count("RelayAntenna50"), 1)
        self.assertEqual(names.count("solarPanels4"), 2)
        self.assertNotIn("parachuteSingle", names)
        self.assertNotIn("landingLeg1-2", names)

    def test_stages(self):
        stages = {int(l.split("=")[1]) for l in CRAFT.splitlines() if l.strip().startswith("istg =")}
        self.assertEqual({s for s in stages if s >= 0}, {2, 3, 4, 5})
        # KSP closes the gap below: craft 5-2 become game 3-0 (checked on the
        # pad 06.12.2026). The autopilot uses the game's numbers.
        craft_to_game = {c: c - min(s for s in stages if s >= 0) for c in stages if c >= 0}
        self.assertEqual(craft_to_game, {5: 3, 4: 2, 3: 1, 2: 0})

    def test_probe_has_enough_delta_v(self):
        # Ejection 1,710 + trim 100, plus 15 % margin.
        self.assertGreater(CHECKS["ideal_vacuum_delta_v_m_s"]["orbiter"], 1.15 * 1_810)


if __name__ == "__main__":
    unittest.main()
