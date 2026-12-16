"""Exercise the xy_radius warning and rejection boundaries through the offline CLI (#20, #21)."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class RadiusTest(unittest.TestCase):
    def test_radius_boundaries(self):
        fixture = (ROOT / "tools/baseline/sites/sim.conf").read_text(encoding="utf-8")
        lines = [line for line in fixture.splitlines() if not line.startswith("xy_radius=")]
        with tempfile.TemporaryDirectory() as directory:
            site = Path(directory) / "radius.conf"
            for radius in (50, 50.1, 100, 200, 201):
                with self.subTest(radius=radius):
                    site.write_text("\n".join(lines + [f"xy_radius={radius}", ""]), encoding="utf-8")
                    result = subprocess.run(
                        [sys.executable, "stage14_mission.py", "--dry-run", "--json",
                         "--sites-dir", directory, "--site", "radius"],
                        cwd=ROOT, stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=30,
                    )
                    self.assertEqual(result.returncode, int(radius > 200), result.stderr or result.stdout)
                    report = json.loads(result.stdout)
                    self.assertEqual(report["ok"], radius <= 200)
                    if radius > 200:
                        self.assertTrue(any("xy_radius" in s for s in report["errors"]))
                        continue
                    self.assertEqual(report["params"]["GATE_XY_MAX"], radius)
                    self.assertEqual(report["derived"]["phase_envelope"]["gate"][0], radius + 2)
                    self.assertEqual(any("xy_radius" in s for s in report["warnings"]), radius > 50)


if __name__ == "__main__":
    unittest.main()
