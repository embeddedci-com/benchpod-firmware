"""Exercise the actual strict Makefile gate with synthetic nextpnr reports."""
from pathlib import Path
import subprocess
import tempfile
import unittest


class TimingGate(unittest.TestCase):
    def check_report(self, values, warn, fail):
        fast, control, forward, reverse = values
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "Makefile").write_text(
                (Path(__file__).resolve().parents[1] / "Makefile").read_text()
                + "\nprobe:\n\t$(call pnr,probe.json,probe.asc,1,)\n"
            )
            (root / "report.sh").write_text(f"""touch probe.asc.tmp
cat <<'EOF'
Info: Max frequency for clock 'clk48$glb': {fast} MHz
Info: Max frequency for clock   'clk': {control} MHz
Info: Max delay posedge clk -> posedge clk48$glb: {forward} ns
Info: Max delay posedge clk48$glb -> posedge clk : {reverse} ns
EOF
""")
            result = subprocess.run(
                ["make", "probe", "PNR_STRICT=1", "NEXTPNR=sh report.sh"],
                cwd=root, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            )
            self.assertEqual("below preferred timing margin" in result.stdout, warn, result.stdout)
            self.assertEqual(result.returncode != 0, fail, result.stdout)
            self.assertEqual((root / "probe.asc").exists(), not fail, result.stdout)
            if fail:
                self.assertIn("failed the placement gate", result.stdout)

    def test_boundaries(self):
        preferred = [52, 27, 14, 14]
        self.check_report(preferred, False, False)
        for i, (limit, outside) in enumerate(zip([50, 25.5, 15, 15], [49.99, 25.49, 15.01, 15.01])):
            with self.subTest(gate=i):
                values = preferred.copy()
                values[i] = limit
                self.check_report(values, True, False)
                values[i] = outside
                self.check_report(values, True, True)


if __name__ == "__main__":
    unittest.main()
