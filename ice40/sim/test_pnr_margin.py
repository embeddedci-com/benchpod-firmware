"""Exercise the actual strict Makefile gate with synthetic nextpnr reports."""
from pathlib import Path
import os
import subprocess
import tempfile
import unittest


class TimingGate(unittest.TestCase):
    def check_report(self, values, warn, fail, route="3.000"):
        fast, control, forward, reverse = values
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root / "Makefile").write_text(
                (Path(__file__).resolve().parents[1] / "Makefile").read_text()
                + "\nprobe:\n\t$(call pnr,probe.json,probe.asc,1,)\n"
            )
            (root / "synth").symlink_to(Path(__file__).resolve().parents[1] / "synth")
            (root / "probe.json").write_text('{"type": "SB_LUT4"}')
            (root / "report.sh").write_text(f"""touch probe.asc.tmp
echo 'route_ns {route} hops 3' > "$LAG_OUT"
cat <<'EOF'
Info: ICESTORM_LC: 4123/ 5280
Info: Critical path report for clock 'clk48$glb' (posedge -> posedge):
Info: Source dac.out
Info: Sink pad.in
Info: setup 1.00
Info: Critical path report for clock 'clk' (posedge -> posedge):
Info: Source adc.out
Info: Sink ram.in
Info: setup 1.00
Info: Max frequency for clock 'clk48$glb': {fast} MHz
Info: Max frequency for clock   'clk': {control} MHz
Info: Max delay posedge clk -> posedge clk48$glb: {forward} ns
Info: Max delay posedge clk48$glb -> posedge clk : {reverse} ns
EOF
""")
            result = subprocess.run(
                ["make", "probe", "PNR_STRICT=1", "NEXTPNR=sh report.sh"],
                env=dict(os.environ, GITHUB_STEP_SUMMARY=""), cwd=root, text=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            )
            self.assertEqual("below preferred timing margin" in result.stdout, warn, result.stdout)
            self.assertEqual(result.returncode != 0, fail, result.stdout)
            self.assertEqual((root / "probe.asc").exists(), not fail, result.stdout)
            if not route:
                self.assertIn("Missing timing data", result.stdout)
            elif fail:
                self.assertIn("failed the placement gate", result.stdout)

            else:
                self.assertIn("clk48 critical path", result.stdout)
                self.assertIn("clk critical path", result.stdout)
                self.assertEqual("::warning::loop:" in result.stdout, 20.833 - 1.39 - float(route) - forward < 2)

    def test_divider(self):
        self.check_report([52, 27, 14, 14], False, True, route="")
        self.check_report([52, 27, 14, 14], False, False, route="5.600")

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
