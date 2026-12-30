from pathlib import Path
import unittest

from check_clocks import check_report, check_sources

ROOT = Path(__file__).resolve().parents[1]


class ClockContractTests(unittest.TestCase):
    def setUp(self):
        self.pll = (ROOT / "src/pll.v").read_text()
        self.vendor = (ROOT / "tangprimer25k.sdc").read_text()
        self.oss = (ROOT / "tangprimer25k.oss.sdc").read_text()
        self.report = {"unmatched_clocks": [], "clock_domains": {
            "clk": {"target_period_ps": 8333, "wns_ps": -500},
            "spi_clk": {"target_period_ps": 14286, "wns_ps": 1271},
        }}

    def test_checked_in_contract(self):
        check_sources(self.pll, self.vendor, self.oss)

    def test_both_stack_spi_targets(self):
        for period in ("25.000", "14.286"):
            with self.subTest(period=period):
                vendor = self.vendor.replace("25.000", period).replace("14.286", period)
                oss = self.oss.replace("25.000", period).replace("14.286", period)
                check_sources(self.pll, vendor, oss)

    def test_half_vco_sdram_phase_rejected(self):
        with self.assertRaisesRegex(ValueError, "sdram_clk phase"):
            check_sources(self.pll, self.vendor.replace("-phase 324", "-phase 162"), self.oss)

    def test_half_vco_aux_phase_rejected(self):
        with self.assertRaisesRegex(ValueError, "aux_clk phase"):
            check_sources(self.pll, self.vendor.replace("-phase 216", "-phase 108"), self.oss)

    def test_stale_pll_phase_rejected(self):
        pll = self.pll.replace("CLKOUT2_PE_COARSE = 6;", "CLKOUT2_PE_COARSE = 5;")
        with self.assertRaisesRegex(ValueError, "aux_clk phase"):
            check_sources(pll, self.vendor, self.oss)

    def test_fine_phase_uses_eighth_of_full_vco_period(self):
        pll = self.pll.replace("CLKOUT2_PE_FINE = 0;", "CLKOUT2_PE_FINE = 4;")
        check_sources(pll, self.vendor.replace("-phase 216", "-phase 234"), self.oss)

    def test_frequency_drift_rejected(self):
        with self.assertRaisesRegex(ValueError, "sys_clk period"):
            check_sources(self.pll.replace("MDIV_SEL = 24;", "MDIV_SEL = 25;"), self.vendor, self.oss)

    def test_dynamic_phase_requires_review(self):
        with self.assertRaisesRegex(ValueError, "dynamic PLL setting"):
            check_sources(self.pll.replace('DYN_PE2_SEL = "FALSE";', 'DYN_PE2_SEL = "TRUE";'), self.vendor, self.oss)

    def test_deleted_or_duplicate_declaration_rejected(self):
        spi = next(line for line in self.oss.splitlines() if line.startswith("create_clock -name spi_clk "))
        for oss in (self.oss.replace(spi, ""), self.oss + "\n" + spi):
            with self.subTest(oss=oss), self.assertRaisesRegex(ValueError, "expected one declaration"):
                check_sources(self.pll, self.vendor, oss)

    def test_old_spi_net_selector_rejected(self):
        with self.assertRaisesRegex(ValueError, "SPI clock must bind input port"):
            check_sources(self.pll, self.vendor, self.oss.replace("[get_ports {spi_clk_pin}]", "[get_nets {spi_clk_in}]"))

    def test_oss_period_drift_rejected(self):
        with self.assertRaisesRegex(ValueError, "OSS aux_clk period"):
            check_sources(self.pll, self.vendor, self.oss.replace("-name aux_clk -period 8.333", "-name aux_clk -period 10.000"))

    def test_report_checks_target_not_achieved_frequency(self):
        check_report(self.report, self.oss)

    def test_unmatched_clock_rejected(self):
        self.report["unmatched_clocks"] = ["spi_clk"]
        with self.assertRaisesRegex(ValueError, "unmatched clocks"):
            check_report(self.report, self.oss)

    def test_missing_clock_rejected(self):
        for name in ("clk", "spi_clk"):
            with self.subTest(name=name):
                domains = {k: v for k, v in self.report["clock_domains"].items() if k != name}
                with self.assertRaisesRegex(ValueError, f"nothing is timed by {name}"):
                    check_report({**self.report, "clock_domains": domains}, self.oss)

    def test_other_target_rejected(self):
        self.report["clock_domains"]["spi_clk"]["target_period_ps"] = 83333
        with self.assertRaisesRegex(ValueError, "Siloom spi_clk period"):
            check_report(self.report, self.oss)


if __name__ == "__main__":
    unittest.main()
