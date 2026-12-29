import datetime as dt
import importlib.util
import sys
import unittest
from pathlib import Path


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "usb_cdc_acceptance_report.py"
SPEC = importlib.util.spec_from_file_location("usb_cdc_acceptance_report", SCRIPT)
assert SPEC is not None and SPEC.loader is not None
MODULE = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = MODULE
SPEC.loader.exec_module(MODULE)


class UsbCdcAcceptanceReportTests(unittest.TestCase):
    def test_classifies_successful_text_console(self):
        result = MODULE.CommandResult(
            "smoke",
            ["python", "scripts/usb_cdc_console_smoke.py", "--port", "COM9"],
            0,
            '{"ping_response": "pong", "version_response": "sensor-node firmware v2.8"}',
            "",
        )
        self.assertTrue(MODULE.classify_results([result]).startswith("PASS:"))

    def test_classifies_missing_cdc_port_as_blocked(self):
        result = MODULE.CommandResult(
            "smoke",
            ["python", "scripts/usb_cdc_console_smoke.py"],
            1,
            "",
            "error: no STM32 USB CDC candidate port found; pass --port after Windows enumerates the device",
        )
        self.assertIn("has not enumerated", MODULE.classify_results([result]))

    def test_report_includes_hardware_checklist(self):
        result = MODULE.CommandResult(
            "stlink",
            ["powershell", "-File", "scripts/check_stm32u073_usb_stlink.ps1"],
            0,
            "Windows USB descriptor failure detected\nDevice descriptor response was queued successfully on EP0 IN.",
            "",
        )
        report = MODULE.format_report(
            [result],
            generated_at=dt.datetime(2026, 9, 14, 1, 2, 3, tzinfo=dt.timezone.utc),
        )
        self.assertIn("STM32U073 USB CDC Acceptance Report", report)
        self.assertIn("device descriptor transfer fails", report)
        self.assertIn("PA11/PA12 D-/D+ polarity", report)

    def test_builds_stlink_command_with_adapter_speed(self):
        command = MODULE.build_stlink_command(50)
        self.assertIn("-AdapterSpeed", command)
        self.assertEqual(command[command.index("-AdapterSpeed") + 1], "50")
        self.assertIn("-UsbRegisters", command)

    def test_builds_smoke_command_with_cdc_wait(self):
        command = MODULE.build_smoke_command(wait_s=60, poll_s=0.25)
        self.assertEqual(
            command,
            [
                "python",
                "scripts/usb_cdc_console_smoke.py",
                "--wait-s",
                "60",
                "--poll-s",
                "0.25",
            ],
        )


if __name__ == "__main__":
    unittest.main()
