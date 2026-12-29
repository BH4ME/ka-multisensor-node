import unittest

from ws302_reader.demo import DemoWS302Reader
from ws302_reader.diagnostics import (
    format_human_report,
    parse_address_list,
    report_to_dict,
    run_diagnostics,
)
from ws302_reader.serial_link import SerialPortInfo


class FakeReader:
    def __init__(self, **kwargs) -> None:
        self.kwargs = kwargs

    def __enter__(self) -> "FakeReader":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        return None

    def read(self):
        if self.kwargs["address"] != 1:
            raise RuntimeError("no response")
        return DemoWS302Reader(
            address=self.kwargs["address"],
            count=self.kwargs["count"],
        ).read()


class DiagnosticsTests(unittest.TestCase):
    def test_parse_address_list_ranges_and_deduplicates(self):
        self.assertEqual(parse_address_list("1, 3-5, 3"), [1, 3, 4, 5])

    def test_parse_address_list_rejects_invalid_address(self):
        with self.assertRaises(ValueError):
            parse_address_list("0")

    def test_run_diagnostics_reports_successful_ws302_read(self):
        report = run_diagnostics(
            ports=[SerialPortInfo("COM7", "USB-SERIAL CH340", "USB VID:PID=1A86:7523")],
            selected_port="COM7",
            addresses=[2, 1],
            reader_factory=FakeReader,
        )
        self.assertTrue(report.ok)
        self.assertEqual(len(report.attempts), 2)
        self.assertFalse(report.attempts[0].ok)
        self.assertTrue(report.attempts[1].ok)
        self.assertEqual(report.first_success.address, 1)
        self.assertEqual(report.first_success.state1_hex, "0x0002")

    def test_report_format_and_dict_include_success_result(self):
        report = run_diagnostics(
            ports=[],
            selected_port="DEMO",
            reader_factory=FakeReader,
        )
        data = report_to_dict(report)
        text = format_human_report(report)
        self.assertTrue(data["ok"])
        self.assertIn("found WS302", text)
        self.assertEqual(data["attempts"][0]["relative_wind_valid"], True)


if __name__ == "__main__":
    unittest.main()
