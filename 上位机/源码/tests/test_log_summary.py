import contextlib
import io
import json
import unittest
from datetime import datetime, timedelta, timezone
from pathlib import Path
from tempfile import TemporaryDirectory

from ws302_reader import cli
from ws302_reader.csv_log import CsvSampleLogger
from ws302_reader.demo import DemoSample, DemoWS302Reader
from ws302_reader.log_summary import format_log_summary, summarize_log


def _write_demo_log(path: Path) -> None:
    base = datetime(2026, 8, 17, 1, 2, 3, tzinfo=timezone.utc)
    samples = [
        DemoSample(direction_deg=10, relative_speed_mps=0.0, timestamp=base),
        DemoSample(
            direction_deg=45,
            relative_speed_mps=1.0,
            timestamp=base + timedelta(seconds=1),
        ),
        DemoSample(
            direction_deg=90,
            relative_speed_mps=3.0,
            timestamp=base + timedelta(seconds=3),
        ),
    ]
    with DemoWS302Reader(samples=samples) as reader:
        readings = [reader.read(), reader.read(), reader.read()]
    with CsvSampleLogger(
        path,
        metadata={"source": "Demo", "port": "DEMO", "baud": 9600},
    ) as logger:
        for reading in readings:
            logger.write(
                reading,
                row_context={
                    "source": "Demo",
                    "port": "DEMO",
                    "baud": 9600,
                    "parity": "E",
                    "address": 1,
                },
            )


class LogSummaryTests(unittest.TestCase):
    def test_summarize_csv_log_includes_speed_direction_and_metadata(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.csv"
            _write_demo_log(path)
            summary = summarize_log(path, unit="km/h")

        self.assertEqual(summary.sample_count, 3)
        self.assertEqual(summary.valid_relative_wind_count, 3)
        self.assertEqual(summary.invalid_relative_wind_count, 0)
        self.assertEqual(summary.duration_seconds, 3.0)
        self.assertAlmostEqual(summary.speed_avg_mps, 4.0 / 3.0, places=6)
        self.assertAlmostEqual(summary.speed_max_selected, 10.8, places=3)
        self.assertEqual(summary.max_speed_direction_deg, 90)
        self.assertEqual(summary.direction_first_deg, 10)
        self.assertEqual(summary.direction_last_deg, 90)
        self.assertEqual(summary.metadata["source"], "Demo")
        self.assertEqual(summary.metadata["port"], "DEMO")

    def test_format_log_summary_contains_operator_friendly_values(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.csv"
            _write_demo_log(path)
            text = format_log_summary(summarize_log(path))

        self.assertIn("WS302 log summary", text)
        self.assertIn("samples: 3", text)
        self.assertIn("max=3.000 m/s", text)
        self.assertIn("dir=90 deg", text)
        self.assertIn("metadata:", text)

    def test_cli_summary_json(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.csv"
            _write_demo_log(path)
            buffer = io.StringIO()
            with contextlib.redirect_stdout(buffer):
                result = cli.main(
                    ["summary", str(path), "--unit", "km/h", "--json"]
                )
            data = json.loads(buffer.getvalue())

        self.assertEqual(result, 0)
        self.assertEqual(data["sample_count"], 3)
        self.assertEqual(data["speed_unit"], "km/h")
        self.assertAlmostEqual(data["speed_max_selected"], 10.8, places=3)
        self.assertEqual(data["metadata"]["source"], "Demo")


if __name__ == "__main__":
    unittest.main()
