import contextlib
import csv
import io
import os
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from ws302_reader import cli
from ws302_reader.csv_log import CsvSampleLogger
from ws302_reader.demo import DemoWS302Reader, ReplayWS302Reader


def _data_rows(path: Path) -> list[dict[str, str]]:
    lines = [
        line
        for line in path.read_text(encoding="utf-8").splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]
    return list(csv.DictReader(lines))


class CsvLogTests(unittest.TestCase):
    def test_csv_logger_writes_metadata_header_and_row_context(self):
        reading = DemoWS302Reader().read()
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.csv"
            with CsvSampleLogger(
                path,
                metadata={"source": "Demo", "port": "DEMO", "baud": 9600},
            ) as logger:
                logger.write(
                    reading,
                    unit="km/h",
                    row_context={
                        "source": "Demo",
                        "port": "DEMO",
                        "baud": 9600,
                        "parity": "E",
                        "address": 1,
                    },
                )
            text = path.read_text(encoding="utf-8")
            rows = _data_rows(path)

        self.assertIn("# log_format,ws302-reader-csv-v1", text)
        self.assertEqual(rows[0]["source"], "Demo")
        self.assertEqual(rows[0]["port"], "DEMO")
        self.assertEqual(rows[0]["baud"], "9600")
        self.assertEqual(rows[0]["relative_speed_unit"], "km/h")
        self.assertEqual(rows[0]["state1_hex"], "0x0002")
        self.assertTrue(rows[0]["raw_response"])

    def test_replay_reader_skips_csv_metadata_comments(self):
        reading = DemoWS302Reader().read()
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.csv"
            with CsvSampleLogger(path, metadata={"source": "Demo"}) as logger:
                logger.write(reading, row_context={"source": "Demo"})
            with ReplayWS302Reader(path) as reader:
                replayed = reader.read()

        self.assertEqual(replayed.direction_deg, reading.direction_deg)
        self.assertAlmostEqual(
            replayed.relative_speed_mps,
            reading.relative_speed_mps,
            places=3,
        )
        self.assertEqual(replayed.timestamp, reading.timestamp)

    def test_cli_monitor_csv_log_is_replayable(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.csv"
            config_path = Path(temp_dir) / "settings.json"
            old_config = os.environ.get("WS302_READER_CONFIG")
            os.environ["WS302_READER_CONFIG"] = str(config_path)
            try:
                with contextlib.redirect_stdout(io.StringIO()):
                    result = cli.main(
                        [
                            "monitor",
                            "--demo",
                            "--samples",
                            "2",
                            "--interval",
                            "0.001",
                            "--csv",
                            str(path),
                            "--unit",
                            "m/s",
                        ]
                    )
            finally:
                if old_config is None:
                    os.environ.pop("WS302_READER_CONFIG", None)
                else:
                    os.environ["WS302_READER_CONFIG"] = old_config

            rows = _data_rows(path)
            with ReplayWS302Reader(path) as reader:
                first = reader.read()
                second = reader.read()

        self.assertEqual(result, 0)
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]["source"], "Demo")
        self.assertEqual(first.direction_deg, 0)
        self.assertEqual(second.direction_deg, 45)


if __name__ == "__main__":
    unittest.main()
