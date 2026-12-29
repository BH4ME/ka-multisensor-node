import csv
import json
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from ws302_reader.demo import DemoWS302Reader
from ws302_reader.snapshot import (
    format_snapshot_text,
    register_rows,
    snapshot_dict,
    write_snapshot,
)


class SnapshotTests(unittest.TestCase):
    def test_register_rows_include_known_ws302_fields(self):
        reading = DemoWS302Reader().read()
        rows = register_rows(reading)
        self.assertEqual(len(rows), 96)
        self.assertEqual(rows[0].register, 1)
        self.assertEqual(rows[0].field, "DeviceState1")
        self.assertEqual(rows[0].decoded_value, "relative_wind")
        self.assertEqual(rows[1].field, "RelativeWindDirection")
        self.assertEqual(rows[1].decoded_value, "0 deg")
        self.assertEqual(rows[2].field, "RelativeWindSpeedWord1")
        self.assertEqual(rows[2].decoded_value, "0.000 m/s")
        self.assertEqual(rows[35].decoded_value, "n/a")
        self.assertEqual(rows[73].decoded_value, "n/a")

    def test_snapshot_dict_contains_register_table_and_raw_frames(self):
        reading = DemoWS302Reader().read()
        data = snapshot_dict(reading)
        self.assertEqual(data["register_count"], 96)
        self.assertEqual(data["raw_request"], "01 03 00 00 00 60 45 E2")
        self.assertEqual(data["true_speed_mps"], None)
        self.assertEqual(data["gust_mps"], None)
        self.assertEqual(data["registers"][0]["hex"], "0x0002")

    def test_format_snapshot_text_contains_table(self):
        reading = DemoWS302Reader().read()
        text = format_snapshot_text(reading)
        self.assertIn("WS302 snapshot", text)
        self.assertIn("registers:", text)
        self.assertIn("RelativeWindSpeedWord1", text)

    def test_write_snapshot_json_and_csv(self):
        reading = DemoWS302Reader().read()
        with TemporaryDirectory() as temp_dir:
            json_path = Path(temp_dir) / "snapshot.json"
            csv_path = Path(temp_dir) / "registers.csv"
            write_snapshot(json_path, reading)
            write_snapshot(csv_path, reading)

            data = json.loads(json_path.read_text(encoding="utf-8"))
            self.assertEqual(data["register_count"], 96)

            with csv_path.open(newline="", encoding="utf-8") as handle:
                rows = list(csv.DictReader(handle))
            self.assertEqual(len(rows), 96)
            self.assertEqual(rows[0]["field"], "DeviceState1")


if __name__ == "__main__":
    unittest.main()
