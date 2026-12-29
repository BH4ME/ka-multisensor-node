import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

from ws302_reader.demo import DemoWS302Reader, ReplayWS302Reader
from ws302_reader.protocol import (
    ModbusError,
    append_crc,
    build_read_holding_request,
    decode_reading,
    parse_read_holding_response,
)


class ProtocolTests(unittest.TestCase):
    def test_manual_read_96_request_crc(self):
        request = build_read_holding_request(address=1, register=0, count=96)
        self.assertEqual(request.hex().upper(), "01030000006045E2")

    def test_decode_live_wind_registers(self):
        request = build_read_holding_request(address=1, register=0, count=4)
        payload = bytes.fromhex("00 02 00 49 BD A0 3F 98")
        response = append_crc(bytes([1, 3, len(payload)]) + payload)
        reading = decode_reading(request, response)
        self.assertEqual(reading.state1, 0x0002)
        self.assertTrue(reading.relative_wind_valid)
        self.assertEqual(reading.direction_deg, 73)
        self.assertAlmostEqual(reading.relative_speed_mps, 1.1933, places=3)

    def test_modbus_exception_is_rejected(self):
        request = build_read_holding_request(address=1, register=0x01F4, count=1)
        response = append_crc(bytes.fromhex("01 83 02"))
        with self.assertRaises(ModbusError):
            parse_read_holding_response(request, response)

    def test_demo_reader_returns_valid_wind_samples(self):
        with DemoWS302Reader() as reader:
            first = reader.read()
            second = reader.read()
        self.assertTrue(first.relative_wind_valid)
        self.assertEqual(first.direction_deg, 0)
        self.assertAlmostEqual(first.relative_speed_mps, 0.0, places=3)
        self.assertEqual(second.direction_deg, 45)
        self.assertAlmostEqual(second.relative_speed_mps, 0.42, places=3)

    def test_csv_replay_reader_returns_logged_sample(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.csv"
            path.write_text(
                "timestamp,direction_deg,relative_speed_mps,state1_hex\n"
                "2026-08-17T01:02:03+00:00,73,1.1933,0x0002\n",
                encoding="utf-8",
            )
            with ReplayWS302Reader(path) as reader:
                reading = reader.read()
        self.assertEqual(reading.direction_deg, 73)
        self.assertAlmostEqual(reading.relative_speed_mps, 1.1933, places=3)
        self.assertEqual(reading.timestamp.isoformat(), "2026-08-17T01:02:03+00:00")

    def test_json_replay_preserves_zero_values(self):
        with TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "samples.json"
            path.write_text(
                '[{"direction_deg": 0, "relative_speed_mps": 0.0}]',
                encoding="utf-8",
            )
            with ReplayWS302Reader(path) as reader:
                reading = reader.read()
        self.assertEqual(reading.direction_deg, 0)
        self.assertAlmostEqual(reading.relative_speed_mps, 0.0, places=3)


if __name__ == "__main__":
    unittest.main()
