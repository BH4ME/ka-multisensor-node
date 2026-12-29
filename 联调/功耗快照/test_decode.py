"""在本目录运行 python -B -X utf8 -m unittest -v test_decode.py。"""
import unittest
from pathlib import Path

from decode import crc16, decode, get_payload, read_file

HERE = Path(__file__).resolve().parent
FRAME = read_file(HERE / "demo_frame.hex")
PAYLOAD = read_file(HERE / "demo_payload.hex")


class SnapshotTests(unittest.TestCase):
    def test_firmware_output(self):
        self.assertEqual((len(FRAME), len(PAYLOAD)), (94, 72))
        self.assertEqual(get_payload(FRAME)[1], PAYLOAD)
        self.assertEqual(crc16(FRAME[2:-2]), 0xC312)
        self.assertIn("0x1122334455667788  序号 42", decode(FRAME))

    def test_signed_and_missing(self):
        result = decode(PAYLOAD)
        self.assertIn("-40 µV  -400 µA  -2048 µW", result)
        self.assertIn("CH3 TP10  未测", result)
        self.assertNotIn("CH3 TP10  0 ms", result)

    def test_low_and_rejected(self):
        self.assertIn("4792 mV  4000 µV  200000 µA  958400 µW  曾欠压  最近拒绝",
                      decode(FRAME))

    def test_bad_crc(self):
        bad = bytearray(FRAME)
        bad[40] ^= 1
        with self.assertRaisesRegex(ValueError, "CRC"):
            decode(bad)

    def test_bad_header_or_length(self):
        for offset in (0, 1, 2, 3, 4, 5, 18, 19):
            bad = bytearray(FRAME)
            bad[offset] ^= 1
            # 重新计算 CRC，确认是帧头校验拦截了错误。
            bad[-2:] = crc16(bad[2:-2]).to_bytes(2, "little")
            with self.assertRaises(ValueError):
                decode(bad)
        for data in (FRAME[:72], FRAME[:-1], FRAME + b"\0", PAYLOAD[:-1]):
            with self.assertRaises(ValueError):
                decode(data)

    def test_bad_format(self):
        for offset in range(6):
            bad = bytearray(PAYLOAD)
            bad[offset] |= 8
            with self.assertRaises(ValueError):
                decode(bad)
        with self.assertRaises(ValueError):
            decode(PAYLOAD[:7] + b"\x01" + PAYLOAD[8:])


if __name__ == "__main__":
    unittest.main()
