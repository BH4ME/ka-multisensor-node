import json
import tempfile
import unittest
from pathlib import Path

from host.node_console.lorawan_fragment import encode_fragments
from scripts.validate_cn470_fragments import validate


class Cn470FragmentValidatorTests(unittest.TestCase):
    def test_valid_jsonl_capture_reassembles(self):
        frame = bytes(range(170))
        fragments = encode_fragments(0x12345678, frame)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.jsonl"
            path.write_text(
                "\n".join(
                    json.dumps({"payload_hex": item.hex(), "timestamp_ms": index})
                    for index, item in enumerate(fragments)
                )
                + "\n",
                encoding="utf-8",
            )
            result = validate(path)
        self.assertEqual(result["records"], 6)
        self.assertEqual(result["complete_frames"], 1)
        self.assertTrue(result["all_fragments_within_46_bytes"])

    def test_rejects_non_hex_capture_field(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "capture.json"
            path.write_text(json.dumps({"payload_hex": "not-hex"}), encoding="utf-8")
            with self.assertRaises(ValueError):
                validate(path)


if __name__ == "__main__":
    unittest.main()
