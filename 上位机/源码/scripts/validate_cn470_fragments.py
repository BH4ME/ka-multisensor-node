"""Validate redacted ChirpStack payload captures for the CN470 node path.

The input is a JSON array or JSONL stream. Each record must contain a payload
field named ``data``/``payload``/``data_hex``/``payload_hex`` containing a
hexadecimal application payload. No credentials or node keys are accepted or
written by this tool.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Iterable

from host.node_console.lorawan_fragment import FragmentReassembler


def _records(path: Path) -> Iterable[dict[str, Any]]:
    text = path.read_text(encoding="utf-8")
    try:
        value = json.loads(text)
    except json.JSONDecodeError:
        value = [json.loads(line) for line in text.splitlines() if line.strip()]
    if isinstance(value, dict):
        value = value.get("records", [value])
    if not isinstance(value, list) or not all(isinstance(item, dict) for item in value):
        raise ValueError("capture must be a JSON object, array, or JSONL objects")
    return value


def _payload(record: dict[str, Any]) -> bytes:
    for name in ("data_hex", "payload_hex", "data", "payload"):
        value = record.get(name)
        if isinstance(value, str):
            value = value.removeprefix("0x").replace(" ", "")
            try:
                return bytes.fromhex(value)
            except ValueError as exc:
                raise ValueError(f"record field {name!r} is not hexadecimal") from exc
    raise ValueError("record has no data_hex/payload_hex/data/payload field")


def validate(path: Path) -> dict[str, Any]:
    reassembler = FragmentReassembler()
    seen = 0
    completed = 0
    fragments: list[bytes] = []
    complete_frames: list[bytes] = []
    for index, record in enumerate(_records(path)):
        payload = _payload(record)
        now_ms = int(record.get("timestamp_ms", record.get("time_ms", index)))
        result = reassembler.accept(payload, now_ms=now_ms)
        seen += 1
        fragments.append(payload)
        if result is not None:
            completed += 1
            complete_frames.append(result)

    return {
        "records": seen,
        "fragment_payloads": len(fragments),
        "complete_frames": completed,
        "fragment_lengths": [len(item) for item in fragments],
        "complete_frame_lengths": [len(item) for item in complete_frames],
        "max_fragment_length": max((len(item) for item in fragments), default=0),
        "all_fragments_within_46_bytes": all(len(item) <= 46 for item in fragments),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    args = parser.parse_args()
    result = validate(args.capture)
    print(json.dumps(result, ensure_ascii=True, sort_keys=True))
    if result["records"] == 0 or result["complete_frames"] == 0:
        return 1
    if not result["all_fragments_within_46_bytes"]:
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
