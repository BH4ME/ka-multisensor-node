"""Demo and replay reading sources for the WS302 reader."""

from __future__ import annotations

import csv
import json
import struct
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from .protocol import (
    DEFAULT_ADDRESS,
    DEFAULT_REGISTER,
    DEFAULT_REGISTER_COUNT,
    FUNCTION_READ_HOLDING,
    GUST_INDEX,
    RELATIVE_DIRECTION_INDEX,
    RELATIVE_SPEED_INDEX,
    STATE1_INDEX,
    STATE2_INDEX,
    TRUE_DIRECTION_INDEX,
    TRUE_SPEED_INDEX,
    WS302Reading,
    append_crc,
    build_read_holding_request,
    decode_reading,
)


@dataclass(frozen=True)
class DemoSample:
    direction_deg: int
    relative_speed_mps: float
    state1: int = 0x0002
    state2: int = 0x0000
    true_direction_deg: float | None = None
    true_speed_mps: float | None = None
    gust_mps: float | None = None
    timestamp: datetime | None = None
    raw_response: bytes | None = None


DEFAULT_DEMO_SAMPLES = [
    DemoSample(direction_deg=0, relative_speed_mps=0.0),
    DemoSample(direction_deg=45, relative_speed_mps=0.42),
    DemoSample(direction_deg=73, relative_speed_mps=1.1933, gust_mps=1.8),
    DemoSample(direction_deg=132, relative_speed_mps=2.35, gust_mps=3.1),
    DemoSample(direction_deg=225, relative_speed_mps=0.86),
    DemoSample(direction_deg=310, relative_speed_mps=1.57),
]


def encode_float32_word_swapped(value: float) -> tuple[int, int]:
    payload = struct.pack(">f", float(value))
    return int.from_bytes(payload[2:4], "big"), int.from_bytes(payload[0:2], "big")


def _put_float(registers: list[int], start_index: int, value: float | None) -> None:
    if value is None or start_index + 1 >= len(registers):
        return
    first, second = encode_float32_word_swapped(value)
    registers[start_index] = first
    registers[start_index + 1] = second


def build_ws302_sample_response(
    *,
    address: int = DEFAULT_ADDRESS,
    count: int = DEFAULT_REGISTER_COUNT,
    sample: DemoSample,
) -> bytes:
    if count < 4:
        raise ValueError("at least 4 registers are required for WS302 wind data")

    registers = [0] * count
    state1 = sample.state1 | (1 << 1)
    state2 = sample.state2

    registers[RELATIVE_DIRECTION_INDEX] = int(round(sample.direction_deg)) % 360
    _put_float(registers, RELATIVE_SPEED_INDEX, sample.relative_speed_mps)

    if sample.true_direction_deg is not None:
        state1 |= 1 << 11
        _put_float(registers, TRUE_DIRECTION_INDEX, sample.true_direction_deg)
    if sample.true_speed_mps is not None:
        state1 |= 1 << 12
        _put_float(registers, TRUE_SPEED_INDEX, sample.true_speed_mps)
    if sample.gust_mps is not None:
        state2 |= 1 << 4
        _put_float(registers, GUST_INDEX, sample.gust_mps)

    registers[STATE1_INDEX] = state1
    if len(registers) > STATE2_INDEX:
        registers[STATE2_INDEX] = state2

    payload = b"".join(register.to_bytes(2, "big") for register in registers)
    return append_crc(bytes((address, FUNCTION_READ_HOLDING, len(payload))) + payload)


class DemoWS302Reader:
    """A WS302-compatible source that cycles through built-in demo samples."""

    def __init__(
        self,
        *,
        address: int = DEFAULT_ADDRESS,
        register: int = DEFAULT_REGISTER,
        count: int = DEFAULT_REGISTER_COUNT,
        samples: list[DemoSample] | None = None,
    ) -> None:
        self.address = address
        self.register = register
        self.count = count
        self.samples = samples or DEFAULT_DEMO_SAMPLES
        if not self.samples:
            raise ValueError("at least one demo sample is required")
        self._index = 0

    def __enter__(self) -> "DemoWS302Reader":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        return None

    def read(self) -> WS302Reading:
        sample = self.samples[self._index % len(self.samples)]
        self._index += 1
        return _reading_from_sample(
            sample,
            address=self.address,
            register=self.register,
            count=self.count,
        )


class ReplayWS302Reader:
    """Replay WS302 samples from JSON, JSONL, or CSV files."""

    def __init__(
        self,
        path: str | Path,
        *,
        address: int = DEFAULT_ADDRESS,
        register: int = DEFAULT_REGISTER,
        count: int = DEFAULT_REGISTER_COUNT,
        loop: bool = True,
    ) -> None:
        self.path = Path(path)
        self.address = address
        self.register = register
        self.count = count
        self.loop = loop
        self.samples = load_replay_samples(self.path)
        if not self.samples:
            raise ValueError(f"no replay samples found in {self.path}")
        self._index = 0

    def __enter__(self) -> "ReplayWS302Reader":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        return None

    def read(self) -> WS302Reading:
        if self._index >= len(self.samples):
            if not self.loop:
                raise EOFError("end of replay file")
            self._index = 0
        sample = self.samples[self._index]
        self._index += 1
        return _reading_from_sample(
            sample,
            address=self.address,
            register=self.register,
            count=self.count,
        )


def _reading_from_sample(
    sample: DemoSample,
    *,
    address: int,
    register: int,
    count: int,
) -> WS302Reading:
    # Reuse recorded frames so replay runs the same CRC check and decoder as serial.
    if sample.raw_response:
        response = sample.raw_response
        response_address = response[0] if response else address
        request_count = max((response[2] // 2) if len(response) > 2 else count, 1)
        request = build_read_holding_request(
            address=response_address,
            register=register,
            count=request_count,
        )
    else:
        request = build_read_holding_request(
            address=address,
            register=register,
            count=count,
        )
        response = build_ws302_sample_response(
            address=address,
            count=count,
            sample=sample,
        )
    return decode_reading(
        request,
        response,
        timestamp=sample.timestamp or datetime.now(timezone.utc),
    )


def load_replay_samples(path: Path) -> list[DemoSample]:
    records = _load_records(path)
    return [_sample_from_record(record) for record in records]


def _load_records(path: Path) -> list[dict[str, Any]]:
    suffix = path.suffix.lower()
    if suffix == ".csv":
        with path.open(newline="", encoding="utf-8-sig") as handle:
            return list(csv.DictReader(_non_comment_lines(handle)))

    text = path.read_text(encoding="utf-8-sig").strip()
    if not text:
        return []

    if suffix == ".json":
        parsed = json.loads(text)
        if isinstance(parsed, dict) and isinstance(parsed.get("samples"), list):
            parsed = parsed["samples"]
        if isinstance(parsed, dict):
            return [parsed]
        if isinstance(parsed, list):
            return [record for record in parsed if isinstance(record, dict)]
        raise ValueError(f"unsupported JSON replay structure in {path}")

    records = []
    for line in text.splitlines():
        stripped = line.strip()
        if stripped:
            parsed_line = json.loads(stripped)
            if isinstance(parsed_line, dict):
                records.append(parsed_line)
    return records


def _non_comment_lines(handle):
    for line in handle:
        stripped = line.lstrip()
        if not stripped.strip() or stripped.startswith("#"):
            continue
        yield line


def _sample_from_record(record: dict[str, Any]) -> DemoSample:
    raw_response = _optional_hex_bytes(record.get("raw_response"))
    direction = _optional_int(
        _first_present(record, "direction_deg", "direction", "relative_direction_deg")
    )
    speed = _optional_float(
        _first_present(record, "relative_speed_mps", "speed_mps", "relative_speed")
    )

    if raw_response is None and (direction is None or speed is None):
        raise ValueError("replay rows need raw_response or direction/speed fields")

    state1 = _optional_int(_first_present(record, "state1_hex", "state1"))
    state2 = _optional_int(_first_present(record, "state2_hex", "state2"))
    return DemoSample(
        direction_deg=0 if direction is None else direction,
        relative_speed_mps=0.0 if speed is None else speed,
        state1=0x0002 if state1 is None else state1,
        state2=0x0000 if state2 is None else state2,
        timestamp=_optional_timestamp(
            _first_present(record, "timestamp", "timestamp_utc", "timestamp_local")
        ),
        raw_response=raw_response,
    )


def _first_present(record: dict[str, Any], *keys: str) -> Any:
    for key in keys:
        value = record.get(key)
        if value not in (None, ""):
            return value
    return None


def _optional_float(value: Any) -> float | None:
    if value in (None, ""):
        return None
    return float(value)


def _optional_int(value: Any) -> int | None:
    if value in (None, ""):
        return None
    text = str(value).strip()
    return int(text, 16) if text.lower().startswith("0x") else int(float(text))


def _optional_timestamp(value: Any) -> datetime | None:
    if value in (None, ""):
        return None
    text = str(value).strip().replace("Z", "+00:00")
    timestamp = datetime.fromisoformat(text)
    if timestamp.tzinfo is None:
        timestamp = timestamp.replace(tzinfo=timezone.utc)
    return timestamp


def _optional_hex_bytes(value: Any) -> bytes | None:
    if value in (None, ""):
        return None
    text = str(value).strip()
    if not text:
        return None
    normalized = (
        text.replace("0x", "")
        .replace("0X", "")
        .replace(",", " ")
        .replace("-", " ")
        .replace(":", " ")
    )
    return bytes.fromhex(normalized)
