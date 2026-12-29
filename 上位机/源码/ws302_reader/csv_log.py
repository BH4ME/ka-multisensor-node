"""CSV sample logging helpers for WS302 readings."""

from __future__ import annotations

import csv
from datetime import datetime, timezone
from pathlib import Path
from typing import Mapping, TextIO

from .protocol import (
    DEVICE_STATE1_BITS,
    DEVICE_STATE2_BITS,
    WS302Reading,
    active_state_names,
    hex_bytes,
    speed_in_unit,
)

CSV_FIELDNAMES = [
    "timestamp_utc",
    "timestamp_local",
    "source",
    "port",
    "baud",
    "parity",
    "address",
    "direction_deg",
    "relative_speed_mps",
    "relative_speed_selected",
    "relative_speed_unit",
    "relative_wind_valid",
    "true_direction_deg",
    "true_speed_mps",
    "gust_mps",
    "state1_hex",
    "state1_active",
    "state2_hex",
    "state2_active",
    "raw_request",
    "raw_response",
]


def csv_sample_row(
    reading: WS302Reading,
    *,
    unit: str = "m/s",
    row_context: Mapping[str, object] | None = None,
) -> dict[str, object]:
    """Return one CSV-ready row for a WS302 sample."""

    context = row_context or {}
    timestamp_utc = reading.timestamp.astimezone(timezone.utc)
    timestamp_local = reading.timestamp.astimezone()
    true_direction = (
        reading.true_direction_deg if reading.true_wind_direction_valid else None
    )
    true_speed = reading.true_speed_mps if reading.true_wind_speed_valid else None
    gust = reading.gust_mps if reading.gust_valid else None
    return {
        "timestamp_utc": timestamp_utc.isoformat(),
        "timestamp_local": timestamp_local.isoformat(),
        "source": context.get("source", ""),
        "port": context.get("port", ""),
        "baud": context.get("baud", ""),
        "parity": context.get("parity", ""),
        "address": context.get("address", ""),
        "direction_deg": reading.direction_deg,
        "relative_speed_mps": reading.relative_speed_mps,
        "relative_speed_selected": speed_in_unit(reading.relative_speed_mps, unit),
        "relative_speed_unit": unit,
        "relative_wind_valid": reading.relative_wind_valid,
        "true_direction_deg": true_direction,
        "true_speed_mps": true_speed,
        "gust_mps": gust,
        "state1_hex": f"0x{reading.state1:04X}",
        "state1_active": ";".join(active_state_names(reading.state1, DEVICE_STATE1_BITS)),
        "state2_hex": f"0x{reading.state2:04X}" if reading.state2 is not None else "",
        "state2_active": ";".join(
            active_state_names(reading.state2 or 0, DEVICE_STATE2_BITS)
        ),
        "raw_request": hex_bytes(reading.raw_request),
        "raw_response": hex_bytes(reading.raw_response),
    }


class CsvSampleLogger:
    """Append WS302 readings to a CSV file with a small metadata preamble."""

    def __init__(
        self,
        path: str | Path,
        *,
        metadata: Mapping[str, object] | None = None,
    ) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        is_new = not self.path.exists() or self.path.stat().st_size == 0
        self._handle = self.path.open("a", newline="", encoding="utf-8")
        self._writer = csv.DictWriter(
            self._handle,
            fieldnames=CSV_FIELDNAMES,
            extrasaction="ignore",
        )
        if is_new:
            self._write_metadata(self._handle, metadata or {})
            self._writer.writeheader()
            self._handle.flush()

    def __enter__(self) -> "CsvSampleLogger":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def write(
        self,
        reading: WS302Reading,
        *,
        unit: str = "m/s",
        row_context: Mapping[str, object] | None = None,
    ) -> None:
        self._writer.writerow(
            csv_sample_row(reading, unit=unit, row_context=row_context)
        )
        self._handle.flush()

    def close(self) -> None:
        if not self._handle.closed:
            self._handle.close()

    @staticmethod
    def _write_metadata(handle: TextIO, metadata: Mapping[str, object]) -> None:
        writer = csv.writer(handle)
        rows = {
            "log_format": "ws302-reader-csv-v1",
            "created_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        }
        rows.update(metadata)
        for key, value in rows.items():
            writer.writerow([f"# {key}", "" if value is None else value])


def read_csv_metadata(path: str | Path) -> dict[str, str]:
    metadata: dict[str, str] = {}
    with Path(path).open(newline="", encoding="utf-8-sig") as handle:
        reader = csv.reader(handle)
        for row in reader:
            if not row:
                continue
            key = row[0].strip()
            if not key:
                continue
            if not key.startswith("#"):
                break
            clean_key = key[1:].strip()
            metadata[clean_key] = row[1] if len(row) > 1 else ""
    return metadata
