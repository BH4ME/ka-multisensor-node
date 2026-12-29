"""Summaries for WS302 sample log files."""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path

from .csv_log import read_csv_metadata
from .demo import ReplayWS302Reader
from .protocol import speed_in_unit


@dataclass(frozen=True)
class WindLogSummary:
    path: str
    sample_count: int
    valid_relative_wind_count: int
    invalid_relative_wind_count: int
    first_timestamp_utc: str | None
    last_timestamp_utc: str | None
    duration_seconds: float | None
    speed_unit: str
    speed_min_mps: float | None
    speed_avg_mps: float | None
    speed_max_mps: float | None
    speed_min_selected: float | None
    speed_avg_selected: float | None
    speed_max_selected: float | None
    max_speed_timestamp_utc: str | None
    max_speed_direction_deg: int | None
    direction_first_deg: int | None
    direction_last_deg: int | None
    direction_min_deg: int | None
    direction_max_deg: int | None
    metadata: dict[str, str]

    def as_dict(self) -> dict[str, object]:
        return {
            "path": self.path,
            "sample_count": self.sample_count,
            "valid_relative_wind_count": self.valid_relative_wind_count,
            "invalid_relative_wind_count": self.invalid_relative_wind_count,
            "first_timestamp_utc": self.first_timestamp_utc,
            "last_timestamp_utc": self.last_timestamp_utc,
            "duration_seconds": self.duration_seconds,
            "speed_unit": self.speed_unit,
            "speed_min_mps": self.speed_min_mps,
            "speed_avg_mps": self.speed_avg_mps,
            "speed_max_mps": self.speed_max_mps,
            "speed_min_selected": self.speed_min_selected,
            "speed_avg_selected": self.speed_avg_selected,
            "speed_max_selected": self.speed_max_selected,
            "max_speed_timestamp_utc": self.max_speed_timestamp_utc,
            "max_speed_direction_deg": self.max_speed_direction_deg,
            "direction_first_deg": self.direction_first_deg,
            "direction_last_deg": self.direction_last_deg,
            "direction_min_deg": self.direction_min_deg,
            "direction_max_deg": self.direction_max_deg,
            "metadata": dict(self.metadata),
        }


def summarize_log(path: str | Path, *, unit: str = "m/s") -> WindLogSummary:
    log_path = Path(path)
    readings = _load_readings(log_path)

    speeds = [
        reading.relative_speed_mps
        for reading in readings
        if reading.relative_wind_valid and reading.relative_speed_mps is not None
    ]
    directions = [
        reading.direction_deg
        for reading in readings
        if reading.relative_wind_valid and reading.direction_deg is not None
    ]
    timestamps = [reading.timestamp for reading in readings]
    first_timestamp = min(timestamps) if timestamps else None
    last_timestamp = max(timestamps) if timestamps else None

    max_reading = None
    if speeds:
        max_reading = max(
            (
                reading
                for reading in readings
                if reading.relative_wind_valid and reading.relative_speed_mps is not None
            ),
            key=lambda reading: reading.relative_speed_mps or 0.0,
        )

    speed_min = min(speeds) if speeds else None
    speed_max = max(speeds) if speeds else None
    speed_avg = sum(speeds) / len(speeds) if speeds else None
    metadata = read_csv_metadata(log_path) if log_path.suffix.lower() == ".csv" else {}

    return WindLogSummary(
        path=str(log_path),
        sample_count=len(readings),
        valid_relative_wind_count=len(speeds),
        invalid_relative_wind_count=len(readings) - len(speeds),
        first_timestamp_utc=_timestamp_text(first_timestamp),
        last_timestamp_utc=_timestamp_text(last_timestamp),
        duration_seconds=(last_timestamp - first_timestamp).total_seconds()
        if first_timestamp and last_timestamp
        else None,
        speed_unit=unit,
        speed_min_mps=speed_min,
        speed_avg_mps=speed_avg,
        speed_max_mps=speed_max,
        speed_min_selected=speed_in_unit(speed_min, unit),
        speed_avg_selected=speed_in_unit(speed_avg, unit),
        speed_max_selected=speed_in_unit(speed_max, unit),
        max_speed_timestamp_utc=_timestamp_text(max_reading.timestamp)
        if max_reading
        else None,
        max_speed_direction_deg=max_reading.direction_deg if max_reading else None,
        direction_first_deg=directions[0] if directions else None,
        direction_last_deg=directions[-1] if directions else None,
        direction_min_deg=min(directions) if directions else None,
        direction_max_deg=max(directions) if directions else None,
        metadata=metadata,
    )


def _load_readings(path: Path):
    readings = []
    with ReplayWS302Reader(path, loop=False) as reader:
        while True:
            try:
                readings.append(reader.read())
            except EOFError:
                break
    return readings


def format_log_summary(summary: WindLogSummary) -> str:
    speed_line = "speed: n/a"
    if summary.speed_min_selected is not None:
        speed_line = (
            "speed: "
            f"min={summary.speed_min_selected:.3f} "
            f"avg={summary.speed_avg_selected:.3f} "
            f"max={summary.speed_max_selected:.3f} {summary.speed_unit}"
        )

    lines = [
        "WS302 log summary",
        f"path: {summary.path}",
        f"samples: {summary.sample_count}",
        (
            "relative wind valid: "
            f"{summary.valid_relative_wind_count} ok, "
            f"{summary.invalid_relative_wind_count} invalid"
        ),
        (
            "time span: "
            f"{summary.first_timestamp_utc or 'n/a'} to "
            f"{summary.last_timestamp_utc or 'n/a'} "
            f"({summary.duration_seconds:.3f} s)"
            if summary.duration_seconds is not None
            else "time span: n/a"
        ),
        speed_line,
        (
            "max speed sample: "
            f"{summary.max_speed_timestamp_utc or 'n/a'} "
            f"dir={_optional_deg(summary.max_speed_direction_deg)}"
        ),
        (
            "direction: "
            f"first={_optional_deg(summary.direction_first_deg)} "
            f"last={_optional_deg(summary.direction_last_deg)} "
            f"min={_optional_deg(summary.direction_min_deg)} "
            f"max={_optional_deg(summary.direction_max_deg)}"
        ),
    ]
    if summary.metadata:
        lines.append("metadata:")
        for key in sorted(summary.metadata):
            lines.append(f"  {key}: {summary.metadata[key]}")
    return "\n".join(lines)


def _timestamp_text(timestamp: datetime | None) -> str | None:
    if timestamp is None:
        return None
    return timestamp.astimezone(timezone.utc).isoformat()


def _optional_deg(value: int | None) -> str:
    return "n/a" if value is None else f"{value} deg"
