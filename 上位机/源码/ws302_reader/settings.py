"""Cross-platform user settings for WS302 Reader."""

from __future__ import annotations

import json
import os
import platform
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from .protocol import DEFAULT_ADDRESS, DEFAULT_BAUD, DEFAULT_PARITY

APP_NAME = "WS302 Reader"
CONFIG_FILENAME = "settings.json"


@dataclass(frozen=True)
class ReaderSettings:
    port: str = ""
    baud: int = DEFAULT_BAUD
    parity: str = DEFAULT_PARITY
    address: int = DEFAULT_ADDRESS
    count: int = 96
    response_wait: float = 0.45
    unit: str = "m/s"
    interval: float = 1.0

    def as_dict(self) -> dict[str, object]:
        return asdict(self)


def default_config_dir() -> Path:
    system = platform.system()
    if system == "Windows":
        base = os.environ.get("APPDATA")
        if base:
            return Path(base) / APP_NAME
        return Path.home() / "AppData" / "Roaming" / APP_NAME
    if system == "Darwin":
        return Path.home() / "Library" / "Application Support" / APP_NAME
    base = os.environ.get("XDG_CONFIG_HOME")
    if base:
        return Path(base) / "ws302-reader"
    return Path.home() / ".config" / "ws302-reader"


def default_config_path() -> Path:
    override = os.environ.get("WS302_READER_CONFIG")
    if override:
        return Path(override)
    return default_config_dir() / CONFIG_FILENAME


def load_settings(path: str | Path | None = None) -> ReaderSettings:
    config_path = Path(path) if path is not None else default_config_path()
    if not config_path.exists():
        return ReaderSettings()
    data = json.loads(config_path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"settings file must contain a JSON object: {config_path}")
    return settings_from_dict(data)


def save_settings(settings: ReaderSettings, path: str | Path | None = None) -> Path:
    config_path = Path(path) if path is not None else default_config_path()
    config_path.parent.mkdir(parents=True, exist_ok=True)
    config_path.write_text(
        json.dumps(settings.as_dict(), ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    return config_path


def reset_settings(path: str | Path | None = None) -> Path:
    config_path = Path(path) if path is not None else default_config_path()
    if config_path.exists():
        config_path.unlink()
    return config_path


def settings_from_dict(data: dict[str, Any]) -> ReaderSettings:
    defaults = ReaderSettings()
    merged = defaults.as_dict()
    for key in merged:
        if key in data and data[key] not in (None, ""):
            merged[key] = data[key]

    return ReaderSettings(
        port=str(merged["port"]).strip(),
        baud=_int_value(merged["baud"], "baud"),
        parity=_parity_value(merged["parity"]),
        address=_bounded_int(merged["address"], "address", 1, 247),
        count=_bounded_int(merged["count"], "count", 1, 125),
        response_wait=_positive_float(merged["response_wait"], "response_wait"),
        unit=_unit_value(merged["unit"]),
        interval=_positive_float(merged["interval"], "interval"),
    )


def update_settings(settings: ReaderSettings, updates: dict[str, Any]) -> ReaderSettings:
    data = settings.as_dict()
    for key, value in updates.items():
        if key not in data:
            raise ValueError(f"unknown setting: {key}")
        if value not in (None, ""):
            data[key] = value
    return settings_from_dict(data)


def _int_value(value: Any, name: str) -> int:
    try:
        return int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be an integer") from exc


def _bounded_int(value: Any, name: str, minimum: int, maximum: int) -> int:
    number = _int_value(value, name)
    if not minimum <= number <= maximum:
        raise ValueError(f"{name} must be in range {minimum}..{maximum}")
    return number


def _positive_float(value: Any, name: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a number") from exc
    if number <= 0:
        raise ValueError(f"{name} must be positive")
    return number


def _parity_value(value: Any) -> str:
    parity = str(value).strip().upper()
    if parity not in ("N", "E", "O"):
        raise ValueError("parity must be N, E, or O")
    return parity


def _unit_value(value: Any) -> str:
    unit = str(value).strip()
    if unit not in ("m/s", "km/h", "knots", "mph", "ft/min"):
        raise ValueError("unit must be one of m/s, km/h, knots, mph, ft/min")
    return unit
