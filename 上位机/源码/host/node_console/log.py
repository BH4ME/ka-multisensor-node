"""Portable telemetry log export for the sensor-node console."""

from __future__ import annotations

import csv
import json
import re
import threading
from collections.abc import Mapping
from dataclasses import asdict, is_dataclass
from datetime import datetime, timezone
from enum import Enum
from pathlib import Path
from typing import Any, TextIO

from .protocol import (
    Config,
    Frame,
    ModuleId,
    Status,
    STATUS_FUEL_GAUGE_FLAGS,
    Telemetry,
    Value,
    ERROR_FUEL_GAUGE_FLAG,
)

TELEMETRY_LOG_FORMAT = "sensor-node-telemetry-v1"
SESSION_LOG_FORMAT = "sensor-node-session-v1"

_SENSITIVE_FIELD_NAMES = frozenset(
    {
        "appkey",
        "appkeyhex",
        "apikey",
        "apikeyhex",
        "applicationkey",
        "appskey",
        "devicekey",
        "key",
        "keyhex",
        "networkkey",
        "nwkskey",
        "password",
        "secret",
        "rawsecret",
        "credential",
        "credentials",
        "secretkey",
        "sessionkey",
        "token",
    }
)
_SENSITIVE_TEXT_RE = re.compile(
    r"""(?ix)
    (?P<label>
        app(?:lication)?[\s_.-]*key
        |network[\s_.-]*key
        |(?:nwk|app|session|device)[\s_.-]*s[\s_.-]*key
        |api[\s_.-]*key
        |key[\s_.-]*hex
        |password|secret|token|key
    )
    (?P<separator>\s*[:=]\s*)
    (?P<value>"[^"]*"|'[^']*'|[^,\s}\]]+)
    """
)


def _normalized_field_name(value: object) -> str:
    return "".join(
        character for character in str(value).casefold() if character.isalnum()
    )


def _is_sensitive_field(value: object) -> bool:
    return _normalized_field_name(value) in _SENSITIVE_FIELD_NAMES


def _redact_text(value: str, secrets: tuple[str, ...] = ()) -> str:
    """Remove labeled credentials and registered secret text from a string."""

    redacted = _SENSITIVE_TEXT_RE.sub(
        lambda match: (
            f"{match.group('label')}{match.group('separator')}<redacted>"
        ),
        value,
    )
    for secret in secrets:
        if secret:
            redacted = re.sub(
                re.escape(secret), "<redacted>", redacted, flags=re.IGNORECASE
            )
    return redacted


def _sanitize_for_json(
    value: object,
    *,
    field_name: object | None = None,
    secrets: tuple[str, ...] = (),
) -> object:
    """Convert event values to JSON with defense-in-depth secret redaction.

    Purpose-built CONFIG/STATUS serializers remain the public log format. This
    boundary protects future or third-party event payloads from introducing
    credentials through nested mappings, bytes, dataclasses, or ``str()``
    fallback representations.
    """

    if field_name is not None and _is_sensitive_field(field_name):
        return "<redacted>"
    if value is None or isinstance(value, (bool, int, float)):
        return value
    if isinstance(value, str):
        return _redact_text(value, secrets)
    if isinstance(value, (bytes, bytearray, memoryview)):
        return f"<binary {len(value)} bytes>"
    if isinstance(value, Mapping):
        return {
            str(key): _sanitize_for_json(item, field_name=key, secrets=secrets)
            for key, item in value.items()
        }
    if isinstance(value, (list, tuple, set, frozenset)):
        return [_sanitize_for_json(item, secrets=secrets) for item in value]
    if isinstance(value, Enum):
        return _sanitize_for_json(value.value, field_name=field_name, secrets=secrets)
    if is_dataclass(value):
        return _sanitize_for_json(
            asdict(value), field_name=field_name, secrets=secrets
        )
    return _redact_text(str(value), secrets)

TELEMETRY_LOG_FIELDS = (
    "received_at_utc",
    "sequence",
    "time_valid",
    "epoch_s",
    "status_flags",
    "error_flags",
    "temperature_c",
    "humidity_pct",
    "pressure_pa",
    "wind_direction_deg",
    "wind_speed_mps",
    "lorawan_rssi_dbm",
    "lorawan_joined",
    "lorawan_uplink_ok",
    "present_modules_mask",
    "pm1_0_ug_m3",
    "pm2_5_ug_m3",
    "pm4_0_ug_m3",
    "pm10_ug_m3",
    "sdp33_pressure_pa",
    "sdp33_temperature_c",
    "gas_co_ppm",
    "gas_no2_ppm",
    "gas_so2_ppm",
    "gas_extra_ppm",
)


def _scaled_value(value: Value, scale: float) -> float | int | str:
    if not value.valid:
        return ""
    scaled = value.value / scale
    return int(scaled) if scale == 1 else scaled


def _timestamp(value: datetime | None) -> str:
    stamp = value or datetime.now(timezone.utc)
    if stamp.tzinfo is None:
        stamp = stamp.replace(tzinfo=timezone.utc)
    return stamp.astimezone(timezone.utc).isoformat(timespec="milliseconds").replace(
        "+00:00", "Z"
    )


def telemetry_to_log_row(
    telemetry: Telemetry,
    *,
    received_at: datetime | None = None,
) -> dict[str, object]:
    """Convert one telemetry packet to a stable, human-readable CSV row."""

    return {
        "received_at_utc": _timestamp(received_at),
        "sequence": telemetry.sequence,
        "time_valid": int(telemetry.time_valid),
        "epoch_s": telemetry.epoch_s if telemetry.time_valid else "",
        "status_flags": telemetry.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        "error_flags": telemetry.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        "temperature_c": _scaled_value(telemetry.temperature_centi_c, 100),
        "humidity_pct": _scaled_value(telemetry.humidity_centi_pct, 100),
        "pressure_pa": _scaled_value(telemetry.pressure_pa, 1),
        "wind_direction_deg": _scaled_value(telemetry.wind_direction_centi_deg, 100),
        "wind_speed_mps": _scaled_value(telemetry.wind_speed_mmps, 1000),
        "lorawan_rssi_dbm": _scaled_value(telemetry.lorawan_rssi_dbm, 1),
        "lorawan_joined": int(telemetry.lorawan_joined),
        "lorawan_uplink_ok": int(telemetry.lorawan_uplink_ok),
        "present_modules_mask": telemetry.present_modules_mask,
        "pm1_0_ug_m3": _scaled_value(telemetry.pm1_0_ug_m3_milli, 1000),
        "pm2_5_ug_m3": _scaled_value(telemetry.pm2_5_ug_m3_milli, 1000),
        "pm4_0_ug_m3": _scaled_value(telemetry.pm4_0_ug_m3_milli, 1000),
        "pm10_ug_m3": _scaled_value(telemetry.pm10_ug_m3_milli, 1000),
        "sdp33_pressure_pa": _scaled_value(
            telemetry.sdp33_pressure_pa_milli, 1000
        ),
        "sdp33_temperature_c": _scaled_value(
            telemetry.sdp33_temperature_centi_c, 100
        ),
        "gas_co_ppm": _scaled_value(telemetry.gas_ppm[0], 1000),
        "gas_no2_ppm": _scaled_value(telemetry.gas_ppm[1], 1000),
        "gas_so2_ppm": _scaled_value(telemetry.gas_ppm[2], 1000),
        "gas_extra_ppm": _scaled_value(telemetry.gas_ppm[3], 1000),
    }


def _value_to_dict(value: Value, *, scale: float = 1.0) -> dict[str, object]:
    """Serialize a wire value without losing its validity bit."""

    return {
        "valid": value.valid,
        "value": value.value / scale if value.valid else None,
    }


def config_to_log_dict(config: Config) -> dict[str, object]:
    """Return a redacted, JSON-safe configuration snapshot.

    The application key is deliberately omitted. A session log is intended to
    be shareable for diagnostics and must never become a credential dump.
    """

    return {
        "format_version": config.format_version,
        "report_interval_s": config.report_interval_s,
        "thp_window_s": config.thp_window_s,
        "thp_sample_period_ms": config.thp_sample_period_ms,
        "ws302_interval_s": config.ws302_interval_s,
        "lorawan_join_timeout_s": config.lorawan_join_timeout_s,
        "lorawan_ack_timeout_s": config.lorawan_ack_timeout_s,
        "probe_on_boot": config.probe_on_boot,
        "device_id": config.device_id.hex(),
        "app_key_configured": config.app_key_valid,
        "battery_cells": config.battery_cells,
        "battery_chemistry": config.battery_chemistry,
        "charge_voltage_mv": config.charge_voltage_mv,
        "charge_current_ma": config.charge_current_ma,
        "input_current_ma": config.input_current_ma,
        "modules": [
            {
                "module": module_id.name.lower(),
                "enabled": schedule.enabled,
                "interval_s": schedule.interval_s,
                "warmup_ms": schedule.warmup_ms,
                "active_ms": schedule.active_ms,
                "uart_channel": schedule.uart_channel,
            }
            for module_id, schedule in zip(ModuleId, config.modules)
        ],
    }


def status_to_log_dict(status: Status) -> dict[str, object]:
    """Serialize a STATUS response without runtime battery measurements."""

    return {
        "firmware": [
            status.firmware_version_major,
            status.firmware_version_minor,
            status.firmware_version_patch,
        ],
        "device_id": f"{status.device_id:016x}",
        "present_modules_mask": status.present_modules_mask,
        "status_flags": status.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        "error_flags": status.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        "config_dirty": status.config_dirty,
        "lorawan_joined": status.lorawan_joined,
        "lorawan_uplink_ok": status.lorawan_uplink_ok,
        "time_valid": status.time_valid,
        "time_sequence": status.time_sequence,
        "tx_sequence": status.tx_sequence,
        "epoch_s": status.epoch_s if status.time_valid else None,
        "cycle_active": status.cycle_active,
        "power_domain_mask": status.power_domain_mask,
    }


def telemetry_to_log_dict(telemetry: Telemetry) -> dict[str, object]:
    """Serialize one telemetry packet for the durable session log."""

    return {
        "sequence": telemetry.sequence,
        "time_valid": telemetry.time_valid,
        "epoch_s": telemetry.epoch_s if telemetry.time_valid else None,
        "status_flags": telemetry.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        "error_flags": telemetry.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        "temperature_c": _value_to_dict(telemetry.temperature_centi_c, scale=100),
        "humidity_pct": _value_to_dict(telemetry.humidity_centi_pct, scale=100),
        "pressure_pa": _value_to_dict(telemetry.pressure_pa),
        "wind_direction_deg": _value_to_dict(
            telemetry.wind_direction_centi_deg, scale=100
        ),
        "wind_speed_mps": _value_to_dict(telemetry.wind_speed_mmps, scale=1000),
        "lorawan_rssi_dbm": _value_to_dict(telemetry.lorawan_rssi_dbm),
        "lorawan_joined": telemetry.lorawan_joined,
        "lorawan_uplink_ok": telemetry.lorawan_uplink_ok,
        "present_modules_mask": telemetry.present_modules_mask,
        "gas_ppm": [
            _value_to_dict(value, scale=1000) for value in telemetry.gas_ppm
        ],
    }


def _utc_timestamp(value: datetime | None = None) -> str:
    stamp = value or datetime.now(timezone.utc)
    if stamp.tzinfo is None:
        stamp = stamp.replace(tzinfo=timezone.utc)
    return stamp.astimezone(timezone.utc).isoformat(timespec="milliseconds").replace(
        "+00:00", "Z"
    )


class SessionLogWriter:
    """Append redacted node-console events as portable JSON Lines.

    The log records what the host actually observed: the initial CONFIG/STATUS
    handshake, telemetry, command outcomes, and errors. It is
    intentionally separate from the telemetry CSV so a field log remains easy
    to inspect while preserving the richer session context.
    """

    def __init__(self, path: str | Path, *, append: bool = True) -> None:
        self.path = Path(path)
        self.append = append
        self._stream: TextIO | None = None
        self._lock = threading.RLock()
        self._secrets: set[str] = set()

    def _remember_config_secret(self, config: Config) -> None:
        if config.app_key_valid and config.app_key:
            self._secrets.add(config.app_key.hex())

    def open(self) -> None:
        with self._lock:
            if self._stream is not None:
                return
            self.path.parent.mkdir(parents=True, exist_ok=True)
            mode = "a" if self.append else "w"
            self._stream = self.path.open(mode, encoding="utf-8")

    def write(
        self,
        event: str,
        payload: dict[str, object] | None = None,
        *,
        recorded_at: datetime | None = None,
    ) -> None:
        with self._lock:
            self.open()
            assert self._stream is not None
            record: dict[str, object] = {
                "format": SESSION_LOG_FORMAT,
                "recorded_at_utc": _utc_timestamp(recorded_at),
                "event": event,
            }
            if payload:
                sanitized_payload = _sanitize_for_json(
                    payload, secrets=tuple(self._secrets)
                )
                if isinstance(sanitized_payload, Mapping):
                    record.update(sanitized_payload)
                else:
                    record["value"] = sanitized_payload
            record = _sanitize_for_json(
                record, secrets=tuple(self._secrets)
            )
            self._stream.write(
                json.dumps(record, ensure_ascii=False, sort_keys=True) + "\n"
            )
            self._stream.flush()

    def write_state(
        self,
        config: Config,
        status: Status,
        *,
        event: str = "state_sync",
    ) -> None:
        self._remember_config_secret(config)
        self.write(
            event,
            {
                "config": config_to_log_dict(config),
                "status": status_to_log_dict(status),
            },
        )

    def write_telemetry(
        self,
        telemetry: Telemetry,
        *,
        received_at: datetime | None = None,
    ) -> None:
        self.write(
            "telemetry",
            telemetry_to_log_dict(telemetry),
            recorded_at=received_at,
        )

    def write_error(self, error: BaseException) -> None:
        self.write(
            "error",
            {"error_type": type(error).__name__, "message": str(error)},
        )

    def write_event(self, event: str, payload: object = None) -> None:
        """Record controller events without importing GUI/controller types."""

        if hasattr(payload, "config") and hasattr(payload, "status"):
            self.write_state(payload.config, payload.status, event=event)
            return
        if hasattr(payload, "telemetry") and hasattr(payload, "status"):
            sample_payload: dict[str, object] = {
                "telemetry": telemetry_to_log_dict(payload.telemetry),
                "status": status_to_log_dict(payload.status),
            }
            if hasattr(payload, "baseline_sequence"):
                sample_payload["baseline_sequence"] = payload.baseline_sequence
            if hasattr(payload, "ack"):
                sample_payload["ack"] = {
                    "message_type": payload.ack.message_type.name,
                    "sequence": payload.ack.sequence,
                }
            self.write(
                event,
                sample_payload,
            )
            return
        if isinstance(payload, Config):
            self._remember_config_secret(payload)
            self.write(
                event,
                {"config": config_to_log_dict(payload)},
            )
            return
        if isinstance(payload, Telemetry):
            self.write_telemetry(payload)
            return
        if isinstance(payload, Status):
            self.write(
                event,
                {"status": status_to_log_dict(payload)},
            )
            return
        if isinstance(payload, BaseException):
            self.write_error(payload)
            return
        if isinstance(payload, Frame):
            self.write(
                event,
                {
                    "message_type": payload.message_type.name,
                    "device_id": f"{payload.device_id:016x}",
                    "sequence": payload.sequence,
                },
            )
            return
        if payload is None:
            self.write(event)
            return
        self.write(event, {"value": str(payload)})

    def close(self) -> None:
        with self._lock:
            if self._stream is not None:
                self._stream.close()
            self._stream = None

    def __enter__(self) -> "SessionLogWriter":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()


class TelemetryLogWriter:
    """Write telemetry packets as a standard CSV file on all desktop OSes."""

    def __init__(self, path: str | Path, *, append: bool = False) -> None:
        self.path = Path(path)
        self.append = append
        self._stream: TextIO | None = None
        self._writer: csv.DictWriter[str] | None = None

    def open(self) -> None:
        if self._stream is not None:
            return
        self.path.parent.mkdir(parents=True, exist_ok=True)
        existed = self.path.exists() and self.path.stat().st_size > 0
        mode = "a" if self.append else "w"
        self._stream = self.path.open(mode, newline="", encoding="utf-8")
        self._writer = csv.DictWriter(
            self._stream,
            fieldnames=TELEMETRY_LOG_FIELDS,
            extrasaction="raise",
        )
        if not (self.append and existed):
            self._writer.writeheader()
            self._stream.flush()

    def write(
        self,
        telemetry: Telemetry,
        *,
        received_at: datetime | None = None,
    ) -> None:
        self.open()
        assert self._writer is not None
        assert self._stream is not None
        self._writer.writerow(telemetry_to_log_row(telemetry, received_at=received_at))
        self._stream.flush()

    def close(self) -> None:
        if self._stream is not None:
            self._stream.close()
        self._stream = None
        self._writer = None

    def __enter__(self) -> "TelemetryLogWriter":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()
