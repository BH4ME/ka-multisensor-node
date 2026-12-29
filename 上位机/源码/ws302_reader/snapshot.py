"""Snapshot and register dump helpers for WS302 readings."""

from __future__ import annotations

import csv
import json
from dataclasses import dataclass
from datetime import timezone
from pathlib import Path

from .protocol import (
    DEVICE_STATE1_BITS,
    DEVICE_STATE2_BITS,
    GUST_INDEX,
    RELATIVE_DIRECTION_INDEX,
    RELATIVE_SPEED_INDEX,
    STATE1_INDEX,
    STATE2_INDEX,
    TRUE_DIRECTION_INDEX,
    TRUE_SPEED_INDEX,
    WS302Reading,
    active_state_names,
    hex_bytes,
    speed_in_unit,
)

REGISTER_NAMES = {
    STATE1_INDEX: "DeviceState1",
    RELATIVE_DIRECTION_INDEX: "RelativeWindDirection",
    RELATIVE_SPEED_INDEX: "RelativeWindSpeedWord1",
    RELATIVE_SPEED_INDEX + 1: "RelativeWindSpeedWord2",
    TRUE_DIRECTION_INDEX: "TrueWindDirectionWord1",
    TRUE_DIRECTION_INDEX + 1: "TrueWindDirectionWord2",
    TRUE_SPEED_INDEX: "TrueWindSpeedWord1",
    TRUE_SPEED_INDEX + 1: "TrueWindSpeedWord2",
    STATE2_INDEX: "DeviceState2",
    GUST_INDEX: "GustWord1",
    GUST_INDEX + 1: "GustWord2",
}


@dataclass(frozen=True)
class RegisterRow:
    register: int
    index: int
    hex_value: str
    unsigned: int
    signed: int
    field: str
    decoded_value: str

    def as_dict(self) -> dict[str, object]:
        return {
            "register": self.register,
            "index": self.index,
            "hex": self.hex_value,
            "unsigned": self.unsigned,
            "signed": self.signed,
            "field": self.field,
            "decoded_value": self.decoded_value,
        }


def register_rows(reading: WS302Reading) -> list[RegisterRow]:
    return [
        RegisterRow(
            register=index + 1,
            index=index,
            hex_value=f"0x{value:04X}",
            unsigned=value,
            signed=_signed16(value),
            field=_field_name(reading, index),
            decoded_value=_decoded_value(reading, index),
        )
        for index, value in enumerate(reading.registers)
    ]


def snapshot_dict(reading: WS302Reading, unit: str = "m/s") -> dict[str, object]:
    selected_speed = speed_in_unit(reading.relative_speed_mps, unit)
    return {
        "timestamp": reading.timestamp.astimezone(timezone.utc).isoformat(),
        "state1": reading.state1,
        "state1_hex": f"0x{reading.state1:04X}",
        "state1_active": active_state_names(reading.state1, DEVICE_STATE1_BITS),
        "state2": reading.state2,
        "state2_hex": f"0x{reading.state2:04X}" if reading.state2 is not None else None,
        "state2_active": active_state_names(reading.state2 or 0, DEVICE_STATE2_BITS),
        "relative_wind_valid": reading.relative_wind_valid,
        "true_wind_direction_valid": reading.true_wind_direction_valid,
        "true_wind_speed_valid": reading.true_wind_speed_valid,
        "gust_valid": reading.gust_valid,
        "direction_deg": reading.direction_deg,
        "relative_speed_mps": reading.relative_speed_mps,
        "relative_speed_selected": selected_speed,
        "relative_speed_unit": unit,
        "true_direction_deg": reading.true_direction_deg
        if reading.true_wind_direction_valid
        else None,
        "true_speed_mps": reading.true_speed_mps if reading.true_wind_speed_valid else None,
        "gust_mps": reading.gust_mps if reading.gust_valid else None,
        "raw_request": hex_bytes(reading.raw_request),
        "raw_response": hex_bytes(reading.raw_response),
        "register_count": len(reading.registers),
        "registers": [row.as_dict() for row in register_rows(reading)],
    }


def format_snapshot_text(reading: WS302Reading, unit: str = "m/s") -> str:
    data = snapshot_dict(reading, unit)
    speed_value = data["relative_speed_selected"]
    speed_text = "n/a" if speed_value is None else f"{speed_value:.3f} {unit}"
    true_direction = (
        reading.true_direction_deg if reading.true_wind_direction_valid else None
    )
    true_speed = reading.true_speed_mps if reading.true_wind_speed_valid else None
    gust = reading.gust_mps if reading.gust_valid else None
    lines = [
        "WS302 snapshot",
        f"time: {reading.timestamp.astimezone().isoformat(timespec='seconds')}",
        f"state1: {data['state1_hex']} active={','.join(data['state1_active']) or 'none'}",
        f"state2: {data['state2_hex']} active={','.join(data['state2_active']) or 'none'}",
        f"relative direction: {reading.direction_deg} deg",
        f"relative speed: {speed_text}",
        f"true direction: {_format_optional(true_direction, 'deg')}",
        f"true speed: {_format_optional(true_speed, 'm/s')}",
        f"gust: {_format_optional(gust, 'm/s')}",
        f"tx: {data['raw_request']}",
        f"rx: {data['raw_response']}",
        "",
        "registers:",
        "reg  idx  hex     unsigned  signed  field                         decoded",
    ]
    for row in register_rows(reading):
        lines.append(
            f"{row.register:>3}  {row.index:>3}  {row.hex_value:<6}  "
            f"{row.unsigned:>8}  {row.signed:>6}  "
            f"{row.field:<28}  {row.decoded_value}"
        )
    return "\n".join(lines)


def write_snapshot(path: str | Path, reading: WS302Reading, unit: str = "m/s") -> None:
    output_path = Path(path)
    suffix = output_path.suffix.lower()
    if suffix == ".csv":
        rows = [row.as_dict() for row in register_rows(reading)]
        with output_path.open("w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(
                handle,
                fieldnames=[
                    "register",
                    "index",
                    "hex",
                    "unsigned",
                    "signed",
                    "field",
                    "decoded_value",
                ],
            )
            writer.writeheader()
            writer.writerows(rows)
        return

    data = snapshot_dict(reading, unit)
    output_path.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )


def _signed16(value: int) -> int:
    return value - 0x10000 if value & 0x8000 else value


def _field_name(reading: WS302Reading, index: int) -> str:
    if index == STATE2_INDEX and reading.state2 is None:
        return ""
    return REGISTER_NAMES.get(index, "")


def _decoded_value(reading: WS302Reading, index: int) -> str:
    if index == STATE1_INDEX:
        return ",".join(active_state_names(reading.state1, DEVICE_STATE1_BITS)) or "none"
    if index == RELATIVE_DIRECTION_INDEX:
        return "" if reading.direction_deg is None else f"{reading.direction_deg} deg"
    if index == RELATIVE_SPEED_INDEX:
        return _format_optional(reading.relative_speed_mps, "m/s")
    if index == TRUE_DIRECTION_INDEX:
        if not reading.true_wind_direction_valid:
            return "n/a"
        return _format_optional(reading.true_direction_deg, "deg")
    if index == TRUE_SPEED_INDEX:
        if not reading.true_wind_speed_valid:
            return "n/a"
        return _format_optional(reading.true_speed_mps, "m/s")
    if index == STATE2_INDEX and reading.state2 is not None:
        return ",".join(active_state_names(reading.state2, DEVICE_STATE2_BITS)) or "none"
    if index == GUST_INDEX:
        if not reading.gust_valid:
            return "n/a"
        return _format_optional(reading.gust_mps, "m/s")
    return ""


def _format_optional(value: float | int | None, suffix: str) -> str:
    if value is None:
        return "n/a"
    if isinstance(value, float):
        return f"{value:.3f} {suffix}"
    return f"{value} {suffix}"
