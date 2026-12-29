"""Protocol helpers for the SenTec WS302 Modbus RTU wind sensor."""

from __future__ import annotations

import math
import struct
from dataclasses import dataclass
from datetime import datetime, timezone


DEFAULT_BAUD = 9600
DEFAULT_PARITY = "E"
DEFAULT_BYTESIZE = 8
DEFAULT_STOPBITS = 1
DEFAULT_ADDRESS = 1
DEFAULT_REGISTER = 0
DEFAULT_REGISTER_COUNT = 96

FUNCTION_READ_HOLDING = 0x03

# Indexes for a read starting at address 0. The manual numbers registers from 1.
# Each float occupies two registers.
STATE1_INDEX = 0
RELATIVE_DIRECTION_INDEX = 1
RELATIVE_SPEED_INDEX = 2
TRUE_DIRECTION_INDEX = 35
TRUE_SPEED_INDEX = 39
STATE2_INDEX = 51
GUST_INDEX = 73

DEVICE_STATE1_BITS = {
    15: "accumulated_snow_thickness",
    14: "color_temperature",
    13: "uv_radiation",
    12: "true_wind_speed",
    11: "true_wind_direction",
    10: "altitude",
    9: "visibility",
    8: "illuminance",
    7: "solar_radiation",
    6: "pm",
    5: "gps",
    4: "precipitation",
    3: "compass_heading",
    2: "pressure",
    1: "relative_wind",
    0: "temperature_humidity",
}

DEVICE_STATE2_BITS = {
    7: "two_min_true_wind_direction",
    6: "two_min_true_wind_speed",
    5: "two_min_relative_wind",
    4: "gust",
    3: "ten_min_true_wind_direction",
    2: "ten_min_true_wind_speed",
    1: "ten_min_relative_wind",
    0: "reserved",
}


class ModbusError(RuntimeError):
    """Raised when a Modbus frame is malformed or reports an exception."""


@dataclass(frozen=True)
class ParsedResponse:
    address: int
    function: int
    registers: list[int]
    raw_response: bytes


@dataclass(frozen=True)
class WS302Reading:
    timestamp: datetime
    state1: int
    state2: int | None
    direction_deg: int | None
    relative_speed_mps: float | None
    true_direction_deg: float | None
    true_speed_mps: float | None
    gust_mps: float | None
    registers: list[int]
    raw_request: bytes
    raw_response: bytes

    @property
    def relative_wind_valid(self) -> bool:
        return bool(self.state1 & (1 << 1))

    @property
    def true_wind_speed_valid(self) -> bool:
        return bool(self.state1 & (1 << 12))

    @property
    def true_wind_direction_valid(self) -> bool:
        return bool(self.state1 & (1 << 11))

    @property
    def gust_valid(self) -> bool:
        return bool((self.state2 or 0) & (1 << 4))


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def append_crc(frame_without_crc: bytes) -> bytes:
    crc = crc16_modbus(frame_without_crc)
    # The RTU CRC is little-endian. Register bytes are big-endian.
    return frame_without_crc + bytes((crc & 0xFF, crc >> 8))


def hex_bytes(data: bytes) -> str:
    return data.hex(" ").upper()


def build_read_holding_request(
    address: int = DEFAULT_ADDRESS,
    register: int = DEFAULT_REGISTER,
    count: int = DEFAULT_REGISTER_COUNT,
) -> bytes:
    if not 0 <= address <= 247:
        raise ValueError("address must be in range 0..247")
    if not 0 <= register <= 0xFFFF:
        raise ValueError("register must be in range 0..65535")
    if not 1 <= count <= 125:
        raise ValueError("count must be in range 1..125")
    body = bytes(
        (
            address,
            FUNCTION_READ_HOLDING,
            (register >> 8) & 0xFF,
            register & 0xFF,
            (count >> 8) & 0xFF,
            count & 0xFF,
        )
    )
    return append_crc(body)


def parse_read_holding_response(request: bytes, response: bytes) -> ParsedResponse:
    if len(request) < 6:
        raise ModbusError("request is too short")
    if len(response) < 5:
        raise ModbusError("response is too short")

    expected_crc = crc16_modbus(response[:-2])
    actual_crc = int.from_bytes(response[-2:], "little")
    if expected_crc != actual_crc:
        raise ModbusError(
            f"bad crc expected=0x{expected_crc:04X} actual=0x{actual_crc:04X}"
        )

    address = response[0]
    if address != request[0]:
        raise ModbusError(f"address mismatch response={address} request={request[0]}")

    function = response[1]
    if function & 0x80:
        code = response[2] if len(response) >= 3 else None
        raise ModbusError(f"modbus exception code={code}")
    if function != request[1]:
        raise ModbusError(f"function mismatch response={function} request={request[1]}")

    byte_count = response[2]
    payload = response[3:-2]
    if byte_count != len(payload):
        raise ModbusError(
            f"byte count mismatch header={byte_count} actual={len(payload)}"
        )
    if byte_count % 2:
        raise ModbusError("odd register byte count")

    registers = [
        int.from_bytes(payload[index : index + 2], "big")
        for index in range(0, len(payload), 2)
    ]
    return ParsedResponse(address, function, registers, response)


def decode_float32_word_swapped(first_register: int, second_register: int) -> float:
    """Decode the float order used in the SenTec manual.

    The manual stores D1/D0 in the first register and D3/D2 in the second
    register, so the two 16-bit Modbus words must be swapped before IEEE-754
    decoding.
    """

    payload = second_register.to_bytes(2, "big") + first_register.to_bytes(2, "big")
    value = struct.unpack(">f", payload)[0]
    if not math.isfinite(value):
        raise ValueError("decoded float is not finite")
    return value


def _get_float(registers: list[int], start_index: int) -> float | None:
    if start_index + 1 >= len(registers):
        return None
    return decode_float32_word_swapped(registers[start_index], registers[start_index + 1])


def decode_reading(
    request: bytes,
    response: bytes,
    *,
    timestamp: datetime | None = None,
) -> WS302Reading:
    parsed = parse_read_holding_response(request, response)
    registers = parsed.registers
    if len(registers) < 4:
        raise ModbusError("at least 4 registers are required for WS302 wind data")

    # A short read can return just the first four registers. Missing fields are None.
    state1 = registers[STATE1_INDEX]
    state2 = registers[STATE2_INDEX] if len(registers) > STATE2_INDEX else None
    direction = registers[RELATIVE_DIRECTION_INDEX]
    relative_speed = _get_float(registers, RELATIVE_SPEED_INDEX)
    true_direction = _get_float(registers, TRUE_DIRECTION_INDEX)
    true_speed = _get_float(registers, TRUE_SPEED_INDEX)
    gust = _get_float(registers, GUST_INDEX)

    return WS302Reading(
        timestamp=timestamp or datetime.now(timezone.utc),
        state1=state1,
        state2=state2,
        direction_deg=direction,
        relative_speed_mps=relative_speed,
        true_direction_deg=true_direction,
        true_speed_mps=true_speed,
        gust_mps=gust,
        registers=registers,
        raw_request=request,
        raw_response=response,
    )


def active_state_names(state: int, labels: dict[int, str]) -> list[str]:
    return [label for bit, label in labels.items() if state & (1 << bit)]


def speed_in_unit(speed_mps: float | None, unit: str) -> float | None:
    # Keep raw readings in m/s and convert display and log values as needed.
    if speed_mps is None:
        return None
    normalized = unit.lower()
    if normalized in ("m/s", "mps"):
        return speed_mps
    if normalized in ("km/h", "kph"):
        return speed_mps * 3.6
    if normalized in ("kn", "knot", "knots"):
        return speed_mps / 0.514444
    if normalized == "mph":
        return speed_mps * 2.2369362920544
    if normalized in ("ft/min", "fpm"):
        return speed_mps * 196.8503937007874
    raise ValueError(f"unsupported speed unit: {unit}")
