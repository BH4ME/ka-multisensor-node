"""Binary protocol shared by the STM32 firmware and the host console.

All multi-byte integers are little-endian. The frame CRC covers the version
through the payload and authentication tag. Payload encryption is an optional
HMAC-SHA256-derived stream; encrypted frames also carry a truncated
HMAC-SHA256 authentication tag.
"""

from __future__ import annotations

import hashlib
import hmac
import struct
from dataclasses import dataclass, field
from enum import IntEnum
from typing import Iterable

SYNC = b"\xA5\x5A"
PROTOCOL_VERSION = 4
CONFIG_FORMAT_VERSION = 1
FRAME_HEADER_BYTES = 20
FRAME_CRC_BYTES = 2
FRAME_AUTH_BYTES = 16
MAX_PAYLOAD_BYTES = 192
CONFIG_PAYLOAD_BYTES = 188
TELEMETRY_PAYLOAD_BYTES = 132
STATUS_PAYLOAD_BYTES = 70
TIME_PAYLOAD_BYTES = 12
COMMAND_PAYLOAD_BYTES = 27
ACK_PAYLOAD_BYTES = 8
LOG_READ_REQUEST_PAYLOAD_BYTES = 8
LOG_PAGE_HEADER_BYTES = 20
LOG_PAGE_MAX_RECORD_BYTES = MAX_PAYLOAD_BYTES - LOG_PAGE_HEADER_BYTES
FLAG_ENCRYPTED = 1 << 0
MIN_INTERVAL_S = 1
MAX_INTERVAL_S = 604800
MIN_THP_WINDOW_S = 1
MAX_THP_WINDOW_S = 3600
MIN_SAMPLE_PERIOD_MS = 1
MAX_SAMPLE_PERIOD_MS = 3600000
MIN_LORAWAN_JOIN_TIMEOUT_S = 1
MAX_LORAWAN_JOIN_TIMEOUT_S = 300
MIN_LORAWAN_ACK_TIMEOUT_S = 1
MAX_LORAWAN_ACK_TIMEOUT_S = 60
MIN_CHARGE_VOLTAGE_MV = 7000
MAX_CHARGE_VOLTAGE_MV = 7400
MIN_CHARGE_CURRENT_MA = 50
MAX_CHARGE_CURRENT_MA = 5000
MIN_INPUT_CURRENT_MA = 100
MAX_INPUT_CURRENT_MA = 3300
MIN_MODULE_WARMUP_MS = 0
MAX_MODULE_WARMUP_MS = 300000
MIN_MODULE_ACTIVE_MS = 1
MAX_MODULE_ACTIVE_MS = 300000
MIN_UART_CHANNEL = 0
MAX_UART_CHANNEL = 3
SUPPORTED_BATTERY_CELLS = 2
BATTERY_CHEMISTRY_LIFEPO4 = 1
STATUS_FUEL_GAUGE_FLAGS = (1 << 8) | (1 << 9) | (1 << 10)
ERROR_FUEL_GAUGE_FLAG = 1 << 11


class MessageType(IntEnum):
    HELLO = 1
    GET_CONFIG = 2
    CONFIG = 3
    STATUS = 4
    TELEMETRY = 5
    SET_TIME = 6
    COMMAND = 7
    ACK = 8
    NACK = 9
    LOG_READ_REQUEST = 10
    LOG_PAGE = 11


class CommandId(IntEnum):
    NOOP = 0
    REQUEST_STATUS = 1
    FORCE_SAMPLE = 2
    SET_MODULE = 3
    SAVE_CONFIG = 4
    FACTORY_DEFAULTS = 5
    SET_TIME = 6


class LogSource(IntEnum):
    INTERNAL_FLASH = 0
    NOR = 1


class ModuleId(IntEnum):
    BMP585 = 0
    WS302 = 1
    SPS30 = 2
    SDP33 = 3
    CO = 4
    NO2 = 5
    SO2 = 6
    EXTRA = 7


@dataclass(frozen=True)
class Frame:
    message_type: MessageType
    device_id: int
    sequence: int
    payload: bytes = b""
    flags: int = 0
    version: int = PROTOCOL_VERSION


@dataclass
class ModuleSchedule:
    enabled: bool = False
    interval_s: int = 300
    warmup_ms: int = 0
    active_ms: int = 1000
    uart_channel: int = 0


def _default_module_schedules() -> list[ModuleSchedule]:
    """Return the same module defaults as firmware node_config_set_defaults()."""

    return [
        ModuleSchedule(True, 60, 0, 10000, 0),
        ModuleSchedule(True, 60, 500, 500, 0),
        ModuleSchedule(True, 300, 3000, 1000, 0),
        ModuleSchedule(True, 60, 100, 500, 0),
        ModuleSchedule(False, 300, 0, 1000, 0),
        ModuleSchedule(True, 300, 500, 1000, 1),
        ModuleSchedule(True, 300, 500, 1000, 2),
        ModuleSchedule(False, 300, 0, 1000, 3),
    ]


@dataclass
class Config:
    format_version: int = 1
    report_interval_s: int = 60
    thp_window_s: int = 10
    thp_sample_period_ms: int = 1000
    ws302_interval_s: int = 60
    lorawan_join_timeout_s: int = 30
    lorawan_ack_timeout_s: int = 15
    probe_on_boot: bool = True
    device_id: bytes = b"\0" * 8
    app_key: bytes = b"\0" * 32
    app_key_valid: bool = False
    battery_cells: int = SUPPORTED_BATTERY_CELLS
    battery_chemistry: int = BATTERY_CHEMISTRY_LIFEPO4
    charge_voltage_mv: int = 7300
    charge_current_ma: int = 500
    input_current_ma: int = 1500
    modules: list[ModuleSchedule] = field(default_factory=_default_module_schedules)


@dataclass
class Value:
    valid: bool
    value: int


@dataclass
class Telemetry:
    sequence: int = 0
    time_valid: bool = False
    epoch_s: int = 0
    status_flags: int = 0
    error_flags: int = 0
    temperature_centi_c: Value = field(default_factory=lambda: Value(False, 0))
    humidity_centi_pct: Value = field(default_factory=lambda: Value(False, 0))
    pressure_pa: Value = field(default_factory=lambda: Value(False, 0))
    wind_direction_centi_deg: Value = field(default_factory=lambda: Value(False, 0))
    wind_speed_mmps: Value = field(default_factory=lambda: Value(False, 0))
    battery_mv: Value = field(default_factory=lambda: Value(False, 0))
    battery_ma: Value = field(default_factory=lambda: Value(False, 0))
    battery_soc_permille: Value = field(default_factory=lambda: Value(False, 0))
    lorawan_rssi_dbm: Value = field(default_factory=lambda: Value(False, 0))
    pm1_0_ug_m3_milli: Value = field(default_factory=lambda: Value(False, 0))
    pm2_5_ug_m3_milli: Value = field(default_factory=lambda: Value(False, 0))
    pm4_0_ug_m3_milli: Value = field(default_factory=lambda: Value(False, 0))
    pm10_ug_m3_milli: Value = field(default_factory=lambda: Value(False, 0))
    sdp33_pressure_pa_milli: Value = field(default_factory=lambda: Value(False, 0))
    sdp33_temperature_centi_c: Value = field(default_factory=lambda: Value(False, 0))
    lorawan_joined: bool = False
    lorawan_uplink_ok: bool = False
    present_modules_mask: int = 0
    gas_ppm: list[Value] = field(
        default_factory=lambda: [Value(False, 0) for _ in range(4)]
    )
    battery_rep_cap_mah: Value = field(default_factory=lambda: Value(False, 0))
    battery_full_cap_rep_mah: Value = field(default_factory=lambda: Value(False, 0))


def _merge_last_valid_value(previous: Value, current: Value) -> Value:
    """Use a new sample when valid, otherwise retain the last valid sample."""

    if current.valid:
        return Value(True, current.value)
    if previous.valid:
        return Value(True, previous.value)
    return Value(False, 0)


def merge_telemetry(
    previous: Telemetry | None,
    current: Telemetry,
) -> Telemetry:
    """Merge a sparse telemetry frame into a last-known-good snapshot.

    The firmware intentionally reports ``valid=false`` for modules that were
    not due in the current low-power cycle. Those fields are not failures and
    must not erase a previously valid SPS30, SDP33, WS302, or gas reading.
    Status/time/sequence metadata always comes from the newest frame.
    Runtime battery values remain unavailable at this public boundary.
    """

    if previous is None:
        return current

    return Telemetry(
        sequence=current.sequence,
        time_valid=current.time_valid,
        epoch_s=current.epoch_s,
        status_flags=current.status_flags,
        error_flags=current.error_flags,
        temperature_centi_c=_merge_last_valid_value(
            previous.temperature_centi_c, current.temperature_centi_c
        ),
        humidity_centi_pct=_merge_last_valid_value(
            previous.humidity_centi_pct, current.humidity_centi_pct
        ),
        pressure_pa=_merge_last_valid_value(
            previous.pressure_pa, current.pressure_pa
        ),
        wind_direction_centi_deg=_merge_last_valid_value(
            previous.wind_direction_centi_deg,
            current.wind_direction_centi_deg,
        ),
        wind_speed_mmps=_merge_last_valid_value(
            previous.wind_speed_mmps, current.wind_speed_mmps
        ),
        battery_mv=Value(False, 0),
        battery_ma=Value(False, 0),
        battery_soc_permille=Value(False, 0),
        lorawan_rssi_dbm=_merge_last_valid_value(
            previous.lorawan_rssi_dbm, current.lorawan_rssi_dbm
        ),
        pm1_0_ug_m3_milli=_merge_last_valid_value(
            previous.pm1_0_ug_m3_milli, current.pm1_0_ug_m3_milli
        ),
        pm2_5_ug_m3_milli=_merge_last_valid_value(
            previous.pm2_5_ug_m3_milli, current.pm2_5_ug_m3_milli
        ),
        pm4_0_ug_m3_milli=_merge_last_valid_value(
            previous.pm4_0_ug_m3_milli, current.pm4_0_ug_m3_milli
        ),
        pm10_ug_m3_milli=_merge_last_valid_value(
            previous.pm10_ug_m3_milli, current.pm10_ug_m3_milli
        ),
        sdp33_pressure_pa_milli=_merge_last_valid_value(
            previous.sdp33_pressure_pa_milli,
            current.sdp33_pressure_pa_milli,
        ),
        sdp33_temperature_centi_c=_merge_last_valid_value(
            previous.sdp33_temperature_centi_c,
            current.sdp33_temperature_centi_c,
        ),
        lorawan_joined=current.lorawan_joined,
        lorawan_uplink_ok=current.lorawan_uplink_ok,
        present_modules_mask=current.present_modules_mask,
        gas_ppm=[
            _merge_last_valid_value(previous.gas_ppm[index], current.gas_ppm[index])
            for index in range(len(current.gas_ppm))
        ],
        battery_rep_cap_mah=Value(False, 0),
        battery_full_cap_rep_mah=Value(False, 0),
    )


@dataclass
class Status:
    firmware_version_major: int = 0
    firmware_version_minor: int = 0
    firmware_version_patch: int = 0
    device_id: int = 0
    present_modules_mask: int = 0
    status_flags: int = 0
    error_flags: int = 0
    config_dirty: bool = False
    lorawan_joined: bool = False
    lorawan_uplink_ok: bool = False
    time_valid: bool = False
    time_sequence: int = 0
    tx_sequence: int = 0
    battery_mv: Value = field(default_factory=lambda: Value(False, 0))
    battery_ma: Value = field(default_factory=lambda: Value(False, 0))
    battery_soc_permille: Value = field(default_factory=lambda: Value(False, 0))
    battery_rep_cap_mah: Value = field(default_factory=lambda: Value(False, 0))
    battery_full_cap_rep_mah: Value = field(default_factory=lambda: Value(False, 0))
    epoch_s: int = 0
    cycle_active: bool = False
    power_domain_mask: int = 0


def battery_remaining_percent(
    remaining: Value, full_capacity: Value
) -> float | None:
    """Return the gauge's RepCap/FullCapRep ratio when both are usable."""

    if not remaining.valid or not full_capacity.valid or full_capacity.value <= 0:
        return None
    ratio = remaining.value * 100.0 / full_capacity.value
    return max(0.0, min(100.0, ratio))


@dataclass
class NodeCommand:
    command: CommandId
    module: ModuleId = ModuleId.BMP585
    enabled: bool = False
    interval_s: int = 0
    warmup_ms: int = 0
    active_ms: int = 0
    start_epoch_s: int = 0
    duration_ms: int = 0


@dataclass(frozen=True)
class LogReadRequest:
    source: LogSource
    cursor: int = 0


@dataclass
class LogPage:
    source: LogSource
    end_of_log: bool
    next_cursor: int
    sequence: int = 0
    timestamp_or_sequence: int = 0
    record_type: int = 0
    payload: bytes = b""


@dataclass(frozen=True)
class Ack:
    """Acknowledgement returned by the firmware for a request frame.

    The frame sequence identifies the response transmission.  The
    ``request_sequence`` in the payload identifies the command being
    acknowledged and is the field used for request/response correlation.
    """

    original_message_type: MessageType
    success: bool
    error_code: int = 0
    reserved: int = 0
    request_sequence: int = 0


class ProtocolError(ValueError):
    """Raised when a frame or payload fails validation."""


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if crc & 1 else crc >> 1
    return crc & 0xFFFF


def _xor_stream(key: bytes, device_id: int, sequence: int, message_type: int, data: bytes) -> bytes:
    if not key:
        raise ProtocolError("an encryption key is required")
    nonce = bytearray(17)
    nonce[:8] = device_id.to_bytes(8, "little")
    nonce[8:12] = sequence.to_bytes(4, "little")
    output = bytearray(data)
    offset = 0
    block_counter = 0
    while offset < len(output):
        nonce[12:16] = block_counter.to_bytes(4, "little")
        nonce[16] = message_type
        stream = hmac.new(key, bytes(nonce), hashlib.sha256).digest()
        for byte in stream:
            if offset >= len(output):
                break
            output[offset] ^= byte
            offset += 1
        block_counter += 1
    return bytes(output)


def _auth_tag(key: bytes, authenticated_data: bytes) -> bytes:
    if not key:
        raise ProtocolError("an encryption key is required")
    return hmac.new(key, authenticated_data, hashlib.sha256).digest()[
        :FRAME_AUTH_BYTES
    ]


def encode_frame(frame: Frame, key: bytes | None = None) -> bytes:
    if frame.version != PROTOCOL_VERSION:
        raise ProtocolError("unsupported protocol version")
    try:
        message_type = MessageType(frame.message_type)
    except (TypeError, ValueError) as exc:
        raise ProtocolError("unknown message type") from exc
    if frame.flags & ~FLAG_ENCRYPTED:
        raise ProtocolError("unsupported frame flags")
    if len(frame.payload) > MAX_PAYLOAD_BYTES:
        raise ProtocolError("payload is too large")
    if frame.flags & FLAG_ENCRYPTED:
        if not key:
            raise ProtocolError("an encryption key is required")
        payload = _xor_stream(key, frame.device_id, frame.sequence, int(frame.message_type), frame.payload)
    else:
        payload = frame.payload
    header = (
        SYNC
        + bytes((frame.version, int(message_type), frame.flags, 0))
        + frame.device_id.to_bytes(8, "little")
        + frame.sequence.to_bytes(4, "little")
        + len(payload).to_bytes(2, "little")
    )
    body = header[2:] + payload
    tag = _auth_tag(key, body) if frame.flags & FLAG_ENCRYPTED else b""
    return header + payload + tag + crc16(body + tag).to_bytes(2, "little")


def decode_frame(encoded: bytes, key: bytes | None = None) -> Frame:
    if len(encoded) < FRAME_HEADER_BYTES + FRAME_CRC_BYTES or encoded[:2] != SYNC:
        raise ProtocolError("invalid frame header")
    version, message_type, flags = encoded[2], encoded[3], encoded[4]
    device_id = int.from_bytes(encoded[6:14], "little")
    sequence = int.from_bytes(encoded[14:18], "little")
    payload_length = int.from_bytes(encoded[18:20], "little")
    auth_length = FRAME_AUTH_BYTES if flags & FLAG_ENCRYPTED else 0
    expected = FRAME_HEADER_BYTES + payload_length + auth_length + FRAME_CRC_BYTES
    if (
        version != PROTOCOL_VERSION
        or encoded[5] != 0
        or flags & ~FLAG_ENCRYPTED
        or payload_length > MAX_PAYLOAD_BYTES
        or len(encoded) != expected
    ):
        raise ProtocolError("invalid frame length or version")
    if crc16(encoded[2:-2]) != int.from_bytes(encoded[-2:], "little"):
        raise ProtocolError("bad frame crc")
    payload = encoded[FRAME_HEADER_BYTES : FRAME_HEADER_BYTES + payload_length]
    if flags & FLAG_ENCRYPTED:
        if not key:
            raise ProtocolError("an encryption key is required")
        received_tag = encoded[
            FRAME_HEADER_BYTES + payload_length : -FRAME_CRC_BYTES
        ]
        expected_tag = _auth_tag(
            key, encoded[2 : FRAME_HEADER_BYTES + payload_length]
        )
        if not hmac.compare_digest(received_tag, expected_tag):
            raise ProtocolError("bad frame authentication tag")
        payload = _xor_stream(key, device_id, sequence, message_type, payload)
    try:
        msg_type = MessageType(message_type)
    except ValueError as exc:
        raise ProtocolError(f"unknown message type {message_type}") from exc
    return Frame(msg_type, device_id, sequence, payload, flags, version)


def _encode_bool(value: object, field_name: str) -> int:
    if type(value) is not bool:
        raise ProtocolError(f"{field_name} must be a boolean")
    return int(value)


def encode_config(config: Config) -> bytes:
    if len(config.device_id) != 8 or len(config.app_key) != 32 or len(config.modules) != 8:
        raise ProtocolError("invalid configuration sizes")
    validate_config(config)
    out = bytearray()
    out += struct.pack(
        "<H6IB",
        config.format_version,
        config.report_interval_s,
        config.thp_window_s,
        config.thp_sample_period_ms,
        config.ws302_interval_s,
        config.lorawan_join_timeout_s,
        config.lorawan_ack_timeout_s,
        _encode_bool(config.probe_on_boot, "probe_on_boot"),
    )
    out += config.device_id
    out += config.app_key
    out += struct.pack(
        "<BBB3H",
        _encode_bool(config.app_key_valid, "app_key_valid"),
        config.battery_cells,
        config.battery_chemistry,
        config.charge_voltage_mv,
        config.charge_current_ma,
        config.input_current_ma,
    )
    for module in config.modules:
        out += struct.pack(
            "<BIIIB",
            _encode_bool(module.enabled, "module enabled"),
            module.interval_s,
            module.warmup_ms,
            module.active_ms,
            module.uart_channel,
        )
    if len(out) != CONFIG_PAYLOAD_BYTES:
        raise ProtocolError(f"unexpected config payload size {len(out)}")
    return bytes(out)


def decode_config(payload: bytes) -> Config:
    if len(payload) != CONFIG_PAYLOAD_BYTES:
        raise ProtocolError("invalid config payload length")
    offset = 0
    values = struct.unpack_from("<H6I", payload, offset)
    offset += struct.calcsize("<H6I")
    probe_on_boot, offset = _decode_bool_at(payload, offset, "probe_on_boot")
    config = Config(
        format_version=values[0],
        report_interval_s=values[1],
        thp_window_s=values[2],
        thp_sample_period_ms=values[3],
        ws302_interval_s=values[4],
        lorawan_join_timeout_s=values[5],
        lorawan_ack_timeout_s=values[6],
        probe_on_boot=probe_on_boot,
        device_id=payload[offset : offset + 8],
    )
    offset += 8
    config.app_key = payload[offset : offset + 32]
    offset += 32
    config.app_key_valid, offset = _decode_bool_at(payload, offset, "app_key_valid")
    config.battery_cells, config.battery_chemistry = struct.unpack_from(
        "<BB", payload, offset
    )
    offset += struct.calcsize("<BB")
    (
        config.charge_voltage_mv,
        config.charge_current_ma,
        config.input_current_ma,
    ) = struct.unpack_from("<3H", payload, offset)
    offset += struct.calcsize("<3H")
    config.modules = []
    for _ in range(8):
        enabled, offset = _decode_bool_at(payload, offset, "module enabled")
        interval_s, warmup_ms, active_ms, uart_channel = struct.unpack_from(
            "<IIIB", payload, offset
        )
        offset += struct.calcsize("<IIIB")
        config.modules.append(ModuleSchedule(enabled, interval_s, warmup_ms, active_ms, uart_channel))
    if offset != CONFIG_PAYLOAD_BYTES:
        raise ProtocolError("config payload parser did not consume the full payload")
    validate_config(config)
    return config


def validate_config(config: Config) -> None:
    """Validate the same semantic limits enforced by node_config_validate()."""

    if config.format_version != CONFIG_FORMAT_VERSION:
        raise ProtocolError("unsupported configuration format version")
    if type(config.probe_on_boot) is not bool:
        raise ProtocolError("probe_on_boot must be a boolean")
    if type(config.app_key_valid) is not bool:
        raise ProtocolError("app_key_valid must be a boolean")
    if not MIN_INTERVAL_S <= config.report_interval_s <= MAX_INTERVAL_S:
        raise ProtocolError("report interval is out of range")
    if not MIN_THP_WINDOW_S <= config.thp_window_s <= MAX_THP_WINDOW_S:
        raise ProtocolError("THP window is out of range")
    if not MIN_SAMPLE_PERIOD_MS <= config.thp_sample_period_ms <= MAX_SAMPLE_PERIOD_MS:
        raise ProtocolError("THP sample period is out of range")
    if not MIN_INTERVAL_S <= config.ws302_interval_s <= MAX_INTERVAL_S:
        raise ProtocolError("WS302 interval is out of range")
    if not MIN_LORAWAN_JOIN_TIMEOUT_S <= config.lorawan_join_timeout_s <= MAX_LORAWAN_JOIN_TIMEOUT_S:
        raise ProtocolError("LoRaWAN join timeout is out of range")
    if not MIN_LORAWAN_ACK_TIMEOUT_S <= config.lorawan_ack_timeout_s <= MAX_LORAWAN_ACK_TIMEOUT_S:
        raise ProtocolError("LoRaWAN ACK timeout is out of range")
    if (
        config.battery_cells != SUPPORTED_BATTERY_CELLS
        or config.battery_chemistry != BATTERY_CHEMISTRY_LIFEPO4
    ):
        raise ProtocolError("only 2S LiFePO4 batteries are supported")
    if not MIN_CHARGE_VOLTAGE_MV <= config.charge_voltage_mv <= MAX_CHARGE_VOLTAGE_MV:
        raise ProtocolError("charge voltage must be between 7000 and 7400 mV")
    if not MIN_CHARGE_CURRENT_MA <= config.charge_current_ma <= MAX_CHARGE_CURRENT_MA:
        raise ProtocolError("charge current is out of range")
    if not MIN_INPUT_CURRENT_MA <= config.input_current_ma <= MAX_INPUT_CURRENT_MA:
        raise ProtocolError("input current is out of range")
    if len(config.device_id) != 8 or len(config.app_key) != 32:
        raise ProtocolError("invalid device ID or application key size")
    if len(config.modules) != 8:
        raise ProtocolError("invalid module schedule count")
    if config.modules[int(ModuleId.WS302)].interval_s != config.ws302_interval_s:
        raise ProtocolError("WS302 interval fields must match")
    for module in config.modules:
        if type(module.enabled) is not bool:
            raise ProtocolError("module enabled must be a boolean")
        if not MIN_INTERVAL_S <= module.interval_s <= MAX_INTERVAL_S:
            raise ProtocolError("module interval is out of range")
        if not MIN_MODULE_WARMUP_MS <= module.warmup_ms <= MAX_MODULE_WARMUP_MS:
            raise ProtocolError("module warmup is out of range")
        if not MIN_MODULE_ACTIVE_MS <= module.active_ms <= MAX_MODULE_ACTIVE_MS:
            raise ProtocolError("module active time is out of range")
        if not MIN_UART_CHANNEL <= module.uart_channel <= MAX_UART_CHANNEL:
            raise ProtocolError("UART channel is out of range")


def _encode_value(value: Value) -> bytes:
    return struct.pack("<Bi", _encode_bool(value.valid, "value.valid"), value.value)


def _encode_unavailable_value() -> bytes:
    return _encode_value(Value(False, 0))


def _decode_bool_at(payload: bytes, offset: int, field_name: str) -> tuple[bool, int]:
    if offset < 0 or offset >= len(payload):
        raise ProtocolError(f"truncated {field_name}")
    value = payload[offset]
    if value not in (0, 1):
        raise ProtocolError(f"invalid {field_name} boolean")
    return bool(value), offset + 1


def _decode_value(payload: bytes, offset: int) -> tuple[Value, int]:
    valid, offset = _decode_bool_at(payload, offset, "value.valid")
    if offset + 4 > len(payload):
        raise ProtocolError("truncated value")
    value = struct.unpack_from("<i", payload, offset)[0]
    return Value(valid, value), offset + 4


def encode_telemetry(telemetry: Telemetry) -> bytes:
    out = bytearray(
        struct.pack(
            "<IBQII",
            telemetry.sequence,
            _encode_bool(telemetry.time_valid, "telemetry time_valid"),
            telemetry.epoch_s,
            telemetry.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
            telemetry.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        )
    )
    values: Iterable[Value] = (
        telemetry.temperature_centi_c,
        telemetry.humidity_centi_pct,
        telemetry.pressure_pa,
        telemetry.wind_direction_centi_deg,
        telemetry.wind_speed_mmps,
        Value(False, 0),
        Value(False, 0),
        Value(False, 0),
        telemetry.lorawan_rssi_dbm,
        telemetry.pm1_0_ug_m3_milli,
        telemetry.pm2_5_ug_m3_milli,
        telemetry.pm4_0_ug_m3_milli,
        telemetry.pm10_ug_m3_milli,
        telemetry.sdp33_pressure_pa_milli,
        telemetry.sdp33_temperature_centi_c,
    )
    for value in values:
        out += _encode_value(value)
    out += struct.pack(
        "<BBI",
        _encode_bool(telemetry.lorawan_joined, "telemetry lorawan_joined"),
        _encode_bool(telemetry.lorawan_uplink_ok, "telemetry lorawan_uplink_ok"),
        telemetry.present_modules_mask,
    )
    for value in telemetry.gas_ppm:
        out += _encode_value(value)
    out += _encode_unavailable_value()
    out += _encode_unavailable_value()
    if len(out) != TELEMETRY_PAYLOAD_BYTES:
        raise ProtocolError(f"unexpected telemetry payload size {len(out)}")
    return bytes(out)


def decode_telemetry(payload: bytes) -> Telemetry:
    if len(payload) != TELEMETRY_PAYLOAD_BYTES:
        raise ProtocolError("invalid telemetry payload length")
    sequence = struct.unpack_from("<I", payload, 0)[0]
    time_valid, offset = _decode_bool_at(payload, 4, "telemetry time_valid")
    epoch_s, status_flags, error_flags = struct.unpack_from("<QII", payload, offset)
    offset += struct.calcsize("<QII")
    values = []
    for _ in range(15):
        value, offset = _decode_value(payload, offset)
        values.append(value)
    joined, offset = _decode_bool_at(payload, offset, "telemetry lorawan_joined")
    uplink_ok, offset = _decode_bool_at(payload, offset, "telemetry lorawan_uplink_ok")
    present_mask = struct.unpack_from("<I", payload, offset)[0]
    offset += struct.calcsize("<I")
    gas_values = []
    for _ in range(4):
        value, offset = _decode_value(payload, offset)
        gas_values.append(value)
    battery_rep_cap_mah, offset = _decode_value(payload, offset)
    battery_full_cap_rep_mah, offset = _decode_value(payload, offset)
    if offset != TELEMETRY_PAYLOAD_BYTES:
        raise ProtocolError("telemetry payload parser did not consume the full payload")
    return Telemetry(
        sequence=sequence,
        time_valid=time_valid,
        epoch_s=epoch_s,
        status_flags=status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        error_flags=error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        temperature_centi_c=values[0],
        humidity_centi_pct=values[1],
        pressure_pa=values[2],
        wind_direction_centi_deg=values[3],
        wind_speed_mmps=values[4],
        battery_mv=Value(False, 0),
        battery_ma=Value(False, 0),
        battery_soc_permille=Value(False, 0),
        lorawan_rssi_dbm=values[8],
        pm1_0_ug_m3_milli=values[9],
        pm2_5_ug_m3_milli=values[10],
        pm4_0_ug_m3_milli=values[11],
        pm10_ug_m3_milli=values[12],
        sdp33_pressure_pa_milli=values[13],
        sdp33_temperature_centi_c=values[14],
        lorawan_joined=joined,
        lorawan_uplink_ok=uplink_ok,
        present_modules_mask=present_mask,
        gas_ppm=gas_values,
        battery_rep_cap_mah=Value(False, 0),
        battery_full_cap_rep_mah=Value(False, 0),
    )


def encode_status(status: Status) -> bytes:
    out = bytearray(
        bytes(
            (
                status.firmware_version_major,
                status.firmware_version_minor,
                status.firmware_version_patch,
            )
        )
    )
    out += status.device_id.to_bytes(8, "little")
    out += struct.pack(
        "<III",
        status.present_modules_mask,
        status.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        status.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
    )
    out += bytes(
        (
            _encode_bool(status.config_dirty, "status config_dirty"),
            _encode_bool(status.lorawan_joined, "status lorawan_joined"),
            _encode_bool(status.lorawan_uplink_ok, "status lorawan_uplink_ok"),
            _encode_bool(status.time_valid, "status time_valid"),
        )
    )
    out += struct.pack("<II", status.time_sequence, status.tx_sequence)
    out += _encode_unavailable_value()
    out += _encode_unavailable_value()
    out += _encode_unavailable_value()
    out += struct.pack("<Q", status.epoch_s)
    out += bytes(
        (
            _encode_bool(status.cycle_active, "status cycle_active"),
            status.power_domain_mask,
        )
    )
    out += _encode_unavailable_value()
    out += _encode_unavailable_value()
    if len(out) != STATUS_PAYLOAD_BYTES:
        raise ProtocolError(f"unexpected status payload size {len(out)}")
    return bytes(out)


def decode_status(payload: bytes) -> Status:
    if len(payload) != STATUS_PAYLOAD_BYTES:
        raise ProtocolError("invalid status payload length")
    offset = 0
    version_major, version_minor, version_patch = payload[:3]
    offset = 3
    device_id = int.from_bytes(payload[offset : offset + 8], "little")
    offset += 8
    present_mask, status_flags, error_flags = struct.unpack_from(
        "<III", payload, offset
    )
    offset += struct.calcsize("<III")
    config_dirty, offset = _decode_bool_at(payload, offset, "status config_dirty")
    joined, offset = _decode_bool_at(payload, offset, "status lorawan_joined")
    uplink_ok, offset = _decode_bool_at(payload, offset, "status lorawan_uplink_ok")
    time_valid, offset = _decode_bool_at(payload, offset, "status time_valid")
    time_sequence, tx_sequence = struct.unpack_from("<II", payload, offset)
    offset += struct.calcsize("<II")
    battery_mv, offset = _decode_value(payload, offset)
    battery_ma, offset = _decode_value(payload, offset)
    battery_soc_permille, offset = _decode_value(payload, offset)
    epoch_s = struct.unpack_from("<Q", payload, offset)[0]
    offset += struct.calcsize("<Q")
    cycle_active, offset = _decode_bool_at(payload, offset, "status cycle_active")
    if offset >= len(payload):
        raise ProtocolError("truncated status power domain mask")
    power_domain_mask = payload[offset]
    offset += 1
    battery_rep_cap_mah, offset = _decode_value(payload, offset)
    battery_full_cap_rep_mah, offset = _decode_value(payload, offset)
    if offset != STATUS_PAYLOAD_BYTES:
        raise ProtocolError("status payload parser did not consume the full payload")
    return Status(
        firmware_version_major=version_major,
        firmware_version_minor=version_minor,
        firmware_version_patch=version_patch,
        device_id=device_id,
        present_modules_mask=present_mask,
        status_flags=status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        error_flags=error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        config_dirty=config_dirty,
        lorawan_joined=joined,
        lorawan_uplink_ok=uplink_ok,
        time_valid=time_valid,
        time_sequence=time_sequence,
        tx_sequence=tx_sequence,
        battery_mv=Value(False, 0),
        battery_ma=Value(False, 0),
        battery_soc_permille=Value(False, 0),
        battery_rep_cap_mah=Value(False, 0),
        battery_full_cap_rep_mah=Value(False, 0),
        epoch_s=epoch_s,
        cycle_active=cycle_active,
        power_domain_mask=power_domain_mask,
    )


def encode_time(epoch_s: int, sequence: int = 0) -> bytes:
    return struct.pack("<QI", epoch_s, sequence)


def decode_time(payload: bytes) -> tuple[int, int]:
    if len(payload) != TIME_PAYLOAD_BYTES:
        raise ProtocolError("invalid time payload length")
    return struct.unpack("<QI", payload)


def decode_ack(payload: bytes) -> Ack:
    """Decode the v2 eight-byte ACK/NACK payload used by the firmware."""

    if len(payload) != ACK_PAYLOAD_BYTES:
        raise ProtocolError("invalid acknowledgement payload length")
    if payload[1] > 1:
        raise ProtocolError("invalid acknowledgement success flag")
    if payload[3] != 0:
        raise ProtocolError("invalid acknowledgement reserved byte")
    try:
        original_message_type = MessageType(payload[0])
    except ValueError as exc:
        raise ProtocolError(
            f"unknown acknowledgement message type {payload[0]}"
        ) from exc
    success = payload[1] == 0
    error_code = payload[2]
    if (success and error_code != 0) or (not success and error_code == 0):
        raise ProtocolError("invalid acknowledgement success/error combination")
    return Ack(
        original_message_type=original_message_type,
        success=bool(success),
        error_code=error_code,
        reserved=payload[3],
        request_sequence=int.from_bytes(payload[4:8], "little"),
    )


def encode_ack(ack: Ack) -> bytes:
    """Encode the v2 ACK/NACK payload shared with the firmware."""

    try:
        original_message_type = MessageType(ack.original_message_type)
    except (TypeError, ValueError) as exc:
        raise ProtocolError("invalid acknowledgement message type") from exc
    if type(ack.success) is not bool:
        raise ProtocolError("acknowledgement success must be a boolean")
    if ack.reserved != 0:
        raise ProtocolError("acknowledgement reserved byte must be zero")
    if ack.success and ack.error_code != 0:
        raise ProtocolError("successful acknowledgement cannot carry an error")
    if not ack.success and ack.error_code == 0:
        raise ProtocolError("failed acknowledgement must carry an error")
    return struct.pack(
        "<BBBBI",
        int(original_message_type),
        _encode_bool(not ack.success, "acknowledgement failure flag"),
        ack.error_code,
        ack.reserved,
        ack.request_sequence,
    )


def encode_log_read_request(request: LogReadRequest) -> bytes:
    try:
        source = LogSource(request.source)
    except (TypeError, ValueError) as exc:
        raise ProtocolError("invalid log source") from exc
    if type(request.cursor) is not int or not 0 <= request.cursor <= 0xFFFFFFFF:
        raise ProtocolError("log cursor is out of range")
    return struct.pack("<BBHI", int(source), 0, 0, request.cursor)


def decode_log_read_request(payload: bytes) -> LogReadRequest:
    if len(payload) != LOG_READ_REQUEST_PAYLOAD_BYTES:
        raise ProtocolError("invalid log read request payload length")
    source, reserved_byte, reserved_word, cursor = struct.unpack("<BBHI", payload)
    if reserved_byte != 0 or reserved_word != 0:
        raise ProtocolError("invalid log read request reserved bytes")
    try:
        source_id = LogSource(source)
    except ValueError as exc:
        raise ProtocolError(f"unknown log source {source}") from exc
    return LogReadRequest(source_id, cursor)


def encode_log_page(page: LogPage) -> bytes:
    try:
        source = LogSource(page.source)
    except (TypeError, ValueError) as exc:
        raise ProtocolError("invalid log source") from exc
    if type(page.end_of_log) is not bool:
        raise ProtocolError("log page end_of_log must be a boolean")
    for field_name, value, maximum in (
        ("next_cursor", page.next_cursor, 0xFFFFFFFF),
        ("sequence", page.sequence, 0xFFFFFFFF),
        ("timestamp_or_sequence", page.timestamp_or_sequence, 0xFFFFFFFF),
        ("record_type", page.record_type, 0xFFFF),
    ):
        if type(value) is not int or not 0 <= value <= maximum:
            raise ProtocolError(f"log page {field_name} is out of range")
    if not isinstance(page.payload, bytes):
        raise ProtocolError("log page payload must be bytes")
    if len(page.payload) > LOG_PAGE_MAX_RECORD_BYTES:
        raise ProtocolError("log page record is too large")
    if page.end_of_log and page.payload:
        raise ProtocolError("end-of-log page cannot carry a record")
    if not page.end_of_log and not page.payload:
        raise ProtocolError("log page record cannot be empty")
    return struct.pack(
        "<BBHIIIHH",
        int(source),
        int(page.end_of_log),
        0,
        page.next_cursor,
        page.sequence,
        page.timestamp_or_sequence,
        page.record_type,
        len(page.payload),
    ) + page.payload


def decode_log_page(payload: bytes) -> LogPage:
    if not LOG_PAGE_HEADER_BYTES <= len(payload) <= MAX_PAYLOAD_BYTES:
        raise ProtocolError("invalid log page payload length")
    source, end_of_log, reserved, next_cursor, sequence, timestamp, record_type, record_length = struct.unpack_from(
        "<BBHIIIHH", payload
    )
    if reserved != 0 or end_of_log not in (0, 1):
        raise ProtocolError("invalid log page header")
    if record_length != len(payload) - LOG_PAGE_HEADER_BYTES:
        raise ProtocolError("log page record length does not match payload")
    try:
        source_id = LogSource(source)
    except ValueError as exc:
        raise ProtocolError(f"unknown log source {source}") from exc
    record = payload[LOG_PAGE_HEADER_BYTES:]
    if (end_of_log and record) or (not end_of_log and not record):
        raise ProtocolError("invalid log page end marker")
    return LogPage(
        source=source_id,
        end_of_log=bool(end_of_log),
        next_cursor=next_cursor,
        sequence=sequence,
        timestamp_or_sequence=timestamp,
        record_type=record_type,
        payload=record,
    )


def _command_is_valid(command: NodeCommand) -> bool:
    try:
        command_id = CommandId(command.command)
        module = int(command.module)
    except (TypeError, ValueError):
        return False
    if type(command.enabled) is not bool:
        return False
    if not all(
        (
            type(command.interval_s) is int and 0 <= command.interval_s <= 0xFFFFFFFF,
            type(command.warmup_ms) is int and 0 <= command.warmup_ms <= 0xFFFFFFFF,
            type(command.active_ms) is int and 0 <= command.active_ms <= 0xFFFFFFFF,
            type(command.start_epoch_s) is int
            and 0 <= command.start_epoch_s <= 0xFFFFFFFFFFFFFFFF,
            type(command.duration_ms) is int
            and 0 <= command.duration_ms <= 0xFFFFFFFF,
        )
    ):
        return False

    if command_id in {
        CommandId.NOOP,
        CommandId.REQUEST_STATUS,
        CommandId.SAVE_CONFIG,
        CommandId.FACTORY_DEFAULTS,
        CommandId.FORCE_SAMPLE,
    }:
        return (
            not command.enabled
            and command.interval_s == 0
            and command.warmup_ms == 0
            and command.active_ms == 0
            and command.start_epoch_s == 0
            and command.duration_ms == 0
        )
    if command_id == CommandId.SET_MODULE:
        return (
            0 <= module < 8
            and MIN_INTERVAL_S <= command.interval_s <= MAX_INTERVAL_S
            and MIN_MODULE_WARMUP_MS <= command.warmup_ms <= MAX_MODULE_WARMUP_MS
            and MIN_MODULE_ACTIVE_MS <= command.active_ms <= MAX_MODULE_ACTIVE_MS
            and command.start_epoch_s == 0
            and command.duration_ms == 0
        )
    if command_id == CommandId.SET_TIME:
        return (
            not command.enabled
            and command.interval_s == 0
            and command.warmup_ms == 0
            and command.active_ms == 0
            and command.start_epoch_s != 0
            and command.duration_ms == 0
        )
    return False


def encode_command(command: NodeCommand) -> bytes:
    try:
        module = int(command.module)
    except (TypeError, ValueError) as exc:
        raise ProtocolError("invalid command module") from exc
    if not 0 <= module <= 0xFF or not _command_is_valid(command):
        raise ProtocolError("invalid command parameters")
    try:
        return struct.pack(
            "<BBBIIIQI",
            int(CommandId(command.command)),
            module,
            command.enabled,
            command.interval_s,
            command.warmup_ms,
            command.active_ms,
            command.start_epoch_s,
            command.duration_ms,
        )
    except (TypeError, ValueError, struct.error) as exc:
        raise ProtocolError("invalid command parameters") from exc


def decode_command(payload: bytes) -> NodeCommand:
    if len(payload) != COMMAND_PAYLOAD_BYTES:
        raise ProtocolError("invalid command payload length")
    values = struct.unpack("<BBBIIIQI", payload)
    try:
        command_id = CommandId(values[0])
    except (TypeError, ValueError) as exc:
        raise ProtocolError(f"unknown command {values[0]}") from exc
    if values[2] not in (0, 1):
        raise ProtocolError("invalid command enabled flag")
    module: ModuleId | int
    if command_id == CommandId.SET_MODULE:
        try:
            module = ModuleId(values[1])
        except ValueError as exc:
            raise ProtocolError(f"unknown command module {values[1]}") from exc
    else:
        # The firmware deliberately ignores this fixed-layout byte for commands
        # that do not target a module, so preserve reserved wire values.
        module = values[1]
    command = NodeCommand(
        command=command_id,
        module=module,
        enabled=values[2] == 1,
        interval_s=values[3],
        warmup_ms=values[4],
        active_ms=values[5],
        start_epoch_s=values[6],
        duration_ms=values[7],
    )
    if not _command_is_valid(command):
        raise ProtocolError("invalid command parameters")
    return command
