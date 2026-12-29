"""Command-line interface for configuring and monitoring the node."""

from __future__ import annotations

import argparse
from copy import deepcopy
import json
import sys
import time
from datetime import datetime, timezone

from . import HOST_CONSOLE_VERSION
from .log import SessionLogWriter, TelemetryLogWriter, config_to_log_dict
from .lorawan_client import ChirpStackMqttTransport, NodeLoRaWANClient
from .protocol import (
    MAX_CHARGE_CURRENT_MA,
    MAX_CHARGE_VOLTAGE_MV,
    MAX_INPUT_CURRENT_MA,
    MAX_INTERVAL_S,
    MAX_LORAWAN_ACK_TIMEOUT_S,
    MAX_LORAWAN_JOIN_TIMEOUT_S,
    MAX_MODULE_ACTIVE_MS,
    MAX_MODULE_WARMUP_MS,
    MAX_UART_CHANNEL,
    MAX_SAMPLE_PERIOD_MS,
    MAX_THP_WINDOW_S,
    MIN_CHARGE_CURRENT_MA,
    MIN_CHARGE_VOLTAGE_MV,
    MIN_INPUT_CURRENT_MA,
    MIN_INTERVAL_S,
    MIN_LORAWAN_ACK_TIMEOUT_S,
    MIN_LORAWAN_JOIN_TIMEOUT_S,
    MIN_MODULE_ACTIVE_MS,
    MIN_MODULE_WARMUP_MS,
    MIN_UART_CHANNEL,
    MIN_SAMPLE_PERIOD_MS,
    MIN_THP_WINDOW_S,
    Config,
    LogPage,
    LogSource,
    ModuleId,
    Status,
    STATUS_FUEL_GAUGE_FLAGS,
    Telemetry,
    ERROR_FUEL_GAUGE_FLAG,
    validate_config,
)
from .serial_client import NodeSerialClient, NodeState, SampleResult, list_ports


MODULE_NAMES = {int(module): module.name.lower() for module in ModuleId}
POWER_DOMAIN_NAMES = {
    0: "sensor_1",
    1: "sensor_2",
    2: "sensor_3",
}
STATUS_FLAG_NAMES = {
    0: "pmic_present",
    1: "nor_present",
    2: "config_from_nor",
    3: "time_synced",
    4: "internal_log_ready",
    5: "nor_log_ready",
    6: "bmp585_ready",
    7: "sht40_ready",
}
ERROR_FLAG_NAMES = {
    0: "thp_read",
    1: "ws302_read",
    2: "lorawan_join",
    3: "lorawan_uplink",
    4: "internal_log_full",
    5: "nor_log",
    6: "pmic_config",
    7: "sensor_read",
    8: "gas_read",
    9: "power_control",
    10: "debug_io",
}


def _mask_names(mask: int, names: dict[int, str]) -> list[str]:
    return [name for bit, name in names.items() if mask & (1 << bit)]


def _key(value: str | None) -> bytes | None:
    if not value:
        return None
    try:
        raw = bytes.fromhex(value.removeprefix("0x"))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("key must be hexadecimal") from exc
    if len(raw) != 32:
        raise argparse.ArgumentTypeError("key must contain 32 bytes in hex")
    return raw


def _device_id(value: str) -> bytes:
    try:
        raw = bytes.fromhex(value.removeprefix("0x"))
    except ValueError as exc:
        raise argparse.ArgumentTypeError("device ID must be hexadecimal") from exc
    if len(raw) != 8:
        raise argparse.ArgumentTypeError("device ID must contain 8 bytes in hex")
    return raw


def _node_id(value: str) -> int:
    text = value.removeprefix("0x")
    if not text or len(text) > 16:
        raise argparse.ArgumentTypeError(
            "node ID must contain at most 8 bytes in hex"
        )
    try:
        return int(text, 16)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("node ID must be hexadecimal") from exc


def _epoch(value: str) -> int:
    """Parse an epoch value or the convenient ``now`` token."""

    if value.strip().casefold() == "now":
        return int(time.time())
    try:
        epoch_s = int(value, 10)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(
            "time must be an integer UTC epoch or 'now'"
        ) from exc
    if epoch_s <= 0:
        raise argparse.ArgumentTypeError("time must be positive")
    return epoch_s


def _bounded_int(name: str, minimum: int, maximum: int):
    def parse(value: str) -> int:
        try:
            parsed = int(value, 10)
        except ValueError as exc:
            raise argparse.ArgumentTypeError(
                f"{name} must be an integer"
            ) from exc
        if not minimum <= parsed <= maximum:
            raise argparse.ArgumentTypeError(
                f"{name} must be between {minimum} and {maximum}"
            )
        return parsed

    return parse


def _config_json(config: Config) -> dict:
    # Keep the public JSON shape useful without ever printing the node key.
    result = config_to_log_dict(config)
    result["app_key"] = "<redacted>" if config.app_key_valid else None
    return result


def _print_telemetry(
    telemetry: Telemetry,
    *,
    received_at: datetime | None = None,
) -> None:
    print(
        json.dumps(
            _telemetry_json(telemetry, received_at=received_at),
            ensure_ascii=False,
        )
    )


def _telemetry_json(
    telemetry: Telemetry,
    *,
    received_at: datetime | None = None,
    now: datetime | None = None,
) -> dict:
    def value(name: str, scale: float = 1.0) -> float | None:
        item = getattr(telemetry, name)
        return item.value / scale if item.valid else None

    def gas_value(index: int) -> float | None:
        item = telemetry.gas_ppm[index]
        return item.value / 1000 if item.valid else None

    result = {
        # ``sequence``/``time_valid``/``epoch_s`` are the canonical names
        # shared with CSV/session logs. Keep ``seq``/``time`` for scripts
        # written against older console output.
        "sequence": telemetry.sequence,
        "seq": telemetry.sequence,
        "time_valid": telemetry.time_valid,
        "epoch_s": telemetry.epoch_s if telemetry.time_valid else None,
        "time": (
            datetime.fromtimestamp(telemetry.epoch_s, timezone.utc).isoformat()
            if telemetry.time_valid
            else None
        ),
        "temperature_c": value("temperature_centi_c", 100),
        "humidity_pct": value("humidity_centi_pct", 100),
        "pressure_pa": value("pressure_pa"),
        "wind_direction_deg": value("wind_direction_centi_deg", 100),
        "wind_speed_mps": value("wind_speed_mmps", 1000),
        "lorawan_rssi_dbm": value("lorawan_rssi_dbm"),
        "lorawan_joined": telemetry.lorawan_joined,
        "lorawan_uplink_ok": telemetry.lorawan_uplink_ok,
        "present_modules_mask": telemetry.present_modules_mask,
        "present_modules": _mask_names(telemetry.present_modules_mask, MODULE_NAMES),
        "pm1_0_ug_m3": value("pm1_0_ug_m3_milli", 1000),
        "pm2_5_ug_m3": value("pm2_5_ug_m3_milli", 1000),
        "pm4_0_ug_m3": value("pm4_0_ug_m3_milli", 1000),
        "pm10_ug_m3": value("pm10_ug_m3_milli", 1000),
        "sdp33_pressure_pa": value("sdp33_pressure_pa_milli", 1000),
        "sdp33_temperature_c": value("sdp33_temperature_centi_c", 100),
        "gas_co_ppm": gas_value(0),
        "gas_no2_ppm": gas_value(1),
        "gas_so2_ppm": gas_value(2),
        "gas_extra_ppm": gas_value(3),
        "status_flags": telemetry.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        "status_flag_names": _mask_names(
            telemetry.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
            STATUS_FLAG_NAMES,
        ),
        "error_flags": telemetry.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        "error_flag_names": _mask_names(
            telemetry.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
            ERROR_FLAG_NAMES,
        ),
    }
    if received_at is not None:
        if received_at.tzinfo is None:
            received_at = received_at.replace(tzinfo=timezone.utc)
        received_at = received_at.astimezone(timezone.utc)
        reference = now or datetime.now(timezone.utc)
        if reference.tzinfo is None:
            reference = reference.replace(tzinfo=timezone.utc)
        age_s = max(
            0.0,
            (reference.astimezone(timezone.utc) - received_at).total_seconds(),
        )
        result["received_at_utc"] = received_at.isoformat().replace(
            "+00:00", "Z"
        )
        result["upload_age_s"] = round(age_s, 3)
    else:
        result["received_at_utc"] = None
        result["upload_age_s"] = None
    return result


def _status_json(status: Status) -> dict:
    def value(item):
        return item.value if item.valid else None

    return {
        "firmware": (
            status.firmware_version_major,
            status.firmware_version_minor,
            status.firmware_version_patch,
        ),
        "device_id": f"{status.device_id:016x}",
        "present_modules_mask": status.present_modules_mask,
        "present_modules": _mask_names(status.present_modules_mask, MODULE_NAMES),
        "status_flags": status.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        "status_flag_names": _mask_names(
            status.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
            STATUS_FLAG_NAMES,
        ),
        "error_flags": status.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        "error_flag_names": _mask_names(
            status.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
            ERROR_FLAG_NAMES,
        ),
        "config_dirty": status.config_dirty,
        "lorawan_joined": status.lorawan_joined,
        "lorawan_uplink_ok": status.lorawan_uplink_ok,
        "time_valid": status.time_valid,
        "time_sequence": status.time_sequence,
        "tx_sequence": status.tx_sequence,
        "epoch_s": status.epoch_s if status.time_valid else None,
        "cycle_active": status.cycle_active,
        "power_domain_mask": status.power_domain_mask,
        "power_domains": _mask_names(status.power_domain_mask, POWER_DOMAIN_NAMES),
    }


def _snapshot_json(config: Config, status: Status) -> dict:
    return {"config": _config_json(config), "status": _status_json(status)}


def _sample_json(result: SampleResult) -> dict:
    """Render one complete sample transaction for CLI and log inspection."""

    return {
        "ack": {
            "message_type": result.ack.message_type.name,
            "sequence": result.ack.sequence,
        },
        "baseline_sequence": result.baseline_sequence,
        "telemetry": _telemetry_json(result.telemetry),
        "status": _status_json(result.status),
    }


def _log_page_json(page: LogPage) -> dict:
    return {
        "source": page.source.name.lower().replace("_", "-"),
        "end_of_log": page.end_of_log,
        "next_cursor": page.next_cursor,
        "sequence": page.sequence,
        "timestamp_or_sequence": page.timestamp_or_sequence,
        "record_type": page.record_type,
        "length": len(page.payload),
        "payload_hex": page.payload.hex(),
    }


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="sensor-node-console")
    parser.add_argument(
        "--version",
        action="version",
        version=f"%(prog)s {HOST_CONSOLE_VERSION}",
    )
    parser.add_argument("--port", help="serial port, for example COM7 or /dev/ttyUSB0")
    parser.add_argument("--baudrate", type=int, default=115200)
    parser.add_argument("--key-hex", type=_key, help="32-byte protocol key in hex")
    parser.add_argument(
        "--transport",
        choices=("serial", "lorawan"),
        default="serial",
        help="control transport (default: serial)",
    )
    parser.add_argument("--chirpstack-host", help="ChirpStack MQTT host")
    parser.add_argument(
        "--mqtt-port",
        type=_bounded_int("MQTT port", 1, 65535),
        default=1883,
    )
    parser.add_argument("--application-id", help="ChirpStack application ID")
    parser.add_argument("--dev-eui", help="LoRaWAN device EUI")
    parser.add_argument(
        "--node-id-hex",
        type=_node_id,
        default=0,
        help=(
            "optional node-protocol device ID; zero auto-discovers it from "
            "the authenticated CONFIG response"
        ),
    )
    parser.add_argument(
        "--response-timeout",
        type=float,
        default=120.0,
        help="LoRaWAN response timeout in seconds (default: 120)",
    )
    parser.add_argument(
        "--session-log",
        help=(
            "append a redacted JSONL log of CONFIG/STATUS, commands, telemetry, "
            "and errors"
        ),
    )
    sub = parser.add_subparsers(dest="command", required=True)

    sub.add_parser("ports", help="list serial ports")
    sub.add_parser("get-config", help="read and print the current configuration")
    sub.add_parser("status", help="read device status")
    sub.add_parser(
        "snapshot",
        help="read configuration and status in one connection handshake",
    )
    sub.add_parser(
        "gui",
        help="open the Tkinter configuration and monitoring GUI",
    )
    sub.add_parser("save-config", help="write the current configuration to NOR Flash")
    sub.add_parser("force-sample", help="request an immediate sample cycle")
    sample_parser = sub.add_parser(
        "sample",
        help=(
            "run one sample and wait for TELEMETRY plus final power-domain "
            "shutdown"
        ),
    )
    sample_parser.add_argument(
        "--telemetry-timeout",
        type=float,
        default=65.0,
        help="maximum seconds to wait for the new TELEMETRY frame",
    )
    sample_parser.add_argument(
        "--settle-timeout",
        type=float,
        default=10.0,
        help="maximum seconds to wait for idle status and all rails off",
    )
    sample_parser.add_argument(
        "--log",
        metavar="CSV",
        help="also append the returned telemetry to a CSV file",
    )
    logs_parser = sub.add_parser(
        "read-logs",
        help="read persisted internal Flash or NOR log records as JSON",
    )
    logs_parser.add_argument(
        "--source",
        choices=("internal-flash", "nor"),
        default="internal-flash",
    )
    logs_parser.add_argument(
        "--start-cursor",
        type=int,
        default=0,
        help="first log cursor to request (default: 0)",
    )
    logs_parser.add_argument(
        "--max-records",
        type=int,
        default=None,
        help="maximum records to read (default: read until end-of-log)",
    )
    monitor_parser = sub.add_parser("monitor", help="print telemetry frames as JSON")
    monitor_parser.add_argument(
        "--log",
        metavar="CSV",
        help="also export telemetry to a portable CSV file",
    )
    monitor_parser.add_argument(
        "--count",
        type=int,
        default=0,
        help="stop after this many packets (default: run until interrupted)",
    )
    time_parser = sub.add_parser("set-time", help="set UTC epoch seconds")
    time_parser.add_argument("epoch_s", type=int)
    runtime_parser = sub.add_parser(
        "set-runtime",
        help=(
            "apply live reporting/scheduler parameters and print CONFIG/STATUS "
            "read-back"
        ),
    )
    runtime_parser.add_argument(
        "--report-interval-s",
        type=_bounded_int("report interval (s)", MIN_INTERVAL_S, MAX_INTERVAL_S),
    )
    runtime_parser.add_argument(
        "--thp-window-s",
        type=_bounded_int("THP window (s)", MIN_THP_WINDOW_S, MAX_THP_WINDOW_S),
    )
    runtime_parser.add_argument(
        "--thp-sample-period-ms",
        type=_bounded_int(
            "THP sample period (ms)", MIN_SAMPLE_PERIOD_MS, MAX_SAMPLE_PERIOD_MS
        ),
    )
    runtime_parser.add_argument(
        "--ws302-interval-s",
        type=_bounded_int("WS302 interval (s)", MIN_INTERVAL_S, MAX_INTERVAL_S),
    )
    runtime_parser.add_argument(
        "--lorawan-join-timeout-s",
        type=_bounded_int(
            "LoRaWAN join timeout (s)",
            MIN_LORAWAN_JOIN_TIMEOUT_S,
            MAX_LORAWAN_JOIN_TIMEOUT_S,
        ),
    )
    runtime_parser.add_argument(
        "--lorawan-ack-timeout-s",
        type=_bounded_int(
            "LoRaWAN ACK timeout (s)",
            MIN_LORAWAN_ACK_TIMEOUT_S,
            MAX_LORAWAN_ACK_TIMEOUT_S,
        ),
    )
    runtime_parser.add_argument(
        "--charge-voltage-mv",
        type=_bounded_int(
            "charge voltage (mV)",
            MIN_CHARGE_VOLTAGE_MV,
            MAX_CHARGE_VOLTAGE_MV,
        ),
    )
    runtime_parser.add_argument(
        "--charge-current-ma",
        type=_bounded_int(
            "charge current (mA)",
            MIN_CHARGE_CURRENT_MA,
            MAX_CHARGE_CURRENT_MA,
        ),
    )
    runtime_parser.add_argument(
        "--input-current-ma",
        type=_bounded_int(
            "input current (mA)",
            MIN_INPUT_CURRENT_MA,
            MAX_INPUT_CURRENT_MA,
        ),
    )
    runtime_parser.add_argument(
        "--probe-on-boot",
        action=argparse.BooleanOptionalAction,
        default=None,
    )
    runtime_parser.add_argument(
        "--set-time",
        dest="runtime_epoch_s",
        type=_epoch,
        help="also synchronize UTC time; use an epoch or 'now'",
    )
    runtime_parser.add_argument(
        "--persist",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="also save the changed configuration to NOR Flash",
    )
    key_parser = sub.add_parser(
        "set-node-key",
        help="provision the 32-byte STM32 node protocol key",
    )
    key_parser.add_argument(
        "--app-key-hex",
        type=_key,
        required=True,
        help="32-byte node protocol key in hex; never printed back",
    )
    key_parser.add_argument(
        "--device-id-hex",
        type=_device_id,
        help="optional 8-byte node protocol device ID in hex",
    )
    key_parser.add_argument(
        "--persist",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="save the changed identity/key to NOR Flash",
    )
    module_parser = sub.add_parser("set-module", help="configure one module schedule")
    module_parser.add_argument("module", choices=[module.name.lower() for module in ModuleId])
    module_parser.add_argument("--enabled", action=argparse.BooleanOptionalAction, default=True)
    module_parser.add_argument(
        "--interval-s",
        type=_bounded_int("module interval (s)", MIN_INTERVAL_S, MAX_INTERVAL_S),
        required=True,
    )
    module_parser.add_argument(
        "--warmup-ms",
        type=_bounded_int(
            "module warmup (ms)", MIN_MODULE_WARMUP_MS, MAX_MODULE_WARMUP_MS
        ),
        required=True,
    )
    module_parser.add_argument(
        "--active-ms",
        type=_bounded_int(
            "module active time (ms)", MIN_MODULE_ACTIVE_MS, MAX_MODULE_ACTIVE_MS
        ),
        required=True,
    )
    module_parser.add_argument(
        "--uart-channel",
        type=_bounded_int("UART channel", MIN_UART_CHANNEL, MAX_UART_CHANNEL),
        help="UART channel 0..3; uses the existing CONFIG frame",
    )
    module_parser.add_argument(
        "--persist",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="also save the updated configuration to NOR Flash",
    )
    return parser


def _require_lorawan_connection(args: argparse.Namespace) -> None:
    missing = [
        option
        for option, value in (
            ("--chirpstack-host", args.chirpstack_host),
            ("--application-id", args.application_id),
            ("--dev-eui", args.dev_eui),
        )
        if not value
    ]
    if missing:
        raise SystemExit(
            "LoRaWAN transport requires " + ", ".join(missing)
        )
    if args.response_timeout <= 0:
        raise SystemExit("--response-timeout must be positive")


def _runtime_fields(args: argparse.Namespace) -> dict[str, int | bool]:
    fields = {}
    for name in (
        "report_interval_s",
        "thp_window_s",
        "thp_sample_period_ms",
        "ws302_interval_s",
        "lorawan_join_timeout_s",
        "lorawan_ack_timeout_s",
        "charge_voltage_mv",
        "charge_current_ma",
        "input_current_ma",
        "probe_on_boot",
    ):
        value = getattr(args, name)
        if value is not None:
            fields[name] = value
    if not fields and args.runtime_epoch_s is None:
        raise SystemExit("set-runtime requires a scheduler option or --set-time")
    return fields


def _runtime_config_with_fields(base: Config, fields: dict[str, int | bool]) -> Config:
    updated = deepcopy(base)
    for name, value in fields.items():
        setattr(updated, name, value)
    # WS302's interval is stored in both the global config and module schedule.
    if "ws302_interval_s" in fields:
        updated.modules[int(ModuleId.WS302)].interval_s = updated.ws302_interval_s
    validate_config(updated)
    return updated


def _print_json(result: dict) -> None:
    print(json.dumps(result, ensure_ascii=False, indent=2))


def _print_state_command(command: str, state: NodeState) -> bool:
    if command == "get-config":
        _print_json(_config_json(state.config))
    elif command == "status":
        _print_json(_status_json(state.status))
    elif command == "snapshot":
        _print_json(_snapshot_json(state.config, state.status))
    else:
        return False
    return True


def _runtime_readback(
    args: argparse.Namespace, before: NodeState, after: NodeState
) -> dict:
    return {
        "before": _snapshot_json(before.config, before.status),
        "after": _snapshot_json(after.config, after.status),
        "persisted": bool(args.persist),
        "time_set": args.runtime_epoch_s,
    }


def _set_lorawan_runtime(
    client: NodeLoRaWANClient,
    args: argparse.Namespace,
    before: NodeState,
    session_logger: SessionLogWriter | None,
) -> None:
    fields = _runtime_fields(args)
    after = before
    if fields:
        config = _runtime_config_with_fields(before.config, fields)
        result = client.write_config(config, persist=args.persist)
        after = NodeState(result.config, result.status)
        if session_logger is not None:
            session_logger.write_event(
                "runtime_config_lorawan",
                {"persist": args.persist, "config": result.config},
            )
    if args.runtime_epoch_s is not None:
        status = client.set_time_and_readback(args.runtime_epoch_s)
        after = NodeState(after.config, status)
    _print_json({"transport": "lorawan", **_runtime_readback(args, before, after)})


def _set_lorawan_module(
    client: NodeLoRaWANClient,
    args: argparse.Namespace,
    config: Config,
    session_logger: SessionLogWriter | None,
) -> None:
    module = ModuleId[args.module.upper()]
    if args.uart_channel is None:
        result = client.set_module(
            module,
            enabled=args.enabled,
            interval_s=args.interval_s,
            warmup_ms=args.warmup_ms,
            active_ms=args.active_ms,
            persist=args.persist,
        )
    else:
        # Changing a UART channel requires writing the full configuration.
        updated = deepcopy(config)
        schedule = updated.modules[int(module)]
        schedule.enabled = args.enabled
        schedule.interval_s = args.interval_s
        schedule.warmup_ms = args.warmup_ms
        schedule.active_ms = args.active_ms
        schedule.uart_channel = args.uart_channel
        if module == ModuleId.WS302:
            updated.ws302_interval_s = args.interval_s
        validate_config(updated)
        result = client.write_config(updated, persist=args.persist)
    if session_logger is not None:
        session_logger.write_event("set_module_lorawan", result)
    _print_json({
        "transport": "lorawan",
        "module": args.module,
        "persisted": bool(args.persist),
        "config": _config_json(result.config),
        "status": _status_json(result.status),
    })


def _run_lorawan(
    args: argparse.Namespace,
    session_logger: SessionLogWriter | None,
) -> int:
    _require_lorawan_connection(args)
    if args.command in {"sample", "read-logs", "monitor", "set-node-key"}:
        raise SystemExit(
            f"{args.command} is available only over the serial transport"
        )

    transport = ChirpStackMqttTransport(
        host=args.chirpstack_host,
        port=args.mqtt_port,
        application_id=args.application_id,
        dev_eui=args.dev_eui,
    )
    with NodeLoRaWANClient(
        transport,
        key=args.key_hex,
        device_id=args.node_id_hex,
        response_timeout=args.response_timeout,
    ) as client:
        state = NodeState(client.read_config(), client.read_status())
        if session_logger is not None:
            session_logger.write_state(state.config, state.status)
        if not _print_state_command(args.command, state):
            _run_lorawan_command(client, args, state, session_logger)
    return 0


def _run_lorawan_command(
    client: NodeLoRaWANClient,
    args: argparse.Namespace,
    state: NodeState,
    session_logger: SessionLogWriter | None,
) -> None:
    if args.command == "set-runtime":
        _set_lorawan_runtime(client, args, state, session_logger)
    elif args.command == "set-module":
        _set_lorawan_module(client, args, state.config, session_logger)
    elif args.command == "save-config":
        response = client.save_config()
        current = NodeState(client.read_config(), client.read_status())
        if session_logger is not None:
            session_logger.write_event("save_config_lorawan", current)
        _print_json({
            "transport": "lorawan",
            "ack": response.response.message_type.name,
            "config": _config_json(current.config),
            "status": _status_json(current.status),
        })
    elif args.command == "force-sample":
        response = client.force_sample()
        if session_logger is not None:
            session_logger.write_event("force_sample_lorawan", response)
        _print_json({
            "transport": "lorawan",
            "ack": response.response.message_type.name,
            "request_sequence": response.request.sequence,
        })
    elif args.command == "set-time":
        status = client.set_time_and_readback(args.epoch_s)
        if session_logger is not None:
            session_logger.write_event("set_time_lorawan", status)
        _print_json({"transport": "lorawan", "status": _status_json(status)})
    else:
        raise SystemExit(f"{args.command} is not supported over the LoRaWAN transport")


def _sample_serial(
    client: NodeSerialClient,
    args: argparse.Namespace,
    session_logger: SessionLogWriter | None,
) -> None:
    if args.telemetry_timeout <= 0:
        raise SystemExit("--telemetry-timeout must be positive")
    if args.settle_timeout <= 0:
        raise SystemExit("--settle-timeout must be positive")
    result = client.sample_once(
        telemetry_timeout=args.telemetry_timeout,
        settle_timeout=args.settle_timeout,
    )
    if args.log:
        with TelemetryLogWriter(args.log) as logger:
            logger.write(result.telemetry)
    if session_logger is not None:
        session_logger.write_event("sample", result)
    _print_json(_sample_json(result))


def _read_serial_logs(client: NodeSerialClient, args: argparse.Namespace) -> None:
    if args.start_cursor < 0:
        raise SystemExit("--start-cursor must be non-negative")
    if args.max_records is not None and args.max_records < 0:
        raise SystemExit("--max-records must be non-negative")
    source = LogSource.NOR
    if args.source == "internal-flash":
        source = LogSource.INTERNAL_FLASH
    result = client.read_logs_result(
        source,
        start_cursor=args.start_cursor,
        max_records=args.max_records,
    )
    _print_json({
        "source": args.source,
        "start_cursor": result.start_cursor,
        "next_cursor": result.next_cursor,
        "end_of_log": result.end_of_log,
        "count": len(result.records),
        "records": [_log_page_json(page) for page in result.records],
    })


def _set_serial_runtime(
    client: NodeSerialClient,
    args: argparse.Namespace,
    before: NodeState,
    session_logger: SessionLogWriter | None,
) -> None:
    fields = _runtime_fields(args)
    after = before
    if fields:
        after = client.update_runtime_config(**fields, persist=args.persist)
        if session_logger is not None:
            session_logger.write_event(
                "runtime_config_applied",
                {"persist": args.persist, "config": after.config},
            )
    if args.runtime_epoch_s is not None:
        status = client.set_time_and_readback(args.runtime_epoch_s)
        after = NodeState(config=client.config or after.config, status=status)
        if session_logger is not None:
            session_logger.write_event(
                "set_time", {"epoch_s": args.runtime_epoch_s, "status": status}
            )
    _print_json(_runtime_readback(args, before, after))


def _provision_serial_key(
    client: NodeSerialClient,
    args: argparse.Namespace,
    before: NodeState,
    session_logger: SessionLogWriter | None,
) -> None:
    after = client.provision_node_key(
        args.app_key_hex, device_id=args.device_id_hex, persist=args.persist
    )
    if session_logger is not None:
        session_logger.write_event(
            "node_key_provisioned", {"persist": args.persist, "config": after.config}
        )
    _print_json({
        "before": _snapshot_json(before.config, before.status),
        "after": _snapshot_json(after.config, after.status),
        "persisted": bool(args.persist),
    })


def _monitor_serial(
    client: NodeSerialClient,
    args: argparse.Namespace,
    session_logger: SessionLogWriter | None,
) -> None:
    logger = TelemetryLogWriter(args.log) if args.log else None
    try:
        received = 0
        while args.count <= 0 or received < args.count:
            telemetry = client.read_telemetry()
            received_at = datetime.now(timezone.utc)
            if logger is not None:
                logger.write(telemetry, received_at=received_at)
            if session_logger is not None:
                session_logger.write_telemetry(telemetry, received_at=received_at)
            _print_telemetry(telemetry, received_at=received_at)
            received += 1
            time.sleep(0.05)
    finally:
        if logger is not None:
            logger.close()


def _run_serial(
    args: argparse.Namespace,
    session_logger: SessionLogWriter | None,
) -> int:
    with NodeSerialClient(args.port, baudrate=args.baudrate, key=args.key_hex) as client:
        state = client.connect()
        if session_logger is not None:
            session_logger.write_state(state.config, state.status)
        if not _print_state_command(args.command, state):
            _run_serial_command(client, args, state, session_logger)
    return 0


def _run_serial_command(
    client: NodeSerialClient,
    args: argparse.Namespace,
    state: NodeState,
    session_logger: SessionLogWriter | None,
) -> None:
    if args.command == "sample":
        _sample_serial(client, args, session_logger)
        return
    if args.command == "read-logs":
        _read_serial_logs(client, args)
        return
    if args.command == "set-runtime":
        _set_serial_runtime(client, args, state, session_logger)
        return
    if args.command == "set-node-key":
        _provision_serial_key(client, args, state, session_logger)
        return
    if args.command == "monitor":
        _monitor_serial(client, args, session_logger)
        return

    if args.command == "save-config":
        response = client.save_config()
    elif args.command == "force-sample":
        response = client.force_sample()
    elif args.command == "set-time":
        response = client.set_time(args.epoch_s)
    elif args.command == "set-module":
        response = client.set_module(
            ModuleId[args.module.upper()],
            enabled=args.enabled,
            interval_s=args.interval_s,
            warmup_ms=args.warmup_ms,
            active_ms=args.active_ms,
            uart_channel=args.uart_channel,
            persist=args.persist,
        )
    else:
        return

    if session_logger is not None:
        event_name = args.command.replace("-", "_")
        session_logger.write_event(event_name, response)
    print(response.message_type.name)


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.command == "ports":
        for port in list_ports():
            print(f"{port.device}\t{port.description}\t{port.hwid}")
        return 0
    if args.command == "gui":
        # Keep Tkinter lazy so headless CLI commands do not require a display.
        from .gui import main as gui_main

        return gui_main(
            port=args.port,
            baudrate=args.baudrate,
            key=args.key_hex,
            session_log=args.session_log,
            transport=args.transport,
            chirpstack_host=args.chirpstack_host,
            mqtt_port=args.mqtt_port,
            application_id=args.application_id,
            dev_eui=args.dev_eui,
            node_device_id=args.node_id_hex,
            response_timeout=args.response_timeout,
        )
    if args.transport == "serial" and not args.port:
        raise SystemExit("--port is required for this command")

    session_logger = (
        SessionLogWriter(args.session_log) if args.session_log else None
    )
    try:
        if args.transport == "lorawan":
            return _run_lorawan(args, session_logger)
        return _run_serial(args, session_logger)
    except Exception as exc:
        if session_logger is not None:
            session_logger.write_error(exc)
        print(f"error: {exc}", file=sys.stderr)
        return 1
    finally:
        if session_logger is not None:
            session_logger.close()


if __name__ == "__main__":
    raise SystemExit(main())
