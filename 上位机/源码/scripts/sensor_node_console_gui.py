"""Standalone GUI entry point for the STM32 sensor-node console."""

from __future__ import annotations

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from host.node_console.gui import main as gui_main
from host.node_console.serial_client import DEFAULT_BAUDRATE


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="sensor-node-console-gui",
        description="Configure and monitor the STM32 low-power sensor node.",
    )
    parser.add_argument(
        "--port",
        help="USB CDC port, for example COM6; leave empty to choose in the GUI",
    )
    parser.add_argument(
        "--baudrate",
        type=int,
        default=DEFAULT_BAUDRATE,
        help=f"serial baud rate (default: {DEFAULT_BAUDRATE})",
    )
    parser.add_argument(
        "--key-hex",
        help="optional 32-byte protocol key in hexadecimal",
    )
    parser.add_argument(
        "--session-log",
        help="append a redacted JSONL session log",
    )
    parser.add_argument(
        "--transport",
        choices=("serial", "lorawan"),
        default="serial",
        help="initial control transport (default: serial)",
    )
    parser.add_argument(
        "--chirpstack-host",
        default="localhost",
        help="ChirpStack MQTT host",
    )
    parser.add_argument("--mqtt-port", type=int, default=1883)
    parser.add_argument("--application-id", help="ChirpStack application ID")
    parser.add_argument("--dev-eui", help="LoRaWAN device EUI")
    parser.add_argument(
        "--node-id-hex",
        help="optional node-protocol device ID; blank enables discovery",
    )
    parser.add_argument("--response-timeout", type=float, default=120.0)
    return parser


def _parse_key(value: str | None) -> bytes | None:
    if not value:
        return None
    try:
        key = bytes.fromhex(value.removeprefix("0x"))
    except ValueError as exc:
        raise SystemExit("--key-hex must be hexadecimal") from exc
    if len(key) != 32:
        raise SystemExit("--key-hex must contain 32 bytes")
    return key


def _validate_connection_options(args: argparse.Namespace) -> None:
    if args.baudrate <= 0:
        raise SystemExit("--baudrate must be positive")
    if not 1 <= args.mqtt_port <= 65535:
        raise SystemExit("--mqtt-port must be between 1 and 65535")
    if args.response_timeout <= 0:
        raise SystemExit("--response-timeout must be positive")


def _parse_node_id(value: str | None) -> int:
    # The node protocol reserves zero for device discovery.
    if not value:
        return 0
    try:
        node_device_id = int(value.removeprefix("0x"), 16)
    except ValueError as exc:
        raise SystemExit("--node-id-hex must be hexadecimal") from exc
    if not 0 <= node_device_id <= 0xFFFFFFFFFFFFFFFF:
        raise SystemExit("--node-id-hex must contain at most 8 bytes")
    return node_device_id


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    _validate_connection_options(args)
    node_device_id = _parse_node_id(args.node_id_hex)
    return gui_main(
        port=args.port,
        baudrate=args.baudrate,
        key=_parse_key(args.key_hex),
        session_log=args.session_log,
        transport=args.transport,
        chirpstack_host=args.chirpstack_host,
        mqtt_port=args.mqtt_port,
        application_id=args.application_id,
        dev_eui=args.dev_eui,
        node_device_id=node_device_id,
        response_timeout=args.response_timeout,
    )


if __name__ == "__main__":
    raise SystemExit(main())
