"""Command line interface for the WS302 reader."""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

from .csv_log import CsvSampleLogger
from .diagnostics import (
    demo_reader_factory,
    format_human_report,
    parse_address_list,
    report_to_dict,
    run_diagnostics,
    serial_reader_factory,
)
from .log_summary import format_log_summary, summarize_log
from .protocol import (
    DEVICE_STATE1_BITS,
    DEVICE_STATE2_BITS,
    WS302Reading,
    active_state_names,
    hex_bytes,
    speed_in_unit,
)
from .serial_link import available_ports
from .settings import (
    default_config_path,
    load_settings,
    reset_settings,
    save_settings,
    update_settings,
)
from .snapshot import format_snapshot_text, snapshot_dict, write_snapshot
from .sources import ReadingSource, open_source
from .version import __version__


def _reading_to_dict(reading: WS302Reading, unit: str) -> dict[str, object]:
    selected_speed = speed_in_unit(reading.relative_speed_mps, unit)
    return {
        "timestamp": reading.timestamp.astimezone(timezone.utc).isoformat(),
        "state1": reading.state1,
        "state1_hex": f"0x{reading.state1:04X}",
        "state1_active": active_state_names(reading.state1, DEVICE_STATE1_BITS),
        "state2": reading.state2,
        "state2_hex": f"0x{reading.state2:04X}" if reading.state2 is not None else None,
        "state2_active": active_state_names(reading.state2 or 0, DEVICE_STATE2_BITS),
        "direction_deg": reading.direction_deg,
        "relative_speed_mps": reading.relative_speed_mps,
        "relative_speed_selected": selected_speed,
        "relative_speed_unit": unit,
        "true_speed_mps": reading.true_speed_mps,
        "gust_mps": reading.gust_mps,
        "raw_request": hex_bytes(reading.raw_request),
        "raw_response": hex_bytes(reading.raw_response),
    }


def _print_human(reading: WS302Reading, unit: str) -> None:
    speed_value = speed_in_unit(reading.relative_speed_mps, unit)
    speed_text = "n/a" if speed_value is None else f"{speed_value:.3f} {unit}"
    print(f"time: {reading.timestamp.astimezone().isoformat(timespec='seconds')}")
    print(f"state1: 0x{reading.state1:04X}")
    print(f"direction: {reading.direction_deg} deg")
    print(f"relative wind speed: {speed_text}")
    print(f"true wind speed: {reading.true_speed_mps or 0.0:.3f} m/s")
    print(f"gust: {reading.gust_mps or 0.0:.3f} m/s")
    print(f"tx: {hex_bytes(reading.raw_request)}")
    print(f"rx: {hex_bytes(reading.raw_response)}")


def _reader_from_args(args: argparse.Namespace) -> ReadingSource:
    _apply_reader_settings(args)
    source_mode = _source_name(args)
    if source_mode == "Serial":
        args.port = args.port or _choose_default_port()
        if not args.port:
            raise RuntimeError("no serial port selected; run `ws302-reader ports` first")

    return open_source(
        source_mode,
        getattr(args, "replay", None),
        port=getattr(args, "port", None) or "",
        baud=args.baud,
        parity=args.parity,
        address=args.address,
        count=args.count,
        response_wait=args.response_wait,
    )


def _apply_reader_settings(args: argparse.Namespace) -> None:
    if getattr(args, "_settings_applied", False):
        return
    settings = load_settings()
    if hasattr(args, "port") and not args.port:
        args.port = settings.port or None
    if hasattr(args, "baud") and args.baud is None:
        args.baud = settings.baud
    if hasattr(args, "parity") and args.parity is None:
        args.parity = settings.parity
    if hasattr(args, "address") and args.address is None:
        args.address = settings.address
    if hasattr(args, "count") and args.count is None:
        args.count = settings.count
    if hasattr(args, "response_wait") and args.response_wait is None:
        args.response_wait = settings.response_wait
    if hasattr(args, "unit") and args.unit is None:
        args.unit = settings.unit
    if hasattr(args, "interval") and args.interval is None:
        args.interval = settings.interval
    args._settings_applied = True


def _choose_default_port() -> str:
    ports = available_ports()
    for port in ports:
        if port.device.upper() == "COM7":
            return port.device
    preferred_terms = ("USB", "SERIAL", "CH340", "FTDI", "UART")
    for port in ports:
        haystack = f"{port.device} {port.description} {port.hwid}".upper()
        if any(term in haystack for term in preferred_terms):
            return port.device
    return ports[0].device if ports else ""


def run_ports(_: argparse.Namespace) -> int:
    ports = available_ports()
    if not ports:
        print("No serial ports found.")
        return 1
    for port in ports:
        print(f"{port.device}\t{port.description}\t{port.hwid}")
    return 0


def run_read(args: argparse.Namespace) -> int:
    try:
        with _reader_from_args(args) as reader:
            reading = reader.read()
    except Exception as exc:
        print(f"read failed: {exc}", file=sys.stderr)
        return 1

    data = _reading_to_dict(reading, args.unit)
    if args.json:
        print(json.dumps(data, ensure_ascii=False, indent=2))
    else:
        _print_human(reading, args.unit)
    return 0


def run_monitor(args: argparse.Namespace) -> int:
    _apply_reader_settings(args)
    csv_logger = None
    csv_context = None

    try:
        with _reader_from_args(args) as reader:
            if args.csv:
                csv_logger = CsvSampleLogger(
                    Path(args.csv),
                    metadata=_monitor_csv_metadata(args),
                )
                # The source and serial settings are fixed for the whole session.
                csv_context = _monitor_csv_row_context(args)
            samples = 0
            while args.samples is None or samples < args.samples:
                reading = reader.read()
                if args.json:
                    data = _reading_to_dict(reading, args.unit)
                    print(json.dumps(data, ensure_ascii=False), flush=True)
                else:
                    speed_value = speed_in_unit(reading.relative_speed_mps, args.unit)
                    speed_text = "n/a" if speed_value is None else f"{speed_value:.3f}"
                    print(
                        f"{reading.timestamp.astimezone().isoformat(timespec='seconds')} "
                        f"dir={reading.direction_deg:>3} deg "
                        f"speed={speed_text} {args.unit} "
                        f"state=0x{reading.state1:04X}",
                        flush=True,
                    )
                if csv_logger is not None:
                    csv_logger.write(
                        reading,
                        unit=args.unit,
                        row_context=csv_context,
                    )
                samples += 1
                time.sleep(args.interval)
        return 0
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        print(f"monitor failed: {exc}", file=sys.stderr)
        return 1
    finally:
        if csv_logger is not None:
            csv_logger.close()


def _monitor_csv_metadata(args: argparse.Namespace) -> dict[str, object]:
    return {
        "session_started_utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "source": _source_name(args),
        "port": _source_port_text(args),
        "baud": args.baud,
        "serial_format": f"8{args.parity}1",
        "address": args.address,
        "count": args.count,
        "interval_seconds": args.interval,
        "unit": args.unit,
    }


def _monitor_csv_row_context(args: argparse.Namespace) -> dict[str, object]:
    return {
        "source": _source_name(args),
        "port": _source_port_text(args),
        "baud": args.baud,
        "parity": args.parity,
        "address": args.address,
    }


def _source_name(args: argparse.Namespace) -> str:
    if getattr(args, "demo", False):
        return "Demo"
    if getattr(args, "replay", None):
        return "Replay"
    return "Serial"


def _source_port_text(args: argparse.Namespace) -> str:
    if getattr(args, "demo", False):
        return "DEMO"
    if getattr(args, "replay", None):
        return str(args.replay)
    return args.port or ""


def run_diagnose(args: argparse.Namespace) -> int:
    settings = load_settings()
    ports = available_ports()
    if args.demo:
        selected_port = "DEMO"
        factory = demo_reader_factory
    else:
        selected_port = args.port or settings.port or _choose_default_port()
        factory = serial_reader_factory
        if not selected_port:
            print("diagnose failed: no serial port found", file=sys.stderr)
            return 1

    try:
        address_text = args.addresses or str(settings.address)
        report = run_diagnostics(
            ports=ports,
            selected_port=selected_port,
            bauds=args.baud or [settings.baud],
            parities=args.parity or [settings.parity],
            addresses=parse_address_list(address_text),
            count=args.count if args.count is not None else settings.count,
            response_wait=(
                args.response_wait
                if args.response_wait is not None
                else settings.response_wait
            ),
            reader_factory=factory,
        )
    except Exception as exc:
        print(f"diagnose failed: {exc}", file=sys.stderr)
        return 1

    if args.json:
        print(json.dumps(report_to_dict(report), ensure_ascii=False, indent=2))
    else:
        print(format_human_report(report))
    return 0 if report.ok else 1


def run_snapshot(args: argparse.Namespace) -> int:
    try:
        with _reader_from_args(args) as reader:
            reading = reader.read()
    except Exception as exc:
        print(f"snapshot failed: {exc}", file=sys.stderr)
        return 1

    if args.output:
        try:
            write_snapshot(args.output, reading, args.unit)
        except Exception as exc:
            print(f"snapshot export failed: {exc}", file=sys.stderr)
            return 1

    if args.json:
        print(json.dumps(snapshot_dict(reading, args.unit), ensure_ascii=False, indent=2))
    else:
        print(format_snapshot_text(reading, args.unit))
        if args.output:
            print(f"saved: {args.output}")
    return 0


def run_config(args: argparse.Namespace) -> int:
    try:
        settings = load_settings()
        path = default_config_path()
        if args.action == "show":
            data = settings.as_dict()
            data["path"] = str(path)
            print(json.dumps(data, ensure_ascii=False, indent=2))
            return 0
        if args.action == "reset":
            removed_path = reset_settings()
            print(f"reset: {removed_path}")
            return 0

        updates = {
            "port": args.port,
            "baud": args.baud,
            "parity": args.parity,
            "address": args.address,
            "count": args.count,
            "response_wait": args.response_wait,
            "unit": args.unit,
            "interval": args.interval,
        }
        updated = update_settings(settings, updates)
        saved_path = save_settings(updated)
    except Exception as exc:
        print(f"config failed: {exc}", file=sys.stderr)
        return 1

    print(f"saved: {saved_path}")
    print(json.dumps(updated.as_dict(), ensure_ascii=False, indent=2))
    return 0


def run_summary(args: argparse.Namespace) -> int:
    unit = args.unit or load_settings().unit
    try:
        summary = summarize_log(args.path, unit=unit)
    except Exception as exc:
        print(f"summary failed: {exc}", file=sys.stderr)
        return 1

    if args.json:
        print(json.dumps(summary.as_dict(), ensure_ascii=False, indent=2))
    else:
        print(format_log_summary(summary))
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="ws302-reader",
        description="Read SenTec WS302 wind speed and direction over Modbus RTU.",
    )
    parser.add_argument("--version", action="version", version=f"%(prog)s v{__version__}")
    subparsers = parser.add_subparsers(dest="command", required=True)

    ports = subparsers.add_parser("ports", help="List serial ports.")
    ports.set_defaults(func=run_ports)

    def add_reader_args(p: argparse.ArgumentParser) -> None:
        p.add_argument(
            "--port",
            help=(
                "Serial port, for example COM7 or /dev/ttyUSB0. "
                "Defaults to COM7 if present, otherwise the first serial port."
            ),
        )
        p.add_argument("--baud", type=int, default=None)
        p.add_argument("--parity", choices=["N", "E", "O"], default=None)
        p.add_argument("--address", type=int, default=None)
        p.add_argument("--count", type=int, default=None)
        p.add_argument("--response-wait", type=float, default=None)
        source = p.add_mutually_exclusive_group()
        source.add_argument(
            "--demo",
            action="store_true",
            help="Use built-in WS302 demo samples instead of a serial port.",
        )
        source.add_argument(
            "--replay",
            help="Replay a CSV, JSON, or JSONL file from ws302-reader output.",
        )
        p.add_argument(
            "--unit",
            choices=["m/s", "km/h", "knots", "mph", "ft/min"],
            default=None,
        )
        p.add_argument("--json", action="store_true")

    read = subparsers.add_parser("read", help="Read one sensor sample.")
    add_reader_args(read)
    read.set_defaults(func=run_read)

    monitor = subparsers.add_parser("monitor", help="Continuously read sensor samples.")
    add_reader_args(monitor)
    monitor.add_argument("--interval", type=float, default=None)
    monitor.add_argument("--samples", type=int, help="Stop after this many samples.")
    monitor.add_argument("--csv", help="Append samples to a CSV file.")
    monitor.set_defaults(func=run_monitor)

    snapshot = subparsers.add_parser(
        "snapshot",
        help="Read one sample and dump decoded values plus every returned register.",
    )
    add_reader_args(snapshot)
    snapshot.add_argument(
        "--output",
        help="Write the snapshot to .json or .csv. CSV writes the register table.",
    )
    snapshot.set_defaults(func=run_snapshot)

    summary = subparsers.add_parser(
        "summary",
        help="Summarize a WS302 CSV, JSON, or JSONL sample log.",
    )
    summary.add_argument("path", help="CSV, JSON, or JSONL log exported by the reader.")
    summary.add_argument(
        "--unit",
        choices=["m/s", "km/h", "knots", "mph", "ft/min"],
        default=None,
    )
    summary.add_argument("--json", action="store_true")
    summary.set_defaults(func=run_summary)

    diagnose = subparsers.add_parser(
        "diagnose",
        help="Validate the WS302 serial link and report the working settings.",
    )
    diagnose.add_argument(
        "--port",
        help=(
            "Serial port, for example COM7 or /dev/ttyUSB0. "
            "Defaults to COM7 if present, otherwise the first likely serial port."
        ),
    )
    diagnose.add_argument(
        "--baud",
        type=int,
        action="append",
        default=None,
        help="Baud rate to try. Repeat to try several. Defaults to 9600.",
    )
    diagnose.add_argument(
        "--parity",
        choices=["N", "E", "O"],
        action="append",
        default=None,
        help="Parity to try. Repeat to try several. Defaults to E.",
    )
    diagnose.add_argument(
        "--addresses",
        default=None,
        help="Modbus addresses to try, for example 1 or 1-10.",
    )
    diagnose.add_argument("--count", type=int, default=None)
    diagnose.add_argument("--response-wait", type=float, default=None)
    diagnose.add_argument("--demo", action="store_true")
    diagnose.add_argument("--json", action="store_true")
    diagnose.set_defaults(func=run_diagnose)

    config = subparsers.add_parser(
        "config",
        help="Show, save, or reset cross-platform default reader settings.",
    )
    config_subparsers = config.add_subparsers(dest="action", required=True)
    config_show = config_subparsers.add_parser("show", help="Show saved settings.")
    config_show.set_defaults(func=run_config)
    config_reset = config_subparsers.add_parser("reset", help="Remove saved settings.")
    config_reset.set_defaults(func=run_config)
    config_set = config_subparsers.add_parser("set", help="Save default settings.")
    config_set.add_argument("--port")
    config_set.add_argument("--baud", type=int)
    config_set.add_argument("--parity", choices=["N", "E", "O"])
    config_set.add_argument("--address", type=int)
    config_set.add_argument("--count", type=int)
    config_set.add_argument("--response-wait", type=float)
    config_set.add_argument(
        "--unit",
        choices=["m/s", "km/h", "knots", "mph", "ft/min"],
    )
    config_set.add_argument("--interval", type=float)
    config_set.set_defaults(func=run_config)
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
