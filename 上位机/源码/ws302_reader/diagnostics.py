"""Diagnostics for finding and validating a WS302 Modbus link."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Protocol

from .demo import DemoWS302Reader
from .protocol import (
    DEFAULT_ADDRESS,
    DEFAULT_BAUD,
    DEFAULT_PARITY,
    WS302Reading,
    hex_bytes,
)
from .serial_link import WS302SerialReader, SerialPortInfo


class DiagnosticReader(Protocol):
    def __enter__(self) -> "DiagnosticReader": ...

    def __exit__(self, exc_type, exc, tb) -> None: ...

    def read(self) -> WS302Reading: ...


ReaderFactory = Callable[..., DiagnosticReader]


@dataclass(frozen=True)
class DiagnosticAttempt:
    port: str
    baud: int
    parity: str
    address: int
    ok: bool
    message: str
    state1_hex: str | None = None
    direction_deg: int | None = None
    relative_speed_mps: float | None = None
    relative_wind_valid: bool | None = None
    raw_request: str | None = None
    raw_response: str | None = None


@dataclass(frozen=True)
class DiagnosticReport:
    ports: list[SerialPortInfo]
    attempts: list[DiagnosticAttempt]

    @property
    def first_success(self) -> DiagnosticAttempt | None:
        return next((attempt for attempt in self.attempts if attempt.ok), None)

    @property
    def ok(self) -> bool:
        return self.first_success is not None


def serial_reader_factory(**kwargs) -> WS302SerialReader:
    return WS302SerialReader(**kwargs)


def demo_reader_factory(*, address: int, count: int, **_serial_options) -> DemoWS302Reader:
    return DemoWS302Reader(address=address, count=count)


def parse_address_list(text: str) -> list[int]:
    addresses: list[int] = []
    for part in text.split(","):
        item = part.strip()
        if not item:
            continue
        if "-" in item:
            start_text, end_text = item.split("-", 1)
            start = int(start_text.strip())
            end = int(end_text.strip())
            if start > end:
                start, end = end, start
            addresses.extend(range(start, end + 1))
        else:
            addresses.append(int(item))

    unique: list[int] = []
    seen = set()
    for address in addresses:
        if not 1 <= address <= 247:
            raise ValueError("Modbus addresses must be in range 1..247")
        if address not in seen:
            seen.add(address)
            unique.append(address)
    if not unique:
        raise ValueError("at least one Modbus address is required")
    return unique


def run_diagnostics(
    *,
    ports: list[SerialPortInfo],
    selected_port: str,
    bauds: list[int] | None = None,
    parities: list[str] | None = None,
    addresses: list[int] | None = None,
    count: int = 96,
    response_wait: float = 0.45,
    reader_factory: ReaderFactory = serial_reader_factory,
) -> DiagnosticReport:
    bauds = bauds or [DEFAULT_BAUD]
    parities = [parity.upper() for parity in (parities or [DEFAULT_PARITY])]
    addresses = addresses or [DEFAULT_ADDRESS]
    attempts: list[DiagnosticAttempt] = []

    for baud in bauds:
        for parity in parities:
            for address in addresses:
                attempts.append(
                    _try_read(
                        port=selected_port,
                        baud=baud,
                        parity=parity,
                        address=address,
                        count=count,
                        response_wait=response_wait,
                        reader_factory=reader_factory,
                    )
                )
                if attempts[-1].ok:
                    return DiagnosticReport(ports=ports, attempts=attempts)
    return DiagnosticReport(ports=ports, attempts=attempts)


def _try_read(
    *,
    port: str,
    baud: int,
    parity: str,
    address: int,
    count: int,
    response_wait: float,
    reader_factory: ReaderFactory,
) -> DiagnosticAttempt:
    try:
        with reader_factory(
            port=port,
            baud=baud,
            parity=parity,
            address=address,
            count=count,
            response_wait=response_wait,
        ) as reader:
            reading = reader.read()
    except Exception as exc:
        return DiagnosticAttempt(
            port=port,
            baud=baud,
            parity=parity,
            address=address,
            ok=False,
            message=str(exc),
        )

    return DiagnosticAttempt(
        port=port,
        baud=baud,
        parity=parity,
        address=address,
        ok=True,
        message="WS302 response decoded",
        state1_hex=f"0x{reading.state1:04X}",
        direction_deg=reading.direction_deg,
        relative_speed_mps=reading.relative_speed_mps,
        relative_wind_valid=reading.relative_wind_valid,
        raw_request=hex_bytes(reading.raw_request),
        raw_response=hex_bytes(reading.raw_response),
    )


def report_to_dict(report: DiagnosticReport) -> dict[str, object]:
    return {
        "ok": report.ok,
        "ports": [
            {"device": port.device, "description": port.description, "hwid": port.hwid}
            for port in report.ports
        ],
        "attempts": [
            {
                "port": attempt.port,
                "baud": attempt.baud,
                "parity": attempt.parity,
                "address": attempt.address,
                "ok": attempt.ok,
                "message": attempt.message,
                "state1_hex": attempt.state1_hex,
                "direction_deg": attempt.direction_deg,
                "relative_speed_mps": attempt.relative_speed_mps,
                "relative_wind_valid": attempt.relative_wind_valid,
                "raw_request": attempt.raw_request,
                "raw_response": attempt.raw_response,
            }
            for attempt in report.attempts
        ],
    }


def format_human_report(report: DiagnosticReport) -> str:
    lines: list[str] = ["WS302 diagnostic report"]
    if report.ports:
        lines.append("serial ports:")
        lines.extend(
            f"  - {port.device}: {port.description} [{port.hwid}]"
            for port in report.ports
        )
    else:
        lines.append("serial ports: none")

    lines.append("attempts:")
    for attempt in report.attempts:
        status = "ok" if attempt.ok else "failed"
        lines.append(
            f"  - {status}: port={attempt.port} baud={attempt.baud} "
            f"8{attempt.parity}1 addr={attempt.address} {attempt.message}"
        )
        if attempt.ok:
            speed = attempt.relative_speed_mps
            speed_text = "n/a" if speed is None else f"{speed:.3f} m/s"
            lines.append(
                f"    state={attempt.state1_hex} "
                f"relative_valid={attempt.relative_wind_valid} "
                f"direction={attempt.direction_deg} deg speed={speed_text}"
            )
            lines.append(f"    tx={attempt.raw_request}")
            lines.append(f"    rx={attempt.raw_response}")

    if report.ok:
        success = report.first_success
        if success:
            lines.append(
                f"result: found WS302 on {success.port} "
                f"{success.baud} 8{success.parity}1 addr={success.address}"
            )
    else:
        lines.append(
            "result: no WS302 response decoded; check A/B wiring, power, address, "
            "and that the adapter is the active serial port."
        )
    return "\n".join(lines)
