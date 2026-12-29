"""USB CDC text-console smoke test helpers."""

from __future__ import annotations

import argparse
import sys
import time
from dataclasses import dataclass
from typing import Callable, Iterable, Protocol

from .serial_client import DEFAULT_BAUDRATE, PortInfo, list_ports


class SerialLike(Protocol):
    @property
    def in_waiting(self) -> int: ...

    def read(self, size: int = 1) -> bytes: ...
    def write(self, data: bytes) -> int: ...
    def close(self) -> None: ...
    def reset_input_buffer(self) -> None: ...
    def reset_output_buffer(self) -> None: ...


@dataclass(frozen=True)
class CdcSmokeResult:
    port: str
    banner: str
    ping_response: str
    version_response: str


def _default_serial_factory(
    port: str,
    baudrate: int,
    timeout: float,
) -> SerialLike:
    import serial

    return serial.Serial(
        port,
        baudrate=baudrate,
        bytesize=serial.EIGHTBITS,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        timeout=timeout,
        write_timeout=1.0,
    )


def _port_text(port: PortInfo) -> str:
    return f"{port.device} {port.description} {port.hwid}".casefold()


def is_stm32_cdc_candidate(port: PortInfo) -> bool:
    text = _port_text(port)
    if "vid_0483&pid_3748" in text or "stlink" in text or "st-link" in text:
        return False
    return any(
        token in text
        for token in (
            "vid_0483&pid_5740",
            "vid:pid=0483:5740",
            "cdc_acm001",
            "stm32 virtual comport",
            "stm32 virtual com",
            "stm32",
            "cdc",
        )
    )


def find_stm32_cdc_ports(
    ports: Iterable[PortInfo],
) -> list[PortInfo]:
    return [port for port in ports if is_stm32_cdc_candidate(port)]


def wait_for_stm32_cdc_port(
    *,
    wait_s: float = 0.0,
    poll_s: float = 0.5,
    port_lister: Callable[[], list[PortInfo]] = list_ports,
) -> str:
    deadline = time.monotonic() + max(0.0, wait_s)
    while True:
        candidates = find_stm32_cdc_ports(port_lister())
        if len(candidates) == 1:
            return candidates[0].device
        if len(candidates) > 1:
            names = ", ".join(candidate.device for candidate in candidates)
            raise RuntimeError(f"multiple STM32 USB CDC candidates found: {names}")
        if time.monotonic() >= deadline:
            if wait_s > 0:
                raise RuntimeError(
                    "timed out waiting for an STM32 USB CDC candidate port; "
                    "check USB enumeration"
                )
            raise RuntimeError(
                "no STM32 USB CDC candidate port found; pass --port after "
                "Windows enumerates the device"
            )
        time.sleep(max(0.0, min(poll_s, deadline - time.monotonic())))


def _decode(data: bytes) -> str:
    return data.decode("utf-8", errors="replace")


def _read_until(
    serial_port: SerialLike,
    deadline: float,
    expected: str | None = None,
) -> str:
    received = bytearray()
    expected_lower = expected.casefold() if expected is not None else None
    while time.monotonic() < deadline:
        waiting = getattr(serial_port, "in_waiting", 0)
        size = max(1, min(int(waiting), 256)) if waiting else 1
        chunk = serial_port.read(size)
        if chunk:
            received.extend(chunk)
            if (
                expected_lower is not None
                and expected_lower in _decode(received).casefold()
            ):
                break
        else:
            time.sleep(0.01)
    return _decode(bytes(received))


def _write_command(serial_port: SerialLike, command: str) -> None:
    payload = f"@{command}\r\n".encode("ascii")
    written = serial_port.write(payload)
    if written != len(payload):
        raise RuntimeError(f"short serial write for @{command}")


def run_cdc_smoke(
    *,
    port: str | None = None,
    baudrate: int = DEFAULT_BAUDRATE,
    timeout_s: float = 5.0,
    banner_wait_s: float = 1.0,
    wait_s: float = 0.0,
    poll_s: float = 0.5,
    port_lister: Callable[[], list[PortInfo]] = list_ports,
    serial_factory: Callable[
        [str, int, float],
        SerialLike,
    ] = _default_serial_factory,
) -> CdcSmokeResult:
    if port is None:
        port = wait_for_stm32_cdc_port(
            wait_s=wait_s,
            poll_s=poll_s,
            port_lister=port_lister,
        )

    serial_port = serial_factory(port, baudrate, min(timeout_s, 0.25))
    try:
        serial_port.reset_output_buffer()
        banner = _read_until(serial_port, time.monotonic() + banner_wait_s)

        _write_command(serial_port, "ping")
        ping_response = _read_until(
            serial_port,
            time.monotonic() + timeout_s,
            "pong",
        )
        if "pong" not in ping_response.casefold():
            raise RuntimeError(f"@ping did not return pong; received {ping_response!r}")

        _write_command(serial_port, "version")
        version_response = _read_until(
            serial_port,
            time.monotonic() + timeout_s,
            "sensor-node firmware",
        )
        if "sensor-node firmware" not in version_response.casefold():
            raise RuntimeError(
                f"@version did not return firmware version; received {version_response!r}"
            )

        return CdcSmokeResult(
            port=port,
            banner=banner,
            ping_response=ping_response,
            version_response=version_response,
        )
    finally:
        serial_port.close()


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="usb-cdc-console-smoke",
        description="Smoke-test the STM32U073 USB CDC text console.",
    )
    parser.add_argument("--port", help="CDC COM port; auto-detected when omitted")
    parser.add_argument("--baudrate", type=int, default=DEFAULT_BAUDRATE)
    parser.add_argument("--timeout-s", type=float, default=5.0)
    parser.add_argument("--banner-wait-s", type=float, default=1.0)
    parser.add_argument(
        "--wait-s",
        type=float,
        default=0.0,
        help="Wait this many seconds for an STM32 CDC port when --port is omitted.",
    )
    parser.add_argument(
        "--poll-s",
        type=float,
        default=0.5,
        help="Polling interval while waiting for an STM32 CDC port.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        result = run_cdc_smoke(
            port=args.port,
            baudrate=args.baudrate,
            timeout_s=args.timeout_s,
            banner_wait_s=args.banner_wait_s,
            wait_s=args.wait_s,
            poll_s=args.poll_s,
        )
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    print(f"port: {result.port}")
    if result.banner:
        print("banner:")
        print(result.banner.rstrip())
    print("ping:")
    print(result.ping_response.rstrip())
    print("version:")
    print(result.version_response.rstrip())
    return 0
