#!/usr/bin/env python3
"""Create a Markdown report for STM32U073 USB CDC acceptance runs."""

from __future__ import annotations

import argparse
import datetime as _dt
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class CommandResult:
    title: str
    command: list[str]
    returncode: int
    stdout: str
    stderr: str


def run_command(title: str, command: list[str], *, timeout_s: int) -> CommandResult:
    try:
        completed = subprocess.run(
            command,
            cwd=ROOT,
            check=False,
            capture_output=True,
            encoding="utf-8",
            errors="replace",
            text=True,
            timeout=timeout_s,
        )
        return CommandResult(
            title=title,
            command=command,
            returncode=completed.returncode,
            stdout=completed.stdout,
            stderr=completed.stderr,
        )
    except subprocess.TimeoutExpired as exc:
        return CommandResult(
            title=title,
            command=command,
            returncode=124,
            stdout=str(exc.stdout or ""),
            stderr=str(exc.stderr or "") + f"\nTimed out after {timeout_s} seconds.",
        )


def build_stlink_command(adapter_speed: int) -> list[str]:
    return [
        "powershell",
        "-NoProfile",
        "-ExecutionPolicy",
        "Bypass",
        "-File",
        "scripts/check_stm32u073_usb_stlink.ps1",
        "-UsbRegisters",
        "-AdapterSpeed",
        str(adapter_speed),
    ]


def build_smoke_command(
    *,
    port: str | None = None,
    wait_s: float = 0.0,
    poll_s: float = 0.5,
) -> list[str]:
    command = ["python", "scripts/usb_cdc_console_smoke.py"]
    if port:
        command.extend(["--port", port])
    if wait_s > 0:
        command.extend(["--wait-s", _format_seconds(wait_s)])
        command.extend(["--poll-s", _format_seconds(poll_s)])
    return command


def _format_seconds(value: float) -> str:
    return str(int(value)) if float(value).is_integer() else str(value)


def classify_results(results: list[CommandResult]) -> str:
    combined = "\n".join(result.stdout + "\n" + result.stderr for result in results)
    if "pong" in combined and "sensor-node firmware" in combined:
        return "PASS: STM32 CDC COM responded to @ping and @version."
    if "no STM32 USB CDC candidate port found" in combined:
        return "BLOCKED: Windows has not enumerated an STM32 CDC COM port."
    if "Windows USB descriptor failure detected" in combined or "VID_0000&PID_0002" in combined:
        return "BLOCKED: host sees USB attach, but device descriptor transfer fails."
    if "Host SETUP traffic reached the MCU" in combined and "SET_ADDRESS" in combined:
        return "BLOCKED: MCU receives SETUP, but enumeration does not reach SET_ADDRESS."
    if any(result.returncode != 0 for result in results):
        return "INCOMPLETE: one or more diagnostic commands failed."
    return "INCOMPLETE: diagnostics ran, but no CDC acceptance result was proven."


def _code_block(text: str) -> str:
    if not text:
        return "_No output._"
    normalized = "\n".join(line.rstrip() for line in text.rstrip().splitlines())
    return "```text\n" + normalized + "\n```"


def format_report(
    results: list[CommandResult],
    *,
    generated_at: _dt.datetime | None = None,
) -> str:
    now = generated_at or _dt.datetime.now(_dt.timezone.utc).astimezone()
    lines = [
        "# STM32U073 USB CDC Acceptance Report",
        "",
        f"- Generated: `{now.isoformat(timespec='seconds')}`",
        f"- Firmware version: `{(ROOT.parents[1] / '固件' / 'VERSION').read_text(encoding='utf-8').strip()}`",
        f"- Result: **{classify_results(results)}**",
        "",
        "## Acceptance Criteria",
        "",
        "- Windows must enumerate the STM32 application as a CDC ACM COM port.",
        "- The firmware must print over USB CDC and respond to text commands.",
        "- `@ping` must return `pong`.",
        "- `@version` must return a `sensor-node firmware ...` line.",
        "",
        "## Commands",
        "",
    ]
    for result in results:
        lines.extend(
            [
                f"### {result.title}",
                "",
                "`" + " ".join(result.command) + "`",
                "",
                f"Return code: `{result.returncode}`",
                "",
                "stdout:",
                "",
                _code_block(result.stdout),
                "",
                "stderr:",
                "",
                _code_block(result.stderr),
                "",
            ]
        )
    lines.extend(
        [
            "## Hardware Check When Blocked",
            "",
            "- Check PA11/PA12 D-/D+ polarity and continuity from MCU to connector.",
            "- Check USB-C CC/Rd wiring, USB ground, connector soldering, ESD parts, and series resistors.",
            "- If MCU trace shows EP0 queued the 18-byte device descriptor, prioritize EP0 IN data reaching the host and host ACK returning to the MCU.",
        ]
    )
    return "\n".join(lines) + "\n"


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run USB CDC diagnostics and write a Markdown acceptance report."
    )
    parser.add_argument(
        "--output",
        type=Path,
        default=Path("usb_cdc_acceptance_report.md"),
        help="Markdown report path. Default: usb_cdc_acceptance_report.md",
    )
    parser.add_argument("--port", help="Explicit STM32 CDC COM port for smoke testing.")
    parser.add_argument("--timeout", type=int, default=60, help="Per-command timeout in seconds.")
    parser.add_argument(
        "--stlink-speed",
        type=int,
        default=950,
        help="OpenOCD ST-LINK adapter speed in kHz for USB register diagnostics. Default: 950.",
    )
    parser.add_argument("--skip-stlink", action="store_true", help="Skip ST-LINK USB register diagnostics.")
    parser.add_argument("--skip-smoke", action="store_true", help="Skip @ping/@version CDC smoke test.")
    parser.add_argument(
        "--cdc-wait-s",
        type=float,
        default=0.0,
        help="Wait this many seconds for a CDC COM port before the smoke test fails.",
    )
    parser.add_argument(
        "--cdc-poll-s",
        type=float,
        default=0.5,
        help="Polling interval while waiting for a CDC COM port.",
    )
    parser.add_argument(
        "--require-pass",
        action="store_true",
        help="Return nonzero unless the report proves @ping and @version passed.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    results: list[CommandResult] = []

    if not args.skip_stlink:
        if args.stlink_speed < 50 or args.stlink_speed > 4000:
            raise SystemExit("--stlink-speed must be between 50 and 4000 kHz")
        results.append(
            run_command(
                "USB/ST-LINK diagnostics",
                build_stlink_command(args.stlink_speed),
                timeout_s=args.timeout,
            )
        )

    if not args.skip_smoke:
        smoke = build_smoke_command(
            port=args.port,
            wait_s=args.cdc_wait_s,
            poll_s=args.cdc_poll_s,
        )
        smoke_timeout = args.timeout + int(max(0.0, args.cdc_wait_s))
        results.append(run_command("USB CDC @ping/@version smoke", smoke, timeout_s=smoke_timeout))

    report = format_report(results)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(report, encoding="utf-8")
    print(f"wrote {args.output}")
    print(classify_results(results))
    if args.require_pass and not classify_results(results).startswith("PASS:"):
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

