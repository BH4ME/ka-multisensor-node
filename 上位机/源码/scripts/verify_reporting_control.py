#!/usr/bin/env python3
"""Exercise live reporting controls and verify asynchronous telemetry.

The test changes only runtime scheduling fields through the existing CONFIG
transaction.  It never enables a module and restores the original CONFIG in a
finally block unless ``--keep-config`` is explicitly requested.

Module values are schedule-dependent: a present CO module configured for a
300-second sample interval is not expected to have a value in every 5-second
telemetry report. Use ``--require-present-fields`` when a strict field check is
appropriate for a dedicated module acceptance image.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, TextIO

REPO_ROOT = Path(__file__).resolve().parents[1]
SCRIPT_ROOT = Path(__file__).resolve().parent
for path in (REPO_ROOT, SCRIPT_ROOT):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from check_peripheral_links import audit as audit_peripheral_links
from host.node_console.cli import _config_json, _status_json, _telemetry_json
from host.node_console.protocol import ModuleId
from host.node_console.serial_client import NodeSerialClient


PRESENCE_FIELDS: dict[int, tuple[str, ...]] = {
    int(ModuleId.BMP585): ("temperature_c", "pressure_pa"),
    int(ModuleId.WS302): ("wind_direction_deg", "wind_speed_mps"),
    int(ModuleId.SPS30): (
        "pm1_0_ug_m3",
        "pm2_5_ug_m3",
        "pm4_0_ug_m3",
        "pm10_ug_m3",
    ),
    int(ModuleId.SDP33): ("sdp33_pressure_pa", "sdp33_temperature_c"),
    int(ModuleId.CO): ("gas_co_ppm",),
    int(ModuleId.NO2): ("gas_no2_ppm",),
    int(ModuleId.SO2): ("gas_so2_ppm",),
    int(ModuleId.EXTRA): ("gas_extra_ppm",),
}


def emit(stream: TextIO, kind: str, **fields: Any) -> None:
    record = {
        "kind": kind,
        "monotonic": round(time.monotonic(), 3),
        **fields,
    }
    line = json.dumps(record, ensure_ascii=False)
    print(line, flush=True)
    stream.write(line + "\n")
    stream.flush()


def runtime_config_values(config: Any) -> dict[str, Any]:
    return {
        "report_interval_s": config.report_interval_s,
        "thp_window_s": config.thp_window_s,
        "thp_sample_period_ms": config.thp_sample_period_ms,
        "ws302_interval_s": config.ws302_interval_s,
        "ws302_module_interval_s": config.modules[int(ModuleId.WS302)].interval_s,
        "lorawan_join_timeout_s": config.lorawan_join_timeout_s,
        "lorawan_ack_timeout_s": config.lorawan_ack_timeout_s,
        "probe_on_boot": config.probe_on_boot,
    }


def wait_for_new_telemetry(
    client: NodeSerialClient,
    after_sequence: int,
    timeout: float,
) -> tuple[Any, float]:
    """Return the first strictly newer telemetry and its host receive time."""

    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(
                f"timed out waiting for telemetry newer than {after_sequence}"
            )
        telemetry = client.read_telemetry(timeout=remaining)
        received_at = time.monotonic()
        if client._sequence_is_newer(telemetry.sequence, after_sequence):
            return telemetry, received_at


def wait_for_idle_status(
    client: NodeSerialClient,
    timeout: float,
    poll_interval: float = 0.05,
) -> Any:
    deadline = time.monotonic() + timeout
    last_status = None
    while time.monotonic() < deadline:
        last_status = client.read_status()
        if not last_status.cycle_active and last_status.power_domain_mask == 0:
            return last_status
        time.sleep(min(poll_interval, max(0.0, deadline - time.monotonic())))
    raise TimeoutError(
        "timed out waiting for an idle scheduler and released power domains"
    ) from None


def evaluate_sample(
    telemetry: dict[str, Any],
    status: dict[str, Any],
    *,
    previous_sequence: int,
    sequence_gap: float | None,
    expected_interval_s: int,
    require_present_fields: bool = False,
) -> dict[str, Any]:
    reasons: list[str] = []
    if telemetry["error_flags"] != 0:
        reasons.append(f"telemetry_error_flags={telemetry['error_flags']}")
    if status["error_flags"] != 0:
        reasons.append(f"status_error_flags={status['error_flags']}")
    if not telemetry["time_valid"]:
        reasons.append("telemetry_time_invalid")
    if not status["time_valid"]:
        reasons.append("status_time_invalid")
    if not telemetry["sequence"] or telemetry["sequence"] <= previous_sequence:
        reasons.append(
            f"sequence_not_new={telemetry['sequence']}<=previous:{previous_sequence}"
        )
    if status["cycle_active"]:
        reasons.append("cycle_active")
    if status["power_domain_mask"] != 0:
        reasons.append(f"power_domain_mask={status['power_domain_mask']}")

    missing_fields: list[str] = []
    presence_mask = int(telemetry["present_modules_mask"])
    for bit, fields in PRESENCE_FIELDS.items():
        if presence_mask & (1 << bit):
            missing_fields.extend(
                field for field in fields if telemetry.get(field) is None
            )
    if missing_fields and require_present_fields:
        reasons.append("missing_fields=" + ",".join(missing_fields))

    interval_bounds = None
    if sequence_gap is not None:
        lower = max(0.5, expected_interval_s * 0.35)
        upper = expected_interval_s * 2.5 + 3.0
        interval_bounds = {"lower_s": lower, "upper_s": upper}
        if not lower <= sequence_gap <= upper:
            reasons.append(
                f"report_gap_out_of_range={sequence_gap:.3f}s"
            )

    return {
        "accepted": not reasons,
        "missing_fields": missing_fields,
        "required_present_fields": require_present_fields,
        "reasons": reasons,
        "previous_sequence": previous_sequence,
        "sequence": telemetry["sequence"],
        "sequence_gap_s": sequence_gap,
        "interval_bounds": interval_bounds,
    }


def reset_target() -> str:
    """Reset and run the STM32 through ST-LINK without writing Flash."""

    reset_script = SCRIPT_ROOT / "reset_stm32u073_openocd.ps1"
    completed = subprocess.run(
        [
            "powershell.exe",
            "-NoProfile",
            "-ExecutionPolicy",
            "Bypass",
            "-File",
            str(reset_script),
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    output = "\n".join(
        part.strip()
        for part in (completed.stdout, completed.stderr)
        if part and part.strip()
    )
    if completed.returncode != 0:
        raise RuntimeError("ST-LINK reset run failed: " + output[-1000:])
    return output


def wait_for_port(port: str, timeout: float = 15.0) -> None:
    """Wait for Windows to re-enumerate the USB CDC port after reset."""

    import serial.tools.list_ports

    deadline = time.monotonic() + timeout
    wanted = port.casefold()
    while time.monotonic() < deadline:
        if any(
            info.device.casefold() == wanted
            for info in serial.tools.list_ports.comports()
        ):
            return
        time.sleep(0.25)
    raise TimeoutError(f"serial port {port} did not re-enumerate after reset")


def reconnect_after_reset(
    client: NodeSerialClient,
    port: str,
    timeout: float = 20.0,
) -> Any:
    """Reconnect after USB re-enumeration and tolerate CDC startup latency."""

    deadline = time.monotonic() + timeout
    last_error: BaseException | None = None
    while time.monotonic() < deadline:
        try:
            wait_for_port(port, timeout=min(1.0, max(0.1, deadline - time.monotonic())))
            return client.connect()
        except Exception as exc:
            last_error = exc
            client.close()
            time.sleep(0.25)
    if last_error is not None:
        raise TimeoutError(
            f"node did not complete protocol handshake on {port} after reset"
        ) from last_error
    raise TimeoutError(f"node did not reconnect on {port} after reset")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--count", type=int, default=3)
    parser.add_argument("--report-interval-s", type=int, default=5)
    parser.add_argument("--thp-window-s", type=int, default=1)
    parser.add_argument("--thp-sample-period-ms", type=int, default=1000)
    parser.add_argument("--telemetry-timeout", type=float, default=30.0)
    parser.add_argument("--settle-timeout", type=float, default=8.0)
    parser.add_argument(
        "--persist",
        action="store_true",
        help="persist the temporary runtime configuration before testing",
    )
    parser.add_argument(
        "--reset-after-persist",
        action="store_true",
        help=(
            "close COM, reset the target through ST-LINK, and read CONFIG back; "
            "requires --persist"
        ),
    )
    parser.add_argument(
        "--require-present-fields",
        action="store_true",
        help="fail a cycle when any physically-present module field is invalid",
    )
    parser.add_argument(
        "--keep-config",
        action="store_true",
        help="leave the test configuration applied after the run",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if (
        args.count <= 0
        or args.report_interval_s <= 0
        or args.thp_window_s <= 0
        or args.thp_sample_period_ms <= 0
        or args.telemetry_timeout <= 0
        or args.settle_timeout <= 0
    ):
        raise SystemExit("count, timing values, and timeouts must be positive")
    if args.reset_after_persist and not args.persist:
        raise SystemExit("--reset-after-persist requires --persist")
    if args.output.exists():
        raise SystemExit(f"refusing to overwrite {args.output}")
    args.output.parent.mkdir(parents=True, exist_ok=True)

    audit_result = audit_peripheral_links()
    with args.output.open("x", encoding="utf-8", newline="\n") as stream:
        emit(stream, "peripheral_link_audit", **audit_result)
        if not audit_result["ok"]:
            emit(stream, "result", accepted=False, reason="peripheral_link_audit")
            return 1

        results: list[dict[str, Any]] = []
        changed = False
        original_config = None
        accepted = False
        try:
            with NodeSerialClient(args.port, response_timeout=8.0) as client:
                try:
                    baseline = client.connect()
                    original_config = deepcopy(baseline.config)
                    emit(
                        stream,
                        "baseline",
                        config=_config_json(baseline.config),
                        status=_status_json(baseline.status),
                        runtime=runtime_config_values(baseline.config),
                    )

                    changed = True
                    applied = client.update_runtime_config(
                        report_interval_s=args.report_interval_s,
                        thp_window_s=args.thp_window_s,
                        thp_sample_period_ms=args.thp_sample_period_ms,
                        persist=args.persist,
                    )
                    expected_runtime = {
                        **runtime_config_values(original_config),
                        "report_interval_s": args.report_interval_s,
                        "thp_window_s": args.thp_window_s,
                        "thp_sample_period_ms": args.thp_sample_period_ms,
                    }
                    actual_runtime = runtime_config_values(applied.config)
                    runtime_readback_ok = all(
                        actual_runtime[key] == value
                        for key, value in expected_runtime.items()
                    )
                    emit(
                        stream,
                        "runtime_config_readback",
                        requested=expected_runtime,
                        actual=actual_runtime,
                        accepted=runtime_readback_ok,
                        persisted=args.persist,
                    )

                    if args.reset_after_persist and runtime_readback_ok:
                        client.close()
                        reset_output = reset_target()
                        restarted = reconnect_after_reset(client, args.port)
                        persisted_runtime = runtime_config_values(
                            restarted.config
                        )
                        persisted_readback_ok = all(
                            persisted_runtime[key] == value
                            for key, value in expected_runtime.items()
                        )
                        emit(
                            stream,
                            "persisted_config_readback",
                            requested=expected_runtime,
                            actual=persisted_runtime,
                            accepted=persisted_readback_ok,
                            reset_output=reset_output[-1000:],
                        )
                        runtime_readback_ok = (
                            runtime_readback_ok and persisted_readback_ok
                        )

                    requested_epoch = int(time.time())
                    time_status = client.set_time_and_readback(requested_epoch)
                    time_json = _status_json(time_status)
                    time_readback_ok = (
                        time_status.time_valid
                        and abs(int(time_status.epoch_s) - requested_epoch) <= 2
                    )
                    emit(
                        stream,
                        "time_readback",
                        requested_epoch_s=requested_epoch,
                        status=time_json,
                        accepted=time_readback_ok,
                    )

                    if runtime_readback_ok and time_readback_ok:
                        previous_sequence = baseline.status.time_sequence
                        if client.last_telemetry is not None and client._sequence_is_newer(
                            client.last_telemetry.sequence, previous_sequence
                        ):
                            previous_sequence = client.last_telemetry.sequence
                        previous_received_at: float | None = None
                        for cycle in range(1, args.count + 1):
                            telemetry, received_at = wait_for_new_telemetry(
                                client,
                                previous_sequence,
                                args.telemetry_timeout,
                            )
                            received_at_utc = datetime.now(timezone.utc)
                            telemetry_json = _telemetry_json(
                                telemetry,
                                received_at=received_at_utc,
                            )
                            status = wait_for_idle_status(
                                client, args.settle_timeout
                            )
                            status_json = _status_json(status)
                            gap = (
                                None
                                if previous_received_at is None
                                else received_at - previous_received_at
                            )
                            evaluation = evaluate_sample(
                                telemetry_json,
                                status_json,
                                previous_sequence=previous_sequence,
                                sequence_gap=gap,
                                expected_interval_s=args.report_interval_s,
                                require_present_fields=args.require_present_fields,
                            )
                            results.append(evaluation)
                            emit(
                                stream,
                                "telemetry",
                                cycle=cycle,
                                received_at=round(received_at, 3),
                                telemetry=telemetry_json,
                                status=status_json,
                                evaluation=evaluation,
                            )
                            previous_sequence = telemetry.sequence
                            previous_received_at = received_at

                    accepted = bool(
                        runtime_readback_ok
                        and time_readback_ok
                        and len(results) == args.count
                        and all(result["accepted"] for result in results)
                    )
                finally:
                    if changed and original_config is not None and not args.keep_config:
                        restore_persist = (
                            True
                            if args.reset_after_persist
                            else args.persist or not baseline.status.config_dirty
                        )
                        try:
                            client.write_config(
                                original_config,
                                persist=restore_persist,
                            )
                            restored = client.sync_state()
                            restore_reset_output = None
                            if args.reset_after_persist:
                                client.close()
                                restore_reset_output = reset_target()
                                restored = reconnect_after_reset(
                                    client, args.port
                                )
                            emit(
                                stream,
                                "restore",
                                accepted=True,
                                persisted=restore_persist,
                                runtime=runtime_config_values(restored.config),
                                status=_status_json(restored.status),
                                reset_after_persist=args.reset_after_persist,
                                reset_output=(
                                    restore_reset_output[-1000:]
                                    if restore_reset_output is not None
                                    else None
                                ),
                            )
                        except Exception as exc:
                            emit(stream, "restore", accepted=False, error=repr(exc))
                            accepted = False
        except Exception as exc:
            emit(stream, "error", error=repr(exc))
            accepted = False

        emit(
            stream,
            "result",
            accepted=bool(accepted),
            cycles=len(results),
            restored=not args.keep_config,
        )
        return 0 if accepted else 1


if __name__ == "__main__":
    raise SystemExit(main())
