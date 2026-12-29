#!/usr/bin/env python3
"""Check the CubeMX contract required by the STM32U073 LPTIM1 STOP2 adapter."""

from __future__ import annotations

import argparse
import json
from pathlib import Path


class ContractError(Exception):
    pass


def parse_ioc(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    for raw_line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip()
    return values


def first_value(ioc: dict[str, str], *keys: str) -> str:
    for key in keys:
        if ioc.get(key):
            return ioc[key]
    return ""


def enabled_ip(ioc: dict[str, str], name: str) -> bool:
    return any(key.startswith("Mcu.IP") and value == name for key, value in ioc.items())


def parse_int(value: str) -> int | None:
    try:
        return int(value, 0)
    except (TypeError, ValueError):
        try:
            return int(value, 10)
        except (TypeError, ValueError):
            return None


def check(path: Path) -> dict[str, object]:
    ioc = parse_ioc(path)
    if not enabled_ip(ioc, "LPTIM1"):
        return {
            "status": "NOT_CONFIGURED",
            "messages": [
                "LPTIM1 is not enabled in Mcu.IP*; STOP2 remains on the safe fallback"
            ],
        }

    errors: list[str] = []
    clock_source = first_value(
        ioc,
        "RCC.LPTIM1ClockSelection",
        "RCC.LPTIM1ClockSource",
        "RCC.LPTIM1Clock",
    )
    if clock_source not in {
        "RCC_LPTIM1CLKSOURCE_LSI",
        "RCC_LPTIM1CLKSOURCE_LSE",
    }:
        errors.append("RCC.LPTIM1ClockSelection must be LSI or LSE")

    oscillator_key = (
        "RCC.LSIState"
        if clock_source == "RCC_LPTIM1CLKSOURCE_LSI"
        else "RCC.LSEState"
    )
    if ioc.get(oscillator_key) not in {
        "RCC_LSI_ON",
        "RCC_LSE_ON",
    }:
        errors.append(f"{oscillator_key} must be enabled")

    if first_value(ioc, "LPTIM1.Clock.Source") != (
        "LPTIM_CLOCKSOURCE_APBCLOCK_LPOSC"
    ):
        errors.append("LPTIM1 must use the internal low-power oscillator clock path")
    if first_value(ioc, "LPTIM1.CounterSource") != "LPTIM_COUNTERSOURCE_INTERNAL":
        errors.append("LPTIM1.CounterSource must be internal")
    if first_value(ioc, "LPTIM1.Trigger.Source") != "LPTIM_TRIGSOURCE_SOFTWARE":
        errors.append("LPTIM1.Trigger.Source must be software")
    if parse_int(first_value(ioc, "LPTIM1.Period")) != 0xFFFF:
        errors.append("LPTIM1.Period must be 0xFFFF")
    if first_value(ioc, "LPTIM1.Clock.Prescaler") not in {
        "LPTIM_PRESCALER_DIV1",
        "LPTIM_PRESCALER_DIV2",
        "LPTIM_PRESCALER_DIV4",
        "LPTIM_PRESCALER_DIV8",
        "LPTIM_PRESCALER_DIV16",
        "LPTIM_PRESCALER_DIV32",
        "LPTIM_PRESCALER_DIV64",
        "LPTIM_PRESCALER_DIV128",
    }:
        errors.append("LPTIM1.Clock.Prescaler is missing or invalid")

    irq = ioc.get("NVIC.TIM6_DAC_LPTIM1_IRQn", "")
    if not irq.lower().startswith("true"):
        errors.append("TIM6_DAC_LPTIM1_IRQn must be enabled")

    # CubeMX does not serialize the APBSMENR1 sleep-gate bit in a stable
    # cross-version key. Keep an explicit project contract line so a binding
    # review can prove that MX_LPTIM1_MspInit enables it.
    sleep_gate = first_value(
        ioc,
        "LPTIM1.SleepClockEnabled",
        "RCC.LPTIM1SleepClockEnabled",
    )
    if sleep_gate.lower() != "true":
        errors.append("LPTIM1.SleepClockEnabled=true is required")

    if errors:
        return {"status": "INVALID", "errors": errors}
    return {
        "status": "READY",
        "messages": [
            "LPTIM1 uses an enabled LSI/LSE source",
            "LPTIM1 internal counter and software trigger are configured",
            "TIM6_DAC_LPTIM1_IRQn is enabled",
            "LPTIM1 sleep clock contract is explicit",
        ],
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("ioc", type=Path)
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    try:
        result = check(args.ioc.resolve())
    except (OSError, ValueError, ContractError) as exc:
        result = {"status": "ERROR", "error": str(exc)}
    if args.json:
        print(json.dumps(result, ensure_ascii=True))
    else:
        print(f"STOP2 LPTIM1: {result['status']}")
        for key in ("messages", "errors"):
            for item in result.get(key, []):
                print(f"- {item}")
        if "error" in result:
            print(f"- {result['error']}")
    return 0 if result["status"] in {"NOT_CONFIGURED", "READY"} else 1


if __name__ == "__main__":
    raise SystemExit(main())
