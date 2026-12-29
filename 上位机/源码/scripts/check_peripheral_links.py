#!/usr/bin/env python3
"""Audit that every peripheral driver is present in every firmware target."""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
FIRMWARE = ROOT.parents[1] / "固件"
SOURCE_MANIFESTS = (
    FIRMWARE / "CMakeLists.txt",
    FIRMWARE / "board" / "stm32u073" / "cubemx" / "CMakeLists.txt",
)
EXPECTED_SOURCES = (
    "bmp585.c",
    "sht40.c",
    "ws302_modbus.c",
    "sps30.c",
    "sdp33.c",
    "gas_module.c",
    "bq25798.c",
    "max17205.c",
    "rak3172_at.c",
    "rak3172_lorawan.c",
    "nor_flash.c",
    "internal_flash.c",
    "mx25r6435.c",
    "power_manager.c",
    "debug_service.c",
)
NODE_CALLS = {
    "bmp585.c": ("bmp585_init", "bmp585_read"),
    "sht40.c": ("sht40_init", "sht40_read"),
    "ws302_modbus.c": ("ws302_read",),
    "sps30.c": ("sps30_init", "sps30_start", "sps30_read", "sps30_stop"),
    "sdp33.c": ("sdp33_init", "sdp33_start", "sdp33_read", "sdp33_stop"),
    "gas_module.c": ("gas_module_poll_managed", "gas_module_select_channel_managed"),
    # Runtime battery telemetry is intentionally disabled. Keep the product
    # audit focused on the charger/gauge initialization and LiFePO4 setup that
    # remain part of every firmware target.
    "bq25798.c": ("bq25798_init", "bq25798_apply_lifepo4_2s"),
    "max17205.c": ("max17205_init", "max17205_configure_2s_direct"),
    "nor_flash.c": ("nor_flash_init", "nor_flash_append", "nor_flash_save_config"),
    "internal_flash.c": ("internal_flash_log_init", "internal_flash_log_append"),
    "mx25r6435.c": ("mx25r6435_init", "mx25r6435_probe"),
    "power_manager.c": ("power_manager_init", "power_manager_disable"),
    "debug_service.c": ("debug_service_init", "debug_service_poll"),
}


def audit() -> dict[str, object]:
    errors: list[str] = []
    manifests: dict[str, list[str]] = {}
    for manifest in SOURCE_MANIFESTS:
        text = manifest.read_text(encoding="utf-8")
        missing = [source for source in EXPECTED_SOURCES if source not in text]
        manifests[str(manifest.relative_to(FIRMWARE))] = missing
        errors.extend(
            f"{manifest.relative_to(FIRMWARE)} is missing {source}"
            for source in missing
        )

    node_app_text = (FIRMWARE / "src" / "node_app.c").read_text(
        encoding="utf-8"
    )
    call_gaps = {
        source: [symbol for symbol in symbols if symbol not in node_app_text]
        for source, symbols in NODE_CALLS.items()
    }
    for source, symbols in call_gaps.items():
        errors.extend(f"node_app.c does not reference {symbol} ({source})" for symbol in symbols)

    board_text = (FIRMWARE / "board" / "stm32u073" / "stm32u073_board.c").read_text(
        encoding="utf-8"
    )
    if "rak3172_lorawan_attach_hal" not in board_text:
        errors.append("STM32U073 board does not attach the RAK3172 adapter")

    protocol_text = (ROOT / "host" / "node_console" / "protocol.py").read_text(
        encoding="utf-8"
    )
    for module in ("BMP585", "WS302", "SPS30", "SDP33", "CO", "NO2", "SO2", "EXTRA"):
        if f"{module} =" not in protocol_text:
            errors.append(f"host protocol is missing ModuleId.{module}")

    return {
        "ok": not errors,
        "expected_sources": list(EXPECTED_SOURCES),
        "manifests": manifests,
        "node_call_gaps": call_gaps,
        "errors": errors,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--json", action="store_true", help="emit machine-readable JSON")
    args = parser.parse_args()
    result = audit()
    if args.json:
        print(json.dumps(result, ensure_ascii=False, indent=2))
    elif result["ok"]:
        print(f"peripheral link audit: PASS ({len(EXPECTED_SOURCES)} drivers)")
    else:
        for error in result["errors"]:
            print(f"ERROR: {error}", file=sys.stderr)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())

