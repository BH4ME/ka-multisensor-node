"""Contract tests for the sensor-node host protocol.

These tests intentionally use explicit, non-default values.  That makes a
field-order or width change visible instead of allowing two matching
encode/decode implementations to hide the regression.
"""

import struct
import inspect
import tempfile
import unittest
from unittest import mock
import queue
import threading
import time
import json
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace

from host.node_console.cli import (
    _config_json,
    main,
    _status_json,
    _telemetry_json,
    build_parser,
)
from host.node_console.gui import (
    MODULE_POWER_DOMAINS,
    NodeConsoleApp,
    NodeConsoleController,
    _create_app_key_entry,
    _single_module_schedule_change,
    config_from_form,
    module_table_rows,
    parse_key_hex,
    status_display,
    telemetry_display,
)
from host.node_console.log import (
    SESSION_LOG_FORMAT,
    TELEMETRY_LOG_FIELDS,
    SessionLogWriter,
    TelemetryLogWriter,
)
from host.node_console.protocol import (
    ACK_PAYLOAD_BYTES,
    COMMAND_PAYLOAD_BYTES,
    CONFIG_FORMAT_VERSION,
    CONFIG_PAYLOAD_BYTES,
    FLAG_ENCRYPTED,
    FRAME_CRC_BYTES,
    FRAME_AUTH_BYTES,
    FRAME_HEADER_BYTES,
    LOG_PAGE_HEADER_BYTES,
    LOG_PAGE_MAX_RECORD_BYTES,
    MAX_PAYLOAD_BYTES,
    MAX_MODULE_ACTIVE_MS,
    MAX_MODULE_WARMUP_MS,
    MIN_CHARGE_CURRENT_MA,
    MIN_INPUT_CURRENT_MA,
    MAX_CHARGE_CURRENT_MA,
    MAX_INPUT_CURRENT_MA,
    MAX_INTERVAL_S,
    MAX_THP_WINDOW_S,
    MAX_SAMPLE_PERIOD_MS,
    MAX_LORAWAN_JOIN_TIMEOUT_S,
    MAX_LORAWAN_ACK_TIMEOUT_S,
    ERROR_FUEL_GAUGE_FLAG,
    STATUS_FUEL_GAUGE_FLAGS,
    TELEMETRY_PAYLOAD_BYTES,
    STATUS_PAYLOAD_BYTES,
    Ack,
    CommandId,
    Config,
    Frame,
    LogPage,
    LogReadRequest,
    LogSource,
    MessageType,
    ModuleId,
    ModuleSchedule,
    NodeCommand,
    ProtocolError,
    Status,
    Value,
    crc16,
    decode_command,
    decode_config,
    decode_frame,
    decode_ack,
    decode_log_page,
    decode_log_read_request,
    decode_status,
    decode_telemetry,
    encode_ack,
    encode_command,
    encode_config,
    encode_frame,
    encode_log_page,
    encode_log_read_request,
    encode_telemetry,
    encode_status,
    Telemetry,
    merge_telemetry,
    validate_config,
)
from host.node_console.serial_client import (
    DEFAULT_STARTUP_TIMEOUT,
    LogReadResult,
    NodeSerialClient,
    NodeState,
    SampleResult,
)
from host.node_console.lorawan_fragment import (
    FragmentReassembler,
    encode_fragments,
    fragment_count,
)
from host.node_console.serial_client import PortInfo
from host.node_console.cdc_smoke import (
    find_stm32_cdc_ports,
    main as cdc_smoke_main,
    run_cdc_smoke,
    wait_for_stm32_cdc_port,
)


class FakeSerial:
    """Small pyserial-compatible stream used by transport contract tests."""

    def __init__(self, incoming: bytes = b""):
        self.incoming = bytearray(incoming)
        self.writes: list[bytes] = []
        self.is_open = True
        self.timeout = 0.001

    @property
    def in_waiting(self) -> int:
        return len(self.incoming)

    def read(self, size: int = 1) -> bytes:
        count = min(max(1, size), len(self.incoming))
        data = bytes(self.incoming[:count])
        del self.incoming[:count]
        return data

    def write(self, data: bytes) -> int:
        self.writes.append(bytes(data))
        return len(data)

    def flush(self) -> None:
        return None

    def reset_input_buffer(self) -> None:
        self.incoming.clear()

    def reset_output_buffer(self) -> None:
        return None

    def close(self) -> None:
        self.is_open = False


def ack_frame(
    device_id: int,
    sequence: int,
    request_type: MessageType,
    *,
    request_sequence: int = 1,
    success: bool = True,
    error_code: int = 0,
) -> bytes:
    payload = encode_ack(
        Ack(
            original_message_type=request_type,
            success=success,
            error_code=error_code,
            request_sequence=request_sequence,
        )
    )
    return encode_frame(
        Frame(MessageType.ACK if success else MessageType.NACK,
              device_id, sequence, payload)
    )


def attach_fake_serial(client: NodeSerialClient, incoming: bytes) -> FakeSerial:
    fake = FakeSerial(incoming)
    client._serial = fake
    return fake


def wait_for_controller_event(
    events: queue.Queue,
    kind: str,
    *,
    timeout: float = 1.0,
):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            event = events.get(timeout=0.01)
        except queue.Empty:
            continue
        if event.kind == "error":
            raise AssertionError(f"controller emitted error: {event.payload}")
        if event.kind == kind:
            return event
    raise AssertionError(f"timed out waiting for controller event {kind!r}")


class SensorNodeConsoleProtocolTests(unittest.TestCase):
    def test_lorawan_fragments_reassemble_out_of_order_and_duplicate(self):
        original = bytes((index * 13 + 7) & 0xFF for index in range(170))
        fragments = encode_fragments(0x12345678, original)

        self.assertEqual(fragment_count(original), 6)
        self.assertEqual(len(fragments), 6)
        self.assertTrue(all(len(fragment) <= 46 for fragment in fragments))

        reassembler = FragmentReassembler()
        output = None
        for now_ms, index in enumerate((3, 0, 5, 1, 3, 2, 4), start=100):
            result = reassembler.accept(fragments[index], now_ms=now_ms)
            if index == 4:
                output = result
            elif index != 4:
                self.assertIsNone(result)
        self.assertEqual(output, original)

    def test_lorawan_fragment_legacy_payload_and_timeout(self):
        legacy = b"\xA5\x5A\x04\x08\x00"
        reassembler = FragmentReassembler()
        self.assertEqual(reassembler.accept(legacy, now_ms=0), legacy)

        original = bytes([0xA5]) * 70
        fragments = encode_fragments(9, original)
        self.assertIsNone(reassembler.accept(fragments[0], now_ms=1))
        self.assertIsNone(
            reassembler.accept(fragments[1], now_ms=120_001)
        )

    def test_lorawan_fragment_rejects_malformed_and_conflicting_duplicate(self):
        original = bytes([0x11]) * 70
        fragment = bytearray(encode_fragments(1, original)[0])
        reassembler = FragmentReassembler()

        bad_version = bytearray(fragment)
        bad_version[2] = 2
        with self.assertRaises(ProtocolError):
            reassembler.accept(bytes(bad_version), now_ms=0)

        self.assertIsNone(reassembler.accept(bytes(fragment), now_ms=1))
        fragment[-1] ^= 0xFF
        with self.assertRaises(ProtocolError):
            reassembler.accept(bytes(fragment), now_ms=2)

    def test_log_page_uses_the_20_byte_wire_header(self):
        self.assertEqual(LOG_PAGE_HEADER_BYTES, 20)
        self.assertEqual(
            LOG_PAGE_MAX_RECORD_BYTES,
            MAX_PAYLOAD_BYTES - LOG_PAGE_HEADER_BYTES,
        )

        page = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=0x10203040,
            sequence=0x50607080,
            timestamp_or_sequence=0x90A0B0C0,
            record_type=0x1234,
            payload=bytes(range(LOG_PAGE_MAX_RECORD_BYTES)),
        )
        payload = encode_log_page(page)

        self.assertEqual(len(payload), MAX_PAYLOAD_BYTES)
        self.assertEqual(decode_log_page(payload), page)

    def test_usb_cdc_smoke_selects_stm32_cdc_not_stlink(self):
        ports = [
            PortInfo("COM1", "Communications Port", r"ACPI\PNP0501"),
            PortInfo("COM5", "STM32 STLink", r"USB\VID_0483&PID_3748"),
            PortInfo("COM9", "STM32 Virtual ComPort", r"USB\VID_0483&PID_5740"),
        ]
        self.assertEqual(
            [port.device for port in find_stm32_cdc_ports(ports)],
            ["COM9"],
        )

    def test_usb_cdc_smoke_sends_ping_and_version(self):
        class ConsoleSerial(FakeSerial):
            def write(self, data: bytes) -> int:
                result = super().write(data)
                if data == b"@ping\r\n":
                    self.incoming.extend(b"pong\r\n")
                elif data == b"@version\r\n":
                    self.incoming.extend(b"sensor-node firmware v2.8\r\n")
                return result

        fake = ConsoleSerial(b"sensor-node USB CDC ready v2.8 board=KA_v2.8\r\n")

        def factory(port: str, baudrate: int, timeout: float):
            self.assertEqual(port, "COM9")
            self.assertEqual(baudrate, 115200)
            self.assertGreater(timeout, 0)
            return fake

        result = run_cdc_smoke(
            port="COM9",
            timeout_s=0.2,
            banner_wait_s=0.01,
            serial_factory=factory,
        )
        self.assertEqual(result.port, "COM9")
        self.assertIn("USB CDC ready", result.banner)
        self.assertIn("pong", result.ping_response)
        self.assertIn("firmware v2.8", result.version_response)
        self.assertEqual(fake.writes, [b"@ping\r\n", b"@version\r\n"])

    def test_usb_cdc_smoke_waits_for_late_stm32_cdc_port(self):
        calls = 0

        def lister():
            nonlocal calls
            calls += 1
            if calls == 1:
                return [PortInfo("COM5", "STM32 STLink", r"USB\VID_0483&PID_3748")]
            return [PortInfo("COM9", "STM32 Virtual ComPort", r"USB\VID_0483&PID_5740")]

        self.assertEqual(
            wait_for_stm32_cdc_port(wait_s=0.2, poll_s=0.0, port_lister=lister),
            "COM9",
        )
        self.assertEqual(calls, 2)

    def test_usb_cdc_smoke_cli_reports_missing_port_without_traceback(self):
        output = []
        errors = []
        with mock.patch(
            "host.node_console.cdc_smoke.run_cdc_smoke",
            side_effect=RuntimeError(
                "no STM32 USB CDC candidate port found; pass --port after "
                "Windows enumerates the device"
            ),
        ):
            with mock.patch("builtins.print") as fake_print:
                fake_print.side_effect = (
                    lambda *args, **kwargs: (
                        errors if kwargs.get("file") is not None else output
                    ).append(" ".join(str(arg) for arg in args))
                )
                exit_code = cdc_smoke_main([])

        self.assertEqual(exit_code, 1)
        self.assertEqual(output, [])
        self.assertEqual(
            errors,
            [
                "error: no STM32 USB CDC candidate port found; pass --port "
                "after Windows enumerates the device"
            ],
        )

    def test_log_page_end_marker_round_trip_has_no_record(self):
        page = LogPage(
            source=LogSource.INTERNAL_FLASH,
            end_of_log=True,
            next_cursor=0xFFFFFFFF,
        )

        payload = encode_log_page(page)

        self.assertEqual(len(payload), LOG_PAGE_HEADER_BYTES)
        self.assertEqual(decode_log_page(payload), page)

    def test_ack_round_trip_includes_request_sequence(self):
        payload = encode_ack(
            Ack(
                original_message_type=MessageType.CONFIG,
                success=True,
                request_sequence=0xA1B2C3D4,
            )
        )

        self.assertEqual(len(payload), ACK_PAYLOAD_BYTES)
        self.assertEqual(decode_ack(payload).request_sequence, 0xA1B2C3D4)

    def test_ack_decode_rejects_inconsistent_success_and_error(self):
        success_payload = bytearray(
            encode_ack(
                Ack(
                    original_message_type=MessageType.COMMAND,
                    success=True,
                )
            )
        )
        success_payload[2] = 1
        with self.assertRaises(ProtocolError):
            decode_ack(bytes(success_payload))

        failure_payload = bytearray(
            encode_ack(
                Ack(
                    original_message_type=MessageType.COMMAND,
                    success=False,
                    error_code=7,
                )
            )
        )
        failure_payload[2] = 0
        with self.assertRaises(ProtocolError):
            decode_ack(bytes(failure_payload))

    def test_config_round_trip_preserves_all_fields(self):
        config = Config(
            format_version=CONFIG_FORMAT_VERSION,
            report_interval_s=61,
            thp_window_s=10,
            thp_sample_period_ms=250,
            ws302_interval_s=120,
            lorawan_join_timeout_s=31,
            lorawan_ack_timeout_s=6,
            probe_on_boot=False,
            device_id=bytes.fromhex("0123456789ABCDEF"),
            app_key=bytes(range(32)),
            app_key_valid=True,
            battery_cells=2,
            battery_chemistry=1,
            charge_voltage_mv=7300,
            charge_current_ma=875,
            input_current_ma=1450,
            modules=[
                ModuleSchedule(
                    enabled=index % 2 == 0,
                    interval_s=120 if index == int(ModuleId.WS302) else 100 + index,
                    warmup_ms=2000 + index,
                    active_ms=3000 + index,
                    uart_channel=index % 4,
                )
                for index in range(8)
            ],
        )

        payload = encode_config(config)

        self.assertEqual(len(payload), CONFIG_PAYLOAD_BYTES)
        self.assertEqual(decode_config(payload), config)

    def test_config_defaults_match_firmware_and_encode(self):
        config = Config()

        payload = encode_config(config)
        decoded = decode_config(payload)

        self.assertEqual(decoded, config)
        self.assertEqual(
            [
                (
                    module.enabled,
                    module.interval_s,
                    module.warmup_ms,
                    module.active_ms,
                    module.uart_channel,
                )
                for module in config.modules
            ],
            [
                (True, 60, 0, 10000, 0),
                (True, 60, 500, 500, 0),
                (True, 300, 3000, 1000, 0),
                (True, 60, 100, 500, 0),
                (False, 300, 0, 1000, 0),
                (True, 300, 500, 1000, 1),
                (True, 300, 500, 1000, 2),
                (False, 300, 0, 1000, 3),
            ],
        )

    def test_config_validation_enforces_all_firmware_numeric_boundaries(self):
        base = Config()
        boundaries = (
            ("report_interval_s", 1, MAX_INTERVAL_S),
            ("thp_window_s", 1, MAX_THP_WINDOW_S),
            ("thp_sample_period_ms", 1, MAX_SAMPLE_PERIOD_MS),
            ("ws302_interval_s", 1, MAX_INTERVAL_S),
            ("lorawan_join_timeout_s", 1, MAX_LORAWAN_JOIN_TIMEOUT_S),
            ("lorawan_ack_timeout_s", 1, MAX_LORAWAN_ACK_TIMEOUT_S),
            ("charge_voltage_mv", 7000, 7400),
            ("charge_current_ma", MIN_CHARGE_CURRENT_MA, MAX_CHARGE_CURRENT_MA),
            ("input_current_ma", MIN_INPUT_CURRENT_MA, MAX_INPUT_CURRENT_MA),
        )
        for field, minimum, maximum in boundaries:
            with self.subTest(field=field):
                low = deepcopy(base)
                setattr(low, field, minimum)
                if field == "ws302_interval_s":
                    low.modules[int(ModuleId.WS302)].interval_s = minimum
                validate_config(low)
                high = deepcopy(base)
                setattr(high, field, maximum)
                if field == "ws302_interval_s":
                    high.modules[int(ModuleId.WS302)].interval_s = maximum
                validate_config(high)
                below = deepcopy(base)
                setattr(below, field, minimum - 1)
                if field == "ws302_interval_s":
                    below.modules[int(ModuleId.WS302)].interval_s = minimum - 1
                with self.assertRaises(ProtocolError):
                    validate_config(below)
                above = deepcopy(base)
                setattr(above, field, maximum + 1)
                if field == "ws302_interval_s":
                    above.modules[int(ModuleId.WS302)].interval_s = maximum + 1
                with self.assertRaises(ProtocolError):
                    validate_config(above)

        for field, minimum, maximum in (
            ("warmup_ms", 0, MAX_MODULE_WARMUP_MS),
            ("active_ms", 1, MAX_MODULE_ACTIVE_MS),
        ):
            with self.subTest(field=field):
                low = deepcopy(base)
                setattr(low.modules[0], field, minimum)
                validate_config(low)
                high = deepcopy(base)
                setattr(high.modules[0], field, maximum)
                validate_config(high)
                invalid = deepcopy(base)
                setattr(invalid.modules[0], field, maximum + 1)
                with self.assertRaises(ProtocolError):
                    validate_config(invalid)

    def test_config_from_form_updates_pmic_fields(self):
        base = Config()
        updated = config_from_form(
            base,
            global_values={
                "charge_voltage_mv": "7400",
                "charge_current_ma": "5000",
                "input_current_ma": "3300",
            },
        )
        self.assertEqual(updated.charge_voltage_mv, 7400)
        self.assertEqual(updated.charge_current_ma, 5000)
        self.assertEqual(updated.input_current_ma, 3300)

    def test_status_round_trip_hides_battery_values(self):
        status = Status(
            firmware_version_major=2,
            firmware_version_minor=8,
            firmware_version_patch=0,
            device_id=0xEFCDAB8967452301,
            present_modules_mask=0xA5A5A5A5,
            status_flags=0x11223344,
            error_flags=0x55667788,
            config_dirty=True,
            lorawan_joined=True,
            lorawan_uplink_ok=False,
            time_valid=True,
            time_sequence=0x10203040,
            tx_sequence=0x50607080,
            battery_mv=Value(True, 6421),
            battery_ma=Value(False, -37),
            battery_soc_permille=Value(True, 873),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
            epoch_s=0x0102030405060708,
            cycle_active=True,
            power_domain_mask=0x05,
        )

        payload = encode_status(status)

        self.assertEqual(len(payload), STATUS_PAYLOAD_BYTES)
        decoded = decode_status(payload)
        self.assertEqual(decoded.battery_mv, Value(False, 0))
        self.assertEqual(decoded.battery_ma, Value(False, 0))
        self.assertEqual(decoded.battery_soc_permille, Value(False, 0))
        self.assertEqual(decoded.battery_rep_cap_mah, Value(False, 0))
        self.assertEqual(decoded.battery_full_cap_rep_mah, Value(False, 0))
        self.assertEqual(
            decoded.status_flags,
            status.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        )
        self.assertEqual(
            decoded.error_flags,
            status.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        )
        legacy_payload = bytearray(payload)
        struct.pack_into("<?i", legacy_payload, 35, True, 7300)
        struct.pack_into("<?i", legacy_payload, 40, True, -125)
        struct.pack_into("<?i", legacy_payload, 45, True, 812)
        struct.pack_into("<?i", legacy_payload, 60, True, 1200)
        struct.pack_into("<?i", legacy_payload, 65, True, 1500)
        struct.pack_into(
            "<I",
            legacy_payload,
            15,
            status.status_flags | STATUS_FUEL_GAUGE_FLAGS,
        )
        struct.pack_into(
            "<I",
            legacy_payload,
            19,
            status.error_flags | ERROR_FUEL_GAUGE_FLAG,
        )
        legacy_decoded = decode_status(bytes(legacy_payload))
        self.assertEqual(legacy_decoded.battery_mv, Value(False, 0))
        self.assertEqual(legacy_decoded.battery_soc_permille, Value(False, 0))
        self.assertEqual(
            legacy_decoded.status_flags,
            status.status_flags & ~STATUS_FUEL_GAUGE_FLAGS,
        )
        self.assertEqual(
            legacy_decoded.error_flags,
            status.error_flags & ~ERROR_FUEL_GAUGE_FLAG,
        )

    def test_module_table_exposes_schematic_power_domains(self):
        rows = module_table_rows(Config())
        domains = {row["module"]: row["power_domain"] for row in rows}

        self.assertEqual(
            domains[ModuleId.BMP585],
            MODULE_POWER_DOMAINS[ModuleId.BMP585],
        )
        self.assertEqual(domains[ModuleId.WS302], "Sensor 1")
        self.assertEqual(domains[ModuleId.SPS30], "Sensor 2")
        self.assertEqual(domains[ModuleId.SDP33], "Sensor 3")
        self.assertEqual(domains[ModuleId.CO], "Sensor 2")

    def test_status_payload_matches_c_field_order_and_widths(self):
        """Verify the wire offsets used by node_status_snapshot_t in C."""
        status = Status(
            firmware_version_major=2,
            firmware_version_minor=8,
            firmware_version_patch=0,
            device_id=0x0807060504030201,
            present_modules_mask=0x11223344,
            status_flags=0x55667788,
            error_flags=0x99AABBCC,
            config_dirty=True,
            lorawan_joined=False,
            lorawan_uplink_ok=True,
            time_valid=False,
            time_sequence=0xDDEEFF00,
            tx_sequence=0x12345678,
            battery_mv=Value(True, 3300),
            battery_ma=Value(False, -125),
            battery_soc_permille=Value(True, 997),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
            epoch_s=0x0102030405060708,
            cycle_active=True,
            power_domain_mask=0x0B,
        )
        payload = encode_status(status)

        # C node_payload_encode_status() writes these members sequentially:
        # version[3], device_id[8], three u32s, four bools, two u32s,
        # three unavailable {bool, int32} values, epoch u64, bool, domain
        # mask, and two unavailable capacity values.
        expected = (
            b"\x02\x08\x00"
            + struct.pack("<Q", 0x0807060504030201)
            + struct.pack(
                "<III",
                0x11223344,
                0x55667788 & ~STATUS_FUEL_GAUGE_FLAGS,
                0x99AABBCC & ~ERROR_FUEL_GAUGE_FLAG,
            )
            + bytes((1, 0, 1, 0))
            + struct.pack("<II", 0xDDEEFF00, 0x12345678)
            + struct.pack("<?i", False, 0)
            + struct.pack("<?i", False, 0)
            + struct.pack("<?i", False, 0)
            + struct.pack("<Q", 0x0102030405060708)
            + bytes((1, 0x0B))
            + struct.pack("<?i", False, 0)
            + struct.pack("<?i", False, 0)
        )

        self.assertEqual(len(expected), STATUS_PAYLOAD_BYTES)
        self.assertEqual(payload, expected)

        # Keep the important semantic offsets explicit for review/debugging.
        self.assertEqual(payload[23:27], bytes((1, 0, 1, 0)))
        self.assertEqual(payload[35:50], bytes(15))
        self.assertEqual(payload[58:60], bytes((1, 0x0B)))
        self.assertEqual(payload[60:70], bytes(10))

    def test_telemetry_round_trip_hides_battery_values(self):
        telemetry = Telemetry(
            sequence=17,
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
        )

        payload = encode_telemetry(telemetry)

        self.assertEqual(len(payload), TELEMETRY_PAYLOAD_BYTES)
        decoded = decode_telemetry(payload)
        self.assertEqual(decoded.battery_mv, Value(False, 0))
        self.assertEqual(decoded.battery_ma, Value(False, 0))
        self.assertEqual(decoded.battery_soc_permille, Value(False, 0))
        self.assertEqual(decoded.battery_rep_cap_mah, Value(False, 0))
        self.assertEqual(decoded.battery_full_cap_rep_mah, Value(False, 0))
        legacy_payload = bytearray(payload)
        struct.pack_into("<?i", legacy_payload, 46, True, 7300)
        struct.pack_into("<?i", legacy_payload, 51, True, -125)
        struct.pack_into("<?i", legacy_payload, 56, True, 812)
        struct.pack_into("<?i", legacy_payload, 122, True, 1200)
        struct.pack_into("<?i", legacy_payload, 127, True, 1500)
        struct.pack_into(
            "<I",
            legacy_payload,
            13,
            STATUS_FUEL_GAUGE_FLAGS,
        )
        struct.pack_into("<I", legacy_payload, 17, ERROR_FUEL_GAUGE_FLAG)
        legacy_decoded = decode_telemetry(bytes(legacy_payload))
        self.assertEqual(legacy_decoded.battery_mv, Value(False, 0))
        self.assertEqual(legacy_decoded.battery_ma, Value(False, 0))
        self.assertEqual(legacy_decoded.battery_soc_permille, Value(False, 0))
        self.assertEqual(legacy_decoded.battery_rep_cap_mah, Value(False, 0))
        self.assertEqual(legacy_decoded.battery_full_cap_rep_mah, Value(False, 0))
        self.assertEqual(legacy_decoded.status_flags, 0)
        self.assertEqual(legacy_decoded.error_flags, 0)

    def test_merge_telemetry_retains_last_valid_values_until_replaced(self):
        previous = Telemetry(
            sequence=10,
            temperature_centi_c=Value(True, 2300),
            pm1_0_ug_m3_milli=Value(True, 1200),
            pm2_5_ug_m3_milli=Value(True, 2400),
            gas_ppm=[
                Value(True, 700),
                Value(True, 12),
                Value(False, 0),
                Value(False, 0),
            ],
        )
        current = Telemetry(
            sequence=11,
            error_flags=0x20,
            temperature_centi_c=Value(True, 2310),
            pm1_0_ug_m3_milli=Value(False, 0),
            pm2_5_ug_m3_milli=Value(False, 0),
            gas_ppm=[
                Value(False, 0),
                Value(False, 0),
                Value(True, 34),
                Value(False, 0),
            ],
        )

        merged = merge_telemetry(previous, current)

        self.assertEqual(merged.sequence, 11)
        self.assertEqual(merged.error_flags, 0x20)
        self.assertEqual(merged.temperature_centi_c, Value(True, 2310))
        self.assertEqual(merged.pm1_0_ug_m3_milli, Value(True, 1200))
        self.assertEqual(merged.pm2_5_ug_m3_milli, Value(True, 2400))
        self.assertEqual(
            merged.gas_ppm,
            [
                Value(True, 700),
                Value(True, 12),
                Value(True, 34),
                Value(False, 0),
            ],
        )
        # Runtime battery reporting remains disabled even when the old
        # snapshot object came from a legacy frame.
        self.assertEqual(merged.battery_mv, Value(False, 0))
        self.assertEqual(merged.battery_ma, Value(False, 0))

    def test_node_command_round_trip_preserves_schedule_fields(self):
        command = NodeCommand(
            command=CommandId.SET_MODULE,
            module=ModuleId.SO2,
            enabled=True,
            interval_s=900,
            warmup_ms=4500,
            active_ms=12000,
        )

        payload = encode_command(command)

        self.assertEqual(len(payload), COMMAND_PAYLOAD_BYTES)
        self.assertEqual(decode_command(payload), command)

    def test_command_validation_matches_firmware_semantics(self):
        set_module = NodeCommand(
            command=CommandId.SET_MODULE,
            module=ModuleId.SO2,
            enabled=True,
            interval_s=900,
            warmup_ms=4500,
            active_ms=12000,
        )

        for field, value in (
            ("start_epoch_s", 1),
            ("duration_ms", 1),
        ):
            invalid = NodeCommand(**{**set_module.__dict__, field: value})
            with self.subTest(field=field):
                with self.assertRaises(ProtocolError):
                    encode_command(invalid)

        payload = bytearray(encode_command(set_module))
        payload[2] = 2
        with self.assertRaises(ProtocolError):
            decode_command(bytes(payload))

        payload = bytearray(encode_command(set_module))
        payload[0] = 0xFF
        with self.assertRaises(ProtocolError):
            decode_command(bytes(payload))

        payload = bytearray(encode_command(set_module))
        payload[1] = int(ModuleId.EXTRA) + 1
        with self.assertRaises(ProtocolError):
            decode_command(bytes(payload))

        no_argument = NodeCommand(CommandId.NOOP, module=0xFF)
        self.assertEqual(decode_command(encode_command(no_argument)), no_argument)

        set_time = NodeCommand(
            CommandId.SET_TIME,
            module=0xFF,
            start_epoch_s=1_800_000_123,
        )
        self.assertEqual(decode_command(encode_command(set_time)), set_time)

    def test_request_status_command_payload_is_fixed_27_byte_wire_record(self):
        command = NodeCommand(command=CommandId.REQUEST_STATUS)
        payload = encode_command(command)

        self.assertEqual(len(payload), COMMAND_PAYLOAD_BYTES)
        self.assertEqual(
            payload,
            bytes((CommandId.REQUEST_STATUS, ModuleId.BMP585, 0))
            + b"\x00\x00\x00\x00"  # reserved interval_s
            + b"\x00\x00\x00\x00"  # warmup_ms
            + b"\x00\x00\x00\x00"  # reserved active_ms
            + b"\x00" * 8  # start_epoch_s
            + b"\x00" * 4,  # duration_ms
        )
        self.assertEqual(decode_command(payload), command)

    def test_plain_frame_round_trip(self):
        frame = Frame(
            message_type=MessageType.STATUS,
            device_id=0x0807060504030201,
            sequence=0xA1B2C3D4,
            payload=b"status-payload",
        )

        encoded = encode_frame(frame)
        decoded = decode_frame(encoded)

        self.assertEqual(decoded, frame)
        self.assertEqual(encoded[:2], b"\xA5\x5A")
        self.assertEqual(
            len(encoded),
            FRAME_HEADER_BYTES + len(frame.payload) + FRAME_CRC_BYTES,
        )
        self.assertEqual(
            int.from_bytes(encoded[-2:], "little"),
            crc16(encoded[2:-2]),
        )

    def test_encrypted_frame_round_trip_and_crc(self):
        key = bytes(range(32))
        frame = Frame(
            message_type=MessageType.COMMAND,
            device_id=0x1122334455667788,
            sequence=42,
            payload=encode_command(NodeCommand(command=CommandId.REQUEST_STATUS)),
            flags=FLAG_ENCRYPTED,
        )

        encoded = encode_frame(frame, key=key)

        self.assertNotEqual(encoded[FRAME_HEADER_BYTES:-FRAME_CRC_BYTES], frame.payload)
        self.assertEqual(decode_frame(encoded, key=key), frame)
        self.assertEqual(
            len(encoded),
            FRAME_HEADER_BYTES
            + len(frame.payload)
            + FRAME_AUTH_BYTES
            + FRAME_CRC_BYTES,
        )
        self.assertEqual(
            int.from_bytes(encoded[-2:], "little"),
            crc16(encoded[2:-2]),
        )

        corrupted = bytearray(encoded)
        corrupted[FRAME_HEADER_BYTES] ^= 0x01
        with self.assertRaises(ProtocolError):
            decode_frame(bytes(corrupted), key=key)

        retagged = bytearray(encoded)
        retagged[-FRAME_CRC_BYTES - 1] ^= 0x01
        retagged[-FRAME_CRC_BYTES:] = crc16(
            bytes(retagged[2:-FRAME_CRC_BYTES])
        ).to_bytes(2, "little")
        with self.assertRaisesRegex(ProtocolError, "authentication"):
            decode_frame(bytes(retagged), key=key)

    def test_frame_decoder_rejects_unknown_flags_and_reserved_header(self):
        encoded = encode_frame(Frame(MessageType.STATUS, 1, 1, b"payload"))

        for offset, value in ((4, 2), (5, 1)):
            malformed = bytearray(encoded)
            malformed[offset] = value
            malformed[-2:] = crc16(bytes(malformed[2:-2])).to_bytes(2, "little")
            with self.subTest(offset=offset):
                with self.assertRaises(ProtocolError):
                    decode_frame(bytes(malformed))

        with self.assertRaises(ProtocolError):
            encode_frame(Frame(MessageType.STATUS, 1, 1, b"", flags=2))

    def test_payload_decoders_reject_invalid_booleans_and_ack_reserved(self):
        config = bytearray(encode_config(Config()))
        config[26] = 2  # probe_on_boot
        with self.assertRaises(ProtocolError):
            decode_config(bytes(config))

        config = bytearray(encode_config(Config()))
        config[67] = 2  # app_key_valid
        with self.assertRaises(ProtocolError):
            decode_config(bytes(config))

        config = bytearray(encode_config(Config()))
        config[76] = 2  # first module enabled
        with self.assertRaises(ProtocolError):
            decode_config(bytes(config))

        status = bytearray(encode_status(Status()))
        status[23] = 2  # config_dirty
        with self.assertRaises(ProtocolError):
            decode_status(bytes(status))

        status = bytearray(encode_status(Status()))
        status[35] = 2  # battery_mv.valid
        with self.assertRaises(ProtocolError):
            decode_status(bytes(status))

        telemetry = bytearray(encode_telemetry(Telemetry()))
        telemetry[4] = 2  # time_valid
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(telemetry))

        telemetry = bytearray(encode_telemetry(Telemetry()))
        telemetry[21] = 2  # first Value.valid
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(telemetry))

        telemetry = bytearray(encode_telemetry(Telemetry()))
        telemetry[96] = 2  # lorawan_joined
        with self.assertRaises(ProtocolError):
            decode_telemetry(bytes(telemetry))

        ack = bytearray(
            encode_ack(Ack(original_message_type=MessageType.COMMAND, success=True))
        )
        ack[3] = 1
        with self.assertRaises(ProtocolError):
            decode_ack(bytes(ack))


class SensorNodeConsoleSerialTests(unittest.TestCase):
    def test_connect_uses_product_startup_timeout_by_default(self):
        self.assertEqual(DEFAULT_STARTUP_TIMEOUT, 180.0)
        self.assertEqual(
            inspect.signature(NodeSerialClient.connect).parameters[
                "startup_timeout"
            ].default,
            DEFAULT_STARTUP_TIMEOUT,
        )

    def test_connect_retries_bounded_startup_handshake(self):
        client = NodeSerialClient("fake", timeout=0.001)
        attach_fake_serial(client, b"")
        expected = NodeState(Config(), Status())

        with mock.patch.object(
            client,
            "sync_state",
            side_effect=[TimeoutError("booting"), expected],
        ) as sync_state:
            state = client.connect(startup_timeout=0.1, retry_interval=0.001)

        self.assertEqual(state, expected)
        self.assertEqual(sync_state.call_count, 2)

    def test_connect_reads_config_then_status_and_caches_state(self):
        device_id = 0x0807060504030201
        config = Config(
            device_id=device_id.to_bytes(8, "little"),
            report_interval_s=60,
            ws302_interval_s=60,
        )
        config.modules[int(ModuleId.WS302)].interval_s = 60
        status = Status(
            firmware_version_major=2,
            firmware_version_minor=8,
            firmware_version_patch=0,
            device_id=device_id,
            power_domain_mask=0x05,
        )
        incoming = (
            encode_frame(
                Frame(MessageType.CONFIG, device_id, 99, encode_config(Config()))
            )
            + encode_frame(
                Frame(MessageType.CONFIG, device_id, 1, encode_config(config))
            )
            + encode_frame(
                Frame(MessageType.STATUS, device_id, 98, encode_status(Status()))
            )
            + encode_frame(
                Frame(MessageType.STATUS, device_id, 2, encode_status(status))
            )
        )
        client = NodeSerialClient("fake", device_id=0, timeout=0.001)
        serial = attach_fake_serial(client, incoming)

        state = client.connect()

        self.assertEqual(state.config, config)
        self.assertEqual(state.status, status)
        self.assertIs(client.config, state.config)
        self.assertIs(client.status, state.status)
        self.assertEqual(client.device_id, device_id)
        self.assertEqual(
            [decode_frame(frame).message_type for frame in serial.writes],
            [MessageType.GET_CONFIG, MessageType.COMMAND],
        )
        self.assertEqual(
            decode_command(decode_frame(serial.writes[1]).payload).command,
            CommandId.REQUEST_STATUS,
        )

    def test_status_rejects_payload_from_a_different_device(self):
        frame_device_id = 0x0102030405060708
        payload_status = Status(device_id=0x1112131415161718)
        client = NodeSerialClient("fake", device_id=frame_device_id, timeout=0.001)
        attach_fake_serial(
            client,
            encode_frame(
                Frame(
                    MessageType.STATUS,
                    frame_device_id,
                    1,
                    encode_status(payload_status),
                )
            ),
        )

        with self.assertRaisesRegex(ProtocolError, "device ID"):
            client.read_status()

    def test_set_module_with_uart_channel_uses_config_and_can_persist(self):
        device_id = 0x0102030405060708
        config = Config(
            device_id=device_id.to_bytes(8, "little"),
            report_interval_s=60,
            ws302_interval_s=60,
        )
        config.modules[int(ModuleId.WS302)].interval_s = 60
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        client.config = config
        serial = attach_fake_serial(
            client,
            ack_frame(device_id, 900, MessageType.CONFIG)
            + ack_frame(device_id, 901, MessageType.COMMAND, request_sequence=2),
        )

        client.set_module(
            ModuleId.CO,
            enabled=True,
            interval_s=120,
            warmup_ms=4000,
            active_ms=8000,
            uart_channel=3,
            persist=True,
        )

        config_request = decode_frame(serial.writes[0])
        updated = decode_config(config_request.payload)
        self.assertEqual(config_request.message_type, MessageType.CONFIG)
        self.assertTrue(updated.modules[int(ModuleId.CO)].enabled)
        self.assertEqual(updated.modules[int(ModuleId.CO)].interval_s, 120)
        self.assertEqual(updated.modules[int(ModuleId.CO)].warmup_ms, 4000)
        self.assertEqual(updated.modules[int(ModuleId.CO)].active_ms, 8000)
        self.assertEqual(updated.modules[int(ModuleId.CO)].uart_channel, 3)
        self.assertEqual(
            decode_command(decode_frame(serial.writes[1]).payload).command,
            CommandId.SAVE_CONFIG,
        )

    def test_provision_node_key_writes_redacted_identity_and_persists(self):
        old_device_id = 0x0102030405060708
        new_device_bytes = bytes.fromhex("0200000000000001")
        new_device_id = int.from_bytes(new_device_bytes, "little")
        new_key = bytes((0x70 + index) & 0xFF for index in range(32))
        original = Config(
            device_id=old_device_id.to_bytes(8, "little"),
            report_interval_s=60,
            ws302_interval_s=60,
        )
        original.modules[int(ModuleId.WS302)].interval_s = 60
        readback = deepcopy(original)
        readback.device_id = new_device_bytes
        readback.app_key = new_key
        readback.app_key_valid = True
        status = Status(device_id=new_device_id)

        client = NodeSerialClient("fake", device_id=old_device_id, timeout=0.001)
        client.config = original
        encrypted_save_ack = encode_frame(
            Frame(
                MessageType.ACK,
                new_device_id,
                901,
                encode_ack(
                    Ack(
                        original_message_type=MessageType.COMMAND,
                        success=True,
                        request_sequence=2,
                    )
                ),
                flags=FLAG_ENCRYPTED,
            ),
            key=new_key,
        )
        encrypted_config = encode_frame(
            Frame(
                MessageType.CONFIG,
                new_device_id,
                3,
                encode_config(readback),
                flags=FLAG_ENCRYPTED,
            ),
            key=new_key,
        )
        encrypted_status = encode_frame(
            Frame(
                MessageType.STATUS,
                new_device_id,
                4,
                encode_status(status),
                flags=FLAG_ENCRYPTED,
            ),
            key=new_key,
        )
        serial = attach_fake_serial(
            client,
            ack_frame(old_device_id, 900, MessageType.CONFIG, request_sequence=1)
            + encrypted_save_ack
            + encrypted_config
            + encrypted_status,
        )

        state = client.provision_node_key(
            new_key,
            device_id=new_device_bytes,
            persist=True,
        )

        config_request = decode_frame(serial.writes[0])
        sent_config = decode_config(config_request.payload)
        self.assertEqual(config_request.message_type, MessageType.CONFIG)
        self.assertEqual(sent_config.device_id, new_device_bytes)
        self.assertTrue(sent_config.app_key_valid)
        self.assertEqual(sent_config.app_key, new_key)
        self.assertNotIn(new_key.hex(), json.dumps(_config_json(sent_config)))

        save_request = decode_frame(serial.writes[1], key=new_key)
        self.assertEqual(
            decode_command(save_request.payload).command,
            CommandId.SAVE_CONFIG,
        )
        self.assertEqual(save_request.sequence, 2)
        self.assertEqual(decode_frame(serial.writes[2], key=new_key).message_type,
                         MessageType.GET_CONFIG)
        status_request = decode_frame(serial.writes[3], key=new_key)
        self.assertEqual(status_request.message_type, MessageType.COMMAND)
        self.assertEqual(
            decode_command(status_request.payload).command,
            CommandId.REQUEST_STATUS,
        )
        self.assertEqual(status_request.sequence, 4)
        self.assertEqual(client.key, new_key)
        self.assertEqual(client.device_id, new_device_id)
        self.assertEqual(state.config, readback)
        self.assertEqual(state.status, status)

    def test_update_runtime_config_patches_fields_and_reads_back_state(self):
        device_id = 0x0102030405060708
        original = Config(
            device_id=device_id.to_bytes(8, "little"),
            report_interval_s=60,
            thp_window_s=10,
            thp_sample_period_ms=1000,
            ws302_interval_s=60,
        )
        original.modules[int(ModuleId.WS302)].interval_s = 60
        readback = deepcopy(original)
        readback.report_interval_s = 5
        readback.thp_window_s = 1
        readback.thp_sample_period_ms = 250
        readback.ws302_interval_s = 15
        readback.modules[int(ModuleId.WS302)].interval_s = 15
        readback.charge_voltage_mv = 7400
        readback.charge_current_ma = 5000
        readback.input_current_ma = 3300
        status = Status(device_id=device_id, time_valid=True, epoch_s=1_800_000_000)
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        client.config = original
        serial = attach_fake_serial(
            client,
            ack_frame(device_id, 900, MessageType.CONFIG, request_sequence=1)
            + encode_frame(
                Frame(MessageType.CONFIG, device_id, 2, encode_config(readback))
            )
            + encode_frame(Frame(MessageType.STATUS, device_id, 3, encode_status(status))),
        )

        result = client.update_runtime_config(
            report_interval_s=5,
            thp_window_s=1,
            thp_sample_period_ms=250,
            ws302_interval_s=15,
            charge_voltage_mv=7400,
            charge_current_ma=5000,
            input_current_ma=3300,
        )

        request = decode_frame(serial.writes[0])
        self.assertEqual(request.message_type, MessageType.CONFIG)
        sent_config = decode_config(request.payload)
        self.assertEqual(sent_config.report_interval_s, 5)
        self.assertEqual(sent_config.thp_window_s, 1)
        self.assertEqual(sent_config.thp_sample_period_ms, 250)
        self.assertEqual(sent_config.ws302_interval_s, 15)
        self.assertEqual(sent_config.modules[int(ModuleId.WS302)].interval_s, 15)
        self.assertEqual(sent_config.charge_voltage_mv, 7400)
        self.assertEqual(sent_config.charge_current_ma, 5000)
        self.assertEqual(sent_config.input_current_ma, 3300)
        self.assertEqual(result.config, readback)
        self.assertEqual(result.status, status)

    def test_set_time_and_readback_returns_verified_status(self):
        device_id = 0x0102030405060708
        status = Status(
            device_id=device_id,
            time_valid=True,
            epoch_s=1_800_000_123,
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        serial = attach_fake_serial(
            client,
            ack_frame(device_id, 900, MessageType.SET_TIME, request_sequence=1)
            + encode_frame(Frame(MessageType.STATUS, device_id, 2, encode_status(status))),
        )

        result = client.set_time_and_readback(1_800_000_123)

        self.assertEqual(result, status)
        self.assertEqual(client.status, status)
        self.assertEqual(
            [decode_frame(frame).message_type for frame in serial.writes],
            [MessageType.SET_TIME, MessageType.COMMAND],
        )

    def test_send_skips_async_telemetry_and_other_device_frames(self):
        device_id = 0x0102030405060708
        other_device_id = 0x1112131415161718
        telemetry = Telemetry(sequence=77)
        incoming = (
            encode_frame(
                Frame(
                    MessageType.TELEMETRY,
                    device_id,
                    700,
                    encode_telemetry(telemetry),
                )
            )
            + ack_frame(
                other_device_id,
                701,
                MessageType.SET_TIME,
            )
            + ack_frame(device_id, 702, MessageType.SET_TIME)
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        serial = attach_fake_serial(client, incoming)

        response = client.set_time(1_800_000_000)

        self.assertEqual(response.message_type, MessageType.ACK)
        self.assertEqual(client.last_request_sequence, 1)
        request = decode_frame(serial.writes[0])
        self.assertEqual(request.device_id, device_id)
        self.assertEqual(request.sequence, 1)

        received = client.read_telemetry(timeout=0.1)
        self.assertEqual(received.sequence, 77)
        self.assertEqual(len(client._pending_frames), 1)
        self.assertEqual(client._pending_frames[0].device_id, other_device_id)

    def test_read_telemetry_preserves_each_unrelated_frame_once(self):
        device_id = 0x0102030405060708
        unrelated = Frame(MessageType.STATUS, device_id, 700, b"")
        telemetry = Frame(
            MessageType.TELEMETRY,
            device_id,
            701,
            encode_telemetry(Telemetry(sequence=77)),
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        attach_fake_serial(client, encode_frame(unrelated) + encode_frame(telemetry))

        self.assertEqual(client.read_telemetry(timeout=0.1).sequence, 77)
        self.assertEqual(list(client._pending_frames), [unrelated])

    def test_read_telemetry_keeps_sparse_sensor_values_from_previous_frame(self):
        device_id = 0x0102030405060708
        first = Telemetry(
            sequence=77,
            pm1_0_ug_m3_milli=Value(True, 1234),
            gas_ppm=[Value(True, 900), Value(False, 0), Value(False, 0), Value(False, 0)],
        )
        second = Telemetry(
            sequence=78,
            temperature_centi_c=Value(True, 2350),
            pm1_0_ug_m3_milli=Value(False, 0),
            gas_ppm=[Value(False, 0), Value(False, 0), Value(False, 0), Value(False, 0)],
        )
        incoming = (
            encode_frame(
                Frame(
                    MessageType.TELEMETRY,
                    device_id,
                    700,
                    encode_telemetry(first),
                )
            )
            + encode_frame(
                Frame(
                    MessageType.TELEMETRY,
                    device_id,
                    701,
                    encode_telemetry(second),
                )
            )
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        attach_fake_serial(client, incoming)

        first_result = client.read_telemetry(timeout=0.1)
        second_result = client.read_telemetry(timeout=0.1)

        self.assertEqual(first_result.pm1_0_ug_m3_milli, Value(True, 1234))
        self.assertEqual(second_result.sequence, 78)
        self.assertEqual(second_result.temperature_centi_c, Value(True, 2350))
        self.assertEqual(second_result.pm1_0_ug_m3_milli, Value(True, 1234))
        self.assertEqual(second_result.gas_ppm[0], Value(True, 900))

    def test_sample_once_filters_stale_telemetry_and_waits_for_power_release(self):
        device_id = 0x0102030405060708
        baseline = Status(
            device_id=device_id,
            time_sequence=100,
            cycle_active=False,
            power_domain_mask=0,
        )
        stale = Telemetry(sequence=100, error_flags=0x200)
        fresh = Telemetry(
            sequence=101,
            error_flags=0,
            gas_ppm=[Value(True, 1250), Value(False, 0), Value(False, 0), Value(False, 0)],
        )
        final = Status(
            device_id=device_id,
            time_sequence=101,
            cycle_active=False,
            power_domain_mask=0,
        )
        incoming = (
            encode_frame(
                Frame(MessageType.STATUS, device_id, 1, encode_status(baseline))
            )
            + encode_frame(
                Frame(MessageType.TELEMETRY, device_id, 50, encode_telemetry(stale))
            )
            + ack_frame(
                device_id,
                51,
                MessageType.COMMAND,
                request_sequence=2,
            )
            + encode_frame(
                Frame(MessageType.TELEMETRY, device_id, 52, encode_telemetry(fresh))
            )
            + encode_frame(
                Frame(MessageType.STATUS, device_id, 3, encode_status(final))
            )
        )
        client = NodeSerialClient(
            "fake", device_id=device_id, timeout=0.001, response_timeout=0.1
        )
        serial = attach_fake_serial(client, incoming)

        result = client.sample_once(
            telemetry_timeout=0.1,
            settle_timeout=0.1,
            status_poll_interval=0.001,
        )

        self.assertEqual(result.baseline_sequence, 100)
        self.assertEqual(result.telemetry, fresh)
        self.assertEqual(result.status, final)
        self.assertEqual(result.ack.message_type, MessageType.ACK)
        self.assertEqual(client.last_telemetry, fresh)
        commands = [decode_command(decode_frame(write).payload).command for write in serial.writes]
        self.assertEqual(
            commands,
            [
                CommandId.REQUEST_STATUS,
                CommandId.FORCE_SAMPLE,
                CommandId.REQUEST_STATUS,
            ],
        )

    def test_sample_once_rejects_active_power_domain_at_settle_deadline(self):
        device_id = 0x0102030405060708
        baseline = Status(device_id=device_id, time_sequence=7)
        active = Status(
            device_id=device_id,
            time_sequence=8,
            cycle_active=True,
            power_domain_mask=1 << 1,
        )
        incoming = (
            encode_frame(
                Frame(MessageType.STATUS, device_id, 1, encode_status(baseline))
            )
            + ack_frame(
                device_id,
                2,
                MessageType.COMMAND,
                request_sequence=2,
            )
            + encode_frame(
                Frame(
                    MessageType.TELEMETRY,
                    device_id,
                    3,
                    encode_telemetry(Telemetry(sequence=8)),
                )
            )
            + encode_frame(
                Frame(MessageType.STATUS, device_id, 4, encode_status(active))
            )
        )
        client = NodeSerialClient(
            "fake", device_id=device_id, timeout=0.001, response_timeout=0.001
        )
        attach_fake_serial(client, incoming)

        with self.assertRaisesRegex(TimeoutError, "power-domain release"):
            client.sample_once(
                telemetry_timeout=0.05,
                settle_timeout=0.01,
                status_poll_interval=0.001,
            )

    def test_sample_sequence_comparison_handles_wraparound(self):
        self.assertTrue(NodeSerialClient._sequence_is_newer(0, 0xFFFFFFFF))
        self.assertTrue(NodeSerialClient._sequence_is_newer(10, 9))
        self.assertFalse(NodeSerialClient._sequence_is_newer(9, 10))
        self.assertFalse(NodeSerialClient._sequence_is_newer(10, 10))

    def test_write_config_uses_old_id_and_key_until_ack_then_switches(self):
        old_device_id = 0x0102030405060708
        new_device_id = 0x0807060504030201
        old_key = bytes(range(32))
        new_key = bytes((0xA0 + index) & 0xFF for index in range(32))
        config = Config(
            device_id=new_device_id.to_bytes(8, "little"),
            app_key=new_key,
            app_key_valid=True,
            ws302_interval_s=60,
        )
        config.modules[int(ModuleId.WS302)].interval_s = 60
        client = NodeSerialClient(
            "fake", device_id=old_device_id, key=old_key, timeout=0.001
        )
        serial = attach_fake_serial(
            client,
            encode_frame(
                Frame(
                    MessageType.ACK,
                    old_device_id,
                    900,
                    encode_ack(
                        Ack(
                            original_message_type=MessageType.CONFIG,
                            success=True,
                            request_sequence=1,
                        )
                    ),
                    flags=FLAG_ENCRYPTED,
                ),
                key=old_key,
            ),
        )

        response = client.write_config(config)

        request = decode_frame(serial.writes[0], key=old_key)
        self.assertEqual(request.message_type, MessageType.CONFIG)
        self.assertEqual(request.device_id, old_device_id)
        self.assertEqual(client.device_id, new_device_id)
        self.assertIs(client.config, config)
        self.assertEqual(response.device_id, old_device_id)
        self.assertEqual(client.key, new_key)

    def test_consecutive_same_type_requests_ignore_old_ack(self):
        device_id = 0x0102030405060708
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        serial = attach_fake_serial(
            client,
            ack_frame(
                device_id,
                900,
                MessageType.SET_TIME,
                request_sequence=1,
            ),
        )

        client.set_time(1_800_000_010)
        serial.incoming.extend(
            ack_frame(
                device_id,
                901,
                MessageType.SET_TIME,
                request_sequence=1,
            )
            + ack_frame(
                device_id,
                902,
                MessageType.SET_TIME,
                request_sequence=2,
            )
        )

        response = client.set_time(1_800_000_011)

        self.assertEqual(response.sequence, 902)
        self.assertEqual(decode_ack(response.payload).request_sequence, 2)
        self.assertEqual(len(client._pending_frames), 1)
        self.assertEqual(
            decode_ack(client._pending_frames[0].payload).request_sequence, 1
        )

    def test_bad_crc_is_skipped_and_following_valid_frame_is_returned(self):
        device_id = 0x0102030405060708
        bad = bytearray(ack_frame(device_id, 901, MessageType.SET_TIME))
        bad[-1] ^= 0xFF
        good = ack_frame(device_id, 902, MessageType.SET_TIME)
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        attach_fake_serial(client, bytes(bad) + good)

        response = client.set_time(1_800_000_001)

        self.assertEqual(response.sequence, 902)
        self.assertEqual(client.last_request_sequence, 1)

    def test_nack_is_raised_and_does_not_change_client_state(self):
        device_id = 0x0102030405060708
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        attach_fake_serial(
            client,
            ack_frame(
                device_id,
                903,
                MessageType.SET_TIME,
                success=False,
                error_code=7,
            ),
        )

        with self.assertRaisesRegex(ProtocolError, "error code 7"):
            client.set_time(1_800_000_002)

        self.assertEqual(client.device_id, device_id)

    def test_read_log_page_reuses_encryption_and_validates_response(self):
        device_id = 0x0102030405060708
        key = bytes(range(32))
        page = LogPage(
            source=LogSource.INTERNAL_FLASH,
            end_of_log=False,
            next_cursor=3,
            sequence=17,
            timestamp_or_sequence=1_800_000_000,
            record_type=1,
            payload=b"telemetry-record",
        )
        client = NodeSerialClient(
            "fake", device_id=device_id, key=key, timeout=0.001
        )
        serial = attach_fake_serial(
            client,
            encode_frame(
                Frame(
                    MessageType.LOG_PAGE,
                    device_id,
                    1,
                    encode_log_page(page),
                    flags=FLAG_ENCRYPTED,
                ),
                key=key,
            ),
        )

        result = client.read_log_page(LogSource.INTERNAL_FLASH, cursor=2)

        self.assertEqual(result, page)
        request = decode_frame(serial.writes[0], key=key)
        self.assertEqual(request.message_type, MessageType.LOG_READ_REQUEST)
        self.assertEqual(
            decode_log_read_request(request.payload),
            LogReadRequest(LogSource.INTERNAL_FLASH, 2),
        )

    def test_read_logs_advances_cursor_and_stops_at_end_of_log(self):
        device_id = 0x0102030405060708
        first = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=4,
            sequence=10,
            timestamp_or_sequence=100,
            record_type=1,
            payload=b"one",
        )
        second = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=9,
            sequence=11,
            timestamp_or_sequence=160,
            record_type=1,
            payload=b"two",
        )
        end = LogPage(source=LogSource.NOR, end_of_log=True, next_cursor=9)
        incoming = b"".join(
            encode_frame(
                Frame(MessageType.LOG_PAGE, device_id, sequence, encode_log_page(page))
            )
            for sequence, page in ((1, first), (2, second), (3, end))
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        serial = attach_fake_serial(client, incoming)

        records = client.read_logs(LogSource.NOR, start_cursor=0)

        self.assertEqual(records, [first, second])
        requests = [decode_frame(raw) for raw in serial.writes]
        self.assertEqual(
            [decode_log_read_request(request.payload).cursor for request in requests],
            [0, 4, 9],
        )

    def test_read_logs_result_exposes_terminal_cursor_and_preserves_list_api(self):
        device_id = 0x0102030405060708
        record = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=6,
            payload=b"record",
        )
        end = LogPage(source=LogSource.NOR, end_of_log=True, next_cursor=6)
        incoming = b"".join(
            encode_frame(
                Frame(MessageType.LOG_PAGE, device_id, sequence, encode_log_page(page))
            )
            for sequence, page in ((1, record), (2, end))
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        attach_fake_serial(client, incoming)

        result = client.read_logs_result(LogSource.NOR, start_cursor=5)

        self.assertIsInstance(result, LogReadResult)
        self.assertEqual(result.records, [record])
        self.assertEqual(result.start_cursor, 5)
        self.assertEqual(result.next_cursor, 6)
        self.assertTrue(result.end_of_log)

    def test_read_logs_result_reports_limit_cursor_without_claiming_end(self):
        device_id = 0x0102030405060708
        first = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=4,
            payload=b"one",
        )
        second = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=9,
            payload=b"two",
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        serial = attach_fake_serial(
            client,
            b"".join(
                encode_frame(
                    Frame(
                        MessageType.LOG_PAGE,
                        device_id,
                        sequence,
                        encode_log_page(page),
                    )
                )
                for sequence, page in ((1, first), (2, second))
            ),
        )

        result = client.read_logs_result(
            LogSource.NOR, start_cursor=0, max_records=1
        )

        self.assertEqual(result.records, [first])
        self.assertEqual(result.start_cursor, 0)
        self.assertEqual(result.next_cursor, 4)
        self.assertFalse(result.end_of_log)
        self.assertEqual(len(serial.writes), 1)
        self.assertEqual(
            decode_log_read_request(decode_frame(serial.writes[0]).payload).cursor,
            0,
        )

    def test_read_logs_rejects_non_advancing_cursor_and_honors_zero_limit(self):
        device_id = 0x0102030405060708
        stalled = LogPage(
            source=LogSource.INTERNAL_FLASH,
            end_of_log=False,
            next_cursor=0,
            payload=b"record",
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        serial = attach_fake_serial(
            client,
            encode_frame(
                Frame(MessageType.LOG_PAGE, device_id, 1, encode_log_page(stalled))
            ),
        )

        with self.assertRaisesRegex(ProtocolError, "cursor did not advance"):
            client.read_logs(LogSource.INTERNAL_FLASH)
        self.assertEqual(len(serial.writes), 1)

        empty_client = NodeSerialClient(
            "fake", device_id=device_id, timeout=0.001
        )
        empty_serial = attach_fake_serial(empty_client, b"")
        self.assertEqual(
            empty_client.read_logs(
                LogSource.INTERNAL_FLASH, max_records=0
            ),
            [],
        )
        self.assertEqual(empty_serial.writes, [])
        empty_result = empty_client.read_logs_result(
            LogSource.INTERNAL_FLASH, start_cursor=12, max_records=0
        )
        self.assertEqual(empty_result.records, [])
        self.assertEqual(empty_result.start_cursor, 12)
        self.assertEqual(empty_result.next_cursor, 12)
        self.assertFalse(empty_result.end_of_log)

    def test_read_logs_rejects_changed_end_cursor_and_log_nack(self):
        device_id = 0x0102030405060708
        changed_end = LogPage(
            source=LogSource.INTERNAL_FLASH,
            end_of_log=True,
            next_cursor=8,
        )
        client = NodeSerialClient("fake", device_id=device_id, timeout=0.001)
        attach_fake_serial(
            client,
            encode_frame(
                Frame(
                    MessageType.LOG_PAGE,
                    device_id,
                    1,
                    encode_log_page(changed_end),
                )
            ),
        )
        with self.assertRaisesRegex(ProtocolError, "end-of-log"):
            client.read_logs_result(LogSource.INTERNAL_FLASH, start_cursor=7)

        nack_client = NodeSerialClient(
            "fake", device_id=device_id, timeout=0.001
        )
        attach_fake_serial(
            nack_client,
            ack_frame(
                device_id,
                2,
                MessageType.LOG_READ_REQUEST,
                success=False,
                error_code=6,
            ),
        )
        with self.assertRaisesRegex(ProtocolError, "error code 6"):
            nack_client.read_log_page(LogSource.INTERNAL_FLASH)

    def test_read_log_page_rejects_wrong_source_and_message_type(self):
        device_id = 0x0102030405060708
        page = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=1,
            payload=b"record",
        )

        wrong_source_client = NodeSerialClient(
            "fake", device_id=device_id, timeout=0.001, response_timeout=0.001
        )
        attach_fake_serial(
            wrong_source_client,
            encode_frame(
                Frame(
                    MessageType.LOG_PAGE,
                    device_id,
                    1,
                    encode_log_page(page),
                )
            ),
        )
        with self.assertRaisesRegex(ProtocolError, "source"):
            wrong_source_client.read_log_page(LogSource.INTERNAL_FLASH)

        wrong_type_client = NodeSerialClient(
            "fake", device_id=device_id, timeout=0.001, response_timeout=0.001
        )
        attach_fake_serial(
            wrong_type_client,
            encode_frame(
                Frame(MessageType.STATUS, device_id, 1, encode_status(Status()))
            ),
        )
        with self.assertRaises(TimeoutError):
            wrong_type_client.read_log_page(LogSource.INTERNAL_FLASH)


class SensorNodeConsoleGuiLogicTests(unittest.TestCase):
    def test_gui_numeric_validator_enforces_inclusive_bounds(self):
        validator = NodeConsoleApp._spinbox_value_is_valid
        self.assertTrue(validator("7000", "7000", "7400"))
        self.assertTrue(validator("7400", "7000", "7400"))
        self.assertTrue(validator("", "7000", "7400"))
        self.assertFalse(validator("6999", "7000", "7400"))
        self.assertFalse(validator("7401", "7000", "7400"))
        self.assertFalse(validator("7.4", "7000", "7400"))

    def test_app_key_entry_masks_sensitive_input(self):
        with mock.patch(
            "host.node_console.gui.ttk.Entry",
            return_value=mock.sentinel.entry,
        ) as entry_factory:
            result = _create_app_key_entry(
                mock.sentinel.parent,
                mock.sentinel.variable,
            )

        self.assertIs(result, mock.sentinel.entry)
        entry_factory.assert_called_once_with(
            mock.sentinel.parent,
            textvariable=mock.sentinel.variable,
            width=38,
            show="*",
        )

    def test_display_helpers_scale_values_and_name_masks(self):
        telemetry = Telemetry(
            time_valid=True,
            epoch_s=1_800_000_000,
            temperature_centi_c=Value(True, 2350),
            humidity_centi_pct=Value(True, 4567),
            pressure_pa=Value(True, 101325),
            wind_direction_centi_deg=Value(True, 1234),
            wind_speed_mmps=Value(True, 1250),
            battery_mv=Value(True, 7312),
            battery_ma=Value(True, -125),
            battery_soc_permille=Value(True, 876),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
            lorawan_rssi_dbm=Value(True, -97),
            pm1_0_ug_m3_milli=Value(True, 1234),
            pm2_5_ug_m3_milli=Value(True, 2345),
            sdp33_pressure_pa_milli=Value(True, 101325500),
            sdp33_temperature_centi_c=Value(True, 2345),
            gas_ppm=[Value(True, 1200), Value(False, 0),
                     Value(True, 3456), Value(False, 0)],
            present_modules_mask=(1 << ModuleId.BMP585) | (1 << ModuleId.CO),
        )
        received_at = datetime(2026, 9, 18, 8, 30, tzinfo=timezone.utc)
        telemetry_view = telemetry_display(
            telemetry,
            received_at=received_at,
            now=datetime(2026, 9, 18, 8, 31, 1, tzinfo=timezone.utc),
        )
        self.assertEqual(telemetry_view["temperature"], "23.50 C")
        self.assertEqual(telemetry_view["humidity"], "45.67 %RH")
        self.assertEqual(telemetry_view["pressure"], "101325 Pa")
        self.assertEqual(telemetry_view["wind_direction"], "12.34 deg")
        self.assertEqual(telemetry_view["wind_speed"], "1.250 m/s")
        self.assertNotIn("battery_voltage", telemetry_view)
        self.assertNotIn("battery_current", telemetry_view)
        self.assertNotIn("battery_soc", telemetry_view)
        self.assertNotIn("battery_remaining", telemetry_view)
        self.assertNotIn("battery_full_capacity", telemetry_view)
        self.assertEqual(telemetry_view["lorawan_rssi"], "-97 dBm")
        self.assertEqual(telemetry_view["pm1_0"], "1.234 ug/m3")
        self.assertEqual(telemetry_view["pm2_5"], "2.345 ug/m3")
        self.assertEqual(telemetry_view["sdp33_pressure"], "101325.500 Pa")
        self.assertEqual(telemetry_view["sdp33_temperature"], "23.45 C")
        self.assertEqual(telemetry_view["gas_co"], "1.200 ppm")
        self.assertEqual(telemetry_view["gas_no2"], "--")
        self.assertEqual(telemetry_view["gas_so2"], "3.456 ppm")
        self.assertEqual(
            telemetry_view["last_received"],
            "2026-09-18T08:30:00+00:00",
        )
        self.assertEqual(telemetry_view["upload_age"], "1 min ago")
        self.assertIn("BMP585", telemetry_view["present_modules"])
        self.assertIn("CO", telemetry_view["present_modules"])
        self.assertIn("2027-01-15T08:00:00+00:00", telemetry_view["time"])

        status = Status(
            firmware_version_major=2,
            firmware_version_minor=8,
            firmware_version_patch=0,
            device_id=0x0102030405060708,
            present_modules_mask=(1 << ModuleId.WS302) | (1 << ModuleId.SO2),
            power_domain_mask=(1 << 0) | (1 << 2),
            battery_mv=Value(True, 7300),
            battery_ma=Value(False, 0),
            battery_soc_permille=Value(True, 812),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
        )
        status_view = status_display(status)
        self.assertEqual(status_view["firmware"], "2.8.0")
        self.assertEqual(status_view["device_id"], "0102030405060708")
        self.assertEqual(status_view["power_domains"], "Sensor 1, Sensor 3")
        self.assertNotIn("battery_voltage", status_view)
        self.assertNotIn("battery_current", status_view)
        self.assertNotIn("battery_soc", status_view)
        self.assertNotIn("battery_remaining", status_view)
        self.assertNotIn("battery_full_capacity", status_view)
        self.assertEqual(status_view["cycle"], "idle")
        self.assertEqual(status_view["config"], "saved")

    def test_config_from_form_updates_selected_fields_and_preserves_others(self):
        base = Config(
            report_interval_s=60,
            ws302_interval_s=60,
            modules=[
                ModuleSchedule(
                    enabled=index == int(ModuleId.WS302),
                    interval_s=60 if index == int(ModuleId.WS302) else 300,
                    warmup_ms=1000 + index,
                    active_ms=2000 + index,
                    uart_channel=index % 2,
                )
                for index in range(8)
            ],
        )

        updated = config_from_form(
            base,
            global_values={
                "report_interval_s": "120",
                "probe_on_boot": "off",
                "ws302_interval_s": "999",
            },
            module_values={
                "ws302": {"interval_s": "90"},
                "co": {
                    "enabled": "true",
                    "warmup_ms": "4000",
                    "active_ms": "8000",
                    "uart_channel": "3",
                },
            },
        )

        self.assertEqual(base.report_interval_s, 60)
        self.assertEqual(updated.report_interval_s, 120)
        self.assertFalse(updated.probe_on_boot)
        self.assertEqual(updated.ws302_interval_s, 90)
        self.assertEqual(updated.modules[int(ModuleId.WS302)].interval_s, 90)
        self.assertTrue(updated.modules[int(ModuleId.CO)].enabled)
        self.assertEqual(updated.modules[int(ModuleId.CO)].interval_s, 300)
        self.assertEqual(updated.modules[int(ModuleId.CO)].warmup_ms, 4000)
        self.assertEqual(updated.modules[int(ModuleId.CO)].active_ms, 8000)
        self.assertEqual(updated.modules[int(ModuleId.CO)].uart_channel, 3)
        self.assertEqual(
            updated.modules[int(ModuleId.NO2)],
            base.modules[int(ModuleId.NO2)],
        )

    def test_parse_key_hex_accepts_optional_prefix_and_rejects_bad_lengths(self):
        key = bytes(range(32))
        self.assertEqual(parse_key_hex("0x" + key.hex()), key)
        self.assertEqual(parse_key_hex(""), None)
        with self.assertRaisesRegex(ValueError, "hexadecimal"):
            parse_key_hex("not-hex")
        with self.assertRaisesRegex(ValueError, "32 bytes"):
            parse_key_hex("00")

    def test_compact_lorawan_schedule_change_rejects_non_schedule_deltas(self):
        baseline = Config()
        schedule_only = deepcopy(baseline)
        schedule_only.modules[int(ModuleId.SPS30)].interval_s = 17

        compact = _single_module_schedule_change(baseline, schedule_only)
        self.assertIsNotNone(compact)
        self.assertEqual(compact[0], ModuleId.SPS30)
        self.assertEqual(compact[1].interval_s, 17)

        changed_uart = deepcopy(schedule_only)
        changed_uart.modules[int(ModuleId.SPS30)].uart_channel = 2
        self.assertIsNone(
            _single_module_schedule_change(baseline, changed_uart)
        )

        changed_global = deepcopy(schedule_only)
        changed_global.report_interval_s = 120
        self.assertIsNone(
            _single_module_schedule_change(baseline, changed_global)
        )

        changed_multiple = deepcopy(schedule_only)
        changed_multiple.modules[int(ModuleId.SDP33)].active_ms = 900
        self.assertIsNone(
            _single_module_schedule_change(baseline, changed_multiple)
        )

    def test_controller_connect_actions_and_disconnect_emit_events(self):
        device_id = 0x0807060504030201
        config = Config(device_id=device_id.to_bytes(8, "little"))
        status = Status(device_id=device_id, power_domain_mask=0x05)
        state = NodeState(config=config, status=status)
        created_clients = []

        class FakeClient:
            def __init__(self, port, *, baudrate, key):
                self.port = port
                self.baudrate = baudrate
                self.key = key
                self.is_open = True
                self.connect_calls = 0
                self.write_config_calls = []
                self.set_time_calls = []
                self.force_sample_calls = 0
                self.sample_once_calls = 0
                self.read_status_calls = 0
                self.sync_state_calls = 0
                created_clients.append(self)

            def connect(self):
                self.connect_calls += 1
                return state

            def write_config(self, value, *, persist=False):
                self.write_config_calls.append((value, persist))

            def set_time(self, epoch_s):
                self.set_time_calls.append(epoch_s)

            def force_sample(self):
                self.force_sample_calls += 1

            def sample_once(self):
                self.sample_once_calls += 1
                return SampleResult(
                    ack=Frame(
                        MessageType.ACK,
                        state.status.device_id,
                        2,
                        encode_ack(
                            Ack(
                                original_message_type=MessageType.COMMAND,
                                success=True,
                                request_sequence=2,
                            )
                        ),
                    ),
                    telemetry=Telemetry(sequence=2),
                    status=state.status,
                    baseline_sequence=1,
                )

            def read_status(self):
                self.read_status_calls += 1
                return state.status

            def sync_state(self):
                self.sync_state_calls += 1
                return state

            def close(self):
                self.is_open = False

        controller = NodeConsoleController(client_factory=FakeClient)
        try:
            controller.connect("COM7", baudrate=115200, key=b"key")
            connected = wait_for_controller_event(controller.events, "connected")
            self.assertEqual(connected.payload, state)
            self.assertEqual(created_clients[0].connect_calls, 1)
            self.assertEqual(created_clients[0].port, "COM7")
            self.assertEqual(created_clients[0].key, b"key")

            controller.save_config(config)
            saved = wait_for_controller_event(controller.events, "config_saved")
            self.assertEqual(saved.payload, state)
            self.assertEqual(
                created_clients[0].write_config_calls,
                [(config, True)],
            )
            self.assertEqual(created_clients[0].sync_state_calls, 1)

            controller.set_time(1_800_000_123)
            time_set = wait_for_controller_event(controller.events, "time_set")
            self.assertEqual(time_set.payload, state.status)
            self.assertEqual(created_clients[0].set_time_calls, [1_800_000_123])
            self.assertEqual(created_clients[0].read_status_calls, 1)

            controller.force_sample()
            sampled = wait_for_controller_event(controller.events, "sample_forced")
            self.assertIsInstance(sampled.payload, SampleResult)
            self.assertEqual(sampled.payload.status, state.status)
            self.assertEqual(created_clients[0].sample_once_calls, 1)
            self.assertEqual(created_clients[0].force_sample_calls, 0)
            self.assertEqual(created_clients[0].read_status_calls, 1)

            controller.refresh_state()
            refreshed = wait_for_controller_event(
                controller.events, "state_refreshed"
            )
            self.assertEqual(refreshed.payload, state)
            self.assertEqual(created_clients[0].sync_state_calls, 2)

            controller.disconnect()
            wait_for_controller_event(controller.events, "disconnected")
            self.assertFalse(controller.connected)
            self.assertFalse(created_clients[0].is_open)
        finally:
            controller.close()

    def test_controller_monitor_starts_reader_and_triggers_sample(self):
        device_id = 0x0807060504030201
        config = Config(device_id=device_id.to_bytes(8, "little"))
        status = Status(device_id=device_id, time_sequence=10)
        state = NodeState(config=config, status=status)
        cached = Telemetry(sequence=9)
        created_clients = []

        class FakeClient:
            def __init__(self, port, *, baudrate, key):
                self.is_open = True
                self.force_sample_calls = 0
                self.read_telemetry_calls = 0
                created_clients.append(self)

            def connect(self):
                return state

            def read_status(self):
                return status

            def cached_telemetry(self):
                return cached

            def force_sample(self):
                self.force_sample_calls += 1

            def read_telemetry(self, timeout=1.0):
                self.read_telemetry_calls += 1
                raise TimeoutError("no scheduled telemetry yet")

            def close(self):
                self.is_open = False

        controller = NodeConsoleController(client_factory=FakeClient)
        try:
            controller.connect("COM7", baudrate=115200, key=None)
            wait_for_controller_event(controller.events, "connected")

            controller.start_monitor()
            wait_for_controller_event(controller.events, "monitor_started")
            triggered = wait_for_controller_event(
                controller.events, "monitor_triggered"
            )

            self.assertEqual(triggered.payload, status)
            self.assertEqual(created_clients[0].force_sample_calls, 1)
            self.assertGreaterEqual(created_clients[0].read_telemetry_calls, 0)
            telemetry_event = wait_for_controller_event(
                controller.events, "telemetry"
            )
            self.assertEqual(telemetry_event.payload.telemetry, cached)
        finally:
            controller.close()

    def test_controller_closes_client_when_connection_handshake_fails(self):
        created_clients = []

        class FailingClient:
            def __init__(self, port, *, baudrate, key):
                self.is_open = True
                self.closed = False
                created_clients.append(self)

            def connect(self):
                raise TimeoutError("handshake timed out")

            def close(self):
                self.closed = True
                self.is_open = False

        controller = NodeConsoleController(client_factory=FailingClient)
        try:
            controller.connect("COM7", baudrate=115200, key=None)
            deadline = time.monotonic() + 1.0
            error = None
            while time.monotonic() < deadline:
                try:
                    event = controller.events.get(timeout=0.01)
                except queue.Empty:
                    continue
                if event.kind == "error":
                    error = event.payload
                    break
            self.assertIsInstance(error, TimeoutError)
            self.assertEqual(len(created_clients), 1)
            self.assertTrue(created_clients[0].closed)
            self.assertFalse(controller.connected)
        finally:
            controller.close()

    def test_controller_cancels_handshake_after_disconnect(self):
        created_clients = []
        handshake_started = threading.Event()
        release_handshake = threading.Event()

        class BlockingClient:
            def __init__(self, port, *, baudrate, key):
                self.is_open = True
                self.closed = False
                created_clients.append(self)

            def connect(self):
                handshake_started.set()
                release_handshake.wait(timeout=1.0)
                return NodeState(Config(), Status())

            def close(self):
                self.closed = True
                self.is_open = False

        controller = NodeConsoleController(client_factory=BlockingClient)
        try:
            controller.connect("COM7", baudrate=115200, key=None)
            self.assertTrue(handshake_started.wait(timeout=1.0))

            controller.disconnect()
            release_handshake.set()

            deadline = time.monotonic() + 1.0
            events = []
            while time.monotonic() < deadline:
                try:
                    events.append(controller.events.get(timeout=0.01))
                except queue.Empty:
                    if created_clients and created_clients[0].closed:
                        break

            self.assertEqual([event.kind for event in events], ["disconnected"])
            self.assertEqual(len(created_clients), 1)
            self.assertTrue(created_clients[0].closed)
            self.assertFalse(controller.connected)
        finally:
            release_handshake.set()
            controller.close()

    def test_controller_lorawan_connect_save_readback_and_disconnect(self):
        key = bytes(range(32))
        device_id = 0x1716151413121110
        config = Config(
            device_id=device_id.to_bytes(8, "little"),
            app_key=key,
            app_key_valid=True,
        )
        status = Status(device_id=device_id, config_dirty=False)
        transports = []
        clients = []

        class FakeTransport:
            def __init__(self, **kwargs):
                self.kwargs = kwargs
                transports.append(self)

        class FakeClient:
            def __init__(self, transport, **kwargs):
                self.transport = transport
                self.kwargs = kwargs
                self.is_open = False
                self.closed = False
                self.config = deepcopy(config)
                self.set_module_calls = []
                self.write_config_calls = []
                clients.append(self)

            def open(self):
                self.is_open = True

            def read_config(self):
                return deepcopy(self.config)

            def read_status(self):
                return status

            def write_config(self, value, *, persist=False):
                self.write_config_calls.append((value, persist))
                self.config = deepcopy(value)
                return SimpleNamespace(config=value, status=status)

            def set_module(
                self,
                module,
                *,
                enabled,
                interval_s,
                warmup_ms,
                active_ms,
                persist=False,
            ):
                self.set_module_calls.append(
                    (
                        module,
                        enabled,
                        interval_s,
                        warmup_ms,
                        active_ms,
                        persist,
                    )
                )
                schedule = self.config.modules[int(module)]
                schedule.enabled = enabled
                schedule.interval_s = interval_s
                schedule.warmup_ms = warmup_ms
                schedule.active_ms = active_ms
                if module == ModuleId.WS302:
                    self.config.ws302_interval_s = interval_s
                return SimpleNamespace(
                    config=deepcopy(self.config),
                    status=status,
                )

            def close(self):
                self.closed = True
                self.is_open = False

        controller = NodeConsoleController(
            lorawan_transport_factory=FakeTransport,
            lorawan_client_factory=FakeClient,
        )
        try:
            controller.connect_lorawan(
                "broker.example.org",
                mqtt_port=1883,
                application_id="app-id",
                dev_eui="0200000000000001",
                device_id=0,
                key=key,
                response_timeout=7.0,
            )
            connected = wait_for_controller_event(controller.events, "connected")
            self.assertEqual(connected.payload.config.device_id, config.device_id)
            self.assertEqual(controller.transport_kind, "lorawan")
            self.assertEqual(transports[0].kwargs["host"], "broker.example.org")
            self.assertEqual(clients[0].kwargs["key"], key)

            updated = deepcopy(config)
            updated.modules[int(ModuleId.WS302)].interval_s = 17
            updated.ws302_interval_s = 17
            controller.save_config(updated)
            saved = wait_for_controller_event(controller.events, "config_saved")
            self.assertEqual(saved.payload.config.ws302_interval_s, 17)
            self.assertEqual(
                clients[0].set_module_calls,
                [(ModuleId.WS302, True, 17, 500, 500, True)],
            )
            self.assertEqual(clients[0].write_config_calls, [])

            changed_global = deepcopy(saved.payload.config)
            changed_global.report_interval_s = 120
            controller.save_config(changed_global)
            saved_global = wait_for_controller_event(
                controller.events, "config_saved"
            )
            self.assertEqual(saved_global.payload.config.report_interval_s, 120)
            self.assertEqual(
                clients[0].write_config_calls,
                [(changed_global, True)],
            )

            controller.disconnect()
            wait_for_controller_event(controller.events, "disconnected")
            self.assertTrue(clients[0].closed)
            self.assertFalse(controller.connected)
        finally:
            controller.close()


class SensorNodeConsoleLogTests(unittest.TestCase):
    def test_config_json_redacts_application_key(self):
        secret = bytes(range(32))
        rendered = _config_json(
            Config(
                app_key=secret,
                app_key_valid=True,
            )
        )

        self.assertEqual(rendered["app_key"], "<redacted>")
        self.assertTrue(rendered["app_key_configured"])
        self.assertNotIn(secret.hex(), json.dumps(rendered))

    def test_session_log_records_config_telemetry_and_errors_redacted(self):
        secret = bytes(range(32))
        config = Config(app_key=secret, app_key_valid=True)
        status = Status(
            battery_mv=Value(True, 7300),
            battery_soc_permille=Value(True, 812),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
        )
        telemetry = Telemetry(
            sequence=7,
            battery_mv=Value(True, 7312),
            battery_soc_permille=Value(True, 810),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
        )

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "session.jsonl"
            with SessionLogWriter(path) as writer:
                writer.write_state(config, status)
                writer.write_telemetry(telemetry)
                writer.write_error(TimeoutError("no response"))

            records = [
                json.loads(line)
                for line in path.read_text(encoding="utf-8").splitlines()
            ]

        self.assertEqual({record["format"] for record in records}, {SESSION_LOG_FORMAT})
        self.assertEqual(
            [record["event"] for record in records],
            ["state_sync", "telemetry", "error"],
        )
        self.assertEqual(records[0]["config"]["battery_cells"], 2)
        self.assertEqual(records[0]["config"]["battery_chemistry"], 1)
        for record in records:
            self.assertNotIn("battery_voltage_v", json.dumps(record))
            self.assertNotIn("battery_soc_pct", json.dumps(record))
            self.assertNotIn("battery_capacity_pct", json.dumps(record))
        self.assertEqual(records[2]["error_type"], "TimeoutError")
        self.assertNotIn(secret.hex(), json.dumps(records))

    def test_session_log_telemetry_accepts_host_receive_time(self):
        telemetry = Telemetry(sequence=8)
        received_at = datetime(2026, 9, 18, 8, 30, tzinfo=timezone.utc)

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "session.jsonl"
            with SessionLogWriter(path) as writer:
                writer.write_telemetry(telemetry, received_at=received_at)

            record = json.loads(path.read_text(encoding="utf-8").strip())

        self.assertEqual(record["event"], "telemetry")
        self.assertEqual(record["recorded_at_utc"], "2026-09-18T08:30:00.000Z")
        self.assertEqual(record["sequence"], 8)

    def test_session_log_recursively_redacts_future_sensitive_payloads(self):
        secret = bytes(range(32))
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "session.jsonl"
            with SessionLogWriter(path) as writer:
                writer.write(
                    "future_event",
                    {
                        "nested": {
                            "AppKey": secret.hex(),
                            "app_key": secret,
                            "message": f"AppKey={secret.hex()}",
                        },
                        "raw_bytes": secret,
                    },
                )
                writer.write(
                    "after_config",
                    {"nested": {"raw_secret": secret.hex()}},
                )
                writer.write_state(
                    Config(app_key=secret, app_key_valid=True), Status()
                )
                writer.write(
                    "after_config_secret",
                    {"nested": {"raw_secret": secret.hex()}},
                )

            records = [
                json.loads(line)
                for line in path.read_text(encoding="utf-8").splitlines()
            ]

        rendered = json.dumps(records, ensure_ascii=False)
        self.assertNotIn(secret.hex(), rendered)
        self.assertEqual(records[0]["nested"]["AppKey"], "<redacted>")
        self.assertEqual(records[0]["nested"]["app_key"], "<redacted>")
        self.assertEqual(records[0]["raw_bytes"], "<binary 32 bytes>")
        self.assertEqual(
            records[3]["nested"]["raw_secret"], "<redacted>"
        )

    def test_session_log_serializes_complete_sample_result(self):
        result = SampleResult(
            ack=Frame(
                MessageType.ACK,
                0,
                4,
                encode_ack(
                    Ack(
                        original_message_type=MessageType.COMMAND,
                        success=True,
                        request_sequence=2,
                    )
                ),
            ),
            telemetry=Telemetry(sequence=12, gas_ppm=[Value(True, 1250)] + [Value(False, 0)] * 3),
            status=Status(time_sequence=12, power_domain_mask=0),
            baseline_sequence=11,
        )

        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "sample-session.jsonl"
            with SessionLogWriter(path) as writer:
                writer.write_event("sample", result)
            record = json.loads(path.read_text(encoding="utf-8").strip())

        self.assertEqual(record["event"], "sample")
        self.assertEqual(record["baseline_sequence"], 11)
        self.assertEqual(record["ack"]["message_type"], "ACK")
        self.assertEqual(record["telemetry"]["sequence"], 12)
        self.assertEqual(record["telemetry"]["gas_ppm"][0]["value"], 1.25)
        self.assertEqual(record["status"]["power_domain_mask"], 0)

    def test_telemetry_log_writer_exports_scaled_values_without_battery_state(self):
        telemetry = Telemetry(
            sequence=42,
            time_valid=True,
            epoch_s=1_800_000_000,
            status_flags=3,
            error_flags=4,
            temperature_centi_c=Value(True, 2350),
            humidity_centi_pct=Value(True, 4567),
            battery_mv=Value(True, 7312),
            battery_ma=Value(True, -125),
            battery_soc_permille=Value(True, 876),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
            lorawan_rssi_dbm=Value(True, -97),
            lorawan_joined=True,
            lorawan_uplink_ok=False,
            gas_ppm=[Value(True, 1000), Value(False, 0),
                     Value(True, 2000), Value(True, 3000)],
        )
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "telemetry.csv"
            with TelemetryLogWriter(path) as writer:
                writer.write(
                    telemetry,
                    received_at=datetime(2026, 9, 12, tzinfo=timezone.utc),
                )

            lines = path.read_text(encoding="utf-8").splitlines()
            self.assertEqual(lines[0].split(","), list(TELEMETRY_LOG_FIELDS))
            self.assertIn("2026-09-12T00:00:00.000Z", lines[1])
            self.assertIn(",23.5,45.67,", lines[1])
            self.assertNotIn("battery_", lines[0])
            self.assertNotIn("7.312", lines[1])
            self.assertNotIn("7312", lines[1])
            self.assertNotIn("-125", lines[1])
            self.assertNotIn("87.6", lines[1])
            self.assertNotIn("1200", lines[1])
            self.assertNotIn("1500", lines[1])
            self.assertIn(",-97,1,0,", lines[1])
            self.assertIn(",1.0,,2.0,3.0", lines[1])

    def test_telemetry_log_writer_append_does_not_duplicate_header(self):
        telemetry = Telemetry(sequence=1)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "telemetry.csv"
            with TelemetryLogWriter(path) as writer:
                writer.write(telemetry)
            with TelemetryLogWriter(path, append=True) as writer:
                writer.write(telemetry)

            self.assertEqual(
                path.read_text(encoding="utf-8").count("received_at_utc"),
                1,
            )


class SensorNodeConsoleCliTests(unittest.TestCase):
    def test_cli_reports_operational_failure_without_traceback(self):
        class FailingClient:
            closed = False

            def __init__(self, port, *, baudrate, key):
                self.port = port

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc, tb):
                type(self).closed = True

            def connect(self):
                raise TimeoutError("timed out waiting for a node frame")

        stderr = []
        with mock.patch("host.node_console.cli.NodeSerialClient", FailingClient):
            with mock.patch("sys.stderr.write", side_effect=stderr.append):
                exit_code = main(["--port", "COM6", "snapshot"])

        self.assertEqual(exit_code, 1)
        self.assertTrue(FailingClient.closed)
        rendered = "".join(stderr)
        self.assertIn("error: timed out waiting for a node frame", rendered)
        self.assertNotIn("Traceback", rendered)

    def test_status_and_telemetry_json_expose_named_masks_and_all_sensor_groups(self):
        status = Status(
            present_modules_mask=(1 << ModuleId.BMP585) | (1 << ModuleId.CO),
            status_flags=(1 << 0) | (1 << 5) | (1 << 7) | (1 << 8) | (1 << 9),
            error_flags=(1 << 1) | (1 << 8),
            battery_mv=Value(True, 7300),
            battery_soc_permille=Value(True, 812),
            battery_rep_cap_mah=Value(True, 1200),
            battery_full_cap_rep_mah=Value(True, 1500),
            power_domain_mask=(1 << 0) | (1 << 2),
        )
        status_json = _status_json(status)
        self.assertEqual(status_json["present_modules"], ["bmp585", "co"])
        self.assertEqual(
            status_json["status_flag_names"],
            [
                "pmic_present",
                "nor_log_ready",
                "sht40_ready",
            ],
        )
        self.assertEqual(status_json["error_flag_names"], ["ws302_read", "gas_read"])
        self.assertEqual(status_json["power_domains"], ["sensor_1", "sensor_3"])
        self.assertNotIn("battery_v", status_json)
        self.assertNotIn("battery_soc_pct", status_json)
        self.assertNotIn("battery_rep_cap_mah", status_json)
        self.assertNotIn("battery_full_cap_rep_mah", status_json)
        self.assertNotIn("battery_capacity_pct", status_json)

        telemetry = Telemetry(
            sequence=42,
            time_valid=True,
            epoch_s=1_800_000_000,
            pm1_0_ug_m3_milli=Value(True, 1200),
            pm2_5_ug_m3_milli=Value(True, 2300),
            sdp33_pressure_pa_milli=Value(True, 101325000),
            gas_ppm=[Value(True, 1000), Value(True, 2000),
                     Value(True, 3000), Value(True, 4000)],
        )
        telemetry_json = _telemetry_json(telemetry)
        self.assertEqual(telemetry_json["pm2_5_ug_m3"], 2.3)
        self.assertEqual(telemetry_json["sdp33_pressure_pa"], 101325)
        self.assertEqual(telemetry_json["gas_so2_ppm"], 3.0)
        self.assertEqual(telemetry_json["gas_co_ppm"], 1.0)
        self.assertIn("lorawan_uplink_ok", telemetry_json)
        self.assertEqual(telemetry_json["sequence"], 42)
        self.assertEqual(telemetry_json["seq"], 42)
        self.assertTrue(telemetry_json["time_valid"])
        self.assertEqual(telemetry_json["epoch_s"], 1_800_000_000)
        self.assertIsNone(telemetry_json["received_at_utc"])
        received_at = datetime(2027, 1, 15, 8, 0, tzinfo=timezone.utc)
        observed = _telemetry_json(
            telemetry,
            received_at=received_at,
            now=received_at.replace(second=1),
        )
        self.assertEqual(observed["received_at_utc"], "2027-01-15T08:00:00Z")
        self.assertEqual(observed["upload_age_s"], 1.0)

    def test_cli_parser_accepts_connection_sync_and_module_controls(self):
        parser = build_parser()
        args = parser.parse_args(
            [
                "--port",
                "COM7",
                "set-module",
                "no2",
                "--no-enabled",
                "--interval-s",
                "300",
                "--warmup-ms",
                "30000",
                "--active-ms",
                "1000",
                "--uart-channel",
                "1",
                "--persist",
            ]
        )
        self.assertEqual(args.command, "set-module")
        self.assertEqual(args.module, "no2")
        self.assertFalse(args.enabled)
        self.assertEqual(args.uart_channel, 1)
        self.assertTrue(args.persist)

        log_args = parser.parse_args(
            [
                "--port",
                "COM7",
                "read-logs",
                "--source",
                "nor",
                "--max-records",
                "12",
            ]
        )
        self.assertEqual(log_args.command, "read-logs")
        self.assertEqual(log_args.source, "nor")
        self.assertEqual(log_args.start_cursor, 0)
        self.assertEqual(log_args.max_records, 12)

        resumed_log_args = parser.parse_args(
            [
                "--port",
                "COM7",
                "read-logs",
                "--source",
                "internal-flash",
                "--start-cursor",
                "4294967295",
                "--max-records",
                "1",
            ]
        )
        self.assertEqual(resumed_log_args.start_cursor, 0xFFFFFFFF)
        self.assertEqual(resumed_log_args.max_records, 1)

        monitor_args = parser.parse_args(
            ["--port", "/dev/ttyUSB0", "monitor", "--log", "out.csv", "--count", "2"]
        )
        self.assertEqual(monitor_args.log, "out.csv")
        self.assertEqual(monitor_args.count, 2)

        sample_args = parser.parse_args(
            [
                "--port",
                "COM7",
                "sample",
                "--telemetry-timeout",
                "30",
                "--settle-timeout",
                "4",
                "--log",
                "sample.csv",
            ]
        )
        self.assertEqual(sample_args.command, "sample")
        self.assertEqual(sample_args.telemetry_timeout, 30.0)
        self.assertEqual(sample_args.settle_timeout, 4.0)
        self.assertEqual(sample_args.log, "sample.csv")

        gui_args = parser.parse_args(
            ["--port", "COM7", "--baudrate", "115200", "gui"]
        )
        self.assertEqual(gui_args.command, "gui")
        self.assertEqual(gui_args.port, "COM7")
        self.assertEqual(gui_args.baudrate, 115200)

        session_args = parser.parse_args(
            [
                "--port",
                "COM7",
                "--session-log",
                "session.jsonl",
                "status",
            ]
        )
        self.assertEqual(session_args.session_log, "session.jsonl")

        node_key_args = parser.parse_args(
            [
                "--port",
                "COM7",
                "set-node-key",
                "--app-key-hex",
                "00" * 32,
                "--device-id-hex",
                "0200000000000001",
            ]
        )
        self.assertEqual(node_key_args.command, "set-node-key")
        self.assertEqual(node_key_args.app_key_hex, b"\0" * 32)
        self.assertEqual(
            node_key_args.device_id_hex,
            bytes.fromhex("0200000000000001"),
        )
        self.assertTrue(node_key_args.persist)

        lorawan_args = parser.parse_args(
            [
                "--transport",
                "lorawan",
                "--chirpstack-host",
                "broker.example.org",
                "--mqtt-port",
                "1883",
                "--application-id",
                "app-id",
                "--dev-eui",
                "0200000000000001",
                "--node-id-hex",
                "1716151413121110",
                "--key-hex",
                "00" * 32,
                "status",
            ]
        )
        self.assertEqual(lorawan_args.transport, "lorawan")
        self.assertEqual(lorawan_args.chirpstack_host, "broker.example.org")
        self.assertEqual(lorawan_args.mqtt_port, 1883)
        self.assertEqual(lorawan_args.application_id, "app-id")
        self.assertEqual(lorawan_args.dev_eui, "0200000000000001")
        self.assertEqual(lorawan_args.node_id_hex, 0x1716151413121110)

    def test_cli_parser_rejects_values_outside_firmware_limits(self):
        parser = build_parser()
        invalid_arguments = (
            ["--port", "COM6", "set-runtime", "--report-interval-s", "0"],
            ["--port", "COM6", "set-runtime", "--charge-current-ma", "49"],
            ["--port", "COM6", "set-runtime", "--input-current-ma", "3301"],
            [
                "--port", "COM6", "set-module", "ws302",
                "--interval-s", "1", "--warmup-ms", "0", "--active-ms", "300001",
            ],
            [
                "--port", "COM6", "set-module", "ws302",
                "--interval-s", "1", "--warmup-ms", "0", "--active-ms", "1",
                "--uart-channel", "4",
            ],
        )
        for arguments in invalid_arguments:
            with self.subTest(arguments=arguments):
                with self.assertRaises(SystemExit):
                    parser.parse_args(arguments)

    def test_read_logs_cli_outputs_start_and_continuation_cursors(self):
        page = LogPage(
            source=LogSource.NOR,
            end_of_log=False,
            next_cursor=123,
            sequence=7,
            timestamp_or_sequence=1_800_000_000,
            record_type=2,
            payload=b"record",
        )
        result = LogReadResult(
            records=[page],
            start_cursor=100,
            next_cursor=123,
            end_of_log=False,
        )
        calls = []

        class FakeClient:
            def __init__(self, port, *, baudrate, key):
                self.port = port
                self.baudrate = baudrate
                self.key = key

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc, tb):
                return None

            def connect(self):
                return NodeState(Config(), Status())

            def read_logs_result(self, source, *, start_cursor, max_records):
                calls.append((source, start_cursor, max_records))
                return result

        output = []
        with mock.patch("host.node_console.cli.NodeSerialClient", FakeClient):
            with mock.patch("builtins.print", side_effect=output.append):
                exit_code = main(
                    [
                        "--port",
                        "COM7",
                        "read-logs",
                        "--source",
                        "nor",
                        "--start-cursor",
                        "100",
                        "--max-records",
                        "1",
                    ]
                )

        self.assertEqual(exit_code, 0)
        self.assertEqual(calls, [(LogSource.NOR, 100, 1)])
        rendered = json.loads(output[-1])
        self.assertEqual(rendered["start_cursor"], 100)
        self.assertEqual(rendered["next_cursor"], 123)
        self.assertFalse(rendered["end_of_log"])
        self.assertEqual(rendered["count"], 1)
        self.assertEqual(rendered["records"][0]["payload_hex"], "7265636f7264")

    def test_sample_cli_outputs_telemetry_and_final_power_state(self):
        result = SampleResult(
            ack=Frame(
                MessageType.ACK,
                0,
                12,
                encode_ack(
                    Ack(
                        original_message_type=MessageType.COMMAND,
                        success=True,
                        request_sequence=2,
                    )
                ),
            ),
            telemetry=Telemetry(
                sequence=9,
                gas_ppm=[Value(True, 1250), Value(False, 0), Value(False, 0), Value(False, 0)],
            ),
            status=Status(device_id=0, time_sequence=9, power_domain_mask=0),
            baseline_sequence=8,
        )
        calls = []

        class FakeClient:
            def __init__(self, port, *, baudrate, key):
                self.port = port
                self.baudrate = baudrate
                self.key = key

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc, tb):
                return None

            def connect(self):
                return NodeState(Config(), Status())

            def sample_once(self, *, telemetry_timeout, settle_timeout):
                calls.append((telemetry_timeout, settle_timeout))
                return result

        output = []
        with mock.patch("host.node_console.cli.NodeSerialClient", FakeClient):
            with mock.patch("builtins.print", side_effect=output.append):
                exit_code = main(
                    [
                        "--port",
                        "COM7",
                        "sample",
                        "--telemetry-timeout",
                        "30",
                        "--settle-timeout",
                        "4",
                    ]
                )

        self.assertEqual(exit_code, 0)
        self.assertEqual(calls, [(30.0, 4.0)])
        rendered = json.loads(output[-1])
        self.assertEqual(rendered["baseline_sequence"], 8)
        self.assertEqual(rendered["telemetry"]["seq"], 9)
        self.assertEqual(rendered["telemetry"]["gas_co_ppm"], 1.25)
        self.assertEqual(rendered["status"]["power_domain_mask"], 0)

    def test_cli_parser_exposes_host_console_version(self):
        parser = build_parser()
        with self.assertRaises(SystemExit) as context:
            parser.parse_args(["--version"])
        self.assertEqual(context.exception.code, 0)

    def test_lorawan_cli_executes_module_schedule_and_prints_readback(self):
        key = bytes(range(32))
        device_id = 0x1716151413121110
        config = Config(
            device_id=device_id.to_bytes(8, "little"),
            app_key=key,
            app_key_valid=True,
        )
        status = Status(device_id=device_id, config_dirty=False)
        transport_calls = []
        client_calls = []

        class FakeTransport:
            def __init__(self, **kwargs):
                transport_calls.append(kwargs)

        class FakeClient:
            def __init__(self, transport, **kwargs):
                client_calls.append((transport, kwargs))

            def __enter__(self):
                return self

            def __exit__(self, exc_type, exc, tb):
                return None

            def read_config(self):
                return deepcopy(config)

            def read_status(self):
                return status

            def set_module(self, module, **kwargs):
                updated = deepcopy(config)
                schedule = updated.modules[int(module)]
                schedule.enabled = kwargs["enabled"]
                schedule.interval_s = kwargs["interval_s"]
                schedule.warmup_ms = kwargs["warmup_ms"]
                schedule.active_ms = kwargs["active_ms"]
                if module == ModuleId.WS302:
                    updated.ws302_interval_s = kwargs["interval_s"]
                return SimpleNamespace(config=updated, status=status)

        output = []
        with mock.patch(
            "host.node_console.cli.ChirpStackMqttTransport", FakeTransport
        ), mock.patch("host.node_console.cli.NodeLoRaWANClient", FakeClient), mock.patch(
            "builtins.print", side_effect=output.append
        ):
            exit_code = main(
                [
                    "--transport",
                    "lorawan",
                    "--chirpstack-host",
                    "broker.example.org",
                    "--application-id",
                    "app-id",
                    "--dev-eui",
                    "0200000000000001",
                    "--node-id-hex",
                    f"{device_id:016x}",
                    "--key-hex",
                    key.hex(),
                    "set-module",
                    "ws302",
                    "--interval-s",
                    "17",
                    "--warmup-ms",
                    "700",
                    "--active-ms",
                    "900",
                    "--persist",
                ]
            )

        self.assertEqual(exit_code, 0)
        self.assertEqual(transport_calls[0]["host"], "broker.example.org")
        self.assertEqual(client_calls[0][1]["key"], key)
        rendered = json.loads(output[-1])
        self.assertEqual(rendered["transport"], "lorawan")
        self.assertEqual(rendered["module"], "ws302")
        self.assertTrue(rendered["persisted"])
        ws302 = next(
            item
            for item in rendered["config"]["modules"]
            if item["module"] == "ws302"
        )
        self.assertEqual(
            ws302["interval_s"],
            17,
        )


if __name__ == "__main__":
    unittest.main()
