"""Tkinter desktop GUI for configuring and monitoring a sensor node."""

from __future__ import annotations

import queue
from copy import deepcopy
from datetime import datetime, timezone
from typing import Mapping

import tkinter as tk
from tkinter import messagebox, ttk

from . import HOST_CONSOLE_VERSION
from .controller import (
    ControllerEvent as ControllerEvent,
    NodeConsoleController as NodeConsoleController,
    TelemetryObservation as TelemetryObservation,
    _single_module_schedule_change as _single_module_schedule_change,
)
from .log import SessionLogWriter
from .protocol import (
    BATTERY_CHEMISTRY_LIFEPO4,
    Config,
    MAX_CHARGE_CURRENT_MA,
    MAX_CHARGE_VOLTAGE_MV,
    MAX_INPUT_CURRENT_MA,
    MAX_INTERVAL_S,
    MAX_LORAWAN_ACK_TIMEOUT_S,
    MAX_LORAWAN_JOIN_TIMEOUT_S,
    MAX_MODULE_ACTIVE_MS,
    MAX_MODULE_WARMUP_MS,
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
    MIN_SAMPLE_PERIOD_MS,
    MIN_THP_WINDOW_S,
    ModuleId,
    ModuleSchedule,
    ProtocolError,
    Status,
    Telemetry,
    Value,
    validate_config,
)
from .serial_client import NodeState, SampleResult, list_ports


MODULE_LABELS = {
    ModuleId.BMP585: "BMP585",
    ModuleId.WS302: "WS302",
    ModuleId.SPS30: "SPS30",
    ModuleId.SDP33: "SDP33",
    ModuleId.CO: "CO",
    ModuleId.NO2: "NO2",
    ModuleId.SO2: "SO2",
    ModuleId.EXTRA: "Extra gas",
}
POWER_DOMAIN_LABELS = {
    0: "Sensor 1",
    1: "Sensor 2",
    2: "Sensor 3",
}
MODULE_POWER_DOMAINS = {
    ModuleId.BMP585: "AON / MCU",
    ModuleId.WS302: "Sensor 1",
    ModuleId.SPS30: "Sensor 2",
    ModuleId.SDP33: "Sensor 3",
    ModuleId.CO: "Sensor 2",
    ModuleId.NO2: "Sensor 2",
    ModuleId.SO2: "Sensor 2",
    ModuleId.EXTRA: "Sensor 2",
}
MODULE_EDITABLE_FIELDS = ("enabled", "interval_s", "warmup_ms", "active_ms")
TRANSPORT_SERIAL = "Serial USB"
TRANSPORT_LORAWAN = "ChirpStack LoRaWAN"


def _create_app_key_entry(
    parent: ttk.Widget,
    variable: tk.StringVar,
) -> ttk.Entry:
    """Create the AppKey editor without exposing its contents on screen."""

    return ttk.Entry(parent, textvariable=variable, width=38, show="*")


def _mask_names(mask: int, names: Mapping[int, str]) -> list[str]:
    return [name for bit, name in names.items() if mask & (1 << bit)]


def _value_text(
    value: Value,
    *,
    scale: float = 1.0,
    unit: str = "",
    digits: int | None = None,
) -> str:
    if not value.valid:
        return "--"
    number = value.value / scale
    if digits is None:
        rendered = f"{number:g}"
    else:
        rendered = f"{number:.{digits}f}"
    return f"{rendered} {unit}".strip()


def _utc_datetime(value: datetime) -> datetime:
    if value.tzinfo is None:
        value = value.replace(tzinfo=timezone.utc)
    return value.astimezone(timezone.utc)


def _upload_age_text(
    received_at: datetime | None,
    *,
    now: datetime | None = None,
) -> str:
    if received_at is None:
        return "--"
    reference = _utc_datetime(now or datetime.now(timezone.utc))
    age_s = max(0, int((reference - _utc_datetime(received_at)).total_seconds()))
    if age_s < 60:
        return f"{age_s} s ago"
    if age_s < 3600:
        return f"{age_s // 60} min ago"
    if age_s < 86400:
        return f"{age_s // 3600} h ago"
    return f"{age_s // 86400} d ago"


def telemetry_display(
    telemetry: Telemetry,
    *,
    received_at: datetime | None = None,
    now: datetime | None = None,
) -> dict[str, str]:
    """Return stable, human-readable values for the telemetry panel."""

    return {
        "temperature": _value_text(
            telemetry.temperature_centi_c, scale=100, unit="C", digits=2
        ),
        "humidity": _value_text(
            telemetry.humidity_centi_pct, scale=100, unit="%RH", digits=2
        ),
        "pressure": _value_text(telemetry.pressure_pa, unit="Pa"),
        "wind_direction": _value_text(
            telemetry.wind_direction_centi_deg, scale=100, unit="deg", digits=2
        ),
        "wind_speed": _value_text(
            telemetry.wind_speed_mmps, scale=1000, unit="m/s", digits=3
        ),
        "pm1_0": _value_text(
            telemetry.pm1_0_ug_m3_milli, scale=1000, unit="ug/m3", digits=3
        ),
        "pm2_5": _value_text(
            telemetry.pm2_5_ug_m3_milli, scale=1000, unit="ug/m3", digits=3
        ),
        "pm4_0": _value_text(
            telemetry.pm4_0_ug_m3_milli, scale=1000, unit="ug/m3", digits=3
        ),
        "pm10": _value_text(
            telemetry.pm10_ug_m3_milli, scale=1000, unit="ug/m3", digits=3
        ),
        "sdp33_pressure": _value_text(
            telemetry.sdp33_pressure_pa_milli, scale=1000, unit="Pa", digits=3
        ),
        "sdp33_temperature": _value_text(
            telemetry.sdp33_temperature_centi_c, scale=100, unit="C", digits=2
        ),
        "gas_co": _value_text(
            telemetry.gas_ppm[0], scale=1000, unit="ppm", digits=3
        ),
        "gas_no2": _value_text(
            telemetry.gas_ppm[1], scale=1000, unit="ppm", digits=3
        ),
        "gas_so2": _value_text(
            telemetry.gas_ppm[2], scale=1000, unit="ppm", digits=3
        ),
        "gas_extra": _value_text(
            telemetry.gas_ppm[3], scale=1000, unit="ppm", digits=3
        ),
        "lorawan_rssi": _value_text(
            telemetry.lorawan_rssi_dbm, unit="dBm", digits=0
        ),
        "time": (
            datetime.fromtimestamp(telemetry.epoch_s, timezone.utc).isoformat(
                timespec="seconds"
            )
            if telemetry.time_valid
            else "--"
        ),
        "last_received": (
            _utc_datetime(received_at).isoformat(timespec="seconds")
            if received_at is not None
            else "--"
        ),
        "upload_age": _upload_age_text(received_at, now=now),
        "sequence": str(telemetry.sequence),
        "present_modules": ", ".join(
            _mask_names(
                telemetry.present_modules_mask,
                {int(module): MODULE_LABELS[module] for module in ModuleId},
            )
        )
        or "none",
        "lorawan": (
            f"joined={'yes' if telemetry.lorawan_joined else 'no'}, "
            f"uplink={'ok' if telemetry.lorawan_uplink_ok else 'not confirmed'}"
        ),
    }


def status_display(status: Status) -> dict[str, str]:
    """Return stable, human-readable values for the status panel."""

    return {
        "firmware": (
            f"{status.firmware_version_major}."
            f"{status.firmware_version_minor}."
            f"{status.firmware_version_patch}"
        ),
        "device_id": f"{status.device_id:016x}",
        "present_modules": ", ".join(
            _mask_names(
                status.present_modules_mask,
                {int(module): MODULE_LABELS[module] for module in ModuleId},
            )
        )
        or "none",
        "power_domains": ", ".join(
            _mask_names(status.power_domain_mask, POWER_DOMAIN_LABELS)
        )
        or "all off",
        "time": (
            datetime.fromtimestamp(status.epoch_s, timezone.utc).isoformat(
                timespec="seconds"
            )
            if status.time_valid
            else "not synchronized"
        ),
        "cycle": "active" if status.cycle_active else "idle",
        "config": "dirty" if status.config_dirty else "saved",
        "lorawan": (
            f"joined={'yes' if status.lorawan_joined else 'no'}, "
            f"uplink={'ok' if status.lorawan_uplink_ok else 'not confirmed'}"
        ),
    }


def module_form_values(config: Config) -> dict[ModuleId, dict[str, object]]:
    """Convert a Config into editable values keyed by ModuleId."""

    return {
        module: {
            "enabled": config.modules[int(module)].enabled,
            "interval_s": config.modules[int(module)].interval_s,
            "warmup_ms": config.modules[int(module)].warmup_ms,
            "active_ms": config.modules[int(module)].active_ms,
            "uart_channel": config.modules[int(module)].uart_channel,
        }
        for module in ModuleId
    }


def module_table_rows(config: Config) -> list[dict[str, object]]:
    """Return module schedules in a table-friendly representation."""

    return [
        {
            "module": module,
            "name": MODULE_LABELS[module],
            "power_domain": MODULE_POWER_DOMAINS[module],
            **module_form_values(config)[module],
        }
        for module in ModuleId
    ]


def _field(values: Mapping[str, object], name: str, default: object) -> object:
    return values[name] if name in values else default


def _int_field(values: Mapping[str, object], name: str, default: int) -> int:
    raw = _field(values, name, default)
    try:
        return int(str(raw).strip())
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be an integer") from exc


def _bool_field(values: Mapping[str, object], name: str, default: bool) -> bool:
    raw = _field(values, name, default)
    if isinstance(raw, bool):
        return raw
    text = str(raw).strip().lower()
    if text in {"1", "true", "yes", "on"}:
        return True
    if text in {"0", "false", "no", "off"}:
        return False
    raise ValueError(f"{name} must be a boolean")


def config_from_form(
    base_config: Config,
    *,
    global_values: Mapping[str, object] | None = None,
    module_values: Mapping[object, Mapping[str, object]] | None = None,
) -> Config:
    """Build and validate a Config from GUI form values.

    ``module_values`` accepts ModuleId keys, integer keys, or lower-case module
    names. Missing entries retain the corresponding values from ``base_config``.
    """

    updated = deepcopy(base_config)
    globals_map = global_values or {}
    for name in (
        "report_interval_s",
        "thp_window_s",
        "thp_sample_period_ms",
        "lorawan_join_timeout_s",
        "lorawan_ack_timeout_s",
        "charge_voltage_mv",
        "charge_current_ma",
        "input_current_ma",
    ):
        if name in globals_map:
            setattr(updated, name, _int_field(globals_map, name, getattr(updated, name)))
    if "probe_on_boot" in globals_map:
        updated.probe_on_boot = _bool_field(
            globals_map, "probe_on_boot", updated.probe_on_boot
        )

    values_map = module_values or {}
    for module in ModuleId:
        values = values_map.get(module)
        if values is None:
            values = values_map.get(int(module))
        if values is None:
            values = values_map.get(module.name.lower())
        if values is None:
            continue
        current = updated.modules[int(module)]
        updated.modules[int(module)] = ModuleSchedule(
            enabled=_bool_field(values, "enabled", current.enabled),
            interval_s=_int_field(values, "interval_s", current.interval_s),
            warmup_ms=_int_field(values, "warmup_ms", current.warmup_ms),
            active_ms=_int_field(values, "active_ms", current.active_ms),
            uart_channel=_int_field(
                values, "uart_channel", current.uart_channel
            ),
        )

    ws302_in_module_values = any(
        key in values_map
        for key in (ModuleId.WS302, int(ModuleId.WS302), ModuleId.WS302.name.lower())
    )
    if "ws302_interval_s" in globals_map and not ws302_in_module_values:
        updated.ws302_interval_s = _int_field(
            globals_map, "ws302_interval_s", updated.ws302_interval_s
        )
    else:
        updated.ws302_interval_s = updated.modules[int(ModuleId.WS302)].interval_s
    validate_config(updated)
    return updated


def parse_key_hex(value: str) -> bytes | None:
    """Parse the optional 32-byte protocol key used by the GUI."""

    text = value.strip()
    if not text:
        return None
    try:
        key = bytes.fromhex(text.removeprefix("0x"))
    except ValueError as exc:
        raise ValueError("key must be hexadecimal") from exc
    if len(key) != 32:
        raise ValueError("key must contain 32 bytes in hex")
    return key


def parse_node_id_hex(value: str) -> int:
    """Parse an optional node-protocol identity without persisting it."""

    text = value.strip().removeprefix("0x")
    if not text:
        return 0
    if len(text) > 16:
        raise ValueError("node ID must contain at most 8 bytes in hex")
    try:
        return int(text, 16)
    except ValueError as exc:
        raise ValueError("node ID must be hexadecimal") from exc


class NodeConsoleApp(tk.Tk):
    """Cross-platform Tkinter application for sensor-node configuration."""

    def __init__(
        self,
        *,
        port: str | None = None,
        baudrate: int = 115200,
        key: bytes | None = None,
        controller: NodeConsoleController | None = None,
        session_log_path: str | None = None,
        transport: str = "serial",
        chirpstack_host: str | None = None,
        mqtt_port: int = 1883,
        application_id: str | None = None,
        dev_eui: str | None = None,
        node_device_id: int = 0,
        response_timeout: float = 120.0,
    ) -> None:
        super().__init__()
        self.title(f"Sensor Node Console {HOST_CONSOLE_VERSION}")
        # The configuration form contains two global rows and eight module
        # rows. Keep enough vertical space for those rows on first launch;
        # the activity log is the flexible region when the window is resized.
        self.minsize(1280, 980)
        self.geometry("1440x1080")
        if controller is not None:
            self.controller = controller
        else:
            session_logger = (
                SessionLogWriter(session_log_path)
                if session_log_path
                else None
            )
            self.controller = NodeConsoleController(
                session_logger=session_logger
            )
        self.config_state: Config | None = None
        self.status_state: Status | None = None
        self._closing = False
        self._poll_id: str | None = None
        self._last_received_at: datetime | None = None
        self._module_vars: dict[ModuleId, dict[str, tk.Variable]] = {}
        self._global_vars: dict[str, tk.Variable] = {}
        self._telemetry_vars = {
            key: tk.StringVar(value="--")
            for key in (
                "temperature",
                "humidity",
                "pressure",
                "wind_direction",
                "wind_speed",
                "pm1_0",
                "pm2_5",
                "pm4_0",
                "pm10",
                "sdp33_pressure",
                "sdp33_temperature",
                "gas_co",
                "gas_no2",
                "gas_so2",
                "gas_extra",
                "lorawan_rssi",
                "last_received",
                "upload_age",
            )
        }
        self._status_vars = {
            key: tk.StringVar(value="--")
            for key in (
                "firmware",
                "device_id",
                "present_modules",
                "power_domains",
                "time",
                "cycle",
                "config",
                "lorawan",
            )
        }
        self._connection_var = tk.StringVar(value="Disconnected")
        self._activity_var = tk.StringVar(value="Ready")
        self._transport_var = tk.StringVar(
            value=(
                TRANSPORT_LORAWAN
                if transport.casefold() == "lorawan"
                else TRANSPORT_SERIAL
            )
        )
        self._requested_transport = (
            "lorawan" if transport.casefold() == "lorawan" else "serial"
        )
        self._port_var = tk.StringVar(value=port or "")
        self._baud_var = tk.StringVar(value=str(baudrate))
        self._key_var = tk.StringVar(value="")
        self._chirpstack_host_var = tk.StringVar(
            value=chirpstack_host or "localhost"
        )
        self._mqtt_port_var = tk.StringVar(value=str(mqtt_port))
        self._application_id_var = tk.StringVar(value=application_id or "")
        self._dev_eui_var = tk.StringVar(value=dev_eui or "")
        self._node_id_var = tk.StringVar(
            value=f"{node_device_id:016x}" if node_device_id else ""
        )
        self._response_timeout_var = tk.StringVar(value=f"{response_timeout:g}")
        self._battery_cells_var = tk.StringVar(value="--")
        self._battery_chemistry_var = tk.StringVar(value="--")
        if key:
            self._key_var.set(key.hex())
        self._build_ui()
        self.refresh_ports()
        self._poll_id = self.after(100, self._drain_events)

    def _build_ui(self) -> None:
        self.columnconfigure(0, weight=1)
        self.rowconfigure(2, weight=1)
        self._build_connection_panel()
        self._build_command_bar()
        self._build_content()
        self._set_action_state(False)

    def _build_connection_panel(self) -> None:
        connection = ttk.LabelFrame(self, text="Connection", padding=8)
        connection.grid(row=0, column=0, sticky="ew", padx=8, pady=(8, 4))
        connection.columnconfigure(1, weight=1)
        ttk.Label(connection, text="Transport").grid(
            row=0, column=0, sticky="w"
        )
        self._transport_combo = ttk.Combobox(
            connection,
            textvariable=self._transport_var,
            values=(TRANSPORT_SERIAL, TRANSPORT_LORAWAN),
            state="readonly",
            width=22,
        )
        self._transport_combo.grid(row=0, column=1, sticky="w", padx=(6, 14))
        self._transport_combo.bind(
            "<<ComboboxSelected>>", self._transport_changed
        )
        ttk.Label(connection, text="Node key hex").grid(
            row=0, column=2, sticky="w"
        )
        _create_app_key_entry(connection, self._key_var).grid(
            row=0, column=3, sticky="ew", padx=(6, 12)
        )
        connection.columnconfigure(3, weight=1)
        self._connect_button = ttk.Button(
            connection, text="Connect", command=self._connect
        )
        self._connect_button.grid(row=0, column=4, padx=(0, 6))
        self._disconnect_button = ttk.Button(
            connection,
            text="Disconnect",
            command=self._disconnect,
            state=tk.DISABLED,
        )
        self._disconnect_button.grid(row=0, column=5)

        self._build_serial_fields(connection)
        self._build_lorawan_fields(connection)
        ttk.Label(connection, textvariable=self._connection_var).grid(
            row=2, column=0, columnspan=6, sticky="w", pady=(7, 0)
        )
        self._show_transport_fields()

    def _build_serial_fields(self, connection: ttk.LabelFrame) -> None:
        self._serial_connection_frame = ttk.Frame(connection)
        self._serial_connection_frame.grid(
            row=1, column=0, columnspan=6, sticky="ew", pady=(8, 0)
        )
        self._serial_connection_frame.columnconfigure(1, weight=1)
        ttk.Label(self._serial_connection_frame, text="Port").grid(
            row=0, column=0, sticky="w"
        )
        self._port_combo = ttk.Combobox(
            self._serial_connection_frame,
            textvariable=self._port_var,
            width=24,
        )
        self._port_combo.grid(row=0, column=1, sticky="ew", padx=(6, 10))
        ttk.Button(
            self._serial_connection_frame,
            text="Refresh",
            command=self.refresh_ports,
        ).grid(
            row=0, column=2, padx=(0, 12)
        )
        ttk.Label(self._serial_connection_frame, text="Baud").grid(
            row=0, column=3, sticky="w"
        )
        ttk.Entry(
            self._serial_connection_frame,
            textvariable=self._baud_var,
            width=10,
        ).grid(
            row=0, column=4, padx=(6, 12)
        )

    def _build_lorawan_fields(self, connection: ttk.LabelFrame) -> None:
        self._lorawan_connection_frame = ttk.Frame(connection)
        self._lorawan_connection_frame.columnconfigure(1, weight=1)
        self._lorawan_connection_frame.columnconfigure(5, weight=1)
        ttk.Label(self._lorawan_connection_frame, text="Host").grid(
            row=0, column=0, sticky="w"
        )
        ttk.Entry(
            self._lorawan_connection_frame,
            textvariable=self._chirpstack_host_var,
            width=18,
        ).grid(row=0, column=1, sticky="ew", padx=(6, 12))
        ttk.Label(self._lorawan_connection_frame, text="MQTT port").grid(
            row=0, column=2, sticky="w"
        )
        ttk.Entry(
            self._lorawan_connection_frame,
            textvariable=self._mqtt_port_var,
            width=7,
        ).grid(row=0, column=3, padx=(6, 12))
        ttk.Label(self._lorawan_connection_frame, text="Application ID").grid(
            row=0, column=4, sticky="w"
        )
        ttk.Entry(
            self._lorawan_connection_frame,
            textvariable=self._application_id_var,
            width=38,
        ).grid(row=0, column=5, sticky="ew", padx=(6, 0))
        ttk.Label(self._lorawan_connection_frame, text="DevEUI").grid(
            row=1, column=0, sticky="w", pady=(6, 0)
        )
        ttk.Entry(
            self._lorawan_connection_frame,
            textvariable=self._dev_eui_var,
            width=18,
        ).grid(row=1, column=1, sticky="ew", padx=(6, 12), pady=(6, 0))
        ttk.Label(self._lorawan_connection_frame, text="Node ID").grid(
            row=1, column=2, sticky="w", pady=(6, 0)
        )
        ttk.Entry(
            self._lorawan_connection_frame,
            textvariable=self._node_id_var,
            width=18,
        ).grid(row=1, column=3, padx=(6, 12), pady=(6, 0))
        ttk.Label(self._lorawan_connection_frame, text="Timeout (s)").grid(
            row=1, column=4, sticky="w", pady=(6, 0)
        )
        ttk.Entry(
            self._lorawan_connection_frame,
            textvariable=self._response_timeout_var,
            width=10,
        ).grid(row=1, column=5, sticky="w", padx=(6, 0), pady=(6, 0))

    def _build_command_bar(self) -> None:
        actions = ttk.Frame(self, padding=(8, 0, 8, 4))
        actions.grid(row=1, column=0, sticky="ew")
        self._save_button = ttk.Button(
            actions, text="Save configuration", command=self._save_config
        )
        self._save_button.pack(side=tk.LEFT)
        self._apply_button = ttk.Button(
            actions, text="Apply now", command=self._apply_config
        )
        self._apply_button.pack(side=tk.LEFT, padx=(6, 0))
        self._provision_key_button = ttk.Button(
            actions, text="Provision key", command=self._provision_node_key
        )
        self._provision_key_button.pack(side=tk.LEFT, padx=(6, 0))
        self._time_button = ttk.Button(
            actions, text="Set PC time", command=self._set_time
        )
        self._time_button.pack(side=tk.LEFT, padx=(6, 0))
        self._sample_button = ttk.Button(
            actions, text="Force sample", command=self._force_sample
        )
        self._sample_button.pack(side=tk.LEFT, padx=(6, 0))
        self._refresh_state_button = ttk.Button(
            actions, text="Refresh state", command=self._refresh_state
        )
        self._refresh_state_button.pack(side=tk.LEFT, padx=(6, 0))
        self._monitor_button = ttk.Button(
            actions, text="Start monitor", command=self._toggle_monitor
        )
        self._monitor_button.pack(side=tk.LEFT, padx=(6, 0))
        ttk.Label(actions, textvariable=self._activity_var).pack(
            side=tk.LEFT, padx=(16, 0)
        )

    def _build_content(self) -> None:
        content = ttk.Frame(self, padding=(8, 0, 8, 8))
        content.grid(row=2, column=0, sticky="nsew")
        content.columnconfigure(0, weight=3)
        content.columnconfigure(1, weight=2)
        # Configuration and module schedules must retain their requested
        # heights. Only the activity log should expand or contract.
        content.rowconfigure(3, weight=1)
        self._build_telemetry_panel(content)
        self._build_status_panel(content)
        self._build_config_panel(content)
        self._build_schedule_panel(content)
        self._build_activity_log(content)

    def _build_telemetry_panel(self, content: ttk.Frame) -> None:
        telemetry_box = ttk.LabelFrame(content, text="Telemetry", padding=8)
        telemetry_box.grid(row=0, column=0, sticky="nsew", padx=(0, 4), pady=4)
        for column in range(4):
            telemetry_box.columnconfigure(column, weight=1)
        telemetry_items = (
            ("Temperature", "temperature"),
            ("Humidity", "humidity"),
            ("Pressure", "pressure"),
            ("Wind direction", "wind_direction"),
            ("Wind speed", "wind_speed"),
            ("PM1.0", "pm1_0"),
            ("PM2.5", "pm2_5"),
            ("PM4.0", "pm4_0"),
            ("PM10", "pm10"),
            ("SDP33 dP", "sdp33_pressure"),
            ("SDP33 temp", "sdp33_temperature"),
            ("CO", "gas_co"),
            ("NO2", "gas_no2"),
            ("SO2", "gas_so2"),
            ("Extra gas", "gas_extra"),
            ("LoRa RSSI", "lorawan_rssi"),
            ("Last received", "last_received"),
            ("Upload age", "upload_age"),
        )
        for index, (label, key) in enumerate(telemetry_items):
            row, column = divmod(index, 4)
            ttk.Label(telemetry_box, text=label).grid(
                row=row * 2, column=column, sticky="w", padx=6, pady=(2, 0)
            )
            ttk.Label(
                telemetry_box,
                textvariable=self._telemetry_vars[key],
                font=("TkDefaultFont", 12, "bold"),
            ).grid(
                row=row * 2 + 1,
                column=column,
                sticky="w",
                padx=6,
                pady=(0, 4),
            )

    def _build_status_panel(self, content: ttk.Frame) -> None:
        status_box = ttk.LabelFrame(content, text="Node status", padding=8)
        status_box.grid(row=0, column=1, sticky="nsew", padx=(4, 0), pady=4)
        status_box.columnconfigure(1, weight=1)
        status_items = (
            ("Firmware", "firmware"),
            ("Device ID", "device_id"),
            ("Present modules", "present_modules"),
            ("Power domains", "power_domains"),
            ("Time", "time"),
            ("Cycle", "cycle"),
            ("Config", "config"),
            ("LoRaWAN", "lorawan"),
        )
        for row, (label, key) in enumerate(status_items):
            ttk.Label(status_box, text=label).grid(
                row=row, column=0, sticky="nw", padx=(0, 8), pady=2
            )
            ttk.Label(
                status_box, textvariable=self._status_vars[key]
            ).grid(row=row, column=1, sticky="nw", pady=2)

    def _build_config_panel(self, content: ttk.Frame) -> None:
        config_box = ttk.LabelFrame(content, text="Configuration", padding=8)
        config_box.grid(
            row=1, column=0, columnspan=2, sticky="nsew", pady=(4, 4)
        )
        for column in range(7):
            config_box.columnconfigure(column, weight=1 if column in (1, 3, 5) else 0)
        self._add_global_spinbox(
            config_box, 0, 0, "Report interval (s)", "report_interval_s",
            minimum=MIN_INTERVAL_S, maximum=MAX_INTERVAL_S,
        )
        self._add_global_spinbox(
            config_box, 0, 2, "THP window (s)", "thp_window_s",
            minimum=MIN_THP_WINDOW_S, maximum=MAX_THP_WINDOW_S,
        )
        self._add_global_spinbox(
            config_box, 0, 4, "THP sample period (ms)", "thp_sample_period_ms",
            minimum=MIN_SAMPLE_PERIOD_MS, maximum=MAX_SAMPLE_PERIOD_MS,
        )
        self._add_global_spinbox(
            config_box, 1, 0, "Join timeout (s)", "lorawan_join_timeout_s",
            minimum=MIN_LORAWAN_JOIN_TIMEOUT_S,
            maximum=MAX_LORAWAN_JOIN_TIMEOUT_S,
        )
        self._add_global_spinbox(
            config_box, 1, 2, "ACK timeout (s)", "lorawan_ack_timeout_s",
            minimum=MIN_LORAWAN_ACK_TIMEOUT_S,
            maximum=MAX_LORAWAN_ACK_TIMEOUT_S,
        )
        probe_var = tk.BooleanVar(value=True)
        self._global_vars["probe_on_boot"] = probe_var
        ttk.Checkbutton(
            config_box, text="Probe enabled modules at boot", variable=probe_var
        ).grid(row=1, column=4, columnspan=2, sticky="w", padx=4, pady=3)
        self._add_fixed_global(
            config_box, 2, 0, "Battery cells", self._battery_cells_var
        )
        self._add_fixed_global(
            config_box, 2, 2, "Chemistry", self._battery_chemistry_var
        )
        self._add_global_spinbox(
            config_box, 2, 4, "Charge voltage (mV)", "charge_voltage_mv",
            minimum=MIN_CHARGE_VOLTAGE_MV, maximum=MAX_CHARGE_VOLTAGE_MV,
        )
        self._add_global_spinbox(
            config_box, 3, 0, "Charge current (mA)", "charge_current_ma",
            minimum=MIN_CHARGE_CURRENT_MA, maximum=MAX_CHARGE_CURRENT_MA,
        )
        self._add_global_spinbox(
            config_box, 3, 2, "Input current (mA)", "input_current_ma",
            minimum=MIN_INPUT_CURRENT_MA, maximum=MAX_INPUT_CURRENT_MA,
        )

    def _build_schedule_panel(self, content: ttk.Frame) -> None:
        module_box = ttk.LabelFrame(content, text="Module schedules", padding=8)
        module_box.grid(row=2, column=0, columnspan=2, sticky="nsew", pady=(4, 0))
        headers = (
            "Module",
            "Power domain",
            "Enabled",
            "Interval (s)",
            "Warmup (ms)",
            "Active (ms)",
        )
        widths = (16, 14, 9, 14, 14, 14)
        for column, (header, width) in enumerate(zip(headers, widths)):
            module_box.columnconfigure(column, weight=1 if column > 0 else 0)
            ttk.Label(module_box, text=header, width=width).grid(
                row=0, column=column, sticky="w", padx=4, pady=(0, 4)
            )
        for row, module in enumerate(ModuleId, start=1):
            enabled = tk.BooleanVar(value=False)
            interval = tk.StringVar()
            warmup = tk.StringVar()
            active = tk.StringVar()
            self._module_vars[module] = {
                "enabled": enabled,
                "interval_s": interval,
                "warmup_ms": warmup,
                "active_ms": active,
            }
            ttk.Label(module_box, text=MODULE_LABELS[module]).grid(
                row=row, column=0, sticky="w", padx=4, pady=2
            )
            ttk.Label(module_box, text=MODULE_POWER_DOMAINS[module]).grid(
                row=row, column=1, sticky="w", padx=4, pady=2
            )
            ttk.Checkbutton(module_box, variable=enabled).grid(
                row=row, column=2, sticky="w", padx=4, pady=2
            )
            for column, variable, field_name in (
                (3, interval, "interval_s"),
                (4, warmup, "warmup_ms"),
                (5, active, "active_ms"),
            ):
                minimum, maximum = {
                    "interval_s": (MIN_INTERVAL_S, MAX_INTERVAL_S),
                    "warmup_ms": (MIN_MODULE_WARMUP_MS, MAX_MODULE_WARMUP_MS),
                    "active_ms": (MIN_MODULE_ACTIVE_MS, MAX_MODULE_ACTIVE_MS),
                }[field_name]
                self._add_spinbox(
                    module_box, row, column, variable,
                    minimum=minimum, maximum=maximum,
                )

    def _build_activity_log(self, content: ttk.Frame) -> None:
        log_box = ttk.LabelFrame(content, text="Activity", padding=4)
        log_box.grid(row=3, column=0, columnspan=2, sticky="nsew", pady=(4, 0))
        log_box.rowconfigure(0, weight=1)
        log_box.columnconfigure(0, weight=1)
        self._log_text = tk.Text(log_box, height=6, wrap="word", state=tk.DISABLED)
        self._log_text.grid(row=0, column=0, sticky="nsew")
        scrollbar = ttk.Scrollbar(
            log_box, orient=tk.VERTICAL, command=self._log_text.yview
        )
        scrollbar.grid(row=0, column=1, sticky="ns")
        self._log_text.configure(yscrollcommand=scrollbar.set)

    @staticmethod
    def _spinbox_value_is_valid(
        proposed: str, minimum: str, maximum: str
    ) -> bool:
        if proposed == "":
            return True
        try:
            value = int(proposed, 10)
            lower = int(minimum, 10)
            upper = int(maximum, 10)
        except ValueError:
            return False
        return lower <= value <= upper

    def _add_spinbox(
        self,
        parent: ttk.Widget,
        row: int,
        column: int,
        variable: tk.StringVar,
        *,
        minimum: int,
        maximum: int,
    ) -> None:
        validate_command = (
            self.register(self._spinbox_value_is_valid),
            "%P",
            str(minimum),
            str(maximum),
        )
        ttk.Spinbox(
            parent,
            textvariable=variable,
            from_=minimum,
            to=maximum,
            increment=1,
            validate="all",
            validatecommand=validate_command,
            width=12,
        ).grid(row=row, column=column, sticky="ew", padx=4, pady=3)

    def _add_global_spinbox(
        self,
        parent: ttk.Widget,
        row: int,
        label_column: int,
        label: str,
        key: str,
        *,
        minimum: int,
        maximum: int,
    ) -> None:
        ttk.Label(parent, text=label).grid(
            row=row, column=label_column, sticky="w", padx=4, pady=3
        )
        variable = tk.StringVar()
        self._global_vars[key] = variable
        self._add_spinbox(
            parent,
            row,
            label_column + 1,
            variable,
            minimum=minimum,
            maximum=maximum,
        )

    def _add_fixed_global(
        self,
        parent: ttk.Widget,
        row: int,
        label_column: int,
        label: str,
        variable: tk.StringVar,
    ) -> None:
        ttk.Label(parent, text=label).grid(
            row=row, column=label_column, sticky="w", padx=4, pady=3
        )
        ttk.Label(
            parent, textvariable=variable, width=12, anchor="w"
        ).grid(row=row, column=label_column + 1, sticky="ew", padx=4, pady=3)

    def refresh_ports(self) -> None:
        try:
            ports = list_ports()
        except Exception as exc:
            self._log(f"Port scan failed: {exc}")
            return
        values = [port.device for port in ports]
        self._port_combo["values"] = values
        if self._port_var.get() not in values and values:
            self._port_var.set(values[0])
        self._log(
            "Ports: " + (", ".join(values) if values else "none detected")
        )

    def _transport_changed(self, _event: object = None) -> None:
        self._requested_transport = (
            "lorawan"
            if self._transport_var.get() == TRANSPORT_LORAWAN
            else "serial"
        )
        self._show_transport_fields()

    def _show_transport_fields(self) -> None:
        if self._transport_var.get() == TRANSPORT_LORAWAN:
            self._serial_connection_frame.grid_remove()
            self._lorawan_connection_frame.grid(
                row=1,
                column=0,
                columnspan=6,
                sticky="ew",
                pady=(8, 0),
            )
        else:
            self._lorawan_connection_frame.grid_remove()
            self._serial_connection_frame.grid()

    def _connect(self) -> None:
        try:
            key = parse_key_hex(self._key_var.get())
            if self._transport_var.get() == TRANSPORT_LORAWAN:
                host = self._chirpstack_host_var.get().strip()
                application_id = self._application_id_var.get().strip()
                dev_eui = self._dev_eui_var.get().strip()
                if not host or not application_id or not dev_eui:
                    raise ValueError(
                        "host, Application ID, and DevEUI are required"
                    )
                mqtt_port = int(self._mqtt_port_var.get().strip())
                if not 1 <= mqtt_port <= 65535:
                    raise ValueError("MQTT port must be between 1 and 65535")
                response_timeout = float(
                    self._response_timeout_var.get().strip()
                )
                if response_timeout <= 0:
                    raise ValueError("response timeout must be positive")
                device_id = parse_node_id_hex(self._node_id_var.get())
            else:
                port = self._port_var.get().strip()
                if not port:
                    raise ValueError("select a serial port")
                baudrate = int(self._baud_var.get().strip())
                if baudrate <= 0:
                    raise ValueError("baud rate must be positive")
        except ValueError as exc:
            messagebox.showerror("Sensor Node Console", str(exc))
            return
        self._requested_transport = (
            "lorawan"
            if self._transport_var.get() == TRANSPORT_LORAWAN
            else "serial"
        )
        self._activity_var.set("Reading configuration and status...")
        if self._requested_transport == "lorawan":
            self._connection_var.set(f"Connecting to ChirpStack {host}...")
            self.controller.connect_lorawan(
                host,
                mqtt_port=mqtt_port,
                application_id=application_id,
                dev_eui=dev_eui,
                device_id=device_id,
                key=key,
                response_timeout=response_timeout,
            )
        else:
            self._connection_var.set(f"Connecting to {port}...")
            self.controller.connect(port, baudrate=baudrate, key=key)

    def _disconnect(self) -> None:
        self.controller.disconnect()

    def _set_action_state(self, connected: bool) -> None:
        state = tk.NORMAL if connected else tk.DISABLED
        for button in (
            self._save_button,
            self._apply_button,
            self._time_button,
            self._sample_button,
            self._refresh_state_button,
        ):
            button.configure(state=state)
        serial_connected = connected and self.controller.transport_kind != "lorawan"
        self._provision_key_button.configure(
            state=tk.NORMAL if serial_connected else tk.DISABLED
        )
        self._monitor_button.configure(
            state=tk.NORMAL if serial_connected else tk.DISABLED
        )
        self._connect_button.configure(state=tk.DISABLED if connected else tk.NORMAL)
        self._disconnect_button.configure(
            state=tk.NORMAL if connected else tk.DISABLED
        )
        self._transport_combo.configure(
            state=tk.DISABLED if connected else "readonly"
        )

    def _load_state(self, state: NodeState) -> None:
        self.config_state = state.config
        self.status_state = state.status
        for name, value in (
            ("report_interval_s", state.config.report_interval_s),
            ("thp_window_s", state.config.thp_window_s),
            ("thp_sample_period_ms", state.config.thp_sample_period_ms),
            ("lorawan_join_timeout_s", state.config.lorawan_join_timeout_s),
            ("lorawan_ack_timeout_s", state.config.lorawan_ack_timeout_s),
            ("charge_voltage_mv", state.config.charge_voltage_mv),
            ("charge_current_ma", state.config.charge_current_ma),
            ("input_current_ma", state.config.input_current_ma),
        ):
            self._global_vars[name].set(str(value))
        self._global_vars["probe_on_boot"].set(state.config.probe_on_boot)
        self._battery_cells_var.set(f"{state.config.battery_cells}S")
        self._battery_chemistry_var.set(
            "LiFePO4"
            if state.config.battery_chemistry == BATTERY_CHEMISTRY_LIFEPO4
            else str(state.config.battery_chemistry)
        )
        for module, values in module_form_values(state.config).items():
            for name, value in values.items():
                if name in self._module_vars[module]:
                    self._module_vars[module][name].set(value)
        self._update_status(state.status)
        self._connection_var.set(
            f"Connected via "
            f"{'ChirpStack LoRaWAN' if self.controller.transport_kind == 'lorawan' else 'Serial USB'}: "
            f"{state.status.device_id:016x}"
        )
        self._activity_var.set("Configuration and status loaded")
        self._set_action_state(True)

    def _update_status(self, status: Status) -> None:
        for key, value in status_display(status).items():
            if key in self._status_vars:
                self._status_vars[key].set(value)

    def _form_config(self) -> Config:
        if self.config_state is None:
            raise ValueError("connect to a node first")
        globals_map = {
            key: variable.get() for key, variable in self._global_vars.items()
        }
        module_values = {
            module: {
                key: values[key].get()
                for key in MODULE_EDITABLE_FIELDS
                if key in values
            }
            for module, values in self._module_vars.items()
        }
        return config_from_form(
            self.config_state,
            global_values=globals_map,
            module_values=module_values,
        )

    def _save_config(self) -> None:
        try:
            config = self._form_config()
        except (ProtocolError, ValueError) as exc:
            messagebox.showerror("Invalid configuration", str(exc))
            return
        self._activity_var.set("Writing configuration and saving to flash...")
        self.controller.save_config(config)

    def _apply_config(self) -> None:
        try:
            config = self._form_config()
        except (ProtocolError, ValueError) as exc:
            messagebox.showerror("Invalid configuration", str(exc))
            return
        self._activity_var.set("Applying runtime configuration...")
        self.controller.apply_config(config, persist=False)

    def _provision_node_key(self) -> None:
        if self.controller.transport_kind == "lorawan":
            messagebox.showerror(
                "Sensor Node Console",
                "Node-key provisioning is available only over Serial USB.",
            )
            return
        if self.config_state is None:
            messagebox.showerror("Sensor Node Console", "Connect to a node first.")
            return
        try:
            key = parse_key_hex(self._key_var.get())
            if key is None:
                raise ValueError("key must contain 32 bytes in hex")
        except ValueError as exc:
            messagebox.showerror("Invalid node key", str(exc))
            return
        config = deepcopy(self.config_state)
        config.app_key = key
        config.app_key_valid = True
        self._activity_var.set("Provisioning node key and saving to flash...")
        self.controller.apply_config(config, persist=True)

    def _set_time(self) -> None:
        self._activity_var.set("Setting UTC time from this computer...")
        self.controller.set_time()

    def _force_sample(self) -> None:
        self._activity_var.set("Requesting an immediate sample...")
        self.controller.force_sample()

    def _refresh_state(self) -> None:
        self._activity_var.set("Reading current configuration and status...")
        self.controller.refresh_state()

    def _toggle_monitor(self) -> None:
        if self._monitor_button["text"] == "Start monitor":
            self.controller.start_monitor()
        else:
            self.controller.stop_monitor()
            self._monitor_button.configure(text="Start monitor")
            self._activity_var.set("Monitor stopping...")

    def _show_telemetry(
        self,
        telemetry: Telemetry,
        *,
        received_at: datetime | None = None,
    ) -> None:
        if received_at is not None:
            self._last_received_at = _utc_datetime(received_at)
        for key, value in telemetry_display(
            telemetry,
            received_at=self._last_received_at,
        ).items():
            if key in self._telemetry_vars:
                self._telemetry_vars[key].set(value)
        self._activity_var.set(f"Telemetry sequence {telemetry.sequence}")

    def _refresh_upload_age(self) -> None:
        if self._last_received_at is None:
            return
        self._telemetry_vars["upload_age"].set(
            _upload_age_text(self._last_received_at)
        )

    def _drain_events(self) -> None:
        while True:
            try:
                event = self.controller.events.get_nowait()
            except queue.Empty:
                break
            if event.kind == "connected":
                self._load_state(event.payload)
            elif event.kind == "disconnected":
                self._connection_var.set("Disconnected")
                self._activity_var.set("Disconnected")
                self._set_action_state(False)
            elif event.kind == "config_saved":
                self._load_state(event.payload)
                self._activity_var.set("Configuration saved")
                self._log("Configuration saved to node storage")
            elif event.kind == "config_applied":
                self._load_state(event.payload)
                self._activity_var.set("Runtime configuration applied")
                self._log("Runtime configuration applied; storage unchanged")
            elif event.kind == "time_set":
                self.status_state = event.payload
                self._update_status(event.payload)
                self._activity_var.set("UTC time updated")
                self._log("UTC time updated")
            elif event.kind == "sample_forced":
                if isinstance(event.payload, SampleResult):
                    self.status_state = event.payload.status
                    self._update_status(event.payload.status)
                    self._show_telemetry(
                        event.payload.telemetry,
                        received_at=datetime.now(timezone.utc),
                    )
                    self._activity_var.set(
                        "Sample complete; all sensor power domains are off"
                    )
                    self._log(
                        "Sample complete: telemetry received and all rails off"
                    )
                else:
                    # Keep compatibility with injected controllers from older
                    # host integrations that returned STATUS only.
                    self.status_state = event.payload
                    self._update_status(event.payload)
                    self._activity_var.set("Immediate sample requested")
                    self._log("Immediate sample requested")
            elif event.kind == "state_refreshed":
                self._load_state(event.payload)
                self._log("Configuration and status refreshed")
            elif event.kind == "monitor_started":
                self._monitor_button.configure(text="Stop monitor")
                self._activity_var.set("Starting telemetry monitor...")
            elif event.kind == "monitor_triggered":
                if isinstance(event.payload, Status):
                    self.status_state = event.payload
                    self._update_status(event.payload)
                self._activity_var.set(
                    "Monitor active; immediate sample requested"
                )
                self._log(
                    "Monitor active; cached telemetry shown when available, "
                    "immediate sample requested"
                )
            elif event.kind == "monitor_stopped":
                self._monitor_button.configure(text="Start monitor")
                if self._activity_var.get() == "Monitoring telemetry":
                    self._activity_var.set("Monitor stopped")
            elif event.kind == "telemetry":
                if isinstance(event.payload, TelemetryObservation):
                    self._show_telemetry(
                        event.payload.telemetry,
                        received_at=event.payload.received_at,
                    )
                else:
                    # Compatibility for injected controllers using the old
                    # raw-Telemetry event payload.
                    self._show_telemetry(event.payload)
            elif event.kind == "error":
                self._activity_var.set(str(event.payload))
                self._log(f"Error: {event.payload}")
                messagebox.showerror("Sensor Node Console", str(event.payload))
        self._refresh_upload_age()
        if not self._closing:
            self._poll_id = self.after(100, self._drain_events)

    def _log(self, message: str) -> None:
        self._log_text.configure(state=tk.NORMAL)
        self._log_text.insert(tk.END, message + "\n")
        self._log_text.see(tk.END)
        self._log_text.configure(state=tk.DISABLED)

    def destroy(self) -> None:
        self._closing = True
        if self._poll_id is not None:
            try:
                self.after_cancel(self._poll_id)
            except tk.TclError:
                pass
        self.controller.close()
        super().destroy()


def main(
    *,
    port: str | None = None,
    baudrate: int = 115200,
    key: bytes | None = None,
    session_log: str | None = None,
    transport: str = "serial",
    chirpstack_host: str | None = None,
    mqtt_port: int = 1883,
    application_id: str | None = None,
    dev_eui: str | None = None,
    node_device_id: int = 0,
    response_timeout: float = 120.0,
) -> int:
    app = NodeConsoleApp(
        port=port,
        baudrate=baudrate,
        key=key,
        session_log_path=session_log,
        transport=transport,
        chirpstack_host=chirpstack_host,
        mqtt_port=mqtt_port,
        application_id=application_id,
        dev_eui=dev_eui,
        node_device_id=node_device_id,
        response_timeout=response_timeout,
    )
    app.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
