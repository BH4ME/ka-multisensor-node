"""Background serial and ChirpStack operations for the node console."""

from __future__ import annotations

import queue
import threading
import time
from copy import deepcopy
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import Callable

from .log import SessionLogWriter
from .lorawan_client import ChirpStackMqttTransport, NodeLoRaWANClient
from .protocol import Config, ModuleId, ModuleSchedule, Status, Telemetry
from .serial_client import NodeSerialClient, NodeState, SampleResult


def _single_module_schedule_change(
    current: Config,
    requested: Config,
) -> tuple[ModuleId, ModuleSchedule] | None:
    """Return one compact-command-safe module change, if present."""

    changed = [
        module
        for module in ModuleId
        if current.modules[int(module)] != requested.modules[int(module)]
    ]
    if len(changed) != 1:
        return None

    module = changed[0]
    current_schedule = current.modules[int(module)]
    requested_schedule = requested.modules[int(module)]
    if requested_schedule.uart_channel != current_schedule.uart_channel:
        return None

    candidate = deepcopy(current)
    candidate.modules[int(module)] = deepcopy(requested_schedule)
    if module == ModuleId.WS302:
        candidate.ws302_interval_s = requested.ws302_interval_s
    if candidate != requested:
        return None
    return module, requested_schedule


@dataclass(frozen=True)
class ControllerEvent:
    kind: str
    payload: object = None


@dataclass(frozen=True)
class TelemetryObservation:
    telemetry: Telemetry
    received_at: datetime


class NodeConsoleController:
    """Run node operations in background threads for the Tk application.

    The GUI consumes ``ControllerEvent`` objects on the Tk main thread.
    """

    def __init__(
        self,
        *,
        client_factory: Callable[..., NodeSerialClient] = NodeSerialClient,
        lorawan_transport_factory: Callable[..., ChirpStackMqttTransport] = (
            ChirpStackMqttTransport
        ),
        lorawan_client_factory: Callable[..., NodeLoRaWANClient] = (
            NodeLoRaWANClient
        ),
        events: queue.Queue[ControllerEvent] | None = None,
        session_logger: SessionLogWriter | None = None,
    ) -> None:
        self.client_factory = client_factory
        self.lorawan_transport_factory = lorawan_transport_factory
        self.lorawan_client_factory = lorawan_client_factory
        self.events: queue.Queue[ControllerEvent] = events or queue.Queue()
        self._session_logger = session_logger
        self._client: NodeSerialClient | NodeLoRaWANClient | None = None
        self._transport_kind: str | None = None
        self._state: NodeState | None = None
        self._client_lock = threading.RLock()
        self._monitor_stop = threading.Event()
        self._monitor_thread: threading.Thread | None = None
        self._connection_generation = 0
        self._closed = False

    @property
    def connected(self) -> bool:
        with self._client_lock:
            return self._client is not None and self._client.is_open

    @property
    def transport_kind(self) -> str | None:
        with self._client_lock:
            return self._transport_kind

    def _emit(self, kind: str, payload: object = None) -> None:
        if self._session_logger is not None:
            try:
                self._session_logger.write_event(kind, payload)
            except Exception:
                # A diagnostic log must never break serial control or the GUI.
                pass
        self.events.put(ControllerEvent(kind, payload))

    def _start_thread(self, target: Callable[[], None], name: str) -> None:
        threading.Thread(target=target, name=name, daemon=True).start()

    def connect(self, port: str, *, baudrate: int, key: bytes | None) -> None:
        def create_client() -> NodeSerialClient:
            return self.client_factory(port, baudrate=baudrate, key=key)

        self._start_connection("serial", create_client)

    def connect_lorawan(
        self,
        host: str,
        *,
        mqtt_port: int,
        application_id: str,
        dev_eui: str,
        device_id: int,
        key: bytes | None,
        response_timeout: float,
    ) -> None:
        def create_client() -> NodeLoRaWANClient:
            transport = self.lorawan_transport_factory(
                host=host,
                port=mqtt_port,
                application_id=application_id,
                dev_eui=dev_eui,
            )
            return self.lorawan_client_factory(
                transport,
                key=key,
                device_id=device_id,
                response_timeout=response_timeout,
            )

        self._start_connection("lorawan", create_client)

    def _connection_superseded(self, generation: int) -> bool:
        return self._closed or generation != self._connection_generation

    def _start_connection(
        self,
        transport_kind: str,
        create_client: Callable[[], NodeSerialClient | NodeLoRaWANClient],
    ) -> None:
        with self._client_lock:
            if self._closed:
                raise RuntimeError("controller is closed")
            self._connection_generation += 1
            generation = self._connection_generation

        def work() -> None:
            client: NodeSerialClient | NodeLoRaWANClient | None = None
            try:
                self.stop_monitor(wait=True)
                with self._client_lock:
                    if self._connection_superseded(generation):
                        return
                    old_client = self._client
                    self._client = None
                    self._transport_kind = None
                    self._state = None
                if old_client is not None:
                    old_client.close()

                with self._client_lock:
                    if self._connection_superseded(generation):
                        return
                client = create_client()
                with self._client_lock:
                    superseded = self._connection_superseded(generation)
                if superseded:
                    client.close()
                    return

                if transport_kind == "serial":
                    state = client.connect()
                else:
                    client.open()
                    state = NodeState(client.read_config(), client.read_status())

                with self._client_lock:
                    superseded = self._connection_superseded(generation)
                    if not superseded:
                        self._client = client
                        self._transport_kind = transport_kind
                        self._state = state
                        # Keep the connected event ahead of a concurrent disconnect.
                        self._emit("connected", state)
                if superseded:
                    client.close()
            except Exception as exc:
                if client is not None:
                    try:
                        client.close()
                    except Exception:
                        pass
                with self._client_lock:
                    if self._client is client:
                        self._client = None
                        self._transport_kind = None
                        self._state = None
                    if not self._connection_superseded(generation):
                        self._emit("error", exc)

        self._start_thread(work, f"node-console-{transport_kind}-connect")

    def _action(
        self,
        kind: str,
        operation: Callable[[NodeSerialClient | NodeLoRaWANClient], object],
    ) -> None:
        def work() -> None:
            try:
                # Stop the long-polling telemetry reader before a solicited
                # request. The client also has its own I/O lock, so this is a
                # deterministic UI state change rather than a race workaround.
                self.stop_monitor(wait=True)
                with self._client_lock:
                    if self._client is None or not self._client.is_open:
                        raise RuntimeError("connect to a node first")
                    result = operation(self._client)
                    if isinstance(result, NodeState):
                        self._state = result
                self._emit(kind, result)
            except Exception as exc:
                self._emit("error", exc)

        self._start_thread(work, f"node-console-{kind}")

    def apply_config(self, config: Config, *, persist: bool = False) -> None:
        def write_and_return(
            client: NodeSerialClient | NodeLoRaWANClient,
        ) -> NodeState:
            if self._transport_kind == "lorawan":
                compact_change = (
                    _single_module_schedule_change(self._state.config, config)
                    if self._state is not None
                    else None
                )
                if compact_change is not None:
                    module, schedule = compact_change
                    result = client.set_module(
                        module,
                        enabled=schedule.enabled,
                        interval_s=schedule.interval_s,
                        warmup_ms=schedule.warmup_ms,
                        active_ms=schedule.active_ms,
                        persist=persist,
                    )
                    return NodeState(result.config, result.status)
                result = client.write_config(config, persist=persist)
                return NodeState(result.config, result.status)
            client.write_config(config, persist=persist)
            return client.sync_state()

        event_kind = "config_saved" if persist else "config_applied"
        self._action(
            event_kind,
            write_and_return,
        )

    def save_config(self, config: Config) -> None:
        self.apply_config(config, persist=True)

    def set_time(self, epoch_s: int | None = None) -> None:
        timestamp = int(time.time()) if epoch_s is None else int(epoch_s)
        def set_and_refresh(
            client: NodeSerialClient | NodeLoRaWANClient,
        ) -> Status:
            if self._transport_kind == "lorawan":
                return client.set_time_and_readback(timestamp)
            client.set_time(timestamp)
            return client.read_status()

        self._action("time_set", set_and_refresh)

    def force_sample(self) -> None:
        def sample_and_refresh(
            client: NodeSerialClient | NodeLoRaWANClient,
        ) -> SampleResult | Status:
            if self._transport_kind == "lorawan":
                return client.force_sample_and_readback()
            return client.sample_once()

        self._action("sample_forced", sample_and_refresh)

    def refresh_state(self) -> None:
        def read_state(
            client: NodeSerialClient | NodeLoRaWANClient,
        ) -> NodeState:
            if self._transport_kind == "lorawan":
                return NodeState(client.read_config(), client.read_status())
            return client.sync_state()

        self._action("state_refreshed", read_state)

    def start_monitor(self) -> None:
        with self._client_lock:
            client = self._client
            if client is None or not client.is_open:
                self._emit("error", RuntimeError("connect to a node first"))
                return
            if self._transport_kind == "lorawan":
                self._emit(
                    "error",
                    RuntimeError(
                        "continuous monitor is available in ChirpStack Events; "
                        "use Refresh state for LoRaWAN control readback"
                    ),
                )
                return
            if (
                self._monitor_thread is not None
                and self._monitor_thread.is_alive()
            ):
                return
            self._monitor_stop.clear()
            thread = threading.Thread(
                target=self._monitor_loop,
                args=(client,),
                name="node-console-monitor",
                daemon=True,
            )
            self._monitor_thread = thread
            thread.start()

    def _publish_telemetry(self, telemetry: Telemetry) -> None:
        received_at = datetime.now(timezone.utc)
        if self._session_logger is not None:
            try:
                self._session_logger.write_telemetry(
                    telemetry,
                    received_at=received_at,
                )
            except Exception:
                # A diagnostic log must not interrupt live monitoring.
                pass
        self.events.put(
            ControllerEvent(
                "telemetry",
                TelemetryObservation(telemetry, received_at),
            )
        )

    def _monitor_loop(self, client: NodeSerialClient) -> None:
        self._emit("monitor_started")
        try:
            # Do not block monitor startup inside sample_once(). That helper
            # intentionally waits for a complete cycle and its TELEMETRY
            # frame. Start the reader first, show any cached frame, and then
            # trigger a fresh cycle so the monitor remains responsive.
            with self._client_lock:
                status = client.read_status()
                cached = client.cached_telemetry()
                client.force_sample()
            self._emit("monitor_triggered", status)
            if cached is not None:
                self._publish_telemetry(cached)
            while not self._monitor_stop.is_set():
                try:
                    with self._client_lock:
                        telemetry = client.read_telemetry(timeout=1.0)
                    self._publish_telemetry(telemetry)
                except TimeoutError:
                    continue
                except Exception as exc:
                    self._emit("error", exc)
                    break
        finally:
            self._emit("monitor_stopped")

    def stop_monitor(self, *, wait: bool = False) -> None:
        self._monitor_stop.set()
        thread = self._monitor_thread
        if (
            wait
            and thread is not None
            and thread is not threading.current_thread()
        ):
            thread.join(timeout=1.5)
        if thread is not None and not thread.is_alive():
            self._monitor_thread = None

    def disconnect(self) -> None:
        self.stop_monitor(wait=True)
        with self._client_lock:
            self._connection_generation += 1
            client = self._client
            self._client = None
            self._transport_kind = None
            self._state = None
        if client is not None:
            client.close()
        self._emit("disconnected")

    def close(self) -> None:
        with self._client_lock:
            self._closed = True
            self._connection_generation += 1
        self.stop_monitor(wait=True)
        with self._client_lock:
            client = self._client
            self._client = None
            self._transport_kind = None
            self._state = None
        if client is not None:
            client.close()
        if self._session_logger is not None:
            self._session_logger.close()
