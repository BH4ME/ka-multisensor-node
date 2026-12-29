"""Serial transport and request helpers for the sensor node."""

from __future__ import annotations

import time
import threading
from copy import deepcopy
from collections import deque
from dataclasses import dataclass
from typing import Iterable

from .protocol import (
    ACK_PAYLOAD_BYTES,
    Config,
    CommandId,
    FLAG_ENCRYPTED,
    Frame,
    FRAME_HEADER_BYTES,
    FRAME_CRC_BYTES,
    FRAME_AUTH_BYTES,
    MAX_PAYLOAD_BYTES,
    MessageType,
    ModuleId,
    NodeCommand,
    LogPage,
    LogReadRequest,
    LogSource,
    ProtocolError,
    SYNC,
    Telemetry,
    Status,
    decode_ack,
    decode_config,
    decode_frame,
    decode_log_page,
    decode_status,
    decode_telemetry,
    encode_command,
    encode_config,
    encode_frame,
    encode_log_read_request,
    encode_time,
    merge_telemetry,
    validate_config,
)

DEFAULT_BAUDRATE = 115200
DEFAULT_STARTUP_TIMEOUT = 180.0
FRAME_FLAGS_OFFSET = 4
SERIAL_READ_CHUNK_BYTES = 256


@dataclass(frozen=True)
class PortInfo:
    device: str
    description: str
    hwid: str


@dataclass(frozen=True)
class NodeState:
    """The configuration and runtime status read at connection time."""

    config: Config
    status: Status


@dataclass(frozen=True)
class LogReadResult:
    """Records returned by a log read and the cursor for a later continuation."""

    records: list[LogPage]
    start_cursor: int
    next_cursor: int
    end_of_log: bool


@dataclass(frozen=True)
class SampleResult:
    """Result of one complete request-to-sample-to-power-off transaction."""

    ack: Frame
    telemetry: Telemetry
    status: Status
    baseline_sequence: int


def list_ports() -> list[PortInfo]:
    from serial.tools import list_ports as serial_list_ports

    ports = [
        PortInfo(port.device, port.description or "", port.hwid or "")
        for port in serial_list_ports.comports()
    ]
    return sorted(ports, key=lambda port: (port.device.casefold(), port.device))


class NodeSerialClient:
    def __init__(
        self,
        port: str,
        *,
        baudrate: int = DEFAULT_BAUDRATE,
        timeout: float = 0.1,
        response_timeout: float = 3.0,
        key: bytes | None = None,
        device_id: int = 0,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.response_timeout = response_timeout
        self.key = key
        self.device_id = device_id
        self.sequence = 0
        self._serial = None
        self.config: Config | None = None
        self.status: Status | None = None
        self.last_telemetry: Telemetry | None = None
        # Keep the last request sequence for matching the device reply.
        self.last_request_sequence: int | None = None
        # The byte buffer holds partial frames. The queue holds decoded frames.
        self._rx_buffer = bytearray()
        self._pending_frames: deque[Frame] = deque(maxlen=128)
        # A single serial stream cannot safely serve a telemetry reader and a
        # request/response transaction at the same time.
        self._io_lock = threading.RLock()

    @property
    def is_open(self) -> bool:
        return bool(self._serial and self._serial.is_open)

    def open(self) -> None:
        with self._io_lock:
            if self.is_open:
                return
            import serial

            try:
                self._serial = serial.Serial(
                    self.port,
                    baudrate=self.baudrate,
                    bytesize=serial.EIGHTBITS,
                    parity=serial.PARITY_NONE,
                    stopbits=serial.STOPBITS_ONE,
                    timeout=self.timeout,
                    write_timeout=1.0,
                    # STM32 USB CDC does not implement modem-control line
                    # requests reliably. Keep the debug transport as a
                    # plain 8-N-1 stream instead of asking Windows to drive
                    # DTR/RTS during every open.
                    dsrdtr=False,
                    rtscts=False,
                )
                self._serial.reset_input_buffer()
                self._serial.reset_output_buffer()
                self._rx_buffer.clear()
                self._pending_frames.clear()
                self.last_telemetry = None
            except Exception:
                if self._serial is not None:
                    self._serial.close()
                self._serial = None
                raise

    def close(self) -> None:
        with self._io_lock:
            if self._serial is not None:
                self._serial.close()
            self._serial = None
            self._rx_buffer.clear()
            self._pending_frames.clear()
            self.last_telemetry = None

    def __enter__(self) -> "NodeSerialClient":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def connect(
        self,
        *,
        startup_timeout: float = DEFAULT_STARTUP_TIMEOUT,
        retry_interval: float = 0.25,
    ) -> NodeState:
        """Open the port and read the current configuration and status.

        The method is intentionally explicit instead of changing ``__enter__``
        semantics. This keeps library callers that inject a test transport
        predictable while giving the CLI a single connection handshake.

        A freshly reset node may enumerate USB before its power-domain probes,
        NOR scan, and sensor-presence discovery have completed. Retry the
        initial CONFIG/STATUS handshake within a bounded 180-second startup
        window by default. This covers the worst-case synchronous index scan
        of both external-NOR log partitions plus peripheral discovery without
        weakening the normal per-request response timeout.
        """

        if startup_timeout <= 0:
            raise ValueError("startup_timeout must be positive")
        if retry_interval <= 0:
            raise ValueError("retry_interval must be positive")

        with self._io_lock:
            self.open()
            deadline = time.monotonic() + startup_timeout
            while True:
                try:
                    return self.sync_state()
                except TimeoutError:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        raise
                    time.sleep(min(retry_interval, remaining))

    def sync_state(self) -> NodeState:
        """Read the device's persisted/current configuration followed by status."""

        with self._io_lock:
            if not self.is_open:
                self.open()
            config = self.read_config()
            status = self.read_status()
            return NodeState(config=config, status=status)

    def _extract_frame(self) -> Frame | None:
        """Extract one valid frame from the persistent receive buffer.

        Invalid candidates are discarded one byte at a time.  This makes a
        CRC failure recoverable when a valid frame follows it in the same
        serial read, including when the failed frame contains arbitrary
        noise before the next sync word.
        """

        while True:
            sync_index = self._rx_buffer.find(SYNC)
            if sync_index < 0:
                # Keep a trailing A5 if the next read may complete the sync word.
                if self._rx_buffer[-1:] == SYNC[:1]:
                    self._rx_buffer[:] = self._rx_buffer[-1:]
                else:
                    self._rx_buffer.clear()
                return None
            if sync_index:
                del self._rx_buffer[:sync_index]

            if len(self._rx_buffer) < FRAME_HEADER_BYTES:
                return None

            # The last two header bytes give the little-endian payload length.
            payload_length = int.from_bytes(
                self._rx_buffer[FRAME_HEADER_BYTES - 2:FRAME_HEADER_BYTES],
                "little",
            )
            if payload_length > MAX_PAYLOAD_BYTES:
                del self._rx_buffer[0]
                continue

            total_length = FRAME_HEADER_BYTES + payload_length + FRAME_CRC_BYTES
            if self._rx_buffer[FRAME_FLAGS_OFFSET] & FLAG_ENCRYPTED:
                total_length += FRAME_AUTH_BYTES
            if len(self._rx_buffer) < total_length:
                return None

            candidate = bytes(self._rx_buffer[:total_length])
            try:
                frame = decode_frame(candidate, self.key)
            except ProtocolError:
                # Skip one byte so we can still find the next valid sync word.
                del self._rx_buffer[0]
                continue
            del self._rx_buffer[:total_length]
            return frame

    def _read_frame(self, deadline: float) -> Frame:
        if not self.is_open:
            raise RuntimeError("serial port is not open")

        while True:
            frame = self._extract_frame()
            if frame is not None:
                return frame
            # Parse any bytes from the final read before reporting a timeout.
            if time.monotonic() >= deadline:
                raise TimeoutError("timed out waiting for a node frame")

            # Batch queued bytes. Read one byte to wait for new data.
            waiting = getattr(self._serial, "in_waiting", 0)
            read_size = max(1, min(int(waiting or 0), SERIAL_READ_CHUNK_BYTES))
            chunk = self._serial.read(read_size)
            if chunk:
                self._rx_buffer.extend(chunk)

    @staticmethod
    def _default_expected_types(message_type: MessageType) -> set[MessageType]:
        if message_type == MessageType.GET_CONFIG:
            return {MessageType.CONFIG}
        if message_type in (MessageType.CONFIG, MessageType.SET_TIME):
            return {MessageType.ACK}
        if message_type == MessageType.LOG_READ_REQUEST:
            return {MessageType.LOG_PAGE}
        if message_type == MessageType.COMMAND:
            # REQUEST_STATUS returns STATUS; mutating commands return ACK.
            return {MessageType.ACK, MessageType.STATUS}
        return {message_type}

    @staticmethod
    def _frame_matches(
        frame: Frame,
        expected_types: set[MessageType],
        device_ids: set[int] | None,
        request_sequence: int,
    ) -> bool:
        if frame.message_type not in expected_types:
            return False
        if device_ids is not None and 0 not in device_ids:
            # A requested device ID of zero allows discovery.
            if frame.device_id not in device_ids:
                return False

        # ACK/NACK echo the request sequence in the payload. Data replies
        # echo it in the frame header.
        if frame.message_type in (MessageType.ACK, MessageType.NACK):
            try:
                acknowledgement = decode_ack(frame.payload)
            except ProtocolError:
                return False
            return acknowledgement.request_sequence == request_sequence
        if frame.message_type in (
            MessageType.CONFIG,
            MessageType.STATUS,
            MessageType.LOG_PAGE,
        ):
            return frame.sequence == request_sequence
        return True

    def _wait_for_response(
        self,
        deadline: float,
        *,
        request_sequence: int,
        expected_types: set[MessageType],
        response_device_ids: set[int] | None,
    ) -> Frame:
        """Wait for the response belonging to one request."""

        deferred: list[Frame] = []
        try:
            while True:
                if self._pending_frames:
                    frame = self._pending_frames.popleft()
                elif time.monotonic() < deadline:
                    frame = self._read_frame(deadline)
                else:
                    raise TimeoutError("timed out waiting for the expected node response")

                if self._frame_matches(
                    frame, expected_types, response_device_ids, request_sequence
                ):
                    return frame
                # Discard stale CONFIG/STATUS frames of the expected type.
                if frame.message_type in (
                    MessageType.CONFIG,
                    MessageType.STATUS,
                ) and frame.message_type in expected_types:
                    continue
                deferred.append(frame)
        finally:
            # Put other frames back once so the monitor can read its telemetry.
            self._pending_frames.extend(deferred)

    def _validate_ack(
        self,
        response: Frame,
        request_type: MessageType,
        request_sequence: int | None = None,
    ) -> None:
        if response.message_type == MessageType.NACK:
            ack = decode_ack(response.payload)
            if (
                ack.original_message_type != request_type
                or (
                    request_sequence is not None
                    and ack.request_sequence != request_sequence
                )
            ):
                raise ProtocolError(
                    "NACK does not belong to the outstanding request"
                )
            raise ProtocolError(
                f"device rejected {request_type.name} "
                f"(error code {ack.error_code})"
            )
        if response.message_type != MessageType.ACK:
            return
        if len(response.payload) != ACK_PAYLOAD_BYTES:
            raise ProtocolError("invalid ACK payload")
        ack = decode_ack(response.payload)
        if (
            ack.original_message_type != request_type
            or not ack.success
            or (
                request_sequence is not None
                and ack.request_sequence != request_sequence
            )
        ):
            raise ProtocolError("invalid ACK for the outstanding request")

    def send(
        self,
        message_type: MessageType,
        payload: bytes = b"",
        *,
        flags: int | None = None,
        wait: bool = True,
        expected_types: Iterable[MessageType] | None = None,
        response_device_ids: Iterable[int] | None = None,
    ) -> Frame | None:
        with self._io_lock:
            self.open()
            if flags is None:
                flags = FLAG_ENCRYPTED if self.key else 0
            self.sequence = (self.sequence + 1) & 0xFFFFFFFF
            request_sequence = self.sequence
            self.last_request_sequence = request_sequence
            frame = Frame(message_type, self.device_id, request_sequence, payload, flags)
            encoded = encode_frame(frame, self.key)

            expected = (
                set(expected_types)
                if expected_types is not None
                else self._default_expected_types(message_type)
            )
            if not expected:
                raise ProtocolError("at least one expected response type is required")
            # NACK is always a terminal response, even when the caller expects a
            # data response such as CONFIG or STATUS.
            expected.add(MessageType.NACK)
            device_ids = (
                set(response_device_ids)
                if response_device_ids is not None
                else {self.device_id}
            )
            self._serial.write(encoded)
            self._serial.flush()
            if not wait:
                return None
            response = self._wait_for_response(
                time.monotonic() + self.response_timeout,
                request_sequence=request_sequence,
                expected_types=expected,
                response_device_ids=device_ids,
            )
            self._validate_ack(response, message_type, request_sequence)
            return response

    def read_config(self) -> Config:
        response = self.send(
            MessageType.GET_CONFIG,
            b"",
            expected_types=(MessageType.CONFIG,),
        )
        if response is None or response.message_type != MessageType.CONFIG:
            raise ProtocolError("device did not return a configuration")
        config = decode_config(response.payload)
        expected_device_id = int.from_bytes(config.device_id, "little")
        if expected_device_id != response.device_id:
            raise ProtocolError("configuration device ID does not match frame device ID")
        self.config = config
        self.device_id = response.device_id
        self.key = config.app_key if config.app_key_valid else None
        return self.config

    def write_config(self, config: Config, *, persist: bool = False) -> Frame:
        with self._io_lock:
            old_device_id = self.device_id
            new_device_id = int.from_bytes(config.device_id, "little")
            response = self.send(
                MessageType.CONFIG,
                encode_config(config),
                expected_types=(MessageType.ACK,),
                # CONFIG ACK uses the request-side identity and key. Switch the
                # local session only after the old-key ACK is verified.
                response_device_ids=(old_device_id,),
            )
            if response is None:
                raise ProtocolError("device did not acknowledge configuration")
            if response.message_type != MessageType.ACK:
                raise ProtocolError("device did not acknowledge configuration")
            self._validate_ack(response, MessageType.CONFIG, self.last_request_sequence)
            self.config = config
            self.device_id = new_device_id
            self.key = config.app_key if config.app_key_valid else None
            if persist:
                self.save_config()
            return response

    def update_runtime_config(
        self,
        *,
        report_interval_s: int | None = None,
        thp_window_s: int | None = None,
        thp_sample_period_ms: int | None = None,
        ws302_interval_s: int | None = None,
        lorawan_join_timeout_s: int | None = None,
        lorawan_ack_timeout_s: int | None = None,
        charge_voltage_mv: int | None = None,
        charge_current_ma: int | None = None,
        input_current_ma: int | None = None,
        probe_on_boot: bool | None = None,
        persist: bool = False,
    ) -> NodeState:
        """Patch live scheduler parameters and return authoritative read-back.

        A complete CONFIG frame is still used on the wire, so the firmware
        validates and applies the update atomically. ``persist=False`` keeps
        the change in RAM for live experiments; ``persist=True`` additionally
        commits it through the explicit SAVE_CONFIG path.
        """

        requested = (
            report_interval_s,
            thp_window_s,
            thp_sample_period_ms,
            ws302_interval_s,
            lorawan_join_timeout_s,
            lorawan_ack_timeout_s,
            charge_voltage_mv,
            charge_current_ma,
            input_current_ma,
            probe_on_boot,
        )
        if all(value is None for value in requested):
            raise ValueError("at least one runtime configuration field is required")

        with self._io_lock:
            if self.config is None:
                self.read_config()
            assert self.config is not None
            updated = deepcopy(self.config)
            for name, value in (
                ("report_interval_s", report_interval_s),
                ("thp_window_s", thp_window_s),
                ("thp_sample_period_ms", thp_sample_period_ms),
                ("lorawan_join_timeout_s", lorawan_join_timeout_s),
                ("lorawan_ack_timeout_s", lorawan_ack_timeout_s),
                ("charge_voltage_mv", charge_voltage_mv),
                ("charge_current_ma", charge_current_ma),
                ("input_current_ma", input_current_ma),
            ):
                if value is not None:
                    setattr(updated, name, value)
            if ws302_interval_s is not None:
                updated.ws302_interval_s = ws302_interval_s
                updated.modules[int(ModuleId.WS302)].interval_s = ws302_interval_s
            if probe_on_boot is not None:
                updated.probe_on_boot = probe_on_boot
            validate_config(updated)
            self.write_config(updated, persist=persist)
            return self.sync_state()

    def provision_node_key(
        self,
        app_key: bytes,
        *,
        device_id: bytes | None = None,
        persist: bool = True,
    ) -> NodeState:
        """Install the STM32 node-protocol key and return verified read-back."""

        if len(app_key) != 32:
            raise ValueError("app_key must contain 32 bytes")
        if device_id is not None and len(device_id) != 8:
            raise ValueError("device_id must contain 8 bytes")

        with self._io_lock:
            if self.config is None:
                self.read_config()
            assert self.config is not None
            updated = deepcopy(self.config)
            if device_id is not None:
                updated.device_id = device_id
            updated.app_key = app_key
            updated.app_key_valid = True
            validate_config(updated)
            self.write_config(updated, persist=persist)
            return self.sync_state()

    def set_time_and_readback(self, epoch_s: int) -> Status:
        """Set UTC epoch seconds and return the device's verified STATUS."""

        with self._io_lock:
            self.set_time(epoch_s)
            return self.read_status()

    def set_time(self, epoch_s: int) -> Frame:
        response = self.send(
            MessageType.SET_TIME,
            encode_time(epoch_s),
            expected_types=(MessageType.ACK,),
        )
        if response is None:
            raise ProtocolError("device did not acknowledge time")
        self._require_ack(response, MessageType.SET_TIME, self.last_request_sequence)
        return response

    def set_module(
        self,
        module: ModuleId,
        *,
        enabled: bool,
        interval_s: int,
        warmup_ms: int,
        active_ms: int,
        uart_channel: int | None = None,
        persist: bool = False,
    ) -> Frame:
        if uart_channel is not None:
            return self.configure_module(
                module,
                enabled=enabled,
                interval_s=interval_s,
                warmup_ms=warmup_ms,
                active_ms=active_ms,
                uart_channel=uart_channel,
                persist=persist,
            )
        command = NodeCommand(
            CommandId.SET_MODULE,
            module,
            enabled,
            interval_s,
            warmup_ms,
            active_ms,
        )
        response = self.send(
            MessageType.COMMAND,
            encode_command(command),
            expected_types=(MessageType.ACK,),
        )
        if response is None:
            raise ProtocolError("device did not acknowledge module configuration")
        self._require_ack(response, MessageType.COMMAND, self.last_request_sequence)
        if self.config is not None:
            self.config.modules[int(module)].enabled = enabled
            self.config.modules[int(module)].interval_s = interval_s
            self.config.modules[int(module)].warmup_ms = warmup_ms
            self.config.modules[int(module)].active_ms = active_ms
            if module == ModuleId.WS302:
                self.config.ws302_interval_s = interval_s
        if persist:
            self.save_config()
        return response

    def configure_module(
        self,
        module: ModuleId,
        *,
        enabled: bool,
        interval_s: int,
        warmup_ms: int,
        active_ms: int,
        uart_channel: int,
        persist: bool = False,
    ) -> Frame:
        """Apply a complete module schedule through the existing CONFIG frame.

        The fixed COMMAND payload predates ``uart_channel``. Using CONFIG for
        this path preserves the established wire format and makes the UART
        selection effective without inventing a new command payload.
        """

        if self.config is None:
            self.read_config()
        assert self.config is not None
        updated = deepcopy(self.config)
        schedule = updated.modules[int(module)]
        schedule.enabled = enabled
        schedule.interval_s = interval_s
        schedule.warmup_ms = warmup_ms
        schedule.active_ms = active_ms
        schedule.uart_channel = uart_channel
        if module == ModuleId.WS302:
            updated.ws302_interval_s = interval_s
        return self.write_config(updated, persist=persist)

    def save_config(self) -> Frame:
        command = NodeCommand(CommandId.SAVE_CONFIG)
        response = self.send(
            MessageType.COMMAND,
            encode_command(command),
            expected_types=(MessageType.ACK,),
        )
        if response is None:
            raise ProtocolError("device did not acknowledge save request")
        self._require_ack(response, MessageType.COMMAND, self.last_request_sequence)
        return response

    def force_sample(self) -> Frame:
        command = NodeCommand(CommandId.FORCE_SAMPLE)
        response = self.send(
            MessageType.COMMAND,
            encode_command(command),
            expected_types=(MessageType.ACK,),
        )
        if response is None:
            raise ProtocolError("device did not acknowledge sample request")
        self._require_ack(response, MessageType.COMMAND, self.last_request_sequence)
        return response

    @staticmethod
    def _sequence_is_newer(candidate: int, baseline: int) -> bool:
        """Compare 32-bit cycle counters while allowing one wraparound."""

        delta = (candidate - baseline) & 0xFFFFFFFF
        return 0 < delta < 0x80000000

    def sample_once(
        self,
        *,
        telemetry_timeout: float = 65.0,
        settle_timeout: float = 10.0,
        status_poll_interval: float = 0.05,
    ) -> SampleResult:
        """Run one complete sample and verify that all switched rails are off.

        ``FORCE_SAMPLE`` is only an acknowledgement of scheduling. The node
        emits the actual result asynchronously after sensor reads, LoRaWAN,
        and persistence have completed. This method therefore establishes a
        cycle counter baseline, waits for a strictly newer TELEMETRY frame,
        and polls STATUS until the scheduler is idle with no active power
        domain.
        """

        if telemetry_timeout <= 0:
            raise ValueError("telemetry_timeout must be positive")
        if settle_timeout <= 0:
            raise ValueError("settle_timeout must be positive")
        if status_poll_interval <= 0:
            raise ValueError("status_poll_interval must be positive")

        with self._io_lock:
            baseline_status = self.read_status()
            baseline_sequence = baseline_status.time_sequence
            if self.last_telemetry is not None and self._sequence_is_newer(
                self.last_telemetry.sequence, baseline_sequence
            ):
                baseline_sequence = self.last_telemetry.sequence

            acknowledgement = self.force_sample()
            telemetry = self._read_telemetry(
                telemetry_timeout,
                after_sequence=baseline_sequence,
            )

            deadline = time.monotonic() + settle_timeout
            last_timeout: TimeoutError | None = None
            while True:
                try:
                    status = self.read_status()
                except TimeoutError as exc:
                    # A long flash migration or sensor transaction can delay
                    # one STATUS response. Keep the bounded settle window and
                    # retry instead of returning a false power-off result.
                    last_timeout = exc
                else:
                    if not status.cycle_active and status.power_domain_mask == 0:
                        return SampleResult(
                            ack=acknowledgement,
                            telemetry=telemetry,
                            status=status,
                            baseline_sequence=baseline_sequence,
                        )

                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    message = (
                        "timed out waiting for sample completion and power-domain "
                        "release"
                    )
                    if last_timeout is not None:
                        raise TimeoutError(message) from last_timeout
                    raise TimeoutError(message)
                time.sleep(min(status_poll_interval, remaining))

    def read_status(self) -> Status:
        command = NodeCommand(CommandId.REQUEST_STATUS)
        response = self.send(
            MessageType.COMMAND,
            encode_command(command),
            expected_types=(MessageType.STATUS,),
        )
        if response is None or response.message_type != MessageType.STATUS:
            raise ProtocolError("device did not return status")
        self.device_id = response.device_id
        status = decode_status(response.payload)
        if status.device_id != response.device_id:
            raise ProtocolError(
                "status device ID does not match frame device ID"
            )
        self.status = status
        return self.status

    def read_log_page(self, source: LogSource, cursor: int = 0) -> LogPage:
        """Read one persisted log record at ``cursor``.

        The firmware response is correlated by both the device ID and the
        request sequence. The configured key is passed through the existing
        ``send`` path, so encrypted sessions use the same framing and
        authentication rules as all other requests.
        """

        try:
            source_id = LogSource(source)
        except (TypeError, ValueError) as exc:
            raise ProtocolError("invalid log source") from exc

        with self._io_lock:
            response = self.send(
                MessageType.LOG_READ_REQUEST,
                encode_log_read_request(LogReadRequest(source_id, cursor)),
                expected_types=(MessageType.LOG_PAGE,),
            )
            if response is None:
                raise ProtocolError("device did not return a log page")
            if response.message_type != MessageType.LOG_PAGE:
                raise ProtocolError("device returned an unexpected log response")
            if self.device_id != 0 and response.device_id != self.device_id:
                raise ProtocolError("log response device ID does not match request")

            page = decode_log_page(response.payload)
            if page.source != source_id:
                raise ProtocolError("log response source does not match request")
            return page

    def read_logs(
        self,
        source: LogSource,
        start_cursor: int = 0,
        max_records: int | None = None,
    ) -> list[LogPage]:
        """Read records page by page until end-of-log or a record limit.

        This list-returning method is kept for callers using the original API.
        Use ``read_logs_result`` when the continuation cursor is needed.
        """

        return self.read_logs_result(
            source,
            start_cursor=start_cursor,
            max_records=max_records,
        ).records

    def read_logs_result(
        self,
        source: LogSource,
        start_cursor: int = 0,
        max_records: int | None = None,
    ) -> LogReadResult:
        """Read records and return the cursor needed for a later continuation.

        ``end_of_log`` is true only when the device's explicit end marker was
        observed.  It remains false when reading stops because of
        ``max_records`` or because the limit is zero.
        """

        try:
            source_id = LogSource(source)
        except (TypeError, ValueError) as exc:
            raise ProtocolError("invalid log source") from exc
        if type(start_cursor) is not int or not 0 <= start_cursor <= 0xFFFFFFFF:
            raise ProtocolError("log start cursor is out of range")
        if max_records is not None and (
            type(max_records) is not int or max_records < 0
        ):
            raise ProtocolError("max_records must be a non-negative integer")
        if max_records == 0:
            return LogReadResult([], start_cursor, start_cursor, False)

        records: list[LogPage] = []
        cursor = start_cursor
        with self._io_lock:
            while max_records is None or len(records) < max_records:
                page = self.read_log_page(source_id, cursor)
                if page.end_of_log:
                    if page.next_cursor != cursor:
                        raise ProtocolError(
                            "end-of-log response cursor changed"
                        )
                    return LogReadResult(records, start_cursor, page.next_cursor, True)
                if page.next_cursor <= cursor:
                    raise ProtocolError(
                        "log response cursor did not advance"
                    )
                records.append(page)
                cursor = page.next_cursor
        return LogReadResult(records, start_cursor, cursor, False)

    def read_telemetry(self, timeout: float = 65.0) -> Telemetry:
        with self._io_lock:
            return self._read_telemetry(timeout)

    def cached_telemetry(self) -> Telemetry | None:
        """Return the newest telemetry already received without waiting.

        Solicited CONFIG/STATUS transactions preserve asynchronous telemetry
        frames in ``_pending_frames``. Monitor startup can use those frames
        immediately instead of waiting for the next upload.
        """

        with self._io_lock:
            newest = self.last_telemetry
            deferred: list[Frame] = []
            while self._pending_frames:
                frame = self._pending_frames.popleft()
                if self._is_telemetry_for_client(frame):
                    telemetry = decode_telemetry(frame.payload)
                    if (
                        newest is None
                        or self._sequence_is_newer(
                            telemetry.sequence, newest.sequence
                        )
                    ):
                        newest = merge_telemetry(newest, telemetry)
                else:
                    deferred.append(frame)
            self._pending_frames.extend(deferred)
            if newest is not None:
                self.last_telemetry = newest
            return newest

    def _read_telemetry(
        self,
        timeout: float,
        *,
        after_sequence: int | None = None,
    ) -> Telemetry:
        deadline = time.monotonic() + timeout
        deferred: list[Frame] = []
        try:
            while True:
                if self._pending_frames:
                    frame = self._pending_frames.popleft()
                elif time.monotonic() < deadline:
                    frame = self._read_frame(deadline)
                else:
                    raise TimeoutError("timed out waiting for telemetry")

                if not self._is_telemetry_for_client(frame):
                    deferred.append(frame)
                    continue

                telemetry = decode_telemetry(frame.payload)
                # A forced sample must be newer than the pre-trigger cycle.
                if after_sequence is not None and not self._sequence_is_newer(
                    telemetry.sequence, after_sequence
                ):
                    continue

                # Sensors sample at different rates. Keep their last valid values.
                self.device_id = frame.device_id
                self.last_telemetry = merge_telemetry(self.last_telemetry, telemetry)
                return self.last_telemetry
        finally:
            self._pending_frames.extend(deferred)

    def _is_telemetry_for_client(self, frame: Frame) -> bool:
        return (
            frame.message_type == MessageType.TELEMETRY
            and (self.device_id == 0 or frame.device_id == self.device_id)
        )

    def _require_ack(
        self,
        response: Frame,
        request_type: MessageType,
        request_sequence: int | None = None,
    ) -> None:
        if response.message_type != MessageType.ACK:
            raise ProtocolError(
                f"expected ACK for {request_type.name}, got "
                f"{response.message_type.name}"
            )
        self._validate_ack(response, request_type, request_sequence)
