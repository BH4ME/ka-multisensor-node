"""Authenticated sensor-node control through ChirpStack MQTT downlinks."""

from __future__ import annotations

import base64
from dataclasses import dataclass
from datetime import datetime, timedelta, timezone
import json
import os
import threading
import time
from typing import Iterable

from .lorawan_fragment import FragmentReassembler, encode_fragments
from .mqtt_transport import MqttClient
from .protocol import (
    Ack,
    CommandId,
    Config,
    FLAG_ENCRYPTED,
    Frame,
    MessageType,
    ModuleId,
    NodeCommand,
    ProtocolError,
    Status,
    decode_ack,
    decode_config,
    decode_frame,
    decode_status,
    encode_command,
    encode_config,
    encode_frame,
    encode_time,
    validate_config,
)

DEFAULT_NODE_FPORT = 2
DOWNLINK_REQUEST_TTL_S = 110.0


@dataclass(frozen=True)
class ChirpStackUplink:
    f_port: int
    f_cnt: int
    data: bytes
    received_at: str | None = None
    decoded_object: dict[str, object] | None = None


@dataclass(frozen=True)
class LoRaWANRequestResult:
    request: Frame
    response: Frame
    uplink: ChirpStackUplink
    downlink_fragment_count: int


@dataclass(frozen=True)
class LoRaWANScheduleResult:
    module_ack: LoRaWANRequestResult
    save_ack: LoRaWANRequestResult | None
    config: Config
    status: Status


@dataclass(frozen=True)
class LoRaWANConfigResult:
    config_ack: LoRaWANRequestResult
    save_ack: LoRaWANRequestResult | None
    config: Config
    status: Status


class ChirpStackMqttTransport:
    """Queue downlinks and consume uplinks through ChirpStack MQTT topics."""

    def __init__(
        self,
        *,
        host: str,
        application_id: str,
        dev_eui: str,
        port: int = 1883,
        mqtt_client: MqttClient | None = None,
    ) -> None:
        normalized_eui = dev_eui.strip().lower()
        if len(normalized_eui) != 16:
            raise ValueError("DevEUI must contain 16 hexadecimal characters")
        try:
            bytes.fromhex(normalized_eui)
        except ValueError as exc:
            raise ValueError("DevEUI must be hexadecimal") from exc
        if not application_id.strip():
            raise ValueError("ChirpStack application ID is required")
        self.host = host
        self.port = port
        self.application_id = application_id.strip()
        self.dev_eui = normalized_eui
        self.uplink_topic = (
            f"application/{self.application_id}/device/{self.dev_eui}/event/up"
        )
        self.downlink_topic = (
            f"application/{self.application_id}/device/{self.dev_eui}/command/down"
        )
        self._mqtt = mqtt_client or MqttClient(
            host,
            port=port,
            client_id=f"sensor-node-console-{os.getpid()}-{time.time_ns() & 0xFFFFFF:x}",
        )
        self._open = False

    @property
    def is_open(self) -> bool:
        return self._open

    def open(self) -> None:
        if self._open:
            return
        self._mqtt.connect()
        try:
            self._mqtt.subscribe(self.uplink_topic)
        except Exception:
            self._mqtt.close()
            raise
        self._open = True

    def close(self) -> None:
        self._open = False
        self._mqtt.close()

    def __enter__(self) -> "ChirpStackMqttTransport":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def send_downlink(
        self,
        payload: bytes,
        *,
        f_port: int = DEFAULT_NODE_FPORT,
        confirmed: bool = False,
        expires_at: str | None = None,
    ) -> None:
        if not self._open:
            raise RuntimeError("ChirpStack MQTT transport is not open")
        if not isinstance(payload, bytes) or not payload:
            raise ValueError("downlink payload must be non-empty bytes")
        if not 1 <= f_port <= 255:
            raise ValueError("LoRaWAN FPort is out of range")
        if type(confirmed) is not bool:
            raise ValueError("confirmed must be a boolean")
        if expires_at is not None and not expires_at.strip():
            raise ValueError("downlink expiry must be a non-empty timestamp")
        command = {
            "devEui": self.dev_eui,
            "confirmed": confirmed,
            "fPort": f_port,
            "data": base64.b64encode(payload).decode("ascii"),
        }
        if expires_at is not None:
            command["expiresAt"] = expires_at
        self._mqtt.publish(
            self.downlink_topic,
            json.dumps(command, separators=(",", ":")).encode("utf-8"),
            qos=1,
        )

    def read_uplink(self, timeout: float) -> ChirpStackUplink:
        if not self._open:
            raise RuntimeError("ChirpStack MQTT transport is not open")
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("timed out waiting for a ChirpStack uplink")
            message = self._mqtt.read_message(remaining)
            if message.topic != self.uplink_topic:
                continue
            try:
                event = json.loads(message.payload.decode("utf-8"))
                f_port = int(event["fPort"])
                f_cnt = int(event["fCnt"])
                data = base64.b64decode(event["data"], validate=True)
            except (KeyError, TypeError, ValueError, UnicodeDecodeError, json.JSONDecodeError) as exc:
                raise ProtocolError("invalid ChirpStack uplink event") from exc
            decoded_object = event.get("object")
            if decoded_object is not None and not isinstance(decoded_object, dict):
                raise ProtocolError("invalid ChirpStack decoded object")
            return ChirpStackUplink(
                f_port=f_port,
                f_cnt=f_cnt,
                data=data,
                received_at=event.get("time"),
                decoded_object=decoded_object,
            )


class NodeLoRaWANClient:
    """Serialize one node request at a time through a ChirpStack transport."""

    def __init__(
        self,
        transport: ChirpStackMqttTransport,
        *,
        key: bytes | None,
        device_id: int,
        sequence_seed: int | None = None,
        response_timeout: float = 120.0,
        f_port: int = DEFAULT_NODE_FPORT,
    ) -> None:
        if key is not None and len(key) != 32:
            raise ValueError("node protocol key must contain 32 bytes")
        if not 0 <= device_id <= 0xFFFFFFFFFFFFFFFF:
            raise ValueError("node device ID is out of range")
        if response_timeout <= 0:
            raise ValueError("LoRaWAN response timeout must be positive")
        if not 1 <= f_port <= 255:
            raise ValueError("LoRaWAN FPort is out of range")
        seed = int(time.time()) if sequence_seed is None else sequence_seed
        if not 0 <= seed <= 0xFFFFFFFF:
            raise ValueError("node request sequence is out of range")
        self.transport = transport
        self.key = key
        self.device_id = device_id
        self.response_timeout = response_timeout
        self.f_port = f_port
        self._next_sequence_value = seed
        self._open = False
        self._transaction_lock = threading.RLock()

    @property
    def is_open(self) -> bool:
        return self._open

    def open(self) -> None:
        if self._open:
            return
        self.transport.open()
        self._open = True

    def close(self) -> None:
        self._open = False
        self.transport.close()

    def __enter__(self) -> "NodeLoRaWANClient":
        self.open()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def _next_sequence(self) -> int:
        sequence = self._next_sequence_value
        self._next_sequence_value = (sequence + 1) & 0xFFFFFFFF
        return sequence

    def _require_key(self) -> None:
        if self.key is None:
            raise ProtocolError(
                "a 32-byte node protocol key is required for state-changing "
                "LoRaWAN commands"
            )

    def _new_downlink_expiry(self) -> str:
        request_ttl_s = min(self.response_timeout, DOWNLINK_REQUEST_TTL_S)
        return (
            datetime.now(timezone.utc) + timedelta(seconds=request_ttl_s)
        ).isoformat(timespec="milliseconds").replace("+00:00", "Z")

    @staticmethod
    def _ack_for_request(response: Frame, request: Frame) -> Ack | None:
        if response.message_type not in (MessageType.ACK, MessageType.NACK):
            return None
        acknowledgement = decode_ack(response.payload)
        if acknowledgement.request_sequence != request.sequence:
            return None
        if acknowledgement.original_message_type != request.message_type:
            raise ProtocolError("LoRaWAN ACK refers to the wrong request type")
        if response.message_type == MessageType.NACK or not acknowledgement.success:
            raise ProtocolError(
                f"node rejected {request.message_type.name} "
                f"(error code {acknowledgement.error_code})"
            )
        return acknowledgement

    def request(
        self,
        message_type: MessageType,
        payload: bytes = b"",
        *,
        expected_types: Iterable[MessageType],
        expires_at: str | None = None,
    ) -> LoRaWANRequestResult:
        with self._transaction_lock:
            if not self._open:
                self.open()
            sequence = self._next_sequence()
            flags = FLAG_ENCRYPTED if self.key is not None else 0
            request = Frame(
                message_type=message_type,
                device_id=self.device_id,
                sequence=sequence,
                payload=payload,
                flags=flags,
            )
            encoded = encode_frame(request, self.key)
            fragments = encode_fragments(sequence, encoded)
            request_expiry = expires_at or self._new_downlink_expiry()
            for fragment in fragments:
                self.transport.send_downlink(
                    fragment,
                    f_port=self.f_port,
                    confirmed=False,
                    expires_at=request_expiry,
                )

            expected = {MessageType(item) for item in expected_types}
            reassembler = FragmentReassembler()
            deadline = time.monotonic() + self.response_timeout
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError(
                        f"timed out waiting for LoRaWAN response to sequence {sequence}"
                    )
                uplink = self.transport.read_uplink(remaining)
                if uplink.f_port != self.f_port:
                    continue
                complete = reassembler.accept(
                    uplink.data,
                    now_ms=int(time.monotonic() * 1000),
                )
                if complete is None:
                    continue
                try:
                    response = decode_frame(complete, self.key)
                except ProtocolError as exc:
                    raise ProtocolError(
                        "unable to authenticate the LoRaWAN node response; "
                        "check the node protocol key"
                    ) from exc
                if self.device_id and response.device_id != self.device_id:
                    raise ProtocolError("LoRaWAN response device ID does not match")
                acknowledgement = self._ack_for_request(response, request)
                if response.message_type == MessageType.NACK:
                    if acknowledgement is None:
                        continue
                    continue
                if response.message_type == MessageType.ACK:
                    if acknowledgement is None:
                        continue
                    if MessageType.ACK not in expected:
                        continue
                elif response.message_type not in expected:
                    continue
                return LoRaWANRequestResult(
                    request=request,
                    response=response,
                    uplink=uplink,
                    downlink_fragment_count=len(fragments),
                )

    def send_command(
        self,
        command: NodeCommand,
        *,
        expires_at: str | None = None,
    ) -> LoRaWANRequestResult:
        if command.command not in (CommandId.NOOP, CommandId.REQUEST_STATUS):
            self._require_key()
        return self.request(
            MessageType.COMMAND,
            encode_command(command),
            expected_types=(MessageType.ACK,),
            expires_at=expires_at,
        )

    def save_config(
        self,
        *,
        expires_at: str | None = None,
    ) -> LoRaWANRequestResult:
        self._require_key()
        return self.send_command(
            NodeCommand(CommandId.SAVE_CONFIG),
            expires_at=expires_at,
        )

    def force_sample(self) -> LoRaWANRequestResult:
        self._require_key()
        return self.send_command(NodeCommand(CommandId.FORCE_SAMPLE))

    def force_sample_and_readback(self) -> Status:
        with self._transaction_lock:
            self._require_key()
            self.send_command(NodeCommand(CommandId.FORCE_SAMPLE))
            return self.read_status()

    def read_config(self, *, expires_at: str | None = None) -> Config:
        result = self.request(
            MessageType.GET_CONFIG,
            expected_types=(MessageType.CONFIG,),
            expires_at=expires_at,
        )
        config = decode_config(result.response.payload)
        if int.from_bytes(config.device_id, "little") != result.response.device_id:
            raise ProtocolError("LoRaWAN CONFIG device ID does not match frame")
        if self.device_id == 0:
            self.device_id = result.response.device_id
        return config

    def read_status(self, *, expires_at: str | None = None) -> Status:
        result = self.request(
            MessageType.COMMAND,
            encode_command(NodeCommand(CommandId.REQUEST_STATUS)),
            expected_types=(MessageType.STATUS,),
            expires_at=expires_at,
        )
        status = decode_status(result.response.payload)
        if status.device_id != result.response.device_id:
            raise ProtocolError("LoRaWAN STATUS device ID does not match frame")
        return status

    def set_time(
        self,
        epoch_s: int,
        *,
        expires_at: str | None = None,
    ) -> LoRaWANRequestResult:
        self._require_key()
        return self.request(
            MessageType.SET_TIME,
            encode_time(epoch_s),
            expected_types=(MessageType.ACK,),
            expires_at=expires_at,
        )

    def set_time_and_readback(self, epoch_s: int) -> Status:
        with self._transaction_lock:
            self.set_time(epoch_s)
            return self.read_status()

    def set_module(
        self,
        module: ModuleId,
        *,
        enabled: bool,
        interval_s: int,
        warmup_ms: int,
        active_ms: int,
        persist: bool = False,
    ) -> LoRaWANScheduleResult:
        with self._transaction_lock:
            self._require_key()
            module_id = ModuleId(module)
            module_ack = self.send_command(
                NodeCommand(
                    CommandId.SET_MODULE,
                    module_id,
                    enabled,
                    interval_s,
                    warmup_ms,
                    active_ms,
                )
            )
            save_ack = self.save_config() if persist else None
            config = self.read_config()
            status = self.read_status()
            schedule = config.modules[int(module_id)]
            expected = (enabled, interval_s, warmup_ms, active_ms)
            observed = (
                schedule.enabled,
                schedule.interval_s,
                schedule.warmup_ms,
                schedule.active_ms,
            )
            if observed != expected:
                raise ProtocolError(
                    "LoRaWAN module schedule readback does not match"
                )
            if (
                module_id == ModuleId.WS302
                and config.ws302_interval_s != interval_s
            ):
                raise ProtocolError("LoRaWAN WS302 interval readback does not match")
            if persist and status.config_dirty:
                raise ProtocolError(
                    "LoRaWAN configuration is still dirty after save"
                )
            return LoRaWANScheduleResult(
                module_ack=module_ack,
                save_ack=save_ack,
                config=config,
                status=status,
            )

    def write_config(
        self,
        config: Config,
        *,
        persist: bool = False,
    ) -> LoRaWANConfigResult:
        with self._transaction_lock:
            self._require_key()
            validate_config(config)
            if config.device_id != self.device_id.to_bytes(8, "little"):
                raise ProtocolError(
                    "LoRaWAN configuration cannot change the node identity"
                )
            if config.app_key != self.key or not config.app_key_valid:
                raise ProtocolError(
                    "LoRaWAN configuration cannot change or disable the node key"
                )
            config_ack = self.request(
                MessageType.CONFIG,
                encode_config(config),
                expected_types=(MessageType.ACK,),
            )
            save_ack = self.save_config() if persist else None
            readback = self.read_config()
            status = self.read_status()
            if encode_config(readback) != encode_config(config):
                raise ProtocolError("LoRaWAN configuration readback does not match")
            if persist and status.config_dirty:
                raise ProtocolError(
                    "LoRaWAN configuration is still dirty after save"
                )
            return LoRaWANConfigResult(
                config_ack=config_ack,
                save_ack=save_ack,
                config=readback,
                status=status,
            )
