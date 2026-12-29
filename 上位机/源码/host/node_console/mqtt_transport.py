"""Small MQTT 3.1.1 client used by the local ChirpStack integration.

The product console only needs clean-session CONNECT, QoS 0 subscriptions,
QoS 1 publishes, and incoming PUBLISH packets. Keeping this implementation in
the standard library avoids adding a second runtime dependency to the Windows
package.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import socket
import struct
import time
from typing import Callable


class MqttProtocolError(RuntimeError):
    """Raised when the broker returns malformed or unsuccessful MQTT data."""


@dataclass(frozen=True)
class MqttMessage:
    topic: str
    payload: bytes
    qos: int = 0
    retain: bool = False


def _encode_remaining_length(length: int) -> bytes:
    if not 0 <= length <= 268_435_455:
        raise ValueError("MQTT remaining length is out of range")
    encoded = bytearray()
    while True:
        digit = length % 128
        length //= 128
        if length:
            digit |= 0x80
        encoded.append(digit)
        if not length:
            return bytes(encoded)


def _encode_utf8(value: str) -> bytes:
    raw = value.encode("utf-8")
    if len(raw) > 0xFFFF:
        raise ValueError("MQTT string is too long")
    return len(raw).to_bytes(2, "big") + raw


def _packet(packet_type_flags: int, body: bytes) -> bytes:
    return bytes((packet_type_flags,)) + _encode_remaining_length(len(body)) + body


SocketFactory = Callable[[tuple[str, int], float], object]


class MqttClient:
    """Synchronous MQTT client with bounded operations and QoS 1 publishing."""

    def __init__(
        self,
        host: str,
        *,
        port: int = 1883,
        client_id: str,
        connect_timeout: float = 5.0,
        operation_timeout: float = 5.0,
        keepalive_s: int = 30,
        socket_factory: SocketFactory = socket.create_connection,
    ) -> None:
        if not host:
            raise ValueError("MQTT host is required")
        if not 1 <= port <= 65535:
            raise ValueError("MQTT port is out of range")
        if not client_id:
            raise ValueError("MQTT client ID is required")
        if connect_timeout <= 0 or operation_timeout <= 0:
            raise ValueError("MQTT timeouts must be positive")
        if not 5 <= keepalive_s <= 0xFFFF:
            raise ValueError("MQTT keepalive is out of range")
        self.host = host
        self.port = port
        self.client_id = client_id
        self.connect_timeout = connect_timeout
        self.operation_timeout = operation_timeout
        self.keepalive_s = keepalive_s
        self._socket_factory = socket_factory
        self._socket = None
        self._buffer = bytearray()
        self._messages: deque[MqttMessage] = deque()
        self._packet_id = 0
        self._last_tx = 0.0

    @property
    def is_open(self) -> bool:
        return self._socket is not None

    def connect(self) -> None:
        if self.is_open:
            return
        transport = self._socket_factory(
            (self.host, self.port),
            self.connect_timeout,
        )
        self._socket = transport
        try:
            transport.settimeout(self.operation_timeout)
            body = (
                _encode_utf8("MQTT")
                + bytes((4, 0x02))
                + struct.pack("!H", self.keepalive_s)
                + _encode_utf8(self.client_id)
            )
            self._send(_packet(0x10, body))
            fixed, response = self._wait_for_packet(
                2,
                deadline=time.monotonic() + self.operation_timeout,
            )
            if fixed != 0x20 or len(response) != 2 or response[0] != 0:
                raise MqttProtocolError("invalid MQTT CONNACK")
            if response[1] != 0:
                raise MqttProtocolError(
                    f"MQTT broker rejected connection ({response[1]})"
                )
        except Exception:
            self.close(send_disconnect=False)
            raise

    def close(self, *, send_disconnect: bool = True) -> None:
        transport = self._socket
        self._socket = None
        if transport is None:
            return
        if send_disconnect:
            try:
                transport.sendall(b"\xE0\x00")
            except OSError:
                pass
        try:
            transport.close()
        finally:
            self._buffer.clear()
            self._messages.clear()

    def __enter__(self) -> "MqttClient":
        self.connect()
        return self

    def __exit__(self, exc_type, exc, traceback) -> None:
        self.close()

    def _next_packet_id(self) -> int:
        self._packet_id = (self._packet_id % 0xFFFF) + 1
        return self._packet_id

    def _send(self, data: bytes) -> None:
        if self._socket is None:
            raise RuntimeError("MQTT client is not connected")
        self._socket.sendall(data)
        self._last_tx = time.monotonic()

    @staticmethod
    def _extract_packet(buffer: bytearray) -> tuple[int, bytes] | None:
        if len(buffer) < 2:
            return None
        remaining = 0
        multiplier = 1
        position = 1
        for _ in range(4):
            if position >= len(buffer):
                return None
            digit = buffer[position]
            position += 1
            remaining += (digit & 0x7F) * multiplier
            if not digit & 0x80:
                end = position + remaining
                if len(buffer) < end:
                    return None
                fixed = buffer[0]
                body = bytes(buffer[position:end])
                del buffer[:end]
                return fixed, body
            multiplier *= 128
        raise MqttProtocolError("malformed MQTT remaining length")

    def _read_packet(self, deadline: float) -> tuple[int, bytes]:
        if self._socket is None:
            raise RuntimeError("MQTT client is not connected")
        while True:
            extracted = self._extract_packet(self._buffer)
            if extracted is not None:
                return extracted
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError("timed out waiting for an MQTT packet")
            self._socket.settimeout(min(remaining, 1.0))
            try:
                chunk = self._socket.recv(8192)
            except (socket.timeout, TimeoutError):
                self._send_keepalive_if_due()
                continue
            if not chunk:
                raise ConnectionError("MQTT broker closed the connection")
            self._buffer.extend(chunk)

    def _send_keepalive_if_due(self) -> None:
        if time.monotonic() - self._last_tx >= self.keepalive_s / 2:
            self._send(b"\xC0\x00")

    def _decode_publish(self, fixed: int, body: bytes) -> MqttMessage:
        if len(body) < 2:
            raise MqttProtocolError("truncated MQTT PUBLISH topic")
        topic_length = int.from_bytes(body[:2], "big")
        offset = 2 + topic_length
        if topic_length == 0 or offset > len(body):
            raise MqttProtocolError("invalid MQTT PUBLISH topic")
        try:
            topic = body[2:offset].decode("utf-8")
        except UnicodeDecodeError as exc:
            raise MqttProtocolError("MQTT topic is not valid UTF-8") from exc
        qos = (fixed >> 1) & 0x03
        if qos == 3:
            raise MqttProtocolError("invalid MQTT PUBLISH QoS")
        packet_id = None
        if qos:
            if offset + 2 > len(body):
                raise MqttProtocolError("truncated MQTT PUBLISH packet ID")
            packet_id = int.from_bytes(body[offset : offset + 2], "big")
            offset += 2
            if packet_id == 0:
                raise MqttProtocolError("invalid MQTT PUBLISH packet ID")
        if qos == 2:
            raise MqttProtocolError("incoming MQTT QoS 2 is unsupported")
        if qos == 1 and packet_id is not None:
            self._send(_packet(0x40, packet_id.to_bytes(2, "big")))
        return MqttMessage(
            topic=topic,
            payload=body[offset:],
            qos=qos,
            retain=bool(fixed & 0x01),
        )

    def _wait_for_packet(
        self,
        packet_type: int,
        *,
        deadline: float,
        packet_id: int | None = None,
    ) -> tuple[int, bytes]:
        while True:
            fixed, body = self._read_packet(deadline)
            received_type = fixed >> 4
            if received_type == 3:
                self._messages.append(self._decode_publish(fixed, body))
                continue
            if received_type == 13:
                continue
            if received_type != packet_type:
                continue
            if packet_id is not None:
                if len(body) < 2 or int.from_bytes(body[:2], "big") != packet_id:
                    continue
            return fixed, body

    def subscribe(self, topic: str) -> None:
        if not self.is_open:
            raise RuntimeError("MQTT client is not connected")
        packet_id = self._next_packet_id()
        body = packet_id.to_bytes(2, "big") + _encode_utf8(topic) + b"\x00"
        self._send(_packet(0x82, body))
        fixed, response = self._wait_for_packet(
            9,
            packet_id=packet_id,
            deadline=time.monotonic() + self.operation_timeout,
        )
        if fixed != 0x90 or len(response) < 3 or response[2] == 0x80:
            raise MqttProtocolError("MQTT subscription was rejected")

    def publish(self, topic: str, payload: bytes, *, qos: int = 0) -> None:
        if not self.is_open:
            raise RuntimeError("MQTT client is not connected")
        if qos not in (0, 1):
            raise ValueError("only MQTT QoS 0 and 1 are supported")
        body = bytearray(_encode_utf8(topic))
        packet_id = None
        if qos == 1:
            packet_id = self._next_packet_id()
            body += packet_id.to_bytes(2, "big")
        body += bytes(payload)
        self._send(_packet(0x30 | (qos << 1), bytes(body)))
        if packet_id is not None:
            fixed, response = self._wait_for_packet(
                4,
                packet_id=packet_id,
                deadline=time.monotonic() + self.operation_timeout,
            )
            if fixed != 0x40 or len(response) != 2:
                raise MqttProtocolError("invalid MQTT PUBACK")

    def read_message(self, timeout: float) -> MqttMessage:
        if timeout <= 0:
            raise ValueError("MQTT read timeout must be positive")
        if self._messages:
            return self._messages.popleft()
        deadline = time.monotonic() + timeout
        while True:
            fixed, body = self._read_packet(deadline)
            packet_type = fixed >> 4
            if packet_type == 3:
                return self._decode_publish(fixed, body)
            if packet_type == 13:
                continue
