"""Product tests for ChirpStack MQTT node-control downlinks."""

from __future__ import annotations

import base64
from collections import deque
from copy import deepcopy
import json
import struct
import unittest

from host.node_console.lorawan_client import (
    ChirpStackMqttTransport,
    ChirpStackUplink,
    NodeLoRaWANClient,
)
from host.node_console.lorawan_fragment import (
    FragmentReassembler,
    encode_fragments,
)
from host.node_console.mqtt_transport import MqttClient, MqttMessage
from host.node_console.protocol import (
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
    decode_command,
    decode_frame,
    encode_ack,
    encode_command,
    encode_config,
    encode_frame,
    encode_status,
    encode_time,
)


def _mqtt_packet(packet_type_flags: int, body: bytes) -> bytes:
    remaining = bytearray()
    length = len(body)
    while True:
        digit = length % 128
        length //= 128
        if length:
            digit |= 0x80
        remaining.append(digit)
        if not length:
            break
    return bytes((packet_type_flags,)) + bytes(remaining) + body


class _FakeSocket:
    def __init__(self, incoming: bytes) -> None:
        self.incoming = bytearray(incoming)
        self.sent: list[bytes] = []
        self.timeout = None
        self.closed = False

    def settimeout(self, timeout: float) -> None:
        self.timeout = timeout

    def sendall(self, data: bytes) -> None:
        self.sent.append(bytes(data))

    def recv(self, size: int) -> bytes:
        if not self.incoming:
            raise TimeoutError("no MQTT data")
        count = min(size, len(self.incoming))
        result = bytes(self.incoming[:count])
        del self.incoming[:count]
        return result

    def close(self) -> None:
        self.closed = True


class _FakeMqttClient:
    def __init__(self) -> None:
        self.connected = False
        self.closed = False
        self.subscriptions: list[str] = []
        self.publishes: list[tuple[str, bytes, int]] = []
        self.messages: deque[MqttMessage] = deque()

    def connect(self) -> None:
        self.connected = True

    def subscribe(self, topic: str) -> None:
        self.subscriptions.append(topic)

    def publish(self, topic: str, payload: bytes, *, qos: int = 0) -> None:
        self.publishes.append((topic, bytes(payload), qos))

    def read_message(self, timeout: float) -> MqttMessage:
        if not self.messages:
            raise TimeoutError("no MQTT message")
        return self.messages.popleft()

    def close(self) -> None:
        self.closed = True


class _SimulatedNodeTransport:
    """Small firmware-facing model used to verify host transaction ordering."""

    def __init__(self, *, key: bytes, config: Config) -> None:
        self.key = key
        self.config = deepcopy(config)
        self.config_dirty = False
        self.opened = False
        self.closed = False
        self.downlinks: list[bytes] = []
        self.downlink_expirations: list[str | None] = []
        self.completed_requests: list[Frame] = []
        self.uplinks: deque[ChirpStackUplink] = deque()
        self._request_reassembler = FragmentReassembler()
        self._now_ms = 0
        self._f_cnt = 100
        self._tx_sequence = 1000

    def open(self) -> None:
        self.opened = True

    def close(self) -> None:
        self.closed = True

    def send_downlink(
        self,
        payload: bytes,
        *,
        f_port: int = 2,
        confirmed: bool = False,
        expires_at: str | None = None,
    ) -> None:
        self.downlinks.append(bytes(payload))
        self.downlink_expirations.append(expires_at)
        self._now_ms += 1
        encoded = self._request_reassembler.accept(
            payload,
            now_ms=self._now_ms,
        )
        if encoded is None:
            return
        request = decode_frame(encoded, self.key)
        self.completed_requests.append(request)
        self._handle_request(request)

    def read_uplink(self, timeout: float) -> ChirpStackUplink:
        if not self.uplinks:
            raise TimeoutError("no simulated uplink")
        return self.uplinks.popleft()

    def _queue_response(self, frame: Frame) -> None:
        encoded = encode_frame(frame, self.key)
        for fragment in encode_fragments(frame.sequence, encoded):
            self._f_cnt += 1
            self.uplinks.append(
                ChirpStackUplink(
                    f_port=2,
                    f_cnt=self._f_cnt,
                    data=fragment,
                    received_at="2026-09-26T00:00:00Z",
                )
            )

    def _response_frame(self, message_type: MessageType, payload: bytes) -> Frame:
        self._tx_sequence += 1
        return Frame(
            message_type,
            int.from_bytes(self.config.device_id, "little"),
            self._tx_sequence,
            payload,
            FLAG_ENCRYPTED,
        )

    def _queue_ack(self, request: Frame) -> None:
        self._queue_response(
            self._response_frame(
                MessageType.ACK,
                encode_ack(
                    Ack(
                        original_message_type=request.message_type,
                        success=True,
                        request_sequence=request.sequence,
                    )
                ),
            )
        )

    def _handle_request(self, request: Frame) -> None:
        if request.message_type == MessageType.GET_CONFIG:
            self._queue_response(
                self._response_frame(
                    MessageType.CONFIG,
                    encode_config(self.config),
                )
            )
            return
        if request.message_type == MessageType.SET_TIME:
            self._queue_ack(request)
            return
        if request.message_type != MessageType.COMMAND:
            raise AssertionError(f"unexpected request {request.message_type}")

        command = decode_command(request.payload)
        if command.command == CommandId.NOOP:
            self._queue_ack(request)
        elif command.command == CommandId.SET_MODULE:
            schedule = self.config.modules[int(command.module)]
            schedule.enabled = command.enabled
            schedule.interval_s = command.interval_s
            schedule.warmup_ms = command.warmup_ms
            schedule.active_ms = command.active_ms
            if command.module == ModuleId.WS302:
                self.config.ws302_interval_s = command.interval_s
            self.config_dirty = True
            self._queue_ack(request)
        elif command.command == CommandId.SAVE_CONFIG:
            self.config_dirty = False
            self._queue_ack(request)
        elif command.command == CommandId.REQUEST_STATUS:
            self._queue_response(
                self._response_frame(
                    MessageType.STATUS,
                    encode_status(
                        Status(
                            device_id=int.from_bytes(
                                self.config.device_id,
                                "little",
                            ),
                            config_dirty=self.config_dirty,
                            lorawan_joined=True,
                            lorawan_uplink_ok=True,
                            power_domain_mask=0,
                        )
                    ),
                )
            )
        else:
            raise AssertionError(f"unexpected command {command.command}")


class MqttTransportTests(unittest.TestCase):
    def test_mqtt_client_connects_subscribes_publishes_qos1_and_reads(self):
        topic = "application/app/device/dev/event/up"
        published_topic = "application/app/device/dev/command/down"
        publish_body = (
            len(topic).to_bytes(2, "big") + topic.encode() + b'{"fPort":3}'
        )
        incoming = (
            b"\x20\x02\x00\x00"
            + b"\x90\x03\x00\x01\x00"
            + b"\x40\x02\x00\x02"
            + _mqtt_packet(0x30, publish_body)
        )
        fake_socket = _FakeSocket(incoming)
        client = MqttClient(
            "127.0.0.1",
            client_id="node-console-test",
            socket_factory=lambda address, timeout: fake_socket,
        )

        client.connect()
        client.subscribe(topic)
        client.publish(published_topic, b"payload", qos=1)
        message = client.read_message(timeout=0.1)
        client.close()

        self.assertEqual(message, MqttMessage(topic, b'{"fPort":3}', 0, False))
        self.assertEqual([packet[0] >> 4 for packet in fake_socket.sent[:3]], [1, 8, 3])
        self.assertTrue(fake_socket.closed)

    def test_chirpstack_transport_uses_standard_topics_and_json(self):
        mqtt = _FakeMqttClient()
        transport = ChirpStackMqttTransport(
            host="broker.example.org",
            application_id="app-id",
            dev_eui="0200000000000001",
            mqtt_client=mqtt,
        )
        transport.open()
        transport.send_downlink(
            b"\x01\x02",
            f_port=2,
            confirmed=False,
            expires_at="2026-09-26T00:02:00Z",
        )

        expected_up = (
            "application/app-id/device/0200000000000001/event/up"
        )
        expected_down = (
            "application/app-id/device/0200000000000001/command/down"
        )
        self.assertEqual(mqtt.subscriptions, [expected_up])
        self.assertEqual(mqtt.publishes[0][0], expected_down)
        self.assertEqual(mqtt.publishes[0][2], 1)
        self.assertEqual(
            json.loads(mqtt.publishes[0][1]),
            {
                "devEui": "0200000000000001",
                "confirmed": False,
                "fPort": 2,
                "data": base64.b64encode(b"\x01\x02").decode("ascii"),
                "expiresAt": "2026-09-26T00:02:00Z",
            },
        )

        mqtt.messages.append(
            MqttMessage(
                expected_up,
                json.dumps(
                    {
                        "time": "2026-09-26T00:00:00Z",
                        "fCnt": 77,
                        "fPort": 2,
                        "data": base64.b64encode(b"abc").decode("ascii"),
                    }
                ).encode(),
                0,
                False,
            )
        )
        self.assertEqual(
            transport.read_uplink(0.1),
            ChirpStackUplink(
                f_port=2,
                f_cnt=77,
                data=b"abc",
                received_at="2026-09-26T00:00:00Z",
            ),
        )


class NodeLoRaWANClientTests(unittest.TestCase):
    def setUp(self) -> None:
        self.key = bytes(range(32))
        self.device_id = 0x1716151413121110
        self.config = Config(
            device_id=self.device_id.to_bytes(8, "little"),
            app_key=self.key,
            app_key_valid=True,
        )

    def test_set_module_persists_and_reads_back_config_and_status(self):
        transport = _SimulatedNodeTransport(key=self.key, config=self.config)
        client = NodeLoRaWANClient(
            transport,
            key=self.key,
            device_id=self.device_id,
            sequence_seed=1_800_000_000,
            response_timeout=1.0,
        )

        with client:
            result = client.set_module(
                ModuleId.WS302,
                enabled=True,
                interval_s=17,
                warmup_ms=700,
                active_ms=900,
                persist=True,
            )

        commands = [
            decode_command(frame.payload).command
            for frame in transport.completed_requests
            if frame.message_type == MessageType.COMMAND
        ]
        self.assertEqual(
            commands,
            [
                CommandId.SET_MODULE,
                CommandId.SAVE_CONFIG,
                CommandId.REQUEST_STATUS,
            ],
        )
        self.assertEqual(
            [frame.message_type for frame in transport.completed_requests],
            [
                MessageType.COMMAND,
                MessageType.COMMAND,
                MessageType.GET_CONFIG,
                MessageType.COMMAND,
            ],
        )
        self.assertEqual(len(transport.downlinks[:3]), 3)
        self.assertTrue(all(transport.downlink_expirations))
        self.assertEqual(len(set(transport.downlink_expirations[:3])), 1)
        schedule = result.config.modules[int(ModuleId.WS302)]
        self.assertEqual(
            (schedule.enabled, schedule.interval_s, schedule.warmup_ms, schedule.active_ms),
            (True, 17, 700, 900),
        )
        self.assertEqual(result.config.ws302_interval_s, 17)
        self.assertFalse(result.status.config_dirty)
        self.assertEqual(result.status.power_domain_mask, 0)
        self.assertTrue(transport.closed)

    def test_state_change_requires_runtime_key(self):
        transport = _SimulatedNodeTransport(key=self.key, config=self.config)
        client = NodeLoRaWANClient(
            transport,
            key=None,
            device_id=self.device_id,
            sequence_seed=1_800_000_000,
        )

        with self.assertRaisesRegex(ProtocolError, "key"):
            client.set_module(
                ModuleId.SPS30,
                enabled=True,
                interval_s=60,
                warmup_ms=3000,
                active_ms=1000,
            )
        self.assertEqual(transport.downlinks, [])

    def test_ack_must_match_request_sequence(self):
        transport = _SimulatedNodeTransport(key=self.key, config=self.config)
        original_queue_ack = transport._queue_ack

        def queue_stale_then_current(request: Frame) -> None:
            stale = transport._response_frame(
                MessageType.ACK,
                encode_ack(
                    Ack(
                        original_message_type=request.message_type,
                        success=True,
                        request_sequence=request.sequence - 1,
                    )
                ),
            )
            transport._queue_response(stale)
            original_queue_ack(request)

        transport._queue_ack = queue_stale_then_current
        client = NodeLoRaWANClient(
            transport,
            key=self.key,
            device_id=self.device_id,
            sequence_seed=1_800_000_000,
            response_timeout=1.0,
        )

        with client:
            response = client.send_command(NodeCommand(CommandId.NOOP))

        self.assertEqual(response.request.sequence, 1_800_000_000)
        self.assertEqual(response.response.message_type, MessageType.ACK)

    def test_status_request_ignores_matching_but_unexpected_ack(self):
        transport = _SimulatedNodeTransport(key=self.key, config=self.config)
        original_handle = transport._handle_request

        def queue_ack_before_status(request: Frame) -> None:
            if request.message_type == MessageType.COMMAND:
                command = decode_command(request.payload)
                if command.command == CommandId.REQUEST_STATUS:
                    transport._queue_ack(request)
            original_handle(request)

        transport._handle_request = queue_ack_before_status
        client = NodeLoRaWANClient(
            transport,
            key=self.key,
            device_id=self.device_id,
            sequence_seed=1_800_000_000,
            response_timeout=1.0,
        )

        with client:
            status = client.read_status()

        self.assertEqual(status.device_id, self.device_id)
        self.assertEqual(status.power_domain_mask, 0)

    def test_full_config_cannot_change_identity_or_node_key(self):
        transport = _SimulatedNodeTransport(key=self.key, config=self.config)
        client = NodeLoRaWANClient(
            transport,
            key=self.key,
            device_id=self.device_id,
            sequence_seed=1_800_000_000,
        )
        changed_identity = deepcopy(self.config)
        changed_identity.device_id = b"\x99" * 8
        changed_key = deepcopy(self.config)
        changed_key.app_key = b"\xAA" * 32

        for changed, expected in (
            (changed_identity, "identity"),
            (changed_key, "key"),
        ):
            with self.subTest(expected=expected):
                with self.assertRaisesRegex(ProtocolError, expected):
                    client.write_config(changed)
        self.assertEqual(transport.downlinks, [])

    def test_zero_device_id_adopts_identity_from_config(self):
        transport = _SimulatedNodeTransport(key=self.key, config=self.config)
        client = NodeLoRaWANClient(
            transport,
            key=self.key,
            device_id=0,
            sequence_seed=1_800_000_000,
            response_timeout=1.0,
        )

        with client:
            config = client.read_config()

        self.assertEqual(config.device_id, self.config.device_id)
        self.assertEqual(client.device_id, self.device_id)

    def test_set_time_and_status_readback_use_bounded_expiries(self):
        transport = _SimulatedNodeTransport(key=self.key, config=self.config)
        client = NodeLoRaWANClient(
            transport,
            key=self.key,
            device_id=self.device_id,
            sequence_seed=1_800_000_000,
            response_timeout=1.0,
        )

        with client:
            status = client.set_time_and_readback(1_800_000_123)

        self.assertEqual(
            [frame.message_type for frame in transport.completed_requests],
            [MessageType.SET_TIME, MessageType.COMMAND],
        )
        self.assertEqual(
            transport.completed_requests[0].payload,
            encode_time(1_800_000_123),
        )
        self.assertEqual(status.device_id, self.device_id)
        self.assertTrue(all(transport.downlink_expirations))


if __name__ == "__main__":
    unittest.main()
