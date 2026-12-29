"""Application fragmentation shared with the STM32 CN470 LoRaWAN path."""

from __future__ import annotations

from dataclasses import dataclass

from .protocol import (
    FRAME_AUTH_BYTES,
    FRAME_CRC_BYTES,
    FRAME_HEADER_BYTES,
    MAX_PAYLOAD_BYTES,
    ProtocolError,
)

MAGIC = b"\xF3\x7A"
VERSION = 1
HEADER_BYTES = 14
DATA_BYTES = 32
MAX_FRAGMENT_BYTES = HEADER_BYTES + DATA_BYTES
DIRECT_MAX_BYTES = MAX_FRAGMENT_BYTES
MAX_FRAME_BYTES = (
    FRAME_HEADER_BYTES + MAX_PAYLOAD_BYTES + FRAME_AUTH_BYTES + FRAME_CRC_BYTES
)
MAX_FRAGMENT_COUNT = (MAX_FRAME_BYTES + DATA_BYTES - 1) // DATA_BYTES
TIMEOUT_MS = 120_000


def fragment_count(frame: bytes) -> int:
    if not frame or len(frame) > MAX_FRAME_BYTES:
        raise ProtocolError("node frame length is outside the fragment limit")
    if len(frame) <= DIRECT_MAX_BYTES:
        return 1
    return (len(frame) + DATA_BYTES - 1) // DATA_BYTES


def encode_fragment(message_id: int, index: int, frame: bytes) -> bytes:
    count = fragment_count(frame)
    if index < 0 or index >= count:
        raise ProtocolError("fragment index is outside the message")
    if not 0 <= message_id <= 0xFFFFFFFF:
        raise ProtocolError("message ID is outside the wire range")

    if len(frame) <= DIRECT_MAX_BYTES:
        if index != 0:
            raise ProtocolError("direct payload has only one fragment")
        return bytes(frame)

    offset = index * DATA_BYTES
    data = frame[offset : offset + DATA_BYTES]
    return (
        MAGIC
        + bytes((VERSION,))
        + message_id.to_bytes(4, "little")
        + bytes((index, count))
        + len(frame).to_bytes(2, "little")
        + offset.to_bytes(2, "little")
        + bytes((len(data),))
        + data
    )


def encode_fragments(message_id: int, frame: bytes) -> list[bytes]:
    return [
        encode_fragment(message_id, index, frame)
        for index in range(fragment_count(frame))
    ]


@dataclass
class _Assembly:
    message_id: int
    fragment_count: int
    total_length: int
    received_mask: int
    last_update_ms: int
    frame: bytearray


class FragmentReassembler:
    """Reassemble one in-flight node frame with legacy-frame compatibility."""

    def __init__(self, *, timeout_ms: int = TIMEOUT_MS) -> None:
        if timeout_ms <= 0:
            raise ValueError("timeout_ms must be positive")
        self.timeout_ms = timeout_ms
        self._assembly: _Assembly | None = None

    def reset(self) -> None:
        self._assembly = None

    def accept(self, fragment: bytes, *, now_ms: int) -> bytes | None:
        if not fragment:
            raise ProtocolError("fragment must not be empty")

        if self._assembly is not None and (
            now_ms - self._assembly.last_update_ms
        ) >= self.timeout_ms:
            self.reset()

        if not fragment.startswith(MAGIC):
            if len(fragment) > MAX_FRAME_BYTES:
                raise ProtocolError("legacy node frame is too large")
            self.reset()
            return bytes(fragment)

        if len(fragment) < HEADER_BYTES:
            raise ProtocolError("fragment header is truncated")
        if fragment[2] != VERSION:
            raise ProtocolError("unsupported fragment version")

        message_id = int.from_bytes(fragment[3:7], "little")
        index = fragment[7]
        count = fragment[8]
        total_length = int.from_bytes(fragment[9:11], "little")
        offset = int.from_bytes(fragment[11:13], "little")
        data_length = fragment[13]
        if count < 2 or count > MAX_FRAGMENT_COUNT:
            raise ProtocolError("invalid fragment count")
        if index >= count or total_length <= DIRECT_MAX_BYTES:
            raise ProtocolError("invalid fragment identity")
        expected_count = (total_length + DATA_BYTES - 1) // DATA_BYTES
        if expected_count != count:
            raise ProtocolError("fragment count does not match total length")
        if total_length > MAX_FRAME_BYTES:
            raise ProtocolError("fragment total length is too large")
        expected_offset = index * DATA_BYTES
        if offset != expected_offset:
            raise ProtocolError("fragment offset does not match index")
        if not 0 < data_length <= DATA_BYTES:
            raise ProtocolError("invalid fragment data length")
        if len(fragment) != HEADER_BYTES + data_length:
            raise ProtocolError("fragment length does not match header")
        if offset + data_length > total_length:
            raise ProtocolError("fragment exceeds total frame length")
        expected_data_length = min(DATA_BYTES, total_length - offset)
        if data_length != expected_data_length:
            raise ProtocolError("fragment data length is not canonical")

        assembly = self._assembly
        if (
            assembly is None
            or assembly.message_id != message_id
            or assembly.fragment_count != count
            or assembly.total_length != total_length
        ):
            assembly = _Assembly(
                message_id=message_id,
                fragment_count=count,
                total_length=total_length,
                received_mask=0,
                last_update_ms=now_ms,
                frame=bytearray(total_length),
            )
            self._assembly = assembly
        assembly.last_update_ms = now_ms

        bit = 1 << index
        data = fragment[HEADER_BYTES:]
        if assembly.received_mask & bit:
            if bytes(assembly.frame[offset : offset + data_length]) != data:
                self.reset()
                raise ProtocolError("conflicting duplicate fragment")
        else:
            assembly.frame[offset : offset + data_length] = data
            assembly.received_mask |= bit

        if assembly.received_mask != (1 << count) - 1:
            return None
        complete = bytes(assembly.frame)
        self.reset()
        return complete
