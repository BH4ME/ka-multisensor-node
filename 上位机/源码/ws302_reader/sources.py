"""Select the input for a WS302 read."""

from typing import Protocol

from .demo import DemoWS302Reader, ReplayWS302Reader
from .protocol import DEFAULT_REGISTER_COUNT, WS302Reading
from .serial_link import WS302SerialReader


class ReadingSource(Protocol):
    def __enter__(self) -> "ReadingSource": ...

    def __exit__(self, exc_type, exc, tb) -> None: ...

    def read(self) -> WS302Reading: ...


def open_source(
    source_mode: str,
    replay_path: str | None,
    *,
    port: str,
    baud: int,
    parity: str,
    address: int,
    count: int = DEFAULT_REGISTER_COUNT,
    response_wait: float = 0.45,
) -> ReadingSource:
    if source_mode == "Demo":
        return DemoWS302Reader(address=address, count=count)
    if source_mode == "Replay":
        if not replay_path:
            raise RuntimeError("select a replay file")
        return ReplayWS302Reader(replay_path, address=address, count=count)
    return WS302SerialReader(
        port,
        baud=baud,
        parity=parity,
        address=address,
        count=count,
        response_wait=response_wait,
    )
