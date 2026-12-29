"""Serial transport for WS302 readings."""

from __future__ import annotations

import time
from dataclasses import dataclass

import serial
from serial.tools import list_ports

from .protocol import (
    DEFAULT_ADDRESS,
    DEFAULT_BAUD,
    DEFAULT_BYTESIZE,
    DEFAULT_PARITY,
    DEFAULT_REGISTER,
    DEFAULT_REGISTER_COUNT,
    DEFAULT_STOPBITS,
    ModbusError,
    WS302Reading,
    build_read_holding_request,
    decode_reading,
)


@dataclass(frozen=True)
class SerialPortInfo:
    device: str
    description: str
    hwid: str


def available_ports() -> list[SerialPortInfo]:
    return [
        SerialPortInfo(port.device, port.description, port.hwid)
        for port in list_ports.comports()
    ]


def read_until_quiet(
    ser: serial.Serial,
    first_wait: float = 0.4,
    quiet_wait: float = 0.06,
) -> bytes:
    # Wait for the first bytes, then use a shorter timeout between chunks.
    deadline = time.monotonic() + first_wait
    data = bytearray()
    while time.monotonic() < deadline:
        waiting = ser.in_waiting
        if waiting:
            data.extend(ser.read(waiting))
            deadline = time.monotonic() + quiet_wait
        else:
            time.sleep(0.005)
    return bytes(data)


class WS302SerialReader:
    def __init__(
        self,
        port: str,
        *,
        baud: int = DEFAULT_BAUD,
        parity: str = DEFAULT_PARITY,
        bytesize: int = DEFAULT_BYTESIZE,
        stopbits: float = DEFAULT_STOPBITS,
        address: int = DEFAULT_ADDRESS,
        register: int = DEFAULT_REGISTER,
        count: int = DEFAULT_REGISTER_COUNT,
        timeout: float = 0.05,
        response_wait: float = 0.45,
        quiet_wait: float = 0.06,
    ) -> None:
        self.port = port
        self.baud = baud
        self.parity = parity.upper()
        self.bytesize = bytesize
        self.stopbits = stopbits
        self.address = address
        self.register = register
        self.count = count
        self.timeout = timeout
        self.response_wait = response_wait
        self.quiet_wait = quiet_wait
        self._serial: serial.Serial | None = None

    @property
    def is_open(self) -> bool:
        return bool(self._serial and self._serial.is_open)

    def open(self) -> None:
        if self.is_open:
            return
        self._serial = serial.Serial(
            port=self.port,
            baudrate=self.baud,
            bytesize=self.bytesize,
            parity=self.parity,
            stopbits=self.stopbits,
            timeout=self.timeout,
            write_timeout=1.0,
            rtscts=False,
            dsrdtr=False,
        )
        self._serial.setDTR(False)
        self._serial.setRTS(False)

    def close(self) -> None:
        if self._serial is not None:
            self._serial.close()
        self._serial = None

    def __enter__(self) -> "WS302SerialReader":
        self.open()
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def read(self) -> WS302Reading:
        self.open()
        if self._serial is None:
            raise RuntimeError("serial port is not open")

        request = build_read_holding_request(
            address=self.address,
            register=self.register,
            count=self.count,
        )
        # Clear stale bytes and flush the request before waiting for the response.
        self._serial.reset_input_buffer()
        self._serial.write(request)
        self._serial.flush()
        response = read_until_quiet(
            self._serial,
            first_wait=self.response_wait,
            quiet_wait=self.quiet_wait,
        )
        if not response:
            raise ModbusError("no response")
        return decode_reading(request, response)

