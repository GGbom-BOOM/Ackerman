"""Small, reconnecting TJC serial command writer."""

from __future__ import annotations

from typing import Callable, Iterable, Optional

import serial


TERMINATOR = b"\xff\xff\xff"


class TjcSerialLink:
    def __init__(
        self,
        port: str,
        baudrate: int = 9600,
        timeout: float = 0.2,
        logger: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.logger = logger
        self._serial: Optional[serial.Serial] = None

    @property
    def is_open(self) -> bool:
        return self._serial is not None and self._serial.is_open

    def open(self) -> None:
        self.close()
        self._serial = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=self.timeout,
            write_timeout=self.timeout,
        )

    def close(self) -> None:
        if self._serial is not None:
            try:
                self._serial.close()
            finally:
                self._serial = None

    def send(self, command: str) -> None:
        if not self.is_open:
            raise serial.SerialException("serial port is not open")
        if "\xff" in command:
            raise ValueError("TJC commands cannot contain 0xFF")
        payload = command.encode("ascii") + TERMINATOR
        assert self._serial is not None
        self._serial.write(payload)
        self._serial.flush()

    def send_all(self, commands: Iterable[str]) -> None:
        for command in commands:
            self.send(command)

