"""Voice module drivers for NOTIFY (voice_announcement.py).

A driver only *triggers* a clip that is already stored on the module. Neither driver can tell when the sound has
ended: a successful write is transport evidence, not acoustic proof (the caller estimates completion from the
measured clip length in the manifest).

- WonderEchoI2cDriver: Hiwonder WonderEcho (CI1302) on the Pi I2C bus. Vendor protocol: write the clip's bytes to
  register 0x6E of address 0x34 (factory example: [0xFF, 0x02] plays its own "Kitchen Waste" broadcast). Uses the
  kernel i2c-dev interface directly (no smbus2 dependency). A NACK (module not wired / powered) is an OSError.
- SerialVoiceDriver: the module's USB-C serial port (CH340). Only usable with a firmware that takes its play
  commands on the UART behind that port: the factory firmware logs there (UART0, 921600) and listens on UART1.
  The frame bytes and baud rate come from the manifest; nothing is assumed about the vendor protocol here.
  The same driver serves the Ai-Thinker VC-02 kit (RBT-001), whose UART takes the frames its firmware defines.
- MockVoiceDriver: tests and robots without a module; records what it was asked to play.
"""

from __future__ import annotations

import os
import threading
from typing import Callable, Optional, Sequence

PROVIDER_WONDER_ECHO = "WONDER_ECHO"
PROVIDER_WONDER_ECHO_SERIAL = "WONDER_ECHO_SERIAL"
PROVIDER_VC02 = "VC02"
PROVIDER_MOCK = "MOCK"

_I2C_SLAVE = 0x0703  # linux/i2c-dev.h


class VoiceDriver:
    provider: str = ""

    def trigger(self, frame: Sequence[int]) -> None:
        """Start the clip. Raises on a failed write. Must not be called concurrently (the player serializes)."""
        raise NotImplementedError


class WonderEchoI2cDriver(VoiceDriver):
    provider = PROVIDER_WONDER_ECHO

    def __init__(
        self,
        *,
        bus: int = 1,
        address: int = 0x34,
        register: int = 0x6E,
        opener: Callable[[str, int], int] = os.open,
    ) -> None:
        if not 0x03 <= int(address) <= 0x77:
            raise ValueError(f"I2C address 0x{int(address):02x} out of range")
        if not 0 <= int(register) <= 0xFF:
            raise ValueError("I2C register must be one byte")
        self.bus = int(bus)
        self.address = int(address)
        self.register = int(register)
        self._open = opener
        self._lock = threading.Lock()

    @property
    def device(self) -> str:
        return f"/dev/i2c-{self.bus}"

    def trigger(self, frame: Sequence[int]) -> None:
        data = bytes([self.register, *(_byte(b) for b in frame)])
        import fcntl  # Linux only; imported here so the module loads on any OS for tests

        with self._lock:
            fd = self._open(self.device, os.O_RDWR)
            try:
                fcntl.ioctl(fd, _I2C_SLAVE, self.address)
                written = os.write(fd, data)
                if written != len(data):
                    raise OSError(f"short I2C write ({written}/{len(data)} bytes)")
            finally:
                os.close(fd)


class SerialVoiceDriver(VoiceDriver):
    """Writes the clip's frame to a serial port. The port is opened per write (the module may be replugged)."""

    provider = PROVIDER_WONDER_ECHO_SERIAL

    def __init__(
        self,
        *,
        port: str,
        baud: int,
        write_timeout_sec: float = 1.0,
        opener: Optional[Callable[..., object]] = None,
        provider: str = PROVIDER_WONDER_ECHO_SERIAL,
    ) -> None:
        if not port:
            raise ValueError("serial port is required")
        if int(baud) <= 0:
            raise ValueError("serial baud must be positive")
        self.provider = provider
        self.port = port
        self.baud = int(baud)
        self._write_timeout = float(write_timeout_sec)
        self._open = opener
        self._lock = threading.Lock()

    def trigger(self, frame: Sequence[int]) -> None:
        data = bytes(_byte(b) for b in frame)
        opener = self._open
        if opener is None:
            import serial  # pyserial; imported here so tests and robots without it still load the module

            opener = serial.Serial
        with self._lock:
            # No DTR/RTS toggling on open: on many USB-serial boards those lines reset the chip or enter download mode.
            port = opener(port=None, baudrate=self.baud, timeout=0.2, write_timeout=self._write_timeout)
            try:
                if hasattr(port, "dtr"):
                    port.dtr = False
                    port.rts = False
                port.port = self.port
                port.open()
                written = port.write(data)
                port.flush()
                if written is not None and written != len(data):
                    raise OSError(f"short serial write ({written}/{len(data)} bytes)")
            finally:
                port.close()


class MockVoiceDriver(VoiceDriver):
    provider = PROVIDER_MOCK

    def __init__(self, *, fail_with: Optional[Exception] = None, block: Optional[threading.Event] = None) -> None:
        self.played: list[tuple[int, ...]] = []
        self.fail_with = fail_with
        self.block = block

    def trigger(self, frame: Sequence[int]) -> None:
        if self.block is not None:
            self.block.wait()
        if self.fail_with is not None:
            raise self.fail_with
        self.played.append(tuple(_byte(b) for b in frame))


def _byte(value: int) -> int:
    v = int(value)
    if not 0 <= v <= 0xFF:
        raise ValueError(f"frame byte {v} out of range")
    return v
