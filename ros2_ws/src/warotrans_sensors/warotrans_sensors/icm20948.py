"""Minimal ICM-20948 (GY-ICM20948V2) accel/gyro reader over Linux /dev/i2c-* (no extra Python packages).

Only what the robot needs: gyro (±500 dps, DLPF ~51 Hz) and accel (±4 g, DLPF ~50 Hz), ~102 Hz output data rate.
The magnetometer (AK09916) is not used: next to the motors it would only bias the heading.
Register map: TDK ICM-20948 datasheet DS-000189 rev 1.3 (user banks 0 and 2, selected through REG_BANK_SEL 0x7F).
"""

from __future__ import annotations

import ctypes
import fcntl
import os
import struct
import time

I2C_SLAVE = 0x0703
I2C_RDWR = 0x0707
I2C_M_RD = 0x0001


class _I2cMsg(ctypes.Structure):
    _fields_ = [("addr", ctypes.c_uint16), ("flags", ctypes.c_uint16), ("len", ctypes.c_uint16),
                ("buf", ctypes.POINTER(ctypes.c_uint8))]


class _I2cRdwr(ctypes.Structure):
    _fields_ = [("msgs", ctypes.POINTER(_I2cMsg)), ("nmsgs", ctypes.c_uint32)]

REG_BANK_SEL = 0x7F
# bank 0
WHO_AM_I = 0x00
USER_CTRL = 0x03
PWR_MGMT_1 = 0x06
PWR_MGMT_2 = 0x07
ACCEL_XOUT_H = 0x2D  # accel x,y,z then gyro x,y,z then temp, all big-endian int16
# bank 2
GYRO_SMPLRT_DIV = 0x00
GYRO_CONFIG_1 = 0x01
ACCEL_SMPLRT_DIV_1 = 0x10
ACCEL_SMPLRT_DIV_2 = 0x11
ACCEL_CONFIG = 0x14

WHO_AM_I_EXPECTED = 0xEA
GYRO_LSB_PER_DPS = 65.5      # FS_SEL ±500 dps
ACCEL_LSB_PER_G = 8192.0     # ACCEL_FS_SEL ±4 g
TEMP_SENSITIVITY = 333.87    # LSB/°C, room temperature offset 21 °C
STANDARD_GRAVITY = 9.80665


class Icm20948:
    """Raw access to one ICM-20948. All methods raise OSError on I2C errors."""

    def __init__(self, bus: int = 1, address: int = 0x68) -> None:
        self.device = f"/dev/i2c-{bus}"
        self.address = address
        self._fd = os.open(self.device, os.O_RDWR)
        self._bank = -1
        self.max_retries = 30
        self.retries = 0

    def close(self) -> None:
        if self._fd is not None:
            os.close(self._fd)
            self._fd = None

    # --- registers -------------------------------------------------------------------------------------------
    # Every access is ONE combined I2C transaction (I2C_RDWR: register write + repeated-start read). On this board
    # a separate write + STOP + read is not answered reliably (2026-12-08: 0/100 that way, 100 % combined).
    def _transfer(self, out: bytes, read_len: int = 0) -> bytes:
        """One combined transaction, retried on a NACK: the chip ignores its address for ~0.1-0.2 s after a reset or
        wake-up (2026-12-08: 22 NACKs, then 378 answers in a row). A NACK means nothing was written or read, so a
        retry is safe. `retries` counts them (bus health); OSError only after `max_retries` failures."""
        for attempt in range(self.max_retries + 1):
            try:
                return self._transfer_once(out, read_len)
            except OSError:
                if attempt == self.max_retries:
                    raise
                self.retries += 1
                time.sleep(0.003)
        raise AssertionError("unreachable")

    def _transfer_once(self, out: bytes, read_len: int = 0) -> bytes:
        wbuf = (ctypes.c_uint8 * len(out))(*out)
        msgs = [_I2cMsg(self.address, 0, len(out), wbuf)]
        rbuf = None
        if read_len:
            rbuf = (ctypes.c_uint8 * read_len)()
            msgs.append(_I2cMsg(self.address, I2C_M_RD, read_len, rbuf))
        arr = (_I2cMsg * len(msgs))(*msgs)
        fcntl.ioctl(self._fd, I2C_RDWR, _I2cRdwr(arr, len(msgs)))
        return bytes(rbuf) if rbuf is not None else b""

    def _select_bank(self, bank: int) -> None:
        if bank != self._bank:
            self._transfer(bytes([REG_BANK_SEL, (bank & 0x3) << 4]))
            self._bank = bank

    def write(self, bank: int, register: int, value: int) -> None:
        self._select_bank(bank)
        self._transfer(bytes([register & 0xFF, value & 0xFF]))

    def read(self, bank: int, register: int, length: int) -> bytes:
        self._select_bank(bank)
        return self._transfer(bytes([register & 0xFF]), length)

    # --- setup -----------------------------------------------------------------------------------------------
    def who_am_i(self) -> int:
        return self.read(0, WHO_AM_I, 1)[0]

    def configure(self) -> None:
        """Reset, wake with the best clock, enable accel+gyro, set ranges / filters / ~102 Hz rate."""
        who = self.who_am_i()
        if who != WHO_AM_I_EXPECTED:
            raise RuntimeError(f"WHO_AM_I 0x{who:02X}, want 0x{WHO_AM_I_EXPECTED:02X} (ICM-20948 at 0x{self.address:02X}?)")
        self.write(0, PWR_MGMT_1, 0x80)  # device reset
        time.sleep(0.5)
        self._bank = -1                  # reset puts REG_BANK_SEL back to 0
        self.write(0, PWR_MGMT_1, 0x01)  # wake, auto-select PLL clock
        time.sleep(0.05)
        self.write(0, PWR_MGMT_2, 0x00)  # accel + gyro on
        self.write(0, USER_CTRL, 0x00)   # no DMP / FIFO / I2C master
        # gyro: DLPFCFG 3 (~51 Hz), FS ±500 dps, FCHOICE 1; ODR = 1125 / (1 + 10) = 102 Hz
        self.write(2, GYRO_SMPLRT_DIV, 10)
        self.write(2, GYRO_CONFIG_1, (3 << 3) | (1 << 1) | 1)
        # accel: DLPFCFG 3 (~50 Hz), FS ±4 g, FCHOICE 1; ODR = 1125 / (1 + 10)
        self.write(2, ACCEL_SMPLRT_DIV_1, 0)
        self.write(2, ACCEL_SMPLRT_DIV_2, 10)
        self.write(2, ACCEL_CONFIG, (3 << 3) | (1 << 1) | 1)
        self._select_bank(0)
        time.sleep(0.05)

    def asleep(self) -> bool:
        """True when the chip lost its configuration (brown-out reset puts it to sleep, bit 6 of PWR_MGMT_1)."""
        return bool(self.read(0, PWR_MGMT_1, 1)[0] & 0x40)

    # --- data ------------------------------------------------------------------------------------------------
    def sample(self) -> tuple[tuple[float, float, float], tuple[float, float, float], float]:
        """(accel m/s², gyro rad/s, temperature °C) in the chip's own axes (silkscreen X, Y; Z out of the board)."""
        raw = self.read(0, ACCEL_XOUT_H, 14)
        ax, ay, az, gx, gy, gz, t = struct.unpack(">hhhhhhh", raw)
        a = STANDARD_GRAVITY / ACCEL_LSB_PER_G
        g = (3.141592653589793 / 180.0) / GYRO_LSB_PER_DPS
        return (ax * a, ay * a, az * a), (gx * g, gy * g, gz * g), t / TEMP_SENSITIVITY + 21.0
