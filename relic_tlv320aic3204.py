# SPDX-FileCopyrightText: 2017 Scott Shawcroft, written for Adafruit Industries
# SPDX-FileCopyrightText: Copyright (c) 2026 Cooper Dalrymple
#
# SPDX-License-Identifier: MIT
"""
`relic_tlv320aic3204`
================================================================================

CircuitPython driver library for the TLV320AIC3204 audio codec

* Author(s): Cooper Dalrymple

Implementation Notes
--------------------

**Software and Dependencies:**

* Adafruit CircuitPython firmware for the supported boards:
  https://circuitpython.org/downloads
* Adafruit's Bus Device library: https://github.com/adafruit/Adafruit_CircuitPython_BusDevice
* Adafruit's Register library: https://github.com/adafruit/Adafruit_CircuitPython_Register

**I2C Speed:**

The codec supports the standard mode (100 kHz) and the fast mode (400 kHz) of I2C, and 400 kHz is
its limit. ``board.I2C()`` and ``busio.I2C`` run at 100 kHz unless told otherwise. Create the bus
with ``busio.I2C(scl, sda, frequency=400_000)`` where the other devices on it allow, as the time
of most changes to the codec is spent on the bus. It matters most for filters that change over
time: changing a biquad takes about half as long at 400 kHz.
"""

import math
import time

import digitalio
import microcontroller
import pwmio
from adafruit_bus_device.i2c_device import I2CDevice
from adafruit_register.i2c_bit import RWBit
from adafruit_register.i2c_bits import RWBits
from busio import I2C
from micropython import const

try:
    from typing import Optional, Type

    from circuitpython_typing.device_drivers import I2CDeviceDriver
except ImportError:
    pass

__version__ = "0.0.0+auto.0"
__repo__ = "https://github.com/relic-se/CircuitPython_TLV320AIC3204.git"

# I2C address
_DEFAULT_I2C_ADDR = const(0x18)

_REG_PAGE = const(0x00)

# Page 0 Registers
_REG_SOFTWARE_RESET = const(0x01)
_REG_CLOCK_1 = const(0x04)
_REG_CLOCK_2 = const(0x05)
_REG_CLOCK_3 = const(0x06)
_REG_CLOCK_4 = const(0x07)
_REG_CLOCK_5 = const(0x08)
_REG_NDAC = const(0x0B)
_REG_MDAC = const(0x0C)
_REG_DAC_OSR_MSB = const(0x0D)
_REG_DAC_OSR_LSB = const(0x0E)
_REG_NADC = const(0x12)
_REG_MADC = const(0x13)
_REG_ADC_OSR = const(0x14)
_REG_AUDIO_INTERFACE_1 = const(0x1B)
_REG_AUDIO_INTERFACE_3 = const(0x1D)
_REG_DAC_PROCESSING_BLOCK = const(0x3C)
_REG_ADC_PROCESSING_BLOCK = const(0x3D)
_REG_DAC_CHANNEL_1 = const(0x3F)
_REG_DAC_CHANNEL_2 = const(0x40)
_REG_LEFT_DAC_VOLUME = const(0x41)
_REG_RIGHT_DAC_VOLUME = const(0x42)
_REG_ADC_CHANNEL_1 = const(0x51)
_REG_ADC_CHANNEL_2 = const(0x52)
_REG_LEFT_ADC_VOLUME = const(0x53)
_REG_RIGHT_ADC_VOLUME = const(0x54)

# Page 1 Registers
_REG_POWER_CONFIG = const(0x01)
_REG_LDO_CONTROL = const(0x02)
_REG_OUTPUT_DRIVER_POWER = const(0x09)
_REG_COMMON_MODE = const(0x0A)
_REG_HPL_ROUTING = const(0x0C)
_REG_HPR_ROUTING = const(0x0D)
_REG_LOL_ROUTING = const(0x0E)
_REG_LOR_ROUTING = const(0x0F)
_REG_HPL_GAIN = const(0x10)
_REG_HPR_GAIN = const(0x11)
_REG_LOL_GAIN = const(0x12)
_REG_LOR_GAIN = const(0x13)
_REG_IN1L_TO_HPL_VOLUME = const(0x16)
_REG_IN1R_TO_HPR_VOLUME = const(0x17)
_REG_MIXER_LEFT_VOLUME = const(0x18)
_REG_MIXER_RIGHT_VOLUME = const(0x19)
_REG_MICBIAS = const(0x33)
_REG_LEFT_MICPGA_POS = const(0x34)
_REG_LEFT_MICPGA_NEG = const(0x36)
_REG_RIGHT_MICPGA_POS = const(0x37)
_REG_RIGHT_MICPGA_NEG = const(0x39)
_REG_FLOATING_INPUT = const(0x3A)
_REG_LEFT_MICPGA_GAIN = const(0x3B)
_REG_RIGHT_MICPGA_GAIN = const(0x3C)
_REG_INPUT_POWERUP = const(0x47)
_REG_REF_POWERUP = const(0x7B)

# Page 8 (ADC) and Page 44 (DAC) Registers
_REG_ADAPTIVE_FILTERING = const(0x01)

# Coefficient memory. Each 24-bit coefficient Cn is stored MSB first in registers 8 + 4 * (n % 30)
# onward of page (first page) + n // 30. See the TLV320AIC3204 Application Reference Guide
# (SLAA557).
_BATCH_SIZE = const(120)  # The most registers sent in one write: 8 to 127, a page of coefficients
_ADC_COEFFICIENT_PAGES = (8, 26)  # Buffer A, Buffer B
_DAC_COEFFICIENT_PAGES = (44, 62)  # Buffer A, Buffer B
_ADC_BIQUAD_COEFFICIENT = (7, 39)  # N0 of biquad A of the left and right channels (Table 2-9)
_DAC_BIQUAD_COEFFICIENT = (1, 33)  # N0 of biquad A of the left and right channels (Table 2-18)

# The number of biquads of each processing block from 1 (Tables 2-7 and 2-16)
_ADC_PRB_BIQUADS = (0, 5, 0, 0, 5, 0, 0, 3, 0, 0, 3, 0, 0, 5, 0, 0, 5, 0)
_DAC_PRB_BIQUADS = (3, 6, 6, 3, 6, 6, 0, 4, 4, 6, 6, 0, 4, 4, 6, 6, 0, 4, 4, 0, 4, 4, 2, 5, 5)

_PLL_CLKIN_MCLK = const(0b00)
_PLL_CLKIN_BCLK = const(0b01)
_PLL_CLKIN_GPIO = const(0b10)
_PLL_CLKIN_DIN = const(0b11)

_CODEC_CLKIN_MCLK = const(0b00)
_CODEC_CLKIN_BCLK = const(0b01)
_CODEC_CLKIN_GPIO = const(0b10)
_CODEC_CLKIN_PLL = const(0b11)

_ADC_OSR_256 = const(0b00000000)
_ADC_OSR_32 = const(0b00100000)
_ADC_OSR_64 = const(0b01000000)
_ADC_OSR_128 = const(0b10000000)

# The resource class of each processing block from 1, which MDAC * DOSR / 32 (MADC * AOSR / 32)
# must be at or above (Tables 2-7 and 2-16)
_DAC_PRB_RESOURCE_CLASS = (
    8,
    12,
    10,
    4,
    6,
    6,
    6,
    8,
    8,
    10,
    8,
    3,
    4,
    4,
    6,
    4,
    3,
    6,
    4,
    2,
    3,
    2,
    8,
    12,
    12,
)
_ADC_PRB_RESOURCE_CLASS = (6, 8, 8, 3, 4, 4, 3, 4, 4, 2, 2, 2, 3, 4, 4, 2, 2, 2)

# The ADC oversampling ratios of the decimation filter of each processing block from 1: filter A
# for PRB_R1 to PRB_R6, B for PRB_R7 to PRB_R12 and C for PRB_R13 to PRB_R18 (Table 2-7)
_ADC_PRB_OSR = ((128, 64),) * 6 + ((64,),) * 6 + ((32,),) * 6

_REF_POWERUP_SLOW = const(0b000)
_REF_POWERUP_40MS = const(0b001)
_REF_POWERUP_80MS = const(0b010)
_REF_POWERUP_120MS = const(0b011)
_REF_FORCE_POWERUP_SLOW = const(0b100)
_REF_FORCE_POWERUP_40MS = const(0b101)
_REF_FORCE_POWERUP_80MS = const(0b110)
_REF_FORCE_POWERUP_120MS = const(0b111)

_INPUT_POWERUP_3_1MS = const(0b110001)
_INPUT_POWERUP_6_4MS = const(0b110010)
_INPUT_POWERUP_1_6MS = const(0b110011)

_UINT7_VOLUME_TABLE = (
    0,  #       0  Begin linear segment: round((-1.99 * dB) - 0.2)
    -0.5,  #    1
    -1,  #      2
    -1.5,  #    3
    -2,  #      4
    -2.5,  #    5
    -3,  #      6
    -3.5,  #    7
    -4,  #      8
    -4.5,  #    9
    -5,  #     10
    -5.5,  #   11
    -6,  #     12
    -6.5,  #   13
    -7,  #     14
    -7.5,  #   15
    -8,  #     16
    -8.5,  #   17
    -9,  #     18
    -9.5,  #   19
    -10,  #    20
    -10.5,  #  21
    -11,  #    22
    -11.5,  #  23
    -12,  #    24
    -12.5,  #  25
    -13,  #    26
    -13.5,  #  27
    -14,  #    28
    -14.5,  #  29
    -15,  #    30
    -15.5,  #  31
    -16,  #    32
    -16.5,  #  33
    -17,  #    34
    -17.5,  #  35
    -18.1,  #  36
    -18.6,  #  37
    -19.1,  #  38
    -19.6,  #  39
    -20.1,  #  40
    -20.6,  #  41
    -21.1,  #  42
    -21.6,  #  43
    -22.1,  #  44
    -22.6,  #  45
    -23.1,  #  46
    -23.6,  #  47
    -24.1,  #  48
    -24.6,  #  49
    -25.1,  #  50
    -25.6,  #  51
    -26.1,  #  52
    -26.6,  #  53
    -27.1,  #  54
    -27.6,  #  55
    -28.1,  #  56
    -28.6,  #  57
    -29.1,  #  58
    -29.6,  #  59
    -30.1,  #  60
    -30.6,  #  61
    -31.1,  #  62
    -31.6,  #  63
    -32.1,  #  64
    -32.6,  #  65
    -33.1,  #  66
    -33.6,  #  67
    -34.1,  #  68
    -34.6,  #  69
    -35.2,  #  70
    -35.7,  #  71
    -36.2,  #  72
    -36.7,  #  73
    -37.2,  #  74
    -37.7,  #  75
    -38.2,  #  76
    -38.7,  #  77
    -39.2,  #  78
    -39.7,  #  79
    -40.2,  #  80
    -40.7,  #  81
    -41.2,  #  82
    -41.7,  #  83
    -42.1,  #  84
    -42.7,  #  85
    -43.2,  #  86
    -43.8,  #  87
    -44.3,  #  88
    -44.8,  #  89
    -45.2,  #  90
    -45.8,  #  91
    -46.2,  #  92
    -46.7,  #  93
    -47.4,  #  94
    -47.9,  #  95
    -48.2,  #  96
    -48.7,  #  97
    -49.3,  #  98
    -50,  #    99
    -50.3,  # 100
    -51,  #   101
    -51.4,  # 102
    -51.8,  # 103
    -52.2,  # 104
    -52.7,  # 105  End linear segment: round((-1.99 * dB) - 0.2)
    -53.7,  # 106  Begin curved segment
    -54.2,  # 107
    -55.3,  # 108
    -56.7,  # 109
    -58.3,  # 110
    -60.2,  # 111
    -62.7,  # 112
    -64.3,  # 113
    -66.2,  # 114
    -68.7,  # 115
    -72.3,  # 116  End curved segment, followed by mute
)

_UINT6_VOLUME_TABLE = (
    0.0,
    -0.4,
    -0.9,
    -1.3,
    -1.8,
    -2.3,
    -2.9,
    -3.3,
    -3.9,
    -4.3,
    -4.8,
    -5.2,
    -5.8,
    -6.3,
    -6.6,
    -7.2,
    -7.8,
    -8.2,
    -8.5,
    -9.3,
    -9.7,
    -10.1,
    -10.6,
    -11.0,
    -11.5,
    -12.0,
    -12.6,
    -13.2,
    -13.8,
    -14.5,
    -15.3,
    -16.1,
    -17.0,
    -18.1,
    -19.2,
    -20.6,
    -22.1,
    -24.1,
    -26.6,
    -30.1,
)

AUDIO_INTERFACE_I2S = const(0b00)
"""I2S format. Use with :attr:`TLV320AIC3204.audio_interface`."""

AUDIO_INTERFACE_DSP = const(0b01)
"""DSP format. Use with :attr:`TLV320AIC3204.audio_interface`."""

AUDIO_INTERFACE_RJF = const(0b10)
"""Right justified format. Use with :attr:`TLV320AIC3204.audio_interface`."""

AUDIO_INTERFACE_LJF = const(0b11)
"""Left justified format. Use with :attr:`TLV320AIC3204.audio_interface`."""

DAC_PATH_DISABLED = const(0b00)
"""DAC data path off."""

DAC_PATH_NORMAL = const(0b01)
"""Normal DAC data path (L->L or R->R)."""

DAC_PATH_SWAPPED = const(0b10)
"""Swapped DAC data path (R->L or L->R)."""

DAC_PATH_MIXED = const(0b11)
"""Mixed DAC data path (L+R)."""

MICBIAS_MODE_1V25 = const(0b00)
"""MICBIAS output voltage of 1.25V (when common mode is 0.9V). Use with
:attr:`TLV320AIC3204.micbias_mode`.
"""

MICBIAS_MODE_1V7 = const(0b01)
"""MICBIAS output voltage of 1.7V (when common mode is 0.9V). Use with
:attr:`TLV320AIC3204.micbias_mode`.
"""

MICBIAS_MODE_2V5 = const(0b10)
"""MICBIAS output voltage of 2.5V (when common mode is 0.9V). Use with
:attr:`TLV320AIC3204.micbias_mode`.
"""

MICBIAS_MODE_SOURCE = const(0b11)
"""MICBIAS output voltage is sourced from power supply as dictated by
:attr:`TLV320AIC3204.micbias_source`. Use with :attr:`TLV320AIC3204.micbias_mode`.
"""

SOURCE_AVDD = const(0)
"""Voltage is generated from AVDD. Use with :attr:`TLV320AIC3204.micbias_source`."""

SOURCE_LDOIN = const(1)
"""Voltage is generated from LDOIN. Use with :attr:`TLV320AIC3204.micbias_source`."""

INPUT_1 = const(0)
"""Use for routing either IN1L or IN1R to the MICPGA input with
:attr:`TLV320AIC3204.connect_input`.
"""

INPUT_2 = const(1)
"""Use for routing either IN2L or IN2R to the MICPGA input with
:attr:`TLV320AIC3204.connect_input`.
"""

INPUT_3 = const(2)
"""Use for routing either IN3L or IN3R to the MICPGA input with
:attr:`TLV320AIC3204.connect_input`.
"""

_DISCONNECTED = const(0b00)

IMPEDANCE_10K = const(0b01)
"""Connect an input using 10k resistance. Use with :attr:`TLV320AIC3204.connect_input`."""

IMPEDANCE_20K = const(0b10)
"""Connect an input using 20k resistance. Use with :attr:`TLV320AIC3204.connect_input`."""

IMPEDANCE_40K = const(0b11)
"""Connect an input using 40k resistance. Use with :attr:`TLV320AIC3204.connect_input`."""

_SAMPLE_RATES = (8000, 16000, 32000, 48000, 11025, 22050, 44100)

# PLL configurations when BCLK (32 * sample rate) is the PLL input. Each row keeps PLL_CLK within
# 80-103 MHz, DOSR * sample rate within 2.8-6.2 MHz and MDAC * DOSR / 32 (MADC * AOSR / 32) at or
# above 12, the highest resource class of the processing blocks with interpolation or decimation
# filter A, such as PRB_P3 with 6 biquads. Rates of `None` are not possible because BCLK would be
# below the minimum PLL input frequency of 512 kHz.
_PLL_CONFIG_BCLK = (
    # (PLLP, PLLR, PLLJ, PLLD, NDAC, MDAC, DOSR, NADC, MADC, AOSR)
    None,  # 8000
    (1, 4, 48, 0, 6, 4, 256, 8, 6, _ADC_OSR_128),  # 16000
    (1, 2, 48, 0, 6, 4, 128, 6, 4, _ADC_OSR_128),  # 32000
    (1, 1, 60, 0, 5, 3, 128, 5, 3, _ADC_OSR_128),  # 48000
    None,  # 11025
    (1, 2, 60, 0, 5, 3, 256, 5, 6, _ADC_OSR_128),  # 22050
    (1, 1, 60, 0, 5, 3, 128, 5, 3, _ADC_OSR_128),  # 44100
)

_PLL_CONFIG_MCLK = (
    # (PLLP, PLLR, PLLJ, PLLD, NDAC, MDAC, DOSR, NADC, MADC, AOSR)
    (1, 1, 8, 1920, 8, 2, 768, 8, 12, _ADC_OSR_128),  # 8000
    (1, 1, 8, 1920, 6, 4, 256, 8, 6, _ADC_OSR_128),  # 16000
    (1, 1, 8, 1920, 6, 4, 128, 6, 4, _ADC_OSR_128),  # 32000
    (1, 1, 7, 6800, 5, 3, 128, 5, 3, _ADC_OSR_128),  # 48000
    (1, 1, 7, 560, 5, 6, 256, 5, 12, _ADC_OSR_128),  # 11025
    (1, 1, 7, 560, 5, 3, 256, 5, 6, _ADC_OSR_128),  # 22050
    (1, 1, 7, 560, 5, 3, 128, 5, 3, _ADC_OSR_128),  # 44100
)


class _PagedRWBit(RWBit):
    def __init__(  # noqa: PLR0913
        self,
        page: int,
        register_address: int,
        bit: int,
        register_width: int = 1,
        lsb_first: bool = True,
    ):
        super().__init__(register_address, bit, register_width, lsb_first)
        self._page = page

    def __get__(
        self, obj: Optional[I2CDeviceDriver], objtype: Optional[Type[I2CDeviceDriver]] = None
    ) -> bool:
        obj._page = self._page
        return super().__get__(obj, objtype)

    def __set__(self, obj: I2CDeviceDriver, value: bool):
        obj._page = self._page
        super().__set__(obj, bool(value))


class _PagedRWBits(RWBits):
    def __init__(  # noqa: PLR0913, PLR0917
        self,
        page: int,
        num_bits: int,
        register_address: int,
        lowest_bit: int,
        register_width: int = 1,
        lsb_first: bool = True,
        signed: bool = False,
    ):
        super().__init__(num_bits, register_address, lowest_bit, register_width, lsb_first, signed)
        self._page = page
        self._value_mask = (1 << num_bits) - 1
        # A field that fills its register is written without reading the register first
        self._register = register_address if num_bits == 8 and register_width == 1 else None

    def __get__(
        self, obj: Optional[I2CDeviceDriver], objtype: Optional[Type[I2CDeviceDriver]] = None
    ) -> int:
        obj._page = self._page
        return super().__get__(obj, objtype)

    def __set__(self, obj: I2CDeviceDriver, value: int):
        obj._page = self._page
        # RWBits does not limit the value to the bits of the field. A negative value has all of its
        # upper bits set and would set the other bits of the register with it, so it is written as
        # its two's complement within the field.
        value = int(value) & self._value_mask
        if self._register is None:
            super().__set__(obj, value)
        else:
            with obj.i2c_device as i2c:
                i2c.write(bytes((self._register, value)))


class _PageRegister:
    """Selects the register page, only writing to the device when the page changes. The selected
    page is stored on the driver object as ``_page_cache`` and is `None` when unknown.
    """

    def __init__(self):
        # Used again for each write, as the page is selected often while a filter changes
        self._buffer = bytearray((_REG_PAGE, 0))

    def __get__(
        self, obj: Optional[I2CDeviceDriver], objtype: Optional[Type[I2CDeviceDriver]] = None
    ) -> Optional[int]:
        return obj._page_cache

    def __set__(self, obj: I2CDeviceDriver, value: int):
        if value != obj._page_cache:
            self._buffer[1] = value
            with obj.i2c_device as i2c:
                i2c.write(self._buffer)
            obj._page_cache = value


class _BatchDevice:
    """Stands in for the I2C device during a batch of register writes. The codec moves on to the
    next register after each byte of a write, so writes to registers that follow one another are
    collected here and sent as a single write. This keeps track of the registers that are waiting:

    - A write to the register after the last one, or to one that is already waiting, joins them.
    - Any other write, and selecting another page, sends what is waiting first.
    - Reading a register that is waiting gives the value that will be written, so a field can be
      changed in a register without sending it in between. Other reads go to the codec.
    """

    def __init__(self):
        self.device = None
        self._buffer = bytearray(_BATCH_SIZE + 1)  # The first register, then the values
        self._length = 0

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def flush(self) -> None:
        """Send the writes that are waiting."""
        length = self._length
        if length:
            self._length = 0
            with self.device as i2c:
                i2c.write(self._buffer, end=length + 1)

    def write(self, buffer, *, start: int = 0, end: int = None) -> None:
        if end is None:
            end = len(buffer)
        register = buffer[start]
        count = end - start - 1
        if register == _REG_PAGE or count > _BATCH_SIZE:
            # The registers that are waiting are of the page that was selected for them
            self.flush()
            with self.device as i2c:
                i2c.write(buffer, start=start, end=end)
            return

        offset = register - self._buffer[0]
        if not (self._length and 0 <= offset <= self._length and offset + count <= _BATCH_SIZE):
            self.flush()
            self._buffer[0] = register
            offset = 0
        self._buffer[1 + offset : 1 + offset + count] = buffer[start + 1 : end]
        self._length = max(self._length, offset + count)

    def write_then_readinto(  # noqa: PLR0913
        self,
        out_buffer,
        in_buffer,
        *,
        out_start: int = 0,
        out_end: int = None,
        in_start: int = 0,
        in_end: int = None,
    ) -> None:
        if out_end is None:
            out_end = len(out_buffer)
        if in_end is None:
            in_end = len(in_buffer)
        if self._length:
            offset = out_buffer[out_start] - self._buffer[0]
            count = in_end - in_start
            if out_end - out_start != 1:
                self.flush()
            elif 0 <= offset and offset + count <= self._length:
                in_buffer[in_start:in_end] = self._buffer[1 + offset : 1 + offset + count]
                return
            elif offset < self._length and offset + count > 0:
                self.flush()  # Some of the registers are waiting and some are not
        with self.device as i2c:
            i2c.write_then_readinto(
                out_buffer,
                in_buffer,
                out_start=out_start,
                out_end=out_end,
                in_start=in_start,
                in_end=in_end,
            )

    def readinto(self, buffer, *, start: int = 0, end: int = None) -> None:
        self.flush()
        with self.device as i2c:
            i2c.readinto(buffer, start=start, end=len(buffer) if end is None else end)


class _Batch:
    """Collects the register writes made within ``with codec._batch:`` into as few I2C writes as
    their order allows. See `_BatchDevice`. The writes are sent when the batch ends at the latest,
    so a batch must not hold a delay that waits for one of them to take effect. Batches can be
    nested, and the outermost one sends the writes.
    """

    def __init__(self, codec):
        self._codec = codec
        self._device = _BatchDevice()
        self._depth = 0

    def __enter__(self):
        if not self._depth:
            self._device.device = self._codec.i2c_device
            self._codec.i2c_device = self._device
        self._depth += 1
        return self

    def __exit__(self, *args):
        self._depth -= 1
        if not self._depth:
            self._codec.i2c_device = self._device.device
            self._device.flush()
        return False


class _PagedVolumeRWBits(_PagedRWBits):
    def __init__(self, page: int, register_address: int, table: tuple, mute: bool = False):
        super().__init__(page, 7, register_address, 0)
        self._table = table
        self._mute = mute

    def __get__(
        self, obj: Optional[I2CDeviceDriver], objtype: Optional[Type[I2CDeviceDriver]] = None
    ):
        value = super().__get__(obj, objtype)
        if self._mute and value >= len(self._table):
            return -99.9
        else:
            return self._table[min(max(value, 0), len(self._table) - 1)]

    def __set__(self, obj: I2CDeviceDriver, value: float):
        if self._mute and value < self._table[-1]:
            # The mute setting directly follows the last entry of the table
            index = len(self._table)
        else:
            index = len(self._table) - 1
            for i, db in enumerate(self._table):
                if value >= db:
                    index = i
                    break
        super().__set__(obj, index)


# Kept as constants so that checking a type does not build a tuple each time
_NUMBER = (int, float)
_SEQUENCE = (tuple, list)

_MAX_BIQUADS = const(6)


def _block_value(value) -> float:
    """The present value of a `synthio.BlockInput`: a number or a block such as `synthio.LFO`."""
    if isinstance(value, _NUMBER):
        return float(value)
    return float(value.value)


def _given_coefficients(values, out: list) -> None:
    """Stores the coefficients ``b0, b1, b2, a1, a2`` of a filter that was given as its
    coefficients, which have the denominator first like those of synthio:
    ``(a1, a2, b0, b1, b2)`` or ``(a0, a1, a2, b0, b1, b2)``.
    """
    count = len(values)
    if count != 5 and count != 6:  # noqa: PLR1714, a tuple would be built for each call
        raise ValueError("Need 5 (a1, a2, b0, b1, b2) or 6 (a0, a1, a2, b0, b1, b2) coefficients")
    first = count - 5
    a0 = float(values[0]) if first else 1.0
    out[0] = float(values[first + 2]) / a0
    out[1] = float(values[first + 3]) / a0
    out[2] = float(values[first + 4]) / a0
    out[3] = float(values[first]) / a0
    out[4] = float(values[first + 1]) / a0


def _biquad_coefficients(biquad, sample_rate: int, out: list) -> None:  # noqa: PLR0912, PLR0914, PLR0915
    """Stores the coefficients ``b0, b1, b2, a1, a2`` of a biquad filter in ``out``, normalized
    so that a0 is 1. A `synthio.Biquad` is evaluated with the same formulas as synthio (the Audio
    EQ Cookbook) at the sample rate of the codec.

    This is called for each change of a filter that changes over time, so it is written to not
    use the heap: there are no tuples, and the result goes to a list that is used again.
    """
    if biquad is None:
        out[0] = 1.0
        out[1] = out[2] = out[3] = out[4] = 0.0
        return

    if isinstance(biquad, _SEQUENCE):
        _given_coefficients(biquad, out)
        return

    if hasattr(biquad, "calculate_coefficients"):
        # Newer versions of CircuitPython evaluate the filter for any sample rate, also with the
        # denominator first
        a1, a2, b0, b1, b2 = biquad.calculate_coefficients(sample_rate)
        out[0] = b0
        out[1] = b1
        out[2] = b2
        out[3] = a1
        out[4] = a2
        return

    import synthio  # noqa: PLC0415

    modes = synthio.FilterMode
    mode = biquad.mode
    frequency = _block_value(biquad.frequency)
    q = _block_value(biquad.Q)
    # Only the peaking and shelving filters have a gain. synthio reports an A that was not given
    # as 0, so it is not read for the other modes.
    peaking = mode == modes.PEAKING_EQ
    shelf = mode == modes.LOW_SHELF or mode == modes.HIGH_SHELF  # noqa: PLR1714
    a = _block_value(biquad.A) if peaking or shelf else 1.0
    if not 0 < frequency < sample_rate / 2:
        raise ValueError("Biquad frequency must be between 0 Hz and half of the sample rate")
    if q <= 0:
        raise ValueError("Biquad Q must be greater than 0")
    if a <= 0:
        raise ValueError("Biquad A must be greater than 0 for a peaking or shelving filter")

    w0 = 2 * math.pi * frequency / sample_rate
    sin_w0 = math.sin(w0)
    cos_w0 = math.cos(w0)
    alpha = sin_w0 / (2 * q)

    if peaking:
        b0 = 1 + alpha * a
        b1 = -2 * cos_w0
        b2 = 1 - alpha * a
        a0 = 1 + alpha / a
        a1 = -2 * cos_w0
        a2 = 1 - alpha / a
    elif shelf:
        sign = 1 if mode == modes.LOW_SHELF else -1
        k = 2 * math.sqrt(a) * alpha
        b0 = a * ((a + 1) - sign * (a - 1) * cos_w0 + k)
        b1 = sign * 2 * a * ((a - 1) - sign * (a + 1) * cos_w0)
        b2 = a * ((a + 1) - sign * (a - 1) * cos_w0 - k)
        a0 = (a + 1) + sign * (a - 1) * cos_w0 + k
        a1 = -sign * 2 * ((a - 1) + sign * (a + 1) * cos_w0)
        a2 = (a + 1) + sign * (a - 1) * cos_w0 - k
    else:
        a0 = 1 + alpha
        a1 = -2 * cos_w0
        a2 = 1 - alpha
        if mode == modes.LOW_PASS:
            b0 = b2 = (1 - cos_w0) / 2
            b1 = 1 - cos_w0
        elif mode == modes.HIGH_PASS:
            b0 = b2 = (1 + cos_w0) / 2
            b1 = -(1 + cos_w0)
        elif mode == modes.BAND_PASS:
            b0 = alpha
            b1 = 0.0
            b2 = -alpha
        elif mode == modes.NOTCH:
            b0 = b2 = 1.0
            b1 = -2 * cos_w0
        else:
            raise ValueError("Unsupported biquad filter mode")

    out[0] = b0 / a0
    out[1] = b1 / a0
    out[2] = b2 / a0
    out[3] = a1 / a0
    out[4] = a2 / a0


def _is_filter_list(value) -> bool:
    """Whether a value assigned to a filter of the codec is a list or tuple of filters. A filter
    given as a tuple of coefficients is not a list of filters.
    """
    if not isinstance(value, _SEQUENCE):
        return False
    for x in value:
        if not isinstance(x, _NUMBER):
            return True
    return not value


def _fixed_point(value: float) -> int:
    """A value from -1.0 to 1.0 as a 24-bit two's complement number, limited to its range."""
    return min(max(round(value * 0x800000), -0x800000), 0x7FFFFF) & 0xFFFFFF


def _biquad_registers(coefficients: list, values: list, offset: int) -> float:
    """Stores the register values ``N0, N1, N2, D1, D2`` of a biquad of the codec in ``values``
    from ``offset``. Returns the gain in dB that was applied to the numerator to keep it within
    range, 0 or less in steps of 0.5 dB to match the steps of the digital volume. The transfer
    function of the codec is
    ``(N0 + 2 * N1 * z^-1 + N2 * z^-2) / (2^23 - 2 * D1 * z^-1 - D2 * z^-2)``.
    """
    b0 = coefficients[0]
    b1 = coefficients[1] / 2
    b2 = coefficients[2]
    peak = max(abs(b0), abs(b1), abs(b2))
    # 40 * log10(peak), without math.log10 which CircuitPython does not provide on every board
    gain = 0.0 if peak <= 1.0 else -math.ceil(40 * math.log(peak) / math.log(10)) / 2
    scale = 10 ** (gain / 20)
    values[offset] = _fixed_point(b0 * scale)
    values[offset + 1] = _fixed_point(b1 * scale)
    values[offset + 2] = _fixed_point(b2 * scale)
    values[offset + 3] = _fixed_point(-coefficients[3] / 2)
    values[offset + 4] = _fixed_point(-coefficients[4])
    return gain


class _FilterState:
    """What the driver knows about the biquads of the DAC or of the ADC. Its lists have a fixed
    size and are changed in place, so that `TLV320AIC3204.update` can be called in a loop without
    using the heap: memory that is used and dropped on each call makes CircuitPython stop to
    collect it, which can be heard in audio that it generates.
    """

    def __init__(self):
        self.block = None  # The processing block that ``written`` was written for
        self.sample_rate = None
        # What each biquad was last calculated from
        self.filters = [self] * _MAX_BIQUADS  # Never equal to a filter: calculate all of them
        self.frequency = [0.0] * _MAX_BIQUADS
        self.q = [0.0] * _MAX_BIQUADS
        self.a = [0.0] * _MAX_BIQUADS
        # The result: the gain applied to fit each biquad, and its 5 register values
        self.gains = [0.0] * _MAX_BIQUADS
        self.values = [0] * (_MAX_BIQUADS * 5)
        self.written = [None] * (_MAX_BIQUADS * 5)  # The values that the codec holds
        self.changed = [False] * _MAX_BIQUADS  # Biquads whose values are not written yet
        self.coefficients = [0.0] * 5
        self.run = bytearray(1 + 30 * 4)  # A register, then the coefficients of up to a page

    def forget(self) -> None:
        """Calculate each biquad again the next time."""
        for i in range(_MAX_BIQUADS):
            self.filters[i] = self
            self.changed[i] = False

    def settings_changed(self, i: int, biquad) -> bool:  # noqa: PLR0911
        """Whether what biquad ``i`` is calculated from differs from the last time. Remembers it."""
        stored = self.filters[i]
        if biquad is None:
            if stored is None:
                return False
        elif isinstance(biquad, _SEQUENCE):
            if stored is biquad:
                return False  # Only a tuple is stored as it is, and it does not change
            if isinstance(stored, tuple) and len(stored) == len(biquad):
                for k in range(len(stored)):
                    if stored[k] != biquad[k]:
                        break
                else:
                    return False
            biquad = tuple(biquad)
        else:
            a = biquad.A
            a = 0.0 if a is None else _block_value(a)
            frequency = _block_value(biquad.frequency)
            q = _block_value(biquad.Q)
            if (
                stored is biquad
                and frequency == self.frequency[i]
                and q == self.q[i]
                and a == self.a[i]
            ):
                return False
            self.frequency[i] = frequency
            self.q[i] = q
            self.a[i] = a
        self.filters[i] = biquad
        return True

    def wrote(self) -> None:
        """The values of the biquads that changed are in the codec now."""
        values = self.values
        written = self.written
        changed = self.changed
        for i in range(_MAX_BIQUADS):
            if changed[i]:
                changed[i] = False
                for k in range(i * 5, i * 5 + 5):
                    written[k] = values[k]


class TLV320AIC3204:  # noqa: PLR0904
    """Driver for the TI TLV320AIC3204 Stereo Codec with Line Inputs, Mic Inputs, Line Outputs and
    Headphone Amplifier.
    """

    _page: int = _PageRegister()
    _page_cache = None

    def __init__(  # noqa: PLR0913
        self,
        i2c: I2C,
        mclk: microcontroller.Pin = None,
        rst: microcontroller.Pin = None,
        address: int = _DEFAULT_I2C_ADDR,
        sample_rate: int = 44100,
        *,
        mclk_frequency: int = 12_000_000,
        mclk_multiplier: int = None,
    ) -> None:
        """Initialize the TLV320AIC3204. The I2S bus will default to a bit depth of 16 bits. Power
        will be configured according to Figure 21 of the datasheet with 3.3V power to LDOIN for
        high performance operation.

        :param i2c: The I2C bus the device is connected to. The codec supports up to 400 kHz,
            which is recommended. See the implementation notes.
        :param mclk: The main clock pin. If provided, it will be driven at ``mclk_frequency`` and
            used as the clock source of the codec instead of the bit clock. The I2S bus must be
            clocked from the same source as this pin or samples will be dropped or repeated.
        :param rst: The reset pin. If provided, calling :attr:`TLV320AIC3204.reset` will perform a
            hardware reset rather than a software reset for more dependable operation.
        :param address: The I2C device address (default is 0x18).
        :param sample_rate: The desired sample rate of the I2S bus. Must be 8000, 11025, 16000,
            22050, 32000, 44100 or 48000.
        :param mclk_frequency: The frequency in Hz to drive the main clock pin at. Must be left at
            the default of 12 MHz unless ``mclk_multiplier`` is set. Check that the board is able to
            generate this frequency exactly.
        :param mclk_multiplier: If provided, the main clock is used directly without the PLL for
            the lowest jitter. ``mclk_frequency`` must then be exactly this multiple of the actual
            frame rate of the I2S bus. Must be a multiple of 128 from 256 to 1024 and is limited to
            sample rates of 22050 and above.
        """
        # Perform the hardware reset before looking for the device on the I2C bus. The codec may
        # not respond until it has been reset after power-up.
        if rst is not None:
            self._reset = digitalio.DigitalInOut(rst)
            self._reset.direction = digitalio.Direction.OUTPUT
            self._reset.value = True
            self.reset()
        else:
            self._reset = None

        self.i2c_device: I2CDevice = I2CDevice(i2c, address)
        self._batch = _Batch(self)

        if mclk_multiplier is not None:
            if mclk is None:
                raise ValueError("mclk_multiplier requires a main clock pin")
            if mclk_multiplier % 128 or not 256 <= mclk_multiplier <= 1024:
                raise ValueError("mclk_multiplier must be a multiple of 128 from 256 to 1024")
        elif mclk_frequency != 12_000_000:
            raise ValueError("mclk_frequency must be 12 MHz without mclk_multiplier")
        self._mclk_multiplier = mclk_multiplier

        self._mclk = (
            pwmio.PWMOut(mclk, frequency=mclk_frequency, duty_cycle=2**15)
            if mclk is not None
            else None
        )

        if self._reset is None:
            self.reset()

        # Power Configuration (See Figure 21)
        self._power_isolation = True
        self._avdd_ldo_enabled = True
        self._reference_powerup = _REF_POWERUP_40MS
        self._input_powerup = _INPUT_POWERUP_6_4MS
        self._analog_block_power_disabled = False
        self._ldoin_3v3 = True
        self._line_output_power_source = SOURCE_LDOIN
        self._headphone_output_power_source = SOURCE_LDOIN

        # Double buffer the filter coefficients so that they can be changed while the DAC or ADC is
        # running. This can only be enabled while they are powered down.
        self._dac_adaptive_filtering = True
        self._adc_adaptive_filtering = True

        self.dac_volume = -63.5
        self.adc_volume = -12.0

        self.audio_interface = AUDIO_INTERFACE_I2S
        self.bit_depth = 16
        self.sample_rate = sample_rate

        # Processing blocks with biquads for both filters, selected while the DAC and ADC are
        # powered down and once the clocks are set so that they can be checked against them
        try:
            self.dac_processing_block = 3  # PRB_P3: 6 biquads and a first-order IIR
        except ValueError:
            pass  # Keep PRB_P1 with 3 biquads where the clocks have no room for PRB_P3
        self.adc_processing_block = 2  # PRB_R2: 5 biquads and a first-order IIR

    _software_reset: bool = _PagedRWBit(0, _REG_SOFTWARE_RESET, 0)

    def reset(self) -> None:
        """Perform a full reset of the device configuration registers. If a reset pin was provided,
        a hardware reset will be performed rather than a software reset.
        """
        if self._reset is not None:
            self._reset.value = False
            time.sleep(0.002)
            self._reset.value = True
            time.sleep(0.002)
        else:
            self._software_reset = True
        time.sleep(0.01)

        # The device returns to page 0 after a reset, force the next access to select its page
        self._page_cache = None

        # The filters return to passing audio through unfiltered
        self._dac_filter = self._adc_filter = None
        self._dac_filters = _FilterState()
        self._adc_filters = _FilterState()
        self._dac_filter_gain = self._adc_filter_gain = 0.0

        # The processing blocks return to PRB_P1 and PRB_R1
        self._dac_block = self._adc_block = 1

        # The volumes return to 0 dB
        self._left_dac_volume_setting = self._right_dac_volume_setting = 0.0
        self._left_adc_volume_setting = self._right_adc_volume_setting = 0.0

    # Power

    _power_isolation: bool = _PagedRWBit(1, _REG_POWER_CONFIG, 3)

    _analog_block_power_disabled: bool = _PagedRWBit(1, _REG_LDO_CONTROL, 3)

    _avdd_ldo_enabled: bool = _PagedRWBit(1, _REG_LDO_CONTROL, 0)

    _reference_powerup: int = _PagedRWBits(1, 3, _REG_REF_POWERUP, 0)

    _input_powerup: int = _PagedRWBits(1, 6, _REG_INPUT_POWERUP, 0)

    _ldoin_3v3: bool = _PagedRWBit(1, _REG_COMMON_MODE, 0)

    _line_output_power_source: bool = _PagedRWBit(1, _REG_COMMON_MODE, 3)

    _headphone_output_power_source: bool = _PagedRWBit(1, _REG_COMMON_MODE, 1)

    # Audio Interface

    audio_interface: int = _PagedRWBits(0, 2, _REG_AUDIO_INTERFACE_1, 6)
    """The audio interface type. See AUDIO_INTERFACE_* constants for valid settings.

    :default: :const:`AUDIO_INTERFACE_I2S`.
    """

    _bit_depth: int = _PagedRWBits(0, 2, _REG_AUDIO_INTERFACE_1, 4)

    @property
    def bit_depth(self) -> int:
        """The number of bits per sample. The values of 16, 20, 24, and 32 are possible, but
        only 16 is supported by `audiobusio.I2SOut`.

        :default: 16
        """
        value = self._bit_depth
        return 16 + (4 if value == 0b11 else value) * 4

    @bit_depth.setter
    def bit_depth(self, value: int) -> None:
        if value not in {16, 20, 24, 32}:
            raise ValueError("Need a valid bit depth: 16, 20, 24, or 32")
        self._bit_depth = min((value - 16) // 4, 0b11)

    # Clocking

    _pll_enabled: bool = _PagedRWBit(0, _REG_CLOCK_2, 7)
    _pll_p: int = _PagedRWBits(0, 3, _REG_CLOCK_2, 4)
    _pll_r: int = _PagedRWBits(0, 3, _REG_CLOCK_2, 0)
    _pll_j: int = _PagedRWBits(0, 6, _REG_CLOCK_3, 0)

    _pll_d_msb: int = _PagedRWBits(0, 6, _REG_CLOCK_4, 0)
    _pll_d_lsb: int = _PagedRWBits(0, 8, _REG_CLOCK_5, 0)

    @property
    def _pll_d(self) -> int:
        return self._pll_d_lsb | (self._pll_d_msb << 8)

    @_pll_d.setter
    def _pll_d(self, value: int) -> None:
        self._pll_d_msb = (value >> 8) & 0x3F
        self._pll_d_lsb = value & 0xFF

    _pll_clkin: int = _PagedRWBits(0, 2, _REG_CLOCK_1, 2)

    _codec_clkin: int = _PagedRWBits(0, 2, _REG_CLOCK_1, 0)

    _ndac_enabled: bool = _PagedRWBit(0, _REG_NDAC, 7)

    _ndac: int = _PagedRWBits(0, 7, _REG_NDAC, 0)

    _mdac_enabled: bool = _PagedRWBit(0, _REG_MDAC, 7)

    _mdac: int = _PagedRWBits(0, 7, _REG_MDAC, 0)

    _dac_osr_lsb: int = _PagedRWBits(0, 8, _REG_DAC_OSR_LSB, 0)
    _dac_osr_msb: int = _PagedRWBits(0, 2, _REG_DAC_OSR_MSB, 0)

    @property
    def _dac_osr(self) -> int:
        return self._dac_osr_lsb | (self._dac_osr_msb << 8)

    @_dac_osr.setter
    def _dac_osr(self, value: int) -> None:
        self._dac_osr_msb = (value >> 8) & 0x03
        self._dac_osr_lsb = value & 0xFF

    _nadc_enabled: bool = _PagedRWBit(0, _REG_NADC, 7)

    _nadc: int = _PagedRWBits(0, 7, _REG_NADC, 0)

    _madc_enabled: bool = _PagedRWBit(0, _REG_MADC, 7)

    _madc: int = _PagedRWBits(0, 7, _REG_MADC, 0)

    _adc_osr: int = _PagedRWBits(0, 8, _REG_ADC_OSR, 0)

    @property
    def sample_rate(self) -> int:
        """The target sampling rate of the ADC and DAC interface in Hz. Supports the
        following values: 8000, 11025, 16000, 22050, 32000, 44100 and 48000. The rates of 8000 and
        11025 are only available if a main clock pin was provided because the bit clock is too slow
        to drive the PLL.

        :default: 44100
        """
        return self._sample_rate

    @sample_rate.setter
    def sample_rate(self, value: int) -> None:
        if value not in _SAMPLE_RATES:
            raise ValueError(
                "Need a valid sample rate: {}".format(", ".join(map(str, _SAMPLE_RATES)))
            )

        config = None
        if self._mclk_multiplier is not None:
            if value < 22050:
                raise ValueError("Sample rate must be at least 22050 with mclk_multiplier")
        else:
            config = (_PLL_CONFIG_BCLK if self._mclk is None else _PLL_CONFIG_MCLK)[
                _SAMPLE_RATES.index(value)
            ]
            if config is None:
                raise ValueError("Sample rate requires a main clock")

        if config is None:
            # Divide MCLK down to the sample rate with an oversampling ratio of 128
            ndac = nadc = 1
            mdac = madc = self._mclk_multiplier // 128
            dosr = 128
            aosr = _ADC_OSR_128
        else:
            p, r, j, d, ndac, mdac, dosr, nadc, madc, aosr = config

        # The processing blocks must still fit within the processing budget of the new dividers
        self._check_processing_block(False, self.dac_processing_block, mdac, dosr)
        self._check_processing_block(True, self.adc_processing_block, madc, aosr)

        self._sample_rate = value

        # Ensure DAC, ADC and PLL are powered down
        self.dac_enabled = False
        self.adc_enabled = False
        self._pll_enabled = False
        time.sleep(0.001)

        if config is None:
            # Set mux to route MCLK to CODEC_CLKIN and leave the PLL powered down
            self._codec_clkin = _CODEC_CLKIN_MCLK
        else:
            # The registers of each batch follow one another and are written in ascending order, so
            # that each batch is a single write
            with self._batch:
                # Set mux for PLL input clock source (PLL_CLKIN)
                self._pll_clkin = _PLL_CLKIN_BCLK if self._mclk is None else _PLL_CLKIN_MCLK

                # Set PLL clock scaling registers
                self._pll_p = p
                self._pll_r = r
                self._pll_j = j
                self._pll_d = d

            # Power up  PLL and wait briefly for PLL lock
            self._pll_enabled = True
            time.sleep(0.01)

            # Set mux to route PLL output (PLL_CLK) to CODEC_CLKIN
            self._codec_clkin = _CODEC_CLKIN_PLL

        # Configure codec clock dividers for oversampling and DSP
        with self._batch:
            self._ndac = ndac
            self._ndac_enabled = True
            self._mdac = mdac
            self._mdac_enabled = True
            self._dac_osr = dosr

        with self._batch:
            self._nadc = nadc
            self._nadc_enabled = True
            self._madc = madc
            self._madc_enabled = True
            self._adc_osr = aosr

    def _check_processing_block(  # noqa: PLR6301
        self, adc: bool, block: int, multiplier: int, osr: int
    ) -> None:
        """Raise `ValueError` if a processing block does not exist or does not fit within the
        processing budget of the clock dividers: MDAC * DOSR / 32 (MADC * AOSR / 32).
        """
        if adc:
            name = f"PRB_R{block}"
            if not 1 <= block <= len(_ADC_PRB_RESOURCE_CLASS):
                raise ValueError("The ADC processing block must be from 1 to 18")
            osr = osr or 256  # The register holds AOSR, with 0 for 256
            if osr not in _ADC_PRB_OSR[block - 1]:
                ratios = " or ".join(str(ratio) for ratio in _ADC_PRB_OSR[block - 1])
                raise ValueError(f"{name} needs an ADC oversampling ratio of {ratios}, not {osr}")
            resource_class = _ADC_PRB_RESOURCE_CLASS[block - 1]
        else:
            name = f"PRB_P{block}"
            if not 1 <= block <= len(_DAC_PRB_RESOURCE_CLASS):
                raise ValueError("The DAC processing block must be from 1 to 25")
            resource_class = _DAC_PRB_RESOURCE_CLASS[block - 1]

        budget = multiplier * osr // 32
        if budget < resource_class:
            message = (
                f"{name} needs a processing budget of {resource_class}, the clocks give {budget}"
            )
            raise ValueError(
                message + ". Choose a smaller processing block or another sample rate."
            )

    # DAC

    dac_loopback: bool = _PagedRWBit(0, _REG_AUDIO_INTERFACE_3, 5)
    """If set as `True`, I2S DAC input is routed to ADC output.

    :default: `False`
    """

    _dac_processing_block: int = _PagedRWBits(0, 5, _REG_DAC_PROCESSING_BLOCK, 0)

    @property
    def dac_processing_block(self) -> int:
        """The signal processing block of the DAC from 1 to 25. See Table 3 in the datasheet for
        details. Can only be changed while the DAC is powered down. Each block has a resource class,
        which the clock dividers of the :attr:`sample_rate` must leave room for, so larger blocks
        may raise `ValueError`.

        The driver selects PRB_P3, which has 6 biquads for :attr:`dac_filter`, in place of the
        codec's default of PRB_P1 with 3. Where the clocks do not leave room for PRB_P3, such as
        with an ``mclk_multiplier`` of 256, it keeps PRB_P1.

        :default: 3 (PRB_P3)
        """
        return self._dac_block

    @dac_processing_block.setter
    def dac_processing_block(self, value: int) -> None:
        self._check_processing_block(False, value, self._mdac or 128, self._dac_osr or 1024)
        self._dac_processing_block = value
        self._dac_block = value

    left_dac_enabled: bool = _PagedRWBit(0, _REG_DAC_CHANNEL_1, 7)
    """The power state of the left channel of the DAC. Must be enabled to use either the left
    channel of the DAC or ADC.

    :default: `False`
    """

    right_dac_enabled: bool = _PagedRWBit(0, _REG_DAC_CHANNEL_1, 6)
    """The power state of the left channel of the DAC. Must be enabled to use either the left
    channel of the DAC or ADC.

    :default: `False`
    """

    @property
    def dac_enabled(self) -> bool:
        """The power state of both channels of the DAC. Must be enabled to use either the DAC or
        ADC.

        :default: `False`
        """
        return self.left_dac_enabled or self.right_dac_enabled

    @dac_enabled.setter
    def dac_enabled(self, value: bool) -> None:
        self.left_dac_enabled = value
        self.right_dac_enabled = value

    left_dac_path: int = _PagedRWBits(0, 2, _REG_DAC_CHANNEL_1, 4)
    """The DAC path of the left channel. See DAC_PATH_* constants for relevant configurations.

    :default: :const:`DAC_PATH_NORMAL`
    """

    right_dac_path: int = _PagedRWBits(0, 2, _REG_DAC_CHANNEL_1, 2)
    """The DAC path of the right channel. See DAC_PATH_* constants for relevant configurations.

    :default: :const:`DAC_PATH_NORMAL`
    """

    @property
    def dac_path(self) -> int:
        """The DAC path of both channels. See DAC_PATH_* constants for relevant configurations.

        :default: :const:`DAC_PATH_NORMAL`
        """
        return self.left_dac_path

    @dac_path.setter
    def dac_path(self, value: int) -> None:
        self.left_dac_path = value
        self.right_dac_path = value

    left_dac_muted: bool = _PagedRWBit(0, _REG_DAC_CHANNEL_2, 3)
    """The muted state of the left channel of the DAC.

    :default: `True`
    """

    right_dac_muted: bool = _PagedRWBit(0, _REG_DAC_CHANNEL_2, 2)
    """The muted state of the right channel of the DAC.

    :default: `True`
    """

    @property
    def dac_muted(self) -> bool:
        """The muted state of both channels of the DAC.

        :default: `True`
        """
        return self.left_dac_muted or self.right_dac_muted

    @dac_muted.setter
    def dac_muted(self, value: bool) -> None:
        self.left_dac_muted = value
        self.right_dac_muted = value

    _left_dac_volume: int = _PagedRWBits(0, 8, _REG_LEFT_DAC_VOLUME, 0, signed=True)

    _left_dac_volume_setting: float = 0.0

    @property
    def left_dac_volume(self) -> float:
        """The digital volume in dB of the left channel of the DAC. Range is -63.5 dB to 24 dB.
        Gain removed from :attr:`dac_filter` to fit it within the codec is added on top.

        :default: 0.0 dB
        """
        return self._left_dac_volume_setting

    @left_dac_volume.setter
    def left_dac_volume(self, value: float) -> None:
        self._left_dac_volume_setting = min(max(round(value * 2), -127), 48) / 2
        self._write_dac_volume()

    _right_dac_volume: int = _PagedRWBits(0, 8, _REG_RIGHT_DAC_VOLUME, 0, signed=True)

    _right_dac_volume_setting: float = 0.0

    @property
    def right_dac_volume(self) -> float:
        """The digital volume in dB of the right channel of the DAC. Range is -63.5 dB to 24 dB.
        Gain removed from :attr:`dac_filter` to fit it within the codec is added on top.

        :default: 0.0 dB
        """
        return self._right_dac_volume_setting

    @right_dac_volume.setter
    def right_dac_volume(self, value: float) -> None:
        self._right_dac_volume_setting = min(max(round(value * 2), -127), 48) / 2
        self._write_dac_volume()

    @property
    def dac_volume(self) -> float:
        """The digital volume in dB of the DAC. Range is -63.5 dB to 24 dB. Gain removed from
        :attr:`dac_filter` to fit it within the codec is added on top.

        :default: 0.0 dB
        """
        return (self.left_dac_volume + self.right_dac_volume) / 2

    @dac_volume.setter
    def dac_volume(self, value: float) -> None:
        self._left_dac_volume_setting = self._right_dac_volume_setting = (
            min(max(round(value * 2), -127), 48) / 2
        )
        self._write_dac_volume()

    def _write_dac_volume(self) -> None:
        # The filter gain is 0 or less in steps of 0.5 dB, so it is made up exactly where in range
        makeup = round(-self._dac_filter_gain * 2)
        # The registers follow one another, so both channels change in the same write
        with self._batch:
            self._left_dac_volume = min(
                max(round(self._left_dac_volume_setting * 2) + makeup, -127), 48
            )
            self._right_dac_volume = min(
                max(round(self._right_dac_volume_setting * 2) + makeup, -127), 48
            )

    # ADC

    adc_loopback: bool = _PagedRWBit(0, _REG_AUDIO_INTERFACE_3, 4)
    """If set as `True`, I2S ADC output is routed to DAC input.

    :default: `False`
    """

    _adc_processing_block: int = _PagedRWBits(0, 5, _REG_ADC_PROCESSING_BLOCK, 0)

    @property
    def adc_processing_block(self) -> int:
        """The signal processing block of the ADC from 1 to 18. See Table 2 in the datasheet for
        details. Can only be changed while the ADC is powered down. Each block has a resource class,
        which the clock dividers of the :attr:`sample_rate` must leave room for, so larger blocks
        may raise `ValueError`. The driver uses an ADC oversampling ratio of 128, so only PRB_R1 to
        PRB_R6 are available.

        The driver selects PRB_R2, which has 5 biquads for :attr:`adc_filter`, in place of the
        codec's default of PRB_R1 with none.

        :default: 2 (PRB_R2)
        """
        return self._adc_block

    @adc_processing_block.setter
    def adc_processing_block(self, value: int) -> None:
        self._check_processing_block(True, value, self._madc or 128, self._adc_osr)
        self._adc_processing_block = value
        self._adc_block = value

    left_adc_enabled: bool = _PagedRWBit(0, _REG_ADC_CHANNEL_1, 7)
    """The power state of the left channel of the ADC. Also depends on
    :attr:`TLV320AIC3204.left_dac_enabled`. Both must be set as `True` to use ADC.

    :default: `False`
    """

    right_adc_enabled: bool = _PagedRWBit(0, _REG_ADC_CHANNEL_1, 6)
    """The power state of the right channel of the ADC. Also depends on
    :attr:`TLV320AIC3204.right_dac_enabled`. Both must be set as `True` to use ADC.

    :default: `False`
    """

    @property
    def adc_enabled(self) -> bool:
        """The power state of both channels of the ADC. Also depends on
        :attr:`TLV320AIC3204.dac_enabled`. Both must be set as `True` to use ADC.

        :default: `False`
        """
        return self.left_adc_enabled or self.right_adc_enabled

    @adc_enabled.setter
    def adc_enabled(self, value: bool) -> None:
        self.left_adc_enabled = value
        self.right_adc_enabled = value

    left_adc_muted: bool = _PagedRWBit(0, _REG_ADC_CHANNEL_2, 7)
    """The muted state of the left channel of the ADC.

    :default: `True`
    """

    right_adc_muted: bool = _PagedRWBit(0, _REG_ADC_CHANNEL_2, 3)
    """The muted state of the right channel of the ADC.

    :default: `True`
    """

    @property
    def adc_muted(self) -> bool:
        """The muted state of both channels of the ADC.

        :default: `True`
        """
        return self.left_adc_muted or self.right_adc_muted

    @adc_muted.setter
    def adc_muted(self, value: bool) -> None:
        self.left_adc_muted = value
        self.right_adc_muted = value

    _left_adc_volume: int = _PagedRWBits(0, 7, _REG_LEFT_ADC_VOLUME, 0, signed=True)

    _left_adc_volume_setting: float = 0.0

    @property
    def left_adc_volume(self) -> float:
        """The digital volume in dB of the left channel of the ADC. Range is -12 dB to 20 dB in
        0.5 dB increments.
        Gain removed from :attr:`adc_filter` to fit it within the codec is added on top.

        :default: 0.0 dB
        """
        return self._left_adc_volume_setting

    @left_adc_volume.setter
    def left_adc_volume(self, value: float) -> None:
        self._left_adc_volume_setting = min(max(round(value * 2), -24), 40) / 2
        self._write_adc_volume()

    _right_adc_volume: int = _PagedRWBits(0, 7, _REG_RIGHT_ADC_VOLUME, 0, signed=True)

    _right_adc_volume_setting: float = 0.0

    @property
    def right_adc_volume(self) -> float:
        """The digital volume in dB of the right channel of the ADC. Range is -12 dB to 20 dB in
        0.5 dB increments.
        Gain removed from :attr:`adc_filter` to fit it within the codec is added on top.

        :default: 0.0 dB
        """
        return self._right_adc_volume_setting

    @right_adc_volume.setter
    def right_adc_volume(self, value: float) -> None:
        self._right_adc_volume_setting = min(max(round(value * 2), -24), 40) / 2
        self._write_adc_volume()

    @property
    def adc_volume(self) -> float:
        """The digital volume in dB of the ADC. Range is -12 dB to 20 dB in 0.5 dB increments. Gain
        removed from :attr:`adc_filter` to fit it within the codec is added on top.

        :default: 0.0 dB
        """
        return (self.left_adc_volume + self.right_adc_volume) / 2

    @adc_volume.setter
    def adc_volume(self, value: float) -> None:
        self._left_adc_volume_setting = self._right_adc_volume_setting = (
            min(max(round(value * 2), -24), 40) / 2
        )
        self._write_adc_volume()

    def _write_adc_volume(self) -> None:
        # The filter gain is 0 or less in steps of 0.5 dB, so it is made up exactly where in range
        makeup = round(-self._adc_filter_gain * 2)
        # The registers follow one another, so both channels change in the same write
        with self._batch:
            self._left_adc_volume = min(
                max(round(self._left_adc_volume_setting * 2) + makeup, -24), 40
            )
            self._right_adc_volume = min(
                max(round(self._right_adc_volume_setting * 2) + makeup, -24), 40
            )

    # Biquad Filters

    _adc_adaptive_filtering: bool = _PagedRWBit(8, _REG_ADAPTIVE_FILTERING, 2)
    _adc_coefficient_buffer_switch: bool = _PagedRWBit(8, _REG_ADAPTIVE_FILTERING, 0)
    _dac_adaptive_filtering: bool = _PagedRWBit(44, _REG_ADAPTIVE_FILTERING, 2)
    _dac_coefficient_buffer_switch: bool = _PagedRWBit(44, _REG_ADAPTIVE_FILTERING, 0)

    # What was assigned to each filter, what is known about its biquads (see `_FilterState`), and
    # the gain applied to fit the filter
    _adc_filter = None
    _adc_filters = None
    _adc_filter_gain = 0.0
    _dac_filter = None
    _dac_filters = None
    _dac_filter_gain = 0.0

    @property
    def dac_filter(self):
        """The biquad filters of the DAC processing block, applied to both channels in series. Set
        to a `synthio.Biquad`, a list or tuple of them, or `None` to pass audio through unfiltered.
        Can be set while the DAC is running.

        The number of biquads depends on :attr:`dac_processing_block`: the default PRB_P3 has 6,
        other blocks have fewer and some have none. See Table 3 of the datasheet. Biquads that
        are not given pass audio through unfiltered.

        The codec only holds the coefficients, so a `synthio.Biquad` is evaluated at the current
        :attr:`sample_rate` with the present value of its ``frequency``, ``Q`` and ``A``. Call
        :meth:`update` to apply changes to them, such as from a `synthio.LFO`, or a new sample
        rate. Where CircuitPython provides ``synthio.Biquad.calculate_coefficients()`` it is used,
        otherwise the driver evaluates the filter with the same formulas.

        Instead of a `synthio.Biquad`, a filter may be given as its coefficients: a tuple of
        ``(a1, a2, b0, b1, b2)`` normalized so that a0 is 1, or ``(a0, a1, a2, b0, b1, b2)``. This
        is the order of ``synthio.Biquad.calculate_coefficients()``, with the denominator first.

        The coefficients of the codec are limited to -1.0 to 1.0, so a filter with larger
        coefficients, such as a high shelf boost, is attenuated to fit. The attenuation is added
        back to the digital volume after the filters, on top of :attr:`dac_volume`, up to its limit
        of 24 dB, so the filter sounds as intended. Boosting a signal that is near full scale will
        clip, so lower :attr:`dac_volume` to leave room.

        :default: `None`
        """
        return self._dac_filter

    @dac_filter.setter
    def dac_filter(self, value) -> None:
        self._write_filter(False, value)

    @property
    def adc_filter(self):
        """The biquad filters of the ADC processing block, applied to both channels in series. See
        :attr:`dac_filter`. Can be set while the ADC is running.

        The number of biquads depends on :attr:`adc_processing_block`: the default PRB_R2 has 5,
        others have 3 or none. See Table 2 of the datasheet. Attenuation is added back on top of
        :attr:`adc_volume`, up to its limit of 20 dB.

        :default: `None`
        """
        return self._adc_filter

    @adc_filter.setter
    def adc_filter(self, value) -> None:
        self._write_filter(True, value)

    def update(self) -> None:
        """Apply changes to the objects assigned to the codec: the ``frequency``, ``Q`` and ``A``
        of each `synthio.Biquad` of :attr:`dac_filter` and :attr:`adc_filter`, and the
        :attr:`sample_rate`. Call this regularly, such as in the main loop, for filters that change
        over time. Only coefficients that changed are written to the codec.

        A call that changes nothing does not use the I2C bus. A change is written over I2C, which
        takes about half as long with the bus at 400 kHz as at 100 kHz.
        """
        if self._dac_filter is not None:
            self._write_filter(False, self._dac_filter)
        if self._adc_filter is not None:
            self._write_filter(True, self._adc_filter)

    def _write_filter(self, adc: bool, value) -> None:
        if adc:
            block = self.adc_processing_block
            counts = _ADC_PRB_BIQUADS
            state = self._adc_filters
        else:
            block = self.dac_processing_block
            counts = _DAC_PRB_BIQUADS
            state = self._dac_filters

        count = counts[block - 1] if 1 <= block <= len(counts) else 0
        if _is_filter_list(value):
            given = len(value)
        else:
            given = -1 if value is not None else 0  # A single filter
        if max(given, -given) > count:
            name = "ADC" if adc else "DAC"
            given = max(given, -given)
            raise ValueError(
                f"The {name} processing block {block} has {count} biquads, got {given}"
            )

        try:
            self._apply_filters(adc, state, value, given, count, block)
        except Exception:
            # The values are those of a filter that is not in the codec
            state.forget()
            raise

        state.wrote()
        if adc:
            self._adc_filter = value
        else:
            self._dac_filter = value

    def _apply_filters(  # noqa: PLR0913, PLR0917
        self, adc: bool, state: _FilterState, value, given: int, count: int, block: int
    ) -> None:
        changed = self._calculate_filters(state, value, given, count, block)
        gain = 0.0
        gains = state.gains
        for i in range(count):
            gain += gains[i]

        # Lower the volume before the filters get louder and raise it after they get quieter
        previous_gain = self._adc_filter_gain if adc else self._dac_filter_gain
        louder = gain > previous_gain
        if louder:
            self._set_filter_gain(adc, gain)
        if changed:
            try:
                self._write_coefficient_buffers(adc, state, count)
            except RuntimeError:
                self._set_filter_gain(adc, previous_gain)
                raise
        if not louder:
            self._set_filter_gain(adc, gain)

    def _calculate_filters(  # noqa: PLR0913, PLR0917
        self, state: _FilterState, value, given: int, count: int, block: int
    ) -> bool:
        """Calculate the register values of the biquads whose settings changed since they were
        last calculated, and the gain that was applied to fit them. ``given`` is the number of
        filters in ``value``, or -1 if it is a single filter. Returns whether any register value
        differs from what the codec holds.
        """
        sample_rate = self.sample_rate
        values = state.values
        written = state.written
        if state.block != block:
            # Another processing block has other biquads: write all of them
            state.block = block
            state.forget()
            for k in range(len(written)):
                written[k] = None
        if state.sample_rate != sample_rate:
            state.sample_rate = sample_rate
            state.forget()

        any_changed = False
        coefficients = state.coefficients
        for i in range(count):
            if given < 0:
                biquad = None if i else value
            else:
                biquad = value[i] if i < given else None
            if state.settings_changed(i, biquad):
                _biquad_coefficients(biquad, sample_rate, coefficients)
                state.gains[i] = _biquad_registers(coefficients, values, i * 5)
                for k in range(i * 5, i * 5 + 5):
                    if values[k] != written[k]:
                        state.changed[i] = any_changed = True
                        break
        return any_changed

    def _set_filter_gain(self, adc: bool, gain: float) -> None:
        if adc:
            if gain != self._adc_filter_gain:
                self._adc_filter_gain = gain
                self._write_adc_volume()
        elif gain != self._dac_filter_gain:
            self._dac_filter_gain = gain
            self._write_dac_volume()

    def _write_coefficient_buffers(self, adc: bool, state: _FilterState, count: int) -> None:
        if adc:
            pages = _ADC_COEFFICIENT_PAGES
            first = _ADC_BIQUAD_COEFFICIENT
            running = self.left_adc_enabled or self.right_adc_enabled
            adaptive = self._adc_adaptive_filtering
        else:
            pages = _DAC_COEFFICIENT_PAGES
            first = _DAC_BIQUAD_COEFFICIENT
            running = self.left_dac_enabled or self.right_dac_enabled
            adaptive = self._dac_adaptive_filtering

        if not running:
            # The coefficients are written to the buffer that is addressed, so write both
            if not adaptive:
                if adc:
                    self._adc_adaptive_filtering = True
                else:
                    self._dac_adaptive_filtering = True
            for page in pages:
                self._write_coefficients(page, state, count, first)
            return

        if not adaptive:
            name = "ADC" if adc else "DAC"
            raise RuntimeError(f"Power down the {name} to change its filters")

        # While running, the coefficients are written to the buffer that is not in use. Switch
        # buffers at the next sample and write the other one so that both stay the same.
        self._write_coefficients(pages[0], state, count, first)
        if not self._switch_coefficient_buffers(adc):
            # The switch had to wait: the filters are not running yet, although they are powered,
            # which takes tens of milliseconds after power-up. Until then each buffer has its own
            # pages, and the switch makes the filters start with the buffer that was not written.
            # Write that one as well, then repeat the switch in case they have started by now.
            self._write_coefficients(pages[1], state, count, first)
            self._switch_coefficient_buffers(adc)
        self._write_coefficients(pages[0], state, count, first)

    def _switch_coefficient_buffers(self, adc: bool) -> bool:
        """Switch the coefficient buffers and wait for it. Returns whether they switched at once,
        which they do at the next sample while the filters are running.
        """
        name = "_adc_coefficient_buffer_switch" if adc else "_dac_coefficient_buffer_switch"
        setattr(self, name, True)
        if not getattr(self, name):
            return True
        deadline = time.monotonic() + 0.05
        while getattr(self, name) and time.monotonic() < deadline:
            pass
        return False

    def _write_coefficients(self, page: int, state: _FilterState, count: int, first: tuple) -> None:
        """Write the biquads that changed to a coefficient buffer, for both channels."""
        # A coefficient is 3 registers followed by a reserved one, which is written as 0 so that
        # coefficients that follow one another are sent in a single write. This is the same as a
        # batch does, without its work for each write, as updating filters is time critical.
        run = state.run
        values = state.values
        changed = state.changed
        length = 0
        following = -1
        run_page = page
        for channel in first:  # The number of the first coefficient of each channel
            for i in range(count):
                if not changed[i]:
                    continue
                for k in range(i * 5, i * 5 + 5):
                    number = channel + k
                    if number != following or not number % 30:  # Each page holds 30 coefficients
                        if length:
                            self._write_run(run_page, run, length)
                        run_page = page + number // 30
                        run[0] = 8 + (number % 30) * 4
                        length = 1
                    value = values[k]
                    run[length] = value >> 16
                    run[length + 1] = (value >> 8) & 0xFF
                    run[length + 2] = value & 0xFF
                    run[length + 3] = 0
                    length += 4
                    following = number + 1
        if length:
            self._write_run(run_page, run, length)

    def _write_run(self, page: int, run: bytearray, length: int) -> None:
        self._page = page
        with self.i2c_device as i2c:
            i2c.write(run, end=length)

    # Headphone Output

    left_headphone_output_enabled: bool = _PagedRWBit(1, _REG_OUTPUT_DRIVER_POWER, 5)
    """Whether or not the left channel of the headphone amplifier is powered.

    :default: `False`
    """

    right_headphone_output_enabled: bool = _PagedRWBit(1, _REG_OUTPUT_DRIVER_POWER, 4)
    """Whether or not the right channel of the headphone amplifier is powered.

    :default: `False`
    """

    @property
    def headphone_output_enabled(self) -> bool:
        """Whether or not the both channels of the headphone amplifier are powered.

        :default: `False`
        """
        return self.left_headphone_output_enabled or self.right_headphone_output_enabled

    @headphone_output_enabled.setter
    def headphone_output_enabled(self, value: bool) -> None:
        self.left_headphone_output_enabled = value
        self.right_headphone_output_enabled = value

    left_headphone_output_muted: bool = _PagedRWBit(1, _REG_HPL_GAIN, 6)
    """Whether or not the left channel of the headphone amplifier is muted.

    :default: `True`
    """

    right_headphone_output_muted: bool = _PagedRWBit(1, _REG_HPR_GAIN, 6)
    """Whether or not the right channel of the headphone amplifier is muted.

    :default: `True`
    """

    @property
    def headphone_output_muted(self) -> bool:
        """Whether or not both channels of the headphone amplifier are muted.

        :default: `True`
        """
        return self.left_headphone_output_muted or self.right_headphone_output_muted

    @headphone_output_muted.setter
    def headphone_output_muted(self, value: bool) -> None:
        self.left_headphone_output_muted = value
        self.right_headphone_output_muted = value

    left_headphone_output_gain: int = _PagedRWBits(1, 6, _REG_HPL_GAIN, 0, signed=True)
    """The amount of gain in decibels of the left channel of the headphone amplifier from -6 dB to
    29 dB.

    :default: 0 dB
    """

    right_headphone_output_gain: int = _PagedRWBits(1, 6, _REG_HPR_GAIN, 0, signed=True)
    """The amount of gain in decibels of the right channel of the headphone amplifier from -6 dB to
    29 dB.

    :default: 0 dB
    """

    @property
    def headphone_output_gain(self) -> int:
        """The amount of gain in decibels of both channels of the headphone amplifier from -6 dB to
        29 dB.

        :default: 0 dB
        """
        return (self.left_headphone_output_gain + self.right_headphone_output_gain) / 2

    @headphone_output_gain.setter
    def headphone_output_gain(self, value: int) -> None:
        self.left_headphone_output_gain = value
        self.right_headphone_output_gain = value

    # Headphone Output Routing

    left_dac_to_left_headphone_output: bool = _PagedRWBit(1, _REG_HPL_ROUTING, 3)
    """Whether or not to route the output of the left channel of the DAC to the left channel of the
    headphone amplifier.

    :default: `False`
    """

    right_dac_to_right_headphone_output: bool = _PagedRWBit(1, _REG_HPR_ROUTING, 3)
    """Whether or not to route the output of the right channel of the DAC to the right channel of
    the headphone amplifier.

    :default: `False`
    """

    @property
    def dac_to_headphone_output(self) -> bool:
        """Whether or not to route the output of the DAC to the headphone amplifier.

        :default: `False`
        """
        return self.left_dac_to_left_headphone_output or self.right_dac_to_right_headphone_output

    @dac_to_headphone_output.setter
    def dac_to_headphone_output(self, value: bool) -> None:
        self.left_dac_to_left_headphone_output = value
        self.right_dac_to_right_headphone_output = value

    left_input_to_left_headphone_output: bool = _PagedRWBit(1, _REG_HPL_ROUTING, 1)
    """Whether or not to route the output of the left channel of the input passthrough to the left
    channel of the headphone amplifier. See :attr:`TLV320AIC3204.left_input_passthrough_enabled`
    and :attr:`TLV320AIC3204.left_input_passthrough_volume` to control the passthrough mixer.

    :default: `False`
    """

    right_input_to_right_headphone_output: bool = _PagedRWBit(1, _REG_HPR_ROUTING, 1)
    """Whether or not to route the output of the right channel of the input passthrough to the right
    channel of the headphone amplifier. See :attr:`TLV320AIC3204.right_input_passthrough_enabled`
    and :attr:`TLV320AIC3204.right_input_passthrough_volume` to control the passthrough mixer.

    :default: `False`
    """

    @property
    def input_to_headphone_output(self) -> bool:
        """Whether or not to route the output of the input passthrough to the headphone amplifier.
        See :attr:`TLV320AIC3204.input_passthrough_enabled` and
        :attr:`TLV320AIC3204.input_passthrough_volume` to control the passthrough mixer.

        :default: `False`
        """
        return (
            self.left_input_to_left_headphone_output or self.right_input_to_right_headphone_output
        )

    @input_to_headphone_output.setter
    def input_to_headphone_output(self, value: bool) -> None:
        self.left_input_to_left_headphone_output = value
        self.right_input_to_right_headphone_output = value

    left_input1_to_left_headphone_output: bool = _PagedRWBit(1, _REG_HPL_ROUTING, 2)
    """Whether or not to route the output of the direct passthrough of the left channel of input 1
    (IN1_L) to the left channel of the headphone amplifier. See
    :attr:`TLV320AIC3204.left_input1_to_left_headphone_output_volume` to control the volume of this
    passthrough.

    :default: `False`
    """

    right_input1_to_right_headphone_output: bool = _PagedRWBit(1, _REG_HPR_ROUTING, 2)
    """Whether or not to route the output of the direct passthrough of the right channel of input 1
    (IN1_R) to the right channel of the headphone amplifier. See
    :attr:`TLV320AIC3204.right_input1_to_left_headphone_output_volume` to control the volume of this
    passthrough.

    :default: `False`
    """

    @property
    def input1_to_headphone_output(self) -> bool:
        """Whether or not to route the output of the direct passthrough of input 1 (IN1_L and IN1_R)
        to the headphone amplifier. See :attr:`TLV320AIC3204.input1_to_headphone_output_volume` to
        control the volume of this passthrough.

        :default: `False`
        """
        return (
            self.left_input1_to_left_headphone_output or self.right_input1_to_right_headphone_output
        )

    @input1_to_headphone_output.setter
    def input1_to_headphone_output(self, value: bool) -> None:
        self.left_input1_to_left_headphone_output = value
        self.right_input1_to_right_headphone_output = value

    left_input1_to_left_headphone_output_volume: float = _PagedVolumeRWBits(
        1, _REG_IN1L_TO_HPL_VOLUME, _UINT7_VOLUME_TABLE, True
    )
    """The volume of the direct passthrough of the left channel of input 1 (IN1_L) to the left
    channel of the headphone amplifier in decibels from -72.3 dB to 0.0 dB. Set is as a value below
    -72.3 dB to mute the output See :attr:`TLV320AIC3204.left_input1_to_left_headphone_output`
    to enable this passthrough.

    :default: 0.0 dB
    """

    right_input1_to_right_headphone_output_volume: float = _PagedVolumeRWBits(
        1, _REG_IN1R_TO_HPR_VOLUME, _UINT7_VOLUME_TABLE, True
    )
    """The volume of the direct passthrough of the right channel of input 1 (IN1_R) to the right
    channel of the headphone amplifier in decibels from -72.3 dB to 0.0 dB. Set is as a value below
    -72.3 dB to mute the output See :attr:`TLV320AIC3204.right_input1_to_right_headphone_output`
    to enable this passthrough.

    :default: 0.0 dB
    """

    @property
    def input1_to_headphone_output_volume(self) -> float:
        """The volume of the direct passthrough of input 1 (IN1_L and IN1_R) to the headphone
        amplifier in decibels from -72.3 dB to 0.0 dB. Set is as a value below -72.3 dB to mute the
        output See :attr:`TLV320AIC3204.input1_to_headphone_output` to enable this passthrough.

        :default: 0.0 dB
        """
        return (
            self.left_input1_to_left_headphone_output_volume
            + self.right_input1_to_right_headphone_output_volume
        ) / 2

    @input1_to_headphone_output_volume.setter
    def input1_to_headphone_output_volume(self, value: float) -> None:
        self.left_input1_to_left_headphone_output_volume = value
        self.right_input1_to_right_headphone_output_volume = value

    # Line Output

    left_line_output_enabled: bool = _PagedRWBit(1, _REG_OUTPUT_DRIVER_POWER, 3)
    """Whether or not the left channel of the line level output driver is powered.

    :default: `False`
    """

    right_line_output_enabled: bool = _PagedRWBit(1, _REG_OUTPUT_DRIVER_POWER, 2)
    """Whether or not the right channel of the line level output driver is powered.

    :default: `False`
    """

    @property
    def line_output_enabled(self) -> bool:
        """Whether or not both channels of the line level output driver are powered.

        :default: `False`
        """
        return self.left_line_output_enabled or self.right_line_output_enabled

    @line_output_enabled.setter
    def line_output_enabled(self, value: bool) -> None:
        self.left_line_output_enabled = value
        self.right_line_output_enabled = value

    left_line_output_muted: bool = _PagedRWBit(1, _REG_LOL_GAIN, 6)
    """Whether or not the left channel of the line level output driver is muted.

    :default: `True`
    """

    right_line_output_muted: bool = _PagedRWBit(1, _REG_LOR_GAIN, 6)
    """Whether or not the right channel of the line level output driver is muted.

    :default: `True`
    """

    @property
    def line_output_muted(self) -> bool:
        """Whether or not the line level output driver is muted.

        :default: `True`
        """
        return self.left_line_output_muted or self.right_line_output_muted

    @line_output_muted.setter
    def line_output_muted(self, value: bool) -> None:
        self.left_line_output_muted = value
        self.right_line_output_muted = value

    left_line_output_gain: int = _PagedRWBits(1, 6, _REG_LOL_GAIN, 0, signed=True)
    """The amount of gain in decibels of the left channel of the line level output driver from -6 dB
    to 29 dB.

    :default: 0 dB
    """

    right_line_output_gain: int = _PagedRWBits(1, 6, _REG_LOR_GAIN, 0, signed=True)
    """The amount of gain in decibels of the right channel of the line level output driver from -6
    dB to 29 dB.

    :default: 0 dB
    """

    @property
    def line_output_gain(self) -> int:
        """The amount of gain in decibels of the line level output driver from -6 dB to 29 dB.

        :default: 0 dB
        """
        return (self.left_line_output_gain + self.right_line_output_gain) // 2

    @line_output_gain.setter
    def line_output_gain(self, value: int) -> None:
        self.left_line_output_gain = value
        self.right_line_output_gain = value

    # Line Output Routing

    left_dac_to_left_line_output: bool = _PagedRWBit(1, _REG_LOL_ROUTING, 3)
    """Whether or not to route the output of the left channel of the DAC to the left channel of the
    line level output driver.

    :default: `False`
    """

    right_dac_to_right_line_output: bool = _PagedRWBit(1, _REG_LOR_ROUTING, 3)
    """Whether or not to route the output of the right channel of the DAC to the right channel of
    the line level output driver.

    :default: `False`
    """

    @property
    def dac_to_line_output(self) -> bool:
        """Whether or not to route the output of the DAC to the line level output driver.

        :default: `False`
        """
        return self.left_dac_to_left_line_output or self.right_dac_to_right_line_output

    @dac_to_line_output.setter
    def dac_to_line_output(self, value: bool) -> None:
        self.left_dac_to_left_line_output = value
        self.right_dac_to_right_line_output = value

    left_input_to_left_line_output: bool = _PagedRWBit(1, _REG_LOL_ROUTING, 1)
    """Whether or not to route the output of the left channel of the input passthrough to the left
    channel of the line level output driver. See
    :attr:`TLV320AIC3204.left_input_passthrough_enabled` and
    :attr:`TLV320AIC3204.left_input_passthrough_volume` to control the passthrough mixer.

    :default: `False`
    """

    right_input_to_right_line_output: bool = _PagedRWBit(1, _REG_LOR_ROUTING, 1)
    """Whether or not to route the output of the right channel of the input passthrough to the right
    channel of the line level output driver. See
    :attr:`TLV320AIC3204.right_input_passthrough_enabled` and
    :attr:`TLV320AIC3204.right_input_passthrough_volume` to control the passthrough mixer.

    :default: `False`
    """

    @property
    def input_to_line_output(self) -> bool:
        """Whether or not to route the output of the input passthrough to the line level output
        driver. See :attr:`TLV320AIC3204.input_passthrough_enabled` and
        :attr:`TLV320AIC3204.input_passthrough_volume` to control the passthrough mixer.

        :default: `False`
        """
        return self.left_input_to_left_line_output or self.right_input_to_right_line_output

    @input_to_line_output.setter
    def input_to_line_output(self, value: bool) -> None:
        self.left_input_to_left_line_output = value
        self.right_input_to_right_line_output = value

    # MICBIAS

    micbias_enabled: bool = _PagedRWBit(1, _REG_MICBIAS, 6)
    """The power state of the MICBIAS output.

    :default: `False`
    """

    micbias_mode: int = _PagedRWBits(1, 2, _REG_MICBIAS, 4)
    """The output voltage configuration of MICBIAS. See MICBIAS_MODE_* constants for valid settings.

    :default: :const:`MICBIAS_MODE_1V25`
    """

    micbias_source: bool = _PagedRWBit(1, _REG_MICBIAS, 3)
    """The voltage source of MICBIAS when :attr:`TLV320AIC3204.micbias_mode` is set as
    :const:`MICBIAS_MODE_SOURCE`. See SOURCE_* constants for valid settings.

    :default: :const:`SOURCE_AVDD`
    """

    # Input

    _in1l_to_left_input_pos: int = _PagedRWBits(1, 2, _REG_LEFT_MICPGA_POS, 6)
    _in2l_to_left_input_pos: int = _PagedRWBits(1, 2, _REG_LEFT_MICPGA_POS, 4)
    _in3l_to_left_input_pos: int = _PagedRWBits(1, 2, _REG_LEFT_MICPGA_POS, 2)

    _cm_to_left_input_neg: int = _PagedRWBits(1, 2, _REG_LEFT_MICPGA_NEG, 6)
    _in2r_to_left_input_neg: int = _PagedRWBits(1, 2, _REG_LEFT_MICPGA_NEG, 4)
    _in3r_to_left_input_neg: int = _PagedRWBits(1, 2, _REG_LEFT_MICPGA_NEG, 2)

    _in1r_to_right_input_pos: int = _PagedRWBits(1, 2, _REG_RIGHT_MICPGA_POS, 6)
    _in2r_to_right_input_pos: int = _PagedRWBits(1, 2, _REG_RIGHT_MICPGA_POS, 4)
    _in3r_to_right_input_pos: int = _PagedRWBits(1, 2, _REG_RIGHT_MICPGA_POS, 2)

    _cm_to_right_input_neg: int = _PagedRWBits(1, 2, _REG_RIGHT_MICPGA_NEG, 6)
    _in1l_to_right_input_neg: int = _PagedRWBits(1, 2, _REG_RIGHT_MICPGA_NEG, 4)
    _in3l_to_right_input_neg: int = _PagedRWBits(1, 2, _REG_RIGHT_MICPGA_NEG, 2)

    _in1l_floating: bool = _PagedRWBit(1, _REG_FLOATING_INPUT, 7)
    _in1r_floating: bool = _PagedRWBit(1, _REG_FLOATING_INPUT, 6)
    _in2l_floating: bool = _PagedRWBit(1, _REG_FLOATING_INPUT, 5)
    _in2r_floating: bool = _PagedRWBit(1, _REG_FLOATING_INPUT, 4)
    _in3l_floating: bool = _PagedRWBit(1, _REG_FLOATING_INPUT, 3)
    _in3r_floating: bool = _PagedRWBit(1, _REG_FLOATING_INPUT, 2)

    def _update_floating(self) -> None:
        self._in1l_floating = (
            self._in1l_to_left_input_pos == _DISCONNECTED
            and self._in1l_to_right_input_neg == _DISCONNECTED
        )
        self._in1r_floating = self._in1r_to_right_input_pos == _DISCONNECTED
        self._in2l_floating = self._in2l_to_left_input_pos == _DISCONNECTED
        self._in2r_floating = (
            self._in2r_to_left_input_neg == _DISCONNECTED
            and self._in2r_to_right_input_pos == _DISCONNECTED
        )
        self._in3l_floating = (
            self._in3l_to_left_input_pos == _DISCONNECTED
            and self._in3l_to_right_input_neg == _DISCONNECTED
        )
        self._in3r_floating = (
            self._in3r_to_left_input_neg == _DISCONNECTED
            and self._in3r_to_right_input_pos == _DISCONNECTED
        )

    def connect_left_input(
        self, input: int, impedance: int = IMPEDANCE_10K, balanced: bool = False
    ) -> None:
        """Connect an input source to the left channel of the input amplifier.

        :param input: The desired input source. See INPUT_* constants for valid settings.
        :param impedance: The amount of resistance to use when connecting to the input amplifier.
            See IMPEDANCE_* for valid settings. Defaults to :const:`IMPEDANCE_10K`.
        :param balanced: Whether or not to use both channels of an input source to drive the input
            amplifier for balanced operation. Only supported with :const:`INPUT_2` and
            :const:`INPUT_3`. Defaults to `False`.
        """
        if input == INPUT_1 and balanced:
            raise ValueError("Balanced IN1 input only supported on right channel")

        self._in1l_to_left_input_pos = impedance if input == INPUT_1 else _DISCONNECTED
        self._in2l_to_left_input_pos = impedance if input == INPUT_2 else _DISCONNECTED
        self._in3l_to_left_input_pos = impedance if input == INPUT_3 else _DISCONNECTED

        self._cm_to_left_input_neg = impedance if not balanced else _DISCONNECTED
        self._in2r_to_left_input_neg = impedance if input == INPUT_2 and balanced else _DISCONNECTED
        self._in3r_to_left_input_neg = impedance if input == INPUT_3 and balanced else _DISCONNECTED

        self._update_floating()

    def connect_right_input(
        self, input: int, impedance: int = IMPEDANCE_10K, balanced: bool = False
    ) -> None:
        """Connect an input source to the right channel of the input amplifier.

        :param input: The desired input source. See INPUT_* constants for valid settings.
        :param impedance: The amount of resistance to use when connecting to the input amplifier.
            See IMPEDANCE_* for valid settings. Defaults to :const:`IMPEDANCE_10K`.
        :param balanced: Whether or not to use both channels of an input source to drive the input
            amplifier for balanced operation. Only supported with :const:`INPUT_1` and
            :const:`INPUT_3`. Defaults to `False`.
        """
        if input == INPUT_2 and balanced:
            raise ValueError("Balanced IN2 input only supported on left channel")

        self._in1r_to_right_input_pos = impedance if input == INPUT_1 else _DISCONNECTED
        self._in2r_to_right_input_pos = impedance if input == INPUT_2 else _DISCONNECTED
        self._in3r_to_right_input_pos = impedance if input == INPUT_3 else _DISCONNECTED

        self._cm_to_right_input_neg = impedance if not balanced else _DISCONNECTED
        self._in1l_to_right_input_neg = (
            impedance if input == INPUT_1 and balanced else _DISCONNECTED
        )
        self._in3l_to_right_input_neg = (
            impedance if input == INPUT_3 and balanced else _DISCONNECTED
        )

        self._update_floating()

    def connect_input(self, input: int, impedance: int = IMPEDANCE_10K) -> None:
        """Connect an input source to both channels of the input amplifier. Only supports unbalanced
        operation.

        :param input: The desired input source. See INPUT_* constants for valid settings.
        :param impedance: The amount of resistance to use when connecting to the input amplifier.
            See IMPEDANCE_* for valid settings. Defaults to :const:`IMPEDANCE_10K`.
        """
        self.connect_left_input(input, impedance)
        self.connect_right_input(input, impedance)

    _left_input_gain_disabled: bool = _PagedRWBit(1, _REG_LEFT_MICPGA_GAIN, 7)
    _left_input_gain: int = _PagedRWBits(1, 7, _REG_LEFT_MICPGA_GAIN, 0)

    @property
    def left_input_gain(self) -> float:
        """The amount of gain in decibels of the left channel of the input amplifier from 0.0 dB to
        47.5 dB in 0.5 dB increments.

        :default: 0.0 dB
        """
        return (
            min(max(self._left_input_gain, 0), 95) / 2
            if not self._left_input_gain_disabled
            else 0.0
        )

    @left_input_gain.setter
    def left_input_gain(self, value: float) -> None:
        value = min(max(round(value * 2), 0), 95)
        self._left_input_gain_disabled = value <= 0
        self._left_input_gain = value

    _right_input_gain_disabled: bool = _PagedRWBit(1, _REG_RIGHT_MICPGA_GAIN, 7)
    _right_input_gain: int = _PagedRWBits(1, 7, _REG_RIGHT_MICPGA_GAIN, 0)

    @property
    def right_input_gain(self) -> float:
        """The amount of gain in decibels of the right channel of the input amplifier from 0.0 dB to
        47.5 dB in 0.5 dB increments.

        :default: 0.0 dB
        """
        return (
            min(max(self._right_input_gain, 0), 95) / 2
            if not self._right_input_gain_disabled
            else 0.0
        )

    @right_input_gain.setter
    def right_input_gain(self, value: float) -> None:
        value = min(max(round(value * 2), 0), 95)
        self._right_input_gain_disabled = value <= 0
        self._right_input_gain = value

    @property
    def input_gain(self) -> float:
        """The amount of gain in decibels of the input amplifier from 0.0 dB to 47.5 dB in 0.5 dB
        increments.

        :default: 0.0 dB
        """
        return (self.left_input_gain + self.right_input_gain) / 2

    @input_gain.setter
    def input_gain(self, value: float) -> None:
        self.left_input_gain = value
        self.right_input_gain = value

    # Input Passthrough

    left_input_passthrough_enabled: bool = _PagedRWBit(1, _REG_OUTPUT_DRIVER_POWER, 1)
    """Whether or not the left channel of the input passthrough is powered.

    :default: `False`
    """

    right_input_passthrough_enabled: bool = _PagedRWBit(1, _REG_OUTPUT_DRIVER_POWER, 0)
    """Whether or not the right channel of the input passthrough is powered.

    :default: `False`
    """

    @property
    def input_passthrough_enabled(self) -> bool:
        """Whether or not both channels of the input passthrough are powered.

        :default: `False`
        """
        return self.left_input_passthrough_enabled or self.right_input_passthrough_enabled

    @input_passthrough_enabled.setter
    def input_passthrough_enabled(self, value: bool) -> None:
        self.left_input_passthrough_enabled = value
        self.right_input_passthrough_enabled = value

    left_input_passthrough_volume: float = _PagedVolumeRWBits(
        1, _REG_MIXER_LEFT_VOLUME, _UINT6_VOLUME_TABLE, True
    )
    """The volume of the left channel of the input passthrough from -30.1 dB to 0.0 dB. If set to a
    value below -30.1 dB, the passthrough will be muted.

    :default: 0.0 dB
    """

    right_input_passthrough_volume: float = _PagedVolumeRWBits(
        1, _REG_MIXER_RIGHT_VOLUME, _UINT6_VOLUME_TABLE, True
    )
    """The volume of the right channel of the input passthrough from -30.1 dB to 0.0 dB. If set to a
    value below -30.1 dB, the passthrough will be muted.

    :default: 0.0 dB
    """

    @property
    def input_passthrough_volume(self) -> float:
        """The volume of both channels of the input passthrough from -30.1 dB to 0.0 dB. If set to a
        value below -30.1 dB, the passthrough will be muted.

        :default: 0.0 dB
        """
        return (self.left_input_passthrough_volume + self.right_input_passthrough_volume) / 2

    @input_passthrough_volume.setter
    def input_passthrough_volume(self, value: float) -> None:
        self.left_input_passthrough_volume = value
        self.right_input_passthrough_volume = value
