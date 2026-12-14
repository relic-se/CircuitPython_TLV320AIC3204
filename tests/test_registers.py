# SPDX-FileCopyrightText: Copyright (c) 2026 Cooper Dalrymple
#
# SPDX-License-Identifier: MIT

"""Tests of what the driver writes to the registers of the codec. They run on a computer with
`pytest` from the root of the repository, with the real ``adafruit_register`` library and a
stand-in for the I2C bus that keeps the registers of each page."""

import os
import sys
import types

import pytest


class FakeCodec:
    """Stands in for ``I2CDevice``: register 0 selects the page of the other registers."""

    # Registers that do not reset to 0: the DAC and ADC processing blocks PRB_P1 and PRB_R1
    RESET_VALUES = {(0, 0x3C): 1, (0, 0x3D): 1}

    def __init__(self, i2c=None, address=None):
        self.page = 0
        self.registers = dict(self.RESET_VALUES)

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def write(self, buffer, *, start=0, end=None):
        data = bytes(buffer[start:end])
        for offset, value in enumerate(data[1:]):
            register = data[0] + offset
            if register == 0:
                self.page = value
            elif (self.page, register) == (0, 1) and value & 1:
                self.registers.clear()  # software reset
                self.registers.update(self.RESET_VALUES)
            else:
                self.registers[self.page, register] = value

    def write_then_readinto(  # noqa: PLR0913
        self, out_buffer, in_buffer, *, out_start=0, out_end=None, in_start=0, in_end=None
    ):
        register = out_buffer[out_start]
        if in_end is None:
            in_end = len(in_buffer)
        for offset, index in enumerate(range(in_start, in_end)):
            if register + offset == 0:
                in_buffer[index] = self.page
            else:
                in_buffer[index] = self.registers.get((self.page, register + offset), 0)


def _module(name, **attributes):
    module = types.ModuleType(name)
    module.__dict__.update(attributes)
    sys.modules[name] = module


# The hardware modules of CircuitPython that the driver imports
_module("digitalio", DigitalInOut=object, Direction=types.SimpleNamespace(OUTPUT=1))
_module("microcontroller", Pin=object)
_module("pwmio", PWMOut=object)
_module("busio", I2C=object)
_module("micropython", const=lambda value: value)
_module("adafruit_bus_device")
_module("adafruit_bus_device.i2c_device", I2CDevice=FakeCodec)
# Imported by circuitpython_typing.device_drivers, which adafruit_register needs for its type
# annotations on Python versions that evaluate them
_module("adafruit_bus_device.spi_device", SPIDevice=object)

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

import relic_tlv320aic3204  # noqa: E402
from relic_tlv320aic3204 import TLV320AIC3204  # noqa: E402

PAGE_0 = 0
PAGE_1 = 1
LEFT_ADC_VOLUME = 0x53
HPL_GAIN = 0x10
HPR_GAIN = 0x11
LOL_GAIN = 0x12
LOR_GAIN = 0x13
MUTE = 0x40


@pytest.fixture
def codec():
    return TLV320AIC3204(None)


def register(codec, page, address):
    return codec.i2c_device.registers.get((page, address), 0)


@pytest.mark.parametrize(
    ("name", "address"),
    (
        ("left_line_output", LOL_GAIN),
        ("right_line_output", LOR_GAIN),
        ("left_headphone_output", HPL_GAIN),
        ("right_headphone_output", HPR_GAIN),
    ),
)
@pytest.mark.parametrize("gain", (-6, -1, 0, 3, 29))
def test_output_gain(codec, name, address, gain):
    """The gain is the lower six bits of the register as a signed value. Bit 6 mutes the output."""
    setattr(codec, name + "_muted", False)
    setattr(codec, name + "_gain", gain)
    assert register(codec, PAGE_1, address) == gain & 0x3F
    assert getattr(codec, name + "_gain") == gain
    assert getattr(codec, name + "_muted") is False


@pytest.mark.parametrize("name", ("left_line_output", "left_headphone_output"))
def test_output_gain_keeps_mute(codec, name):
    setattr(codec, name + "_muted", True)
    setattr(codec, name + "_gain", -6)
    assert getattr(codec, name + "_muted") is True
    setattr(codec, name + "_gain", 6)
    assert getattr(codec, name + "_muted") is True
    setattr(codec, name + "_muted", False)
    assert getattr(codec, name + "_gain") == 6


def test_output_gain_after_negative_gain(codec):
    codec.left_line_output_muted = False
    codec.left_line_output_gain = -6
    codec.left_line_output_gain = 3
    assert register(codec, PAGE_1, LOL_GAIN) == 3
    assert codec.left_line_output_muted is False


@pytest.mark.parametrize("volume", (-12.0, -0.5, 0.0, 20.0))
def test_adc_volume(codec, volume):
    """The volume is the lower seven bits of the register in steps of 0.5 dB. Bit 7 is reserved."""
    codec.left_adc_volume = volume
    assert register(codec, PAGE_0, LEFT_ADC_VOLUME) == round(volume * 2) & 0x7F
    assert codec.left_adc_volume == volume


ADC_OSR = {0b00000000: 256, 0b00100000: 32, 0b01000000: 64, 0b10000000: 128}


@pytest.mark.parametrize("table", ("_PLL_CONFIG_BCLK", "_PLL_CONFIG_MCLK"))
def test_pll_configs(table):
    """Each clock configuration meets the limits of TI SLAA557 and has the processing budget for
    the processing blocks with filter A of up to resource class 12, such as PRB_P3.
    """
    for sample_rate, config in zip(
        relic_tlv320aic3204._SAMPLE_RATES, getattr(relic_tlv320aic3204, table)
    ):
        if config is None:
            continue
        p, r, j, d, ndac, mdac, dosr, nadc, madc, aosr = config
        aosr = ADC_OSR[aosr]
        pll_clkin = 12_000_000 if table == "_PLL_CONFIG_MCLK" else 32 * sample_rate
        # PLL_CLKIN / P within 512 kHz to 20 MHz, or 10 MHz to 20 MHz with a fractional J.D
        assert (10_000_000 if d else 512_000) <= pll_clkin / p <= 20_000_000
        assert 4 <= j <= 63
        assert 0 <= d <= 9999
        pll_clk = pll_clkin * r * (j + d / 10000) / p
        assert 80_000_000 <= pll_clk <= 103_000_000, sample_rate
        assert ndac * mdac * dosr * sample_rate == pytest.approx(pll_clk), sample_rate
        assert nadc * madc * aosr * sample_rate == pytest.approx(pll_clk), sample_rate
        assert 2_800_000 <= dosr * sample_rate <= 6_200_000, sample_rate
        assert pll_clk / (ndac * mdac) <= 6_758_000, sample_rate  # DAC_MOD_CLK
        assert pll_clk / (nadc * madc) <= 6_758_000, sample_rate  # ADC_MOD_CLK
        assert dosr % 8 == 0  # Interpolation filter A
        assert mdac * dosr / 32 >= 12, sample_rate
        assert madc * aosr / 32 >= 12, sample_rate


def test_resource_classes():
    """One entry for each processing block of SLAA557 Tables 2-7 and 2-16."""
    assert len(relic_tlv320aic3204._DAC_PRB_RESOURCE_CLASS) == 25
    assert len(relic_tlv320aic3204._ADC_PRB_RESOURCE_CLASS) == 18
    assert len(relic_tlv320aic3204._ADC_PRB_OSR) == 18


@pytest.mark.parametrize("sample_rate", (16000, 22050, 32000, 44100, 48000))
def test_processing_blocks_within_budget(codec, sample_rate):
    """Every DAC block and the ADC blocks of decimation filter A fit the clocks of every rate."""
    codec.sample_rate = sample_rate
    for block in range(1, 26):
        codec.dac_processing_block = block
        assert codec.dac_processing_block == block
    for block in range(1, 7):
        codec.adc_processing_block = block
        assert codec.adc_processing_block == block


def test_processing_block_out_of_range(codec):
    for value in (0, 26):
        with pytest.raises(ValueError):
            codec.dac_processing_block = value
    for value in (0, 19):
        with pytest.raises(ValueError):
            codec.adc_processing_block = value
    assert codec.dac_processing_block == 1
    assert codec.adc_processing_block == 1


@pytest.mark.parametrize("block", (7, 12, 13, 18))
def test_adc_processing_block_needs_oversampling_ratio(codec, block):
    """Decimation filters B and C need an ADC oversampling ratio of 64 or 32, not 128."""
    with pytest.raises(ValueError, match="oversampling ratio"):
        codec.adc_processing_block = block
    assert codec.adc_processing_block == 1


def mclk_codec(multiplier, sample_rate=44100):
    """A codec clocked directly from MCLK, with a budget of ``multiplier / 32``."""
    return TLV320AIC3204(
        None,
        mclk=object(),
        mclk_frequency=multiplier * sample_rate,
        mclk_multiplier=multiplier,
        sample_rate=sample_rate,
    )


def test_processing_block_over_budget(monkeypatch):
    monkeypatch.setattr(relic_tlv320aic3204.pwmio, "PWMOut", lambda *args, **kwargs: None)
    codec = mclk_codec(256)  # A budget of 8
    codec.dac_processing_block = 1  # Resource class 8
    with pytest.raises(ValueError, match="processing budget of 10"):
        codec.dac_processing_block = 3  # PRB_P3
    assert codec.dac_processing_block == 1
    codec.adc_processing_block = 2  # Resource class 8
    codec = mclk_codec(384)  # A budget of 12
    codec.dac_processing_block = 3


def test_sample_rate_keeps_processing_blocks_within_budget(monkeypatch):
    """A sample rate whose clocks cannot run the processing blocks is refused before any change."""
    monkeypatch.setattr(relic_tlv320aic3204.pwmio, "PWMOut", lambda *args, **kwargs: None)
    codec = mclk_codec(256)
    register = codec._mdac
    with pytest.raises(ValueError):
        codec.dac_processing_block = 2
    codec.i2c_device.registers[0, 0x3C] = 2  # PRB_P2 with resource class 12, set behind the check
    with pytest.raises(ValueError, match="PRB_P2"):
        codec.sample_rate = 48000
    assert codec.sample_rate == 44100
    assert codec._mdac == register
