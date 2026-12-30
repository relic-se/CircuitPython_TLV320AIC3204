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
        # Every write and read as ("w" or "r", page, first register, number of registers)
        self.log = []
        # Whether the filters run: a switch of the coefficient buffers then completes at once
        self.filters_running = True

    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False

    def write(self, buffer, *, start=0, end=None):
        data = bytes(buffer[start:end])
        self.log.append(("w", self.page, data[0], len(data) - 1))
        for offset, value in enumerate(data[1:]):
            register = data[0] + offset
            if register == 0:
                self.page = value
            elif (self.page, register) == (0, 1) and value & 1:
                self.registers.clear()  # software reset
                self.registers.update(self.RESET_VALUES)
            else:
                # A switch of the coefficient buffers is done at once while the filters run
                switch = self.filters_running and self.page in {8, 44} and register == 1
                self.registers[self.page, register] = value & ~1 if switch else value

    def write_then_readinto(  # noqa: PLR0913
        self, out_buffer, in_buffer, *, out_start=0, out_end=None, in_start=0, in_end=None
    ):
        register = out_buffer[out_start]
        if in_end is None:
            in_end = len(in_buffer)
        self.log.append(("r", self.page, register, in_end - in_start))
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


class Biquad:
    """Stands in for ``synthio.Biquad``, which only holds the settings of a filter. Like synthio,
    it reports an ``A`` that was not given as 0."""

    def __init__(self, mode, frequency, Q=0.7071067811865475, A=None):  # noqa: N803
        self.mode = mode
        self.frequency = frequency
        self.Q = Q
        self.A = 0.0 if A is None else A


FilterMode = types.SimpleNamespace(
    **{
        name: name
        for name in (
            "LOW_PASS",
            "HIGH_PASS",
            "BAND_PASS",
            "NOTCH",
            "LOW_SHELF",
            "HIGH_SHELF",
            "PEAKING_EQ",
        )
    }
)
_module("synthio", Biquad=Biquad, FilterMode=FilterMode)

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
    assert codec.dac_processing_block == 3
    assert codec.adc_processing_block == 2


@pytest.mark.parametrize("block", (7, 12, 13, 18))
def test_adc_processing_block_needs_oversampling_ratio(codec, block):
    """Decimation filters B and C need an ADC oversampling ratio of 64 or 32, not 128."""
    with pytest.raises(ValueError, match="oversampling ratio"):
        codec.adc_processing_block = block
    assert codec.adc_processing_block == 2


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
    assert codec.dac_processing_block == 1  # Falls back from PRB_P3 to PRB_P1, resource class 8
    assert codec.adc_processing_block == 2
    with pytest.raises(ValueError, match="processing budget of 10"):
        codec.dac_processing_block = 3  # PRB_P3
    assert codec.dac_processing_block == 1
    codec.adc_processing_block = 2  # Resource class 8
    codec = mclk_codec(384)  # A budget of 12
    assert codec.dac_processing_block == 3


def test_sample_rate_keeps_processing_blocks_within_budget(monkeypatch):
    """A sample rate whose clocks cannot run the processing blocks is refused before any change."""
    monkeypatch.setattr(relic_tlv320aic3204.pwmio, "PWMOut", lambda *args, **kwargs: None)
    codec = mclk_codec(256)
    register = codec._mdac
    with pytest.raises(ValueError):
        codec.dac_processing_block = 2
    codec.i2c_device.registers[0, 0x3C] = 2  # PRB_P2 with resource class 12, set behind the check
    codec._dac_block = 2
    with pytest.raises(ValueError, match="PRB_P2"):
        codec.sample_rate = 48000
    assert codec.sample_rate == 44100
    assert codec._mdac == register


def coefficient(codec, page, number):
    """The 24-bit coefficient Cn from the coefficient pages that begin at ``page``."""
    page += number // 30
    address = 8 + (number % 30) * 4
    value = (
        register(codec, page, address) << 16
        | register(codec, page, address + 1) << 8
        | register(codec, page, address + 2)
    )
    return value - (1 << 24) if value & 0x800000 else value


def biquad(codec, page, number):
    """N0, N1, N2, D1 and D2 of a biquad as floats."""
    return [coefficient(codec, page, number + i) / 2**23 for i in range(5)]


DAC_PAGES = (44, 62)
ADC_PAGES = (8, 26)


# Coefficients are given as (a1, a2, b0, b1, b2)
FILTER = (-0.5, 0.125, 0.25, 0.5, 0.25)
FILTER_REGISTERS = [0.25, 0.25, 0.25, 0.25, -0.125]
PASS_THROUGH = (0.0, 0.0, 1.0, 0.0, 0.0)


def count_writes(codec, monkeypatch):
    """Counts the coefficients that are written to the codec, as the register they begin at."""
    writes = []
    write = codec._write_run

    def counting(page, run, length):
        writes.extend((page, run[0] + n) for n in range(0, length - 1, 4))
        write(page, run, length)

    monkeypatch.setattr(codec, "_write_run", counting)
    return writes


def test_dac_filter_tuple(codec):
    """N1 and D1 are halved and D1 and D2 are negated. Both buffers of both channels are written."""
    codec.dac_filter = FILTER
    assert codec.dac_filter == FILTER
    assert codec._dac_filter_gain == 0.0
    for page in DAC_PAGES:
        for number in (1, 33):  # Biquad A of the left and right channels
            assert biquad(codec, page, number) == FILTER_REGISTERS
        assert coefficient(codec, page, 6) == 0x7FFFFF  # Biquad B passes through


def test_dac_filter_list(codec):
    """Biquads are configured in order and the rest pass through."""
    codec.dac_filter = [PASS_THROUGH, FILTER]
    assert codec.dac_filter == [PASS_THROUGH, FILTER]
    for page in DAC_PAGES:
        assert coefficient(codec, page, 1) == 0x7FFFFF
        for number in (6, 38):  # Biquad B of the left and right channels
            assert biquad(codec, page, number) == FILTER_REGISTERS
        assert coefficient(codec, page, 11) == 0x7FFFFF


def test_dac_filter_crosses_page(codec):
    """Biquad F of the left channel ends with C30, the first coefficient of the next page."""
    codec.dac_filter = (None, None, None, None, None, (0.0, -0.75, 0.5, 0.0, 0.0))
    assert coefficient(codec, 44, 26) == 0x400000
    assert coefficient(codec, 44, 30) == 0x600000
    assert register(codec, 45, 8) == 0x60
    assert coefficient(codec, 44, 62) == 0x600000  # Right channel


def test_dac_filter_none_passes_through(codec):
    codec.dac_filter = FILTER
    codec.dac_filter = None
    assert codec.dac_filter is None
    assert coefficient(codec, 44, 1) == 0x7FFFFF
    assert [coefficient(codec, 44, n) for n in range(2, 6)] == [0, 0, 0, 0]


def test_dac_filter_a0(codec):
    codec.dac_filter = (2.0, -1.0, 0.25, 0.5, 1.0, 0.5)
    assert biquad(codec, 44, 1) == FILTER_REGISTERS


def test_dac_filter_synthio_low_pass(codec):
    import math  # noqa: PLC0415

    codec.sample_rate = 48000
    low_pass = Biquad(FilterMode.LOW_PASS, 1000)
    codec.dac_filter = low_pass
    assert codec.dac_filter is low_pass
    w0 = 2 * math.pi * 1000 / 48000
    alpha = math.sin(w0) / (2 * 0.7071067811865475)
    a0 = 1 + alpha
    b0 = (1 - math.cos(w0)) / 2 / a0
    expected = [b0, b0, b0, math.cos(w0) / a0, -(1 - alpha) / a0]
    actual = biquad(codec, 44, 1)
    assert actual == pytest.approx(expected, abs=2**-23)
    # Unity gain at DC: (N0 + 2 * N1 + N2) / (1 - 2 * D1 - D2)
    assert (actual[0] + 2 * actual[1] + actual[2]) / (
        1 - 2 * actual[3] - actual[4]
    ) == pytest.approx(1, abs=1e-4)


LEFT_DAC_VOLUME = 0x41
RIGHT_DAC_VOLUME = 0x42
RIGHT_ADC_VOLUME = 0x54


def volume_register(codec, address, bits=8):
    """A volume register in dB."""
    value = register(codec, PAGE_0, address)
    return (value - (1 << bits) if value & (1 << (bits - 1)) else value) / 2


def test_dac_filter_synthio_boost_is_made_up(codec):
    """A 12 dB high shelf cannot be represented without scaling down the numerator. The
    attenuation, in steps of 0.5 dB, is added to the digital volume, which still reports its own
    setting.
    """
    codec.dac_volume = -6.0
    codec.dac_filter = Biquad(FilterMode.HIGH_SHELF, 4000, A=10 ** (12 / 40))
    gain = codec._dac_filter_gain
    assert gain < 0
    assert gain * 2 == round(gain * 2)
    n0, n1, n2, d1, d2 = biquad(codec, 44, 1)
    assert max(abs(n0), abs(n1), abs(n2)) <= 1
    # The gain at Nyquist: (N0 - 2 * N1 + N2) / (1 + 2 * D1 - D2)
    hf_gain_db = 20 * __import__("math").log10((n0 - 2 * n1 + n2) / (1 + 2 * d1 - d2))
    assert hf_gain_db - gain == pytest.approx(12, abs=0.1)
    assert codec.dac_volume == -6.0
    assert volume_register(codec, LEFT_DAC_VOLUME) == -6.0 - gain
    assert volume_register(codec, RIGHT_DAC_VOLUME) == -6.0 - gain
    # The overall gain of the treble is the volume plus the shelf
    assert hf_gain_db + volume_register(codec, LEFT_DAC_VOLUME) == pytest.approx(6, abs=0.1)


def test_dac_volume_with_filter(codec):
    codec.dac_filter = Biquad(FilterMode.PEAKING_EQ, 1000, Q=1, A=10 ** (6 / 40))
    gain = codec._dac_filter_gain
    assert gain < 0
    codec.left_dac_volume = -10.0
    codec.right_dac_volume = 3.0
    assert codec.left_dac_volume == -10.0
    assert codec.right_dac_volume == 3.0
    assert volume_register(codec, LEFT_DAC_VOLUME) == -10.0 - gain
    assert volume_register(codec, RIGHT_DAC_VOLUME) == 3.0 - gain
    codec.dac_volume = 24.0  # The makeup is limited by the range of the register
    assert codec.dac_volume == 24.0
    assert volume_register(codec, LEFT_DAC_VOLUME) == 24.0
    codec.dac_volume = 0.0
    codec.dac_filter = None
    assert volume_register(codec, LEFT_DAC_VOLUME) == 0.0


def test_filter_gain_adds_up(codec):
    boost = Biquad(FilterMode.HIGH_SHELF, 4000, A=10 ** (12 / 40))
    codec.dac_volume = 0.0
    codec.dac_filter = boost
    gain = codec._dac_filter_gain
    codec.dac_filter = (boost, boost)
    assert codec._dac_filter_gain == 2 * gain
    assert volume_register(codec, LEFT_DAC_VOLUME) == -2 * gain


def test_update_changes_makeup(codec):
    codec.dac_volume = 0.0
    shelf = Biquad(FilterMode.HIGH_SHELF, 4000, A=10 ** (6 / 40))
    codec.dac_filter = shelf
    before = volume_register(codec, LEFT_DAC_VOLUME)
    assert before > 0
    shelf.A = 10 ** (12 / 40)
    codec.update()
    assert volume_register(codec, LEFT_DAC_VOLUME) > before
    shelf.A = 10 ** (-6 / 40)  # A cut needs no makeup
    codec.update()
    assert volume_register(codec, LEFT_DAC_VOLUME) == 0.0


def test_adc_filter_makeup(codec):
    codec.adc_volume = 2.0
    codec.adc_filter = Biquad(FilterMode.HIGH_SHELF, 4000, A=10 ** (6 / 40))
    gain = codec._adc_filter_gain
    assert gain < 0
    assert codec.adc_volume == 2.0
    assert volume_register(codec, RIGHT_ADC_VOLUME, bits=7) == 2.0 - gain


def test_failed_filter_keeps_volume(codec):
    codec.dac_volume = 0.0
    codec.dac_filter = Biquad(FilterMode.HIGH_SHELF, 4000, A=10 ** (12 / 40))
    made_up = volume_register(codec, LEFT_DAC_VOLUME)
    codec._dac_adaptive_filtering = False
    codec.dac_enabled = True
    with pytest.raises(RuntimeError):
        codec.dac_filter = None
    assert volume_register(codec, LEFT_DAC_VOLUME) == made_up


@pytest.mark.parametrize(
    "mode",
    ("HIGH_PASS", "BAND_PASS", "NOTCH", "HIGH_SHELF", "PEAKING_EQ"),
)
def test_dac_filter_synthio_modes(codec, mode):
    codec.dac_filter = Biquad(getattr(FilterMode, mode), 2000, Q=2, A=0.5)
    assert coefficient(codec, 44, 1) != 0


def test_dac_filter_too_many(codec):
    with pytest.raises(ValueError):
        codec.dac_filter = [None] * 7  # PRB_P3 has biquads A to F
    assert codec.dac_filter is None
    codec.dac_processing_block = 7  # No biquads
    with pytest.raises(ValueError):
        codec.dac_filter = FILTER
    codec.dac_filter = None


def test_default_processing_blocks(codec):
    """PRB_P3 and PRB_R2 in place of PRB_P1 and PRB_R1, so that both have biquads."""
    assert codec.dac_processing_block == 3
    assert codec.adc_processing_block == 2


def test_adc_filter_processing_block(codec):
    with pytest.raises(ValueError):
        codec.adc_filter = [None] * 6  # PRB_R2 has biquads A to E
    codec.adc_filter = [None, None, None, None, (0.0, 0.0, 0.5, 0.0, 0.0)]
    for page in ADC_PAGES:
        assert coefficient(codec, page, 27) == 0x400000  # Biquad E of the left channel
        assert coefficient(codec, page, 59) == 0x400000  # Biquad E of the right channel
    codec.adc_filter = None
    codec.adc_processing_block = 1  # PRB_R1 has no biquads
    with pytest.raises(ValueError):
        codec.adc_filter = FILTER


def test_filter_while_running(codec):
    """The buffers are switched and the buffer that is not in use is written before and after."""
    assert register(codec, 44, 1) & 0b100  # Adaptive filtering enabled at start-up
    codec.dac_enabled = True
    codec.i2c_device.log.clear()
    codec.dac_filter = FILTER
    assert biquad(codec, 44, 1) == FILTER_REGISTERS
    assert [page for page, _, _ in coefficient_writes(codec) if page in {44, 62}] == [44, 44]


def test_filter_before_the_filters_run(codec):
    """For some time after power-up the switch waits, and the filters then start with the buffer
    that was not written. Both buffers are written so that the filter is not lost. Found on
    hardware."""
    codec.dac_enabled = True
    codec.i2c_device.filters_running = False
    codec.i2c_device.log.clear()
    codec.dac_filter = FILTER
    for page in DAC_PAGES:
        assert biquad(codec, page, 1) == FILTER_REGISTERS
    assert [page for page, _, _ in coefficient_writes(codec) if page in {44, 62}] == [44, 62, 44]
    assert register(codec, 44, 1) & 0b001  # The switch is left for when the filters start


def test_filter_while_running_without_adaptive_filtering(codec):
    codec._dac_adaptive_filtering = False
    codec.dac_enabled = True
    with pytest.raises(RuntimeError):
        codec.dac_filter = FILTER
    assert codec.dac_filter is None


def test_bad_filter(codec):
    with pytest.raises(ValueError):
        codec.dac_filter = (1, 2, 3)
    with pytest.raises(ValueError):
        codec.dac_filter = Biquad(FilterMode.LOW_PASS, 30000)
    assert codec.dac_filter is None


def test_dac_filter_firmware_coefficients(codec):
    """A ``synthio.Biquad`` that provides its own coefficients is evaluated at the codec rate."""

    class FirmwareBiquad(Biquad):
        def calculate_coefficients(self, sample_rate):
            self.sample_rate = sample_rate
            return FILTER

    codec.sample_rate = 32000
    firmware_biquad = FirmwareBiquad(FilterMode.LOW_PASS, 1000)
    codec.dac_filter = firmware_biquad
    assert firmware_biquad.sample_rate == 32000
    assert biquad(codec, 44, 1) == FILTER_REGISTERS


def test_update_applies_changes(codec):
    codec.sample_rate = 48000
    low_pass = Biquad(FilterMode.LOW_PASS, 1000)
    codec.dac_filter = low_pass
    before = biquad(codec, 44, 1)
    low_pass.frequency = 4000
    codec.update()
    after = biquad(codec, 44, 1)
    assert after != before
    assert after == biquad(codec, 44, 33) == biquad(codec, 62, 1)
    codec.dac_filter = Biquad(FilterMode.LOW_PASS, 4000)
    assert biquad(codec, 44, 1) == after


def test_update_applies_sample_rate(codec):
    codec.sample_rate = 48000
    codec.dac_filter = Biquad(FilterMode.LOW_PASS, 1000)
    before = biquad(codec, 44, 1)
    codec.sample_rate = 16000
    codec.update()
    assert biquad(codec, 44, 1) != before


def test_update_follows_block_input(codec):
    """A ``synthio.LFO`` or other block is read at its present value."""
    lfo = types.SimpleNamespace(value=1000)
    codec.sample_rate = 48000
    codec.dac_filter = Biquad(FilterMode.LOW_PASS, lfo)
    before = biquad(codec, 44, 1)
    lfo.value = 2000
    codec.update()
    assert biquad(codec, 44, 1) != before


def test_update_writes_only_changes(codec, monkeypatch):
    writes = count_writes(codec, monkeypatch)
    peaking = Biquad(FilterMode.PEAKING_EQ, 1000, A=0.5)
    codec.dac_filter = [peaking, FILTER]
    assert len(writes) == 6 * 5 * 2 * 2  # 6 biquads of 5 coefficients, 2 channels, 2 buffers
    writes.clear()
    codec.update()
    assert not writes
    peaking.A = 0.25
    codec.update()
    assert len(writes) == 5 * 2 * 2  # Only biquad A
    writes.clear()
    codec.dac_processing_block = 1
    codec.update()
    assert len(writes) == 3 * 5 * 2 * 2  # All biquads of the new processing block


def test_update_without_filters(codec, monkeypatch):
    writes = count_writes(codec, monkeypatch)
    codec.update()
    assert not writes


def test_reset_clears_filters(codec):
    codec.dac_volume = -6.0
    codec.dac_filter = FILTER
    codec.reset()
    assert codec.dac_filter is None
    assert codec._dac_filter_gain == 0.0
    assert codec.dac_volume == 0.0


@pytest.mark.parametrize("mode", ["LOW_PASS", "HIGH_PASS", "BAND_PASS", "NOTCH"])
def test_filter_without_gain_ignores_a(codec, mode):
    """synthio reports A as 0 for a filter that was made without one. Found on hardware."""
    codec.dac_filter = Biquad(getattr(FilterMode, mode), 1000)
    assert biquad(codec, 44, 1) != (0x7FFFFF, 0, 0, 0, 0)


@pytest.mark.parametrize("mode", ["PEAKING_EQ", "LOW_SHELF", "HIGH_SHELF"])
def test_filter_with_gain_needs_a(codec, mode):
    with pytest.raises(ValueError, match="A must be greater than 0"):
        codec.dac_filter = Biquad(getattr(FilterMode, mode), 1000)


def test_filter_makeup_without_log10(codec, monkeypatch):
    """CircuitPython does not provide math.log10 on every board. Found on hardware."""
    monkeypatch.delattr(relic_tlv320aic3204.math, "log10")
    codec.dac_filter = Biquad(FilterMode.HIGH_SHELF, 3000, A=10 ** (12 / 40))
    assert codec._dac_filter_gain == -10.5


def transactions(codec, kind="w"):
    """The writes (or reads) since the log was cleared, without the page selects."""
    device = getattr(codec.i2c_device, "device", codec.i2c_device)  # Also within a batch
    return [entry[1:] for entry in device.log if entry[0] == kind and entry[2] != 0]


def coefficient_writes(codec):
    """The writes to the coefficients, which begin at register 8 of their pages."""
    return [entry for entry in transactions(codec) if entry[0] >= 8 and entry[1] >= 8]


def write(codec, address, *values):
    with codec.i2c_device as i2c:
        i2c.write(bytes((address, *values)))


def test_batch_joins_writes_that_follow(codec):
    """Writes to registers that follow one another are sent as one write when the batch ends."""
    device = codec.i2c_device
    codec._page = 44
    device.log.clear()
    with codec._batch:
        write(codec, 12, 1, 2, 3, 0)
        write(codec, 16, 4, 5, 6, 0)
        write(codec, 20, 7)
        assert not device.log
    assert codec.i2c_device is device
    assert device.log == [("w", 44, 12, 9)]
    assert [register(codec, 44, 12 + i) for i in range(9)] == [1, 2, 3, 0, 4, 5, 6, 0, 7]


def test_batch_splits_writes_that_do_not_follow(codec):
    codec._page = 44
    codec.i2c_device.log.clear()
    with codec._batch:
        write(codec, 12, 1)
        write(codec, 14, 2)  # Skips a register
        write(codec, 15, 3)
        write(codec, 10, 4)  # Goes back
    assert transactions(codec) == [(44, 12, 1), (44, 14, 2), (44, 10, 1)]


def test_batch_sends_before_another_page(codec):
    """Coefficients that continue on the next page begin a new write there."""
    codec._page = 44
    codec.i2c_device.log.clear()
    with codec._batch:
        write(codec, 124, 1, 2, 3, 0)
        codec._page = 45
        write(codec, 8, 4, 5, 6, 0)
    assert codec.i2c_device.log == [("w", 44, 124, 4), ("w", 44, 0, 1), ("w", 45, 8, 4)]
    assert register(codec, 44, 124) == 1
    assert register(codec, 45, 8) == 4


def test_batch_reads_waiting_registers(codec):
    """Fields of a register that is waiting are changed without sending it in between."""
    codec.i2c_device.log.clear()
    with codec._batch:
        codec._ndac = 5
        codec._ndac_enabled = True
        assert codec._ndac == 5
        codec._mdac = 3
        codec._mdac_enabled = True
        assert not transactions(codec)
    assert transactions(codec) == [(0, 0x0B, 2)]
    assert register(codec, 0, 0x0B) == 0x85
    assert register(codec, 0, 0x0C) == 0x83
    # Each register was read once, before its first field was changed
    assert transactions(codec, "r") == [(0, 0x0B, 1), (0, 0x0C, 1)]


def test_batch_overwrites_waiting_register(codec):
    codec._page = 44
    codec.i2c_device.log.clear()
    with codec._batch:
        write(codec, 12, 1, 2)
        write(codec, 12, 9)
    assert transactions(codec) == [(44, 12, 2)]
    assert register(codec, 44, 12) == 9
    assert register(codec, 44, 13) == 2


def test_batch_nested_and_after_error(codec):
    """The outermost batch sends the writes, also when it ends with an error."""
    device = codec.i2c_device
    codec._page = 44
    device.log.clear()
    with pytest.raises(ZeroDivisionError):
        with codec._batch:
            write(codec, 12, 1)
            with codec._batch:
                write(codec, 13, 2)
            assert not device.log
            1 / 0  # noqa: B018
    assert codec.i2c_device is device
    assert device.log == [("w", 44, 12, 2)]


def test_batch_longer_than_buffer(codec):
    """A run of registers longer than the buffer is sent in parts."""
    codec._page = 46
    codec.i2c_device.log.clear()
    with codec._batch:
        for address in range(1, 128):
            write(codec, address, address)
    assert transactions(codec) == [(46, 1, 120), (46, 121, 7)]
    assert all(register(codec, 46, address) == address for address in range(1, 128))


def test_changed_biquad_is_one_write_per_channel_and_buffer(codec):
    lowpass = Biquad(FilterMode.LOW_PASS, 1000)
    codec.dac_filter = [None, lowpass]
    lowpass.frequency = 2000
    codec.i2c_device.log.clear()
    codec.update()
    # Biquad B of the left and right channels, 5 coefficients of 4 registers, in both buffers
    assert coefficient_writes(codec) == [(44, 32, 20), (45, 40, 20), (62, 32, 20), (63, 40, 20)]


def test_all_biquads_are_one_write_per_page_and_channel(codec):
    codec.i2c_device.log.clear()
    codec.dac_filter = [Biquad(FilterMode.PEAKING_EQ, 500 * (i + 1), A=0.5) for i in range(6)]
    assert coefficient_writes(codec) == [
        # Each channel continues on the next page. C31 and C32 lie between the two channels.
        (44, 12, 116),
        (45, 8, 4),
        (45, 20, 108),
        (46, 8, 12),
        (62, 12, 116),
        (63, 8, 4),
        (63, 20, 108),
        (64, 8, 12),
    ]


def test_volume_is_one_write(codec):
    """Both channels of the DAC volume fill their registers, so nothing is read either."""
    codec.i2c_device.log.clear()
    codec.dac_volume = -6.0
    assert codec.i2c_device.log == [("w", 0, 0x41, 2)]
    assert register(codec, 0, 0x41) == register(codec, 0, 0x42) == 0xF4
    codec.i2c_device.log.clear()
    codec.adc_volume = 3.0
    assert transactions(codec) == [(0, 0x53, 2)]
    assert register(codec, 0, 0x53) == register(codec, 0, 0x54) == 6


def test_sample_rate_batches_clocks(codec):
    codec.i2c_device.log.clear()
    codec.sample_rate = 48000
    writes = transactions(codec)
    assert (0, 0x04, 5) in writes  # PLL input, P and R, J and D
    assert (0, 0x0B, 4) in writes  # NDAC, MDAC and DOSR
    assert (0, 0x12, 3) in writes  # NADC, MADC and AOSR
    assert [register(codec, 0, address) for address in range(0x04, 0x09)] == [
        0x07,  # BCLK to the PLL, the PLL to the codec
        0x91,  # PLL powered, P = 1, R = 1
        60,
        0,
        0,
    ]
    assert [register(codec, 0, address) for address in range(0x0B, 0x0F)] == [0x85, 0x83, 0, 128]
    assert [register(codec, 0, address) for address in range(0x12, 0x15)] == [0x85, 0x83, 128]


def test_update_without_changes_does_not_use_the_bus(codec, monkeypatch):
    lfo = types.SimpleNamespace(value=1000.0)
    codec.dac_filter = [Biquad(FilterMode.LOW_PASS, lfo), FILTER]
    codec.adc_filter = Biquad(FilterMode.HIGH_PASS, 100)
    calculated = []
    calculate = relic_tlv320aic3204._biquad_coefficients

    def counting(biquad, sample_rate, out):
        calculated.append(biquad)
        calculate(biquad, sample_rate, out)

    monkeypatch.setattr(relic_tlv320aic3204, "_biquad_coefficients", counting)
    codec.i2c_device.log.clear()
    codec.update()
    assert not codec.i2c_device.log
    assert not calculated
    lfo.value = 1200.0
    codec.update()
    assert calculated == [codec.dac_filter[0]]  # Only the biquad that changed is calculated


def test_processing_block_is_remembered(codec):
    codec.dac_processing_block = 1
    codec.i2c_device.log.clear()
    assert codec.dac_processing_block == 1
    assert codec.adc_processing_block == 2
    assert not codec.i2c_device.log
    codec.reset()
    assert codec.dac_processing_block == 1
    assert codec.adc_processing_block == 1


def test_update_follows_coefficients_in_a_list(codec, monkeypatch):
    """Coefficients given as a list can be changed in place. An equal filter is not written."""
    coefficients = list(FILTER)
    codec.dac_filter = [coefficients]
    writes = count_writes(codec, monkeypatch)
    codec.update()
    codec.dac_filter = [tuple(coefficients)]
    codec.dac_filter = [coefficients]
    assert not writes
    coefficients[2] = 0.5
    codec.update()
    assert len(writes) == 5 * 2 * 2
    assert biquad(codec, 44, 1)[0] == 0.5


def test_failed_filter_is_not_written_later(codec, monkeypatch):
    """After a filter was refused, the driver still knows what the codec holds."""
    codec.dac_filter = FILTER
    writes = count_writes(codec, monkeypatch)
    with pytest.raises(ValueError):
        codec.dac_filter = [FILTER, Biquad(FilterMode.LOW_PASS, 30000)]
    with pytest.raises(ValueError):
        codec.dac_filter = [PASS_THROUGH, (1, 2, 3)]
    codec.update()
    assert not writes
    assert codec.dac_filter == FILTER
    codec.dac_filter = PASS_THROUGH
    assert len(writes) == 5 * 2 * 2
    assert coefficient(codec, 44, 1) == 0x7FFFFF


def test_update_does_not_use_the_heap_for_its_state(codec):
    """The lists that hold the state of the filters are changed in place."""
    lfo = types.SimpleNamespace(value=1000.0)
    codec.dac_filter = Biquad(FilterMode.LOW_PASS, lfo)
    state = codec._dac_filters
    lists = [id(x) for x in vars(state).values() if isinstance(x, (list, bytearray))]
    assert len(lists) == 10
    lfo.value = 2000.0
    codec.update()
    assert codec._dac_filters is state
    assert [id(x) for x in vars(state).values() if isinstance(x, (list, bytearray))] == lists
