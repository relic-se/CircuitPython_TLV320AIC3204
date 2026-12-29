# SPDX-FileCopyrightText: 2017 Scott Shawcroft, written for Adafruit Industries
# SPDX-FileCopyrightText: Copyright (c) 2026 Cooper Dalrymple
#
# SPDX-License-Identifier: Unlicense

import array

import audiobusio
import board
import busio
import synthio

from relic_tlv320aic3204 import TLV320AIC3204

# Initialize codec
# The codec supports I2C fast mode. At 400 kHz the filter can be updated about twice as often.
i2c = busio.I2C(board.SCL, board.SDA, frequency=400_000)
codec = TLV320AIC3204(
    i2c=i2c, mclk=board.GP17, rst=board.GP16
)  # defaults to 16 bit, 44.1khz sample rate
audio = audiobusio.I2SOut(board.GP18, board.GP19, board.GP20)

# Setup DAC Output
codec.dac_volume = 0.0  # dB
codec.dac_enabled = True
codec.dac_muted = False

# Line Output
codec.dac_to_line_output = True
codec.line_output_enabled = True
codec.line_output_muted = False

# Headphone Output
# codec.dac_to_headphone_output = True
# codec.headphone_output_enabled = True
# codec.headphone_output_muted = False

# Play a sawtooth wave, which has plenty of harmonics for the filter to remove. It is kept well
# below full scale to leave room for the resonance of the filter.
sawtooth = array.array("h", [i * 16000 // 255 - 8000 for i in range(256)])
synth = synthio.Synthesizer(sample_rate=codec.sample_rate, waveform=sawtooth)
audio.play(synth)
synth.press(synthio.Note(frequency=110))

# Sweep the frequency of a low-pass filter between 200 Hz and 2800 Hz. An LFO only advances while
# a synthesizer runs it, so it is added to the blocks of the synthesizer.
lfo = synthio.LFO(rate=0.25, offset=1500, scale=1300)
synth.blocks.append(lfo)

# The filter runs in the codec and does not take any time of the microcontroller
codec.dac_filter = synthio.Biquad(synthio.FilterMode.LOW_PASS, lfo, Q=1.5)

# Or a fixed equalizer of up to 6 filters in series. A is the gain as 10 ** (dB / 40).
# codec.dac_filter = [
#     synthio.Biquad(synthio.FilterMode.LOW_SHELF, 200, A=10 ** (6 / 40)),  # +6 dB of bass
#     synthio.Biquad(synthio.FilterMode.PEAKING_EQ, 1000, Q=2.0, A=10 ** (-4 / 40)),  # -4 dB
#     synthio.Biquad(synthio.FilterMode.HIGH_SHELF, 4000, A=10 ** (3 / 40)),  # +3 dB of treble
# ]

while True:
    # Write the filter to the codec again whenever the LFO has moved it
    codec.update()
