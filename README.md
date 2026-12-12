# PiScope – pulse-timing oscilloscope for Raspberry Pi

A small PyQt5/pyqtgraph "oscilloscope" for a Raspberry Pi Zero 2 W. It measures
**analog pulse widths, periods and peak values** on up to four traces from an

| ADC | Resolution | Interface | Rate (total, shared by enabled traces) |
|---|---|---|---|
| ADS1115 | 16-bit | I2C | 860 S/s with 1 trace; ~650 S/s total with 2–4 (mux cycling) |
| MCP3008 | 10-bit | SPI | ~30–40 kS/s (estimate, depends on SPI clock) |
| MCP3208 | 12-bit | SPI | same protocol as MCP3008 |
| Simulator | – | – | test the GUI without hardware |

![Overlay view](docs/overlay.png)

## Features
- Up to 4 traces, each with its own input (single-ended or differential), polarity,
  level, hysteresis and scale factor. **A trace that is off is not read**, so the
  remaining traces get the whole sample rate.
- Continuous mode (rolling or edge-locked display, running statistics) and
  single-shot mode (pre-trigger, selectable trigger source, Force trigger).
- Overlay or separate plots, a pulse "logic lane" per trace, draggable level lines.
- Hover crosshair with dashed lines and values. The horizontal line snaps to the
  trace selected in the statistics tabs (free cursor on *Summary*).
- Statistics per trace plus a summary table, histogram of width/period/peak,
  pulse list, CSV export of pulses and waveforms.
- Acquisition runs in its own process pinned to the last CPU core. Every sample
  is timestamped; edges are linearly interpolated, and edges that fall in a data
  gap are flagged.

## Sample rate vs. number of traces

The ADCs have one converter behind an input multiplexer, so traces are sampled
one after another (round robin), not simultaneously.

| Traces on | ADS1115 / trace | MCP3008 @ 1.35 MHz / trace | MCP3008 @ ~2 MHz / trace |
|---|---|---|---|
| 1 | 860 S/s | ~33 kS/s | ~42 kS/s |
| 2 | ~330 S/s | ~17 kS/s | ~21 kS/s |
| 3 | ~220 S/s | ~11 kS/s | ~14 kS/s |
| 4 | ~165 S/s | ~8 kS/s | ~10 kS/s |

These are estimates; the status bar shows the measured rate.

## Install (Raspberry Pi OS Bookworm)

```bash
sudo raspi-config nonint do_i2c 0
sudo raspi-config nonint do_spi 0
sudo apt install python3-numpy python3-pyqt5 python3-pyqtgraph python3-lgpio python3-smbus2
# if python3-smbus2 is not available:  pip install --break-system-packages smbus2
```

For the ADS1115, raise the I2C clock: add `dtparam=i2c_arm_baudrate=400000` to
`/boot/firmware/config.txt` and reboot.

## Run

```bash
python3 pulsescope.py                    # ADS1115, window maximised
python3 pulsescope.py --adc MCP3008
python3 pulsescope.py --adc SIM --run    # simulator, starts immediately
python3 pulsescope.py --windowed
```

Space = Run/Stop (continuous) or Arm/Cancel (single shot).

## Hardware notes
- **MCP3008 at 3.3 V** (from the Pi's 3.3 V pin is fine). Do not power it from
  5 V without level shifting: its DOUT would drive 5 V into the Pi, and the Pi's
  3.3 V outputs are below the chip's 5 V input-high threshold.
- Set **Vref** in the GUI to the measured rail voltage. Put 100 nF + 10 µF at
  VDD and VREF; an optional 10 Ω series resistor before VREF's 10 µF filters Pi noise.
- MCP3008 differential inputs are *pseudo*-differential: IN− must stay within
  ±100 mV of ground and negative differences read as 0. ADS1115 differential
  inputs are true differential (signed).
- ADS1115: wire **ALERT/RDY** to a GPIO and enter it in the GUI for exact
  860 S/s timestamps when one trace is enabled.

## Tests

```bash
python3 -m pytest tests/      # no hardware needed
```
