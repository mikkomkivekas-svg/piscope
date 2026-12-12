#!/usr/bin/env python3
"""
PulseScope v2 - multi-channel analog pulse-timing "oscilloscope" for Raspberry Pi (Zero 2 W)

Converters
  * ADS1115  - 16-bit, I2C. 1 trace: continuous 860 SPS. 2-4 traces: the input
               multiplexer is cycled with single-shot conversions (~650 S/s total).
  * MCP3008  - 10-bit, SPI, single-ended or pseudo-differential, tens of kS/s total.
  * MCP3208  - 12-bit version of the same protocol.
  * Simulator - four different pulse trains, no hardware needed.

Up to 4 traces. Each trace can be switched off; a trace that is off is not
read at all, so the remaining traces get the full sample rate. The ADC is
multiplexed, so traces are sampled one after another (round robin), never
simultaneously; every sample has its own timestamp.

Setup on Raspberry Pi OS (Bookworm):
    sudo raspi-config nonint do_i2c 0
    sudo raspi-config nonint do_spi 0
    sudo apt install python3-numpy python3-pyqt5 python3-pyqtgraph python3-lgpio python3-smbus2
    # (if python3-smbus2 is not found:  pip install --break-system-packages smbus2)
    # Faster I2C for the ADS1115 - add to /boot/firmware/config.txt and reboot:
    #     dtparam=i2c_arm_baudrate=400000

Run:
    python3 pulsescope.py                    # ADS1115, opens maximised
    python3 pulsescope.py --adc MCP3008
    python3 pulsescope.py --adc SIM --run    # simulator, starts immediately
    python3 pulsescope.py --windowed         # normal window instead of maximised

Keys: Space = Run/Stop (continuous) or Arm/Cancel (single shot)
"""

import argparse
import csv
import ctypes
import math
import multiprocessing as mp
import os
import queue
import sys
import time
import traceback
from collections import deque
from dataclasses import dataclass, asdict, field
from itertools import islice

import numpy as np

CHUNK_S = 0.02          # the acquisition process ships data to the GUI in ~20 ms chunks
MAX_TRACES = 4

ADS_INPUTS = ["A0", "A1", "A2", "A3", "A0-A1", "A0-A3", "A1-A3", "A2-A3"]
MCP_INPUTS = [f"CH{i}" for i in range(8)] + \
             [f"CH{a}-CH{b}" for m in range(4) for (a, b) in ((2 * m, 2 * m + 1), (2 * m + 1, 2 * m))]


# =============================================================================
# Configuration and rate estimates
# =============================================================================
@dataclass
class AcqConfig:
    adc: str = "ADS1115"                 # ADS1115 | MCP3008 | MCP3208 | SIM
    trace_ids: list = field(default_factory=lambda: [0])
    inputs: list = field(default_factory=lambda: ["A0"])
    scales: list = field(default_factory=lambda: [1.0])
    # ADS1115
    ads_bus: int = 1
    ads_addr: int = 0x48
    ads_fs: float = 4.096                # PGA full scale (V), shared by all traces
    ads_rdy_gpio: int = -1               # BCM pin wired to ALERT/RDY (1-trace mode); -1 = polling
    # MCP3008 / MCP3208
    spi_bus: int = 0
    spi_dev: int = 0
    spi_hz: int = 1_350_000
    mcp_vref: float = 3.3
    mcp_block: int = 500                 # conversions per ioctl (kernel limit 511)
    # Simulator
    sim_rate: float = 50_000.0           # total samples/s over all traces


ADS_OVERHEAD_S = 0.35e-3   # I2C start + poll + read per multiplexed conversion @ 400 kHz (estimate)
SPI_CS_GAP_S = 12e-6       # kernel per-conversion overhead: ~10 us default CS-change delay + setup


def estimate_rate(adc, n_traces, spi_hz=1.35e6, sim_rate=50_000.0):
    """Expected (total, per-trace) sample rates in S/s. The real values are measured while running."""
    if n_traces < 1:
        return 0.0, 0.0
    if adc == "ADS1115":
        total = 860.0 if n_traces == 1 else 1.0 / (1.0 / 860 + ADS_OVERHEAD_S)
    elif adc in ("MCP3008", "MCP3208"):
        total = 1.0 / (24.0 / spi_hz + SPI_CS_GAP_S)
    else:
        total = float(sim_rate)
    return total, total / n_traces


def mcp_command(adc, inp):
    """3-byte SPI command for an MCP3008/MCP3208 input ('CH3' or pseudo-differential 'CH0-CH1')."""
    if "-" in inp:
        a, b = (int(x.upper().replace("CH", "")) for x in inp.split("-"))
        if a // 2 != b // 2 or a == b:
            raise ValueError(f"invalid differential pair {inp}")
        sgl, ch = 0, a                    # D2..D0 = number of the IN+ channel
    else:
        sgl, ch = 1, int(inp.upper().replace("CH", ""))
    if adc == "MCP3008":
        return (0x01, (sgl << 7) | (ch << 4), 0x00)
    return (0x04 | (sgl << 1) | (ch >> 2), (ch & 0x03) << 6, 0x00)


# =============================================================================
# ADC backends (acquisition process)
#   read() -> (t float64 [perf_counter s], v float [V], trace_id int8) or None
# =============================================================================
class ADS1115Backend:
    MUX = {"A0-A1": 0b000, "A0-A3": 0b001, "A1-A3": 0b010, "A2-A3": 0b011,
           "A0": 0b100, "A1": 0b101, "A2": 0b110, "A3": 0b111}
    PGA = {6.144: 0, 4.096: 1, 2.048: 2, 1.024: 3, 0.512: 4, 0.256: 5}

    def __init__(self, cfg: AcqConfig):
        self.cfg = cfg
        self.fs = min(self.PGA, key=lambda k: abs(k - cfg.ads_fs))
        self.k = self.fs / 32768.0
        self.ids = list(cfg.trace_ids)
        self.scales = list(cfg.scales)
        self.multi = len(self.ids) > 1
        self.bus = self.cb = self.h = None

    def describe(self):
        c = self.cfg
        ins = ", ".join(f"T{i + 1}={x}" for i, x in zip(self.ids, c.inputs))
        if self.multi:
            how = "mux cycled, single-shot conversions"
        elif c.ads_rdy_gpio >= 0:
            how = f"continuous 860 SPS, RDY on GPIO{c.ads_rdy_gpio}"
        else:
            how = "continuous 860 SPS, polled (wire ALERT/RDY for exact timing)"
        return f"ADS1115 0x{c.ads_addr:02X} ±{self.fs:g} V  [{ins}]  {how}"

    def _wr(self, reg, val):
        self.bus.i2c_rdwr(self._msg.write(self.cfg.ads_addr, [reg, (val >> 8) & 0xFF, val & 0xFF]))

    def _read_reg(self, reg):
        w = self._msg.write(self.cfg.ads_addr, [reg])
        r = self._msg.read(self.cfg.ads_addr, 2)
        self.bus.i2c_rdwr(w, r)
        hi, lo = list(r)
        return (hi << 8) | lo

    def _read_conv_fast(self):        # pointer already at the conversion register
        m = self._msg.read(self.cfg.ads_addr, 2)
        self.bus.i2c_rdwr(m)
        hi, lo = list(m)
        r = (hi << 8) | lo
        return r - 65536 if r & 0x8000 else r

    def open(self):
        from smbus2 import SMBus, i2c_msg
        self._msg = i2c_msg
        c = self.cfg
        self.bus = SMBus(c.ads_bus)
        pga = self.PGA[self.fs] << 9
        if self.multi:
            # single-shot (MODE=1), DR=860, comparator off, OS=1 starts a conversion
            self.words = [0x8000 | (self.MUX[x] << 12) | pga | (1 << 8) | (0b111 << 5) | 0b11
                          for x in c.inputs]
            self.j = 0
            return
        use_rdy = c.ads_rdy_gpio >= 0
        word = (self.MUX[c.inputs[0]] << 12) | pga | (0b111 << 5) | (0b00 if use_rdy else 0b11)
        if use_rdy:
            self._wr(0x02, 0x0000)        # Lo_thresh MSB=0 and Hi_thresh MSB=1 -> RDY mode
            self._wr(0x03, 0x8000)
        self._wr(0x01, word)
        self.bus.i2c_rdwr(i2c_msg.write(c.ads_addr, [0x00]))
        self.next_t = None
        if use_rdy:
            import threading
            import lgpio
            self._lgpio = lgpio
            self._lock = threading.Lock()
            self._ticks, self._raws = [], []
            self.tick0 = None
            self.h = lgpio.gpiochip_open(0)
            lgpio.gpio_claim_alert(self.h, c.ads_rdy_gpio, lgpio.FALLING_EDGE, lgpio.SET_PULL_UP)
            self.cb = lgpio.callback(self.h, c.ads_rdy_gpio, lgpio.FALLING_EDGE, self._on_rdy)

    def _on_rdy(self, chip, gpio, level, tick):
        if level != 0:
            return
        try:
            raw = self._read_conv_fast()
        except OSError:
            return
        with self._lock:
            self._ticks.append(tick)
            self._raws.append(raw)

    def read(self):
        if self.multi:
            return self._read_multi()
        tid, sc = self.ids[0], self.scales[0]
        if self.cb is not None:
            time.sleep(CHUNK_S)
            with self._lock:
                ticks, raws = self._ticks, self._raws
                self._ticks, self._raws = [], []
            if not ticks:
                return None
            tk = np.asarray(ticks, dtype=np.int64)
            if self.tick0 is None:
                self.tick0, self.pc0 = int(tk[0]), time.perf_counter()
            t = self.pc0 + (tk - self.tick0) * 1e-9
            return t, np.asarray(raws, float) * self.k * sc, np.full(t.size, tid, np.int8)
        period = 1.0 / 860
        n = max(1, int(CHUNK_S / period))
        t, r = np.empty(n), np.empty(n)
        for i in range(n):
            now = time.perf_counter()
            if self.next_t is None or now - self.next_t > 0.05:
                self.next_t = now
            if self.next_t > now:
                time.sleep(self.next_t - now)
            r[i] = self._read_conv_fast()
            t[i] = time.perf_counter()
            self.next_t += period
        return t, r * self.k * sc, np.full(n, tid, np.int8)

    def _read_multi(self):
        tl, vl, cl = [], [], []
        t_end = time.perf_counter() + CHUNK_S
        while time.perf_counter() < t_end:
            j = self.j
            self.j = (j + 1) % len(self.words)
            self._wr(0x01, self.words[j])           # start conversion on input j
            ts = time.perf_counter()
            time.sleep(0.9 / 860)                   # oscillator is ±10 %, so poll the rest
            while not (self._read_reg(0x01) & 0x8000):
                if time.perf_counter() - ts > 0.02:
                    raise TimeoutError("ADS1115 conversion did not finish")
            raw = self._read_reg(0x00)
            raw = raw - 65536 if raw & 0x8000 else raw
            tl.append(ts + 0.5 / 860)               # middle of the conversion
            vl.append(raw * self.k * self.scales[j])
            cl.append(self.ids[j])
        return np.array(tl), np.array(vl), np.array(cl, np.int8)

    def close(self):
        try:
            if self.cb is not None:
                self.cb.cancel()
                self._lgpio.gpio_free(self.h, self.cfg.ads_rdy_gpio)
                self._lgpio.gpiochip_close(self.h)
        except Exception:
            pass
        try:
            if self.bus is not None:
                self._wr(0x01, 0x8583)              # power-on default: single-shot, powered down
                self.bus.close()
        except Exception:
            pass


class SpiIocTransfer(ctypes.Structure):
    """struct spi_ioc_transfer from <linux/spi/spidev.h> (32 bytes)."""
    _fields_ = [("tx_buf", ctypes.c_uint64), ("rx_buf", ctypes.c_uint64),
                ("len", ctypes.c_uint32), ("speed_hz", ctypes.c_uint32),
                ("delay_usecs", ctypes.c_uint16), ("bits_per_word", ctypes.c_uint8),
                ("cs_change", ctypes.c_uint8), ("tx_nbits", ctypes.c_uint8),
                ("rx_nbits", ctypes.c_uint8), ("word_delay_usecs", ctypes.c_uint8),
                ("pad", ctypes.c_uint8)]


def _spi_iow(nr, size):
    return (1 << 30) | (size << 16) | (ord("k") << 8) | nr


class MCP3x08Backend:
    """One ioctl = up to 511 separate 3-byte conversions with CS toggled between
    them, cycling through the enabled inputs. Python runs once per burst; samples
    are assumed evenly spaced inside a burst, and the pause between bursts shows
    up as a data gap (edges falling in it are flagged)."""

    def __init__(self, cfg: AcqConfig):
        self.cfg = cfg
        self.bits = 10 if cfg.adc == "MCP3008" else 12
        self.ids = list(cfg.trace_ids)
        m = len(self.ids)
        self.n = max(m, (min(511, int(cfg.mcp_block)) // m) * m)
        self.cmds = [mcp_command(cfg.adc, x) for x in cfg.inputs]
        self.fd = None

    def describe(self):
        c = self.cfg
        ins = ", ".join(f"T{i + 1}={x}" for i, x in zip(self.ids, c.inputs))
        return (f"{c.adc} Vref {c.mcp_vref:g} V  [{ins}]  /dev/spidev{c.spi_bus}.{c.spi_dev} "
                f"@ {c.spi_hz / 1e6:.2f} MHz, {self.n} conv/burst")

    def open(self):
        import fcntl
        import struct
        self._ioctl = fcntl.ioctl
        c = self.cfg
        self.fd = os.open(f"/dev/spidev{c.spi_bus}.{c.spi_dev}", os.O_RDWR)
        fcntl.ioctl(self.fd, _spi_iow(1, 1), struct.pack("B", 0))          # SPI mode 0
        fcntl.ioctl(self.fd, _spi_iow(3, 1), struct.pack("B", 8))          # 8 bits/word
        fcntl.ioctl(self.fd, _spi_iow(4, 4), struct.pack("I", c.spi_hz))
        n, m = self.n, len(self.ids)
        pattern = [b for i in range(n) for b in self.cmds[i % m]]
        self.tx = (ctypes.c_uint8 * (3 * n))(*pattern)
        self.rx = (ctypes.c_uint8 * (3 * n))()
        self.xfer = (SpiIocTransfer * n)()
        tx0, rx0 = ctypes.addressof(self.tx), ctypes.addressof(self.rx)
        for i in range(n):
            x = self.xfer[i]
            x.tx_buf, x.rx_buf, x.len = tx0 + 3 * i, rx0 + 3 * i, 3
            x.speed_hz, x.bits_per_word = c.spi_hz, 8
            x.cs_change = 1 if i < n - 1 else 0
        self.req = _spi_iow(0, n * ctypes.sizeof(SpiIocTransfer))
        self.rxv = np.frombuffer(self.rx, dtype=np.uint8).reshape(n, 3)
        self.frac = (np.arange(n) + 0.5) / n
        self.ch = np.tile(np.array(self.ids, np.int8), n // m)
        self.kv = np.tile(np.array(c.scales, float), n // m) * c.mcp_vref / (1 << self.bits)
        self.mask = 0x03 if self.bits == 10 else 0x0F

    def read(self):
        t0 = time.perf_counter()
        self._ioctl(self.fd, self.req, self.xfer)
        t1 = time.perf_counter()
        r = self.rxv.astype(np.uint16)
        raw = ((r[:, 1] & self.mask) << 8) | r[:, 2]
        return t0 + self.frac * (t1 - t0), raw * self.kv, self.ch

    def close(self):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None


class SimBackend:
    """Four different pulse trains (one per trace), round-robin sampled."""
    PROFILES = [  # width, width sigma, period min, period max, amplitude
        (2.0e-3, 0.10e-3, 6e-3, 14e-3, 2.0),
        (1.0e-3, 0.05e-3, 3e-3, 5e-3, 1.5),
        (0.5e-3, 0.03e-3, 2e-3, 9e-3, 1.0),
        (3.0e-3, 0.20e-3, 10e-3, 20e-3, 2.5)]

    def __init__(self, cfg: AcqConfig):
        self.cfg = cfg
        self.ids = list(cfg.trace_ids)
        m = len(self.ids)
        self.rate = float(cfg.sim_rate)
        self.n = max(m, (int(self.rate * 0.01) // m) * m)

    def describe(self):
        return f"Simulator, {self.rate:g} S/s total over {len(self.ids)} trace(s)"

    def open(self):
        self.rng = np.random.default_rng()
        self.t_next = time.perf_counter()
        self.state = {i: [deque(), self.t_next] for i in self.ids}

    def _wave(self, tid, t):
        w0, ws, pmin, pmax, amp = self.PROFILES[tid % 4]
        pulses, _ = st = self.state[tid]
        while st[1] < t[-1] + 0.03:
            s = st[1] + self.rng.uniform(pmin, pmax)
            pulses.append((s, s + max(5e-5, self.rng.normal(w0, ws)), self.rng.normal(amp, 0.03)))
            st[1] = s
        tau = 20e-6
        v = self.rng.normal(0.05, 0.02, t.size)
        for s, e, a in pulses:
            if s > t[-1]:
                break
            on = (t >= s) & (t < e)
            v[on] += a * (1 - np.exp(-(t[on] - s) / tau))
            off = (t >= e) & (t < e + 10 * tau)
            v[off] += a * (1 - np.exp(-(e - s) / tau)) * np.exp(-(t[off] - e) / tau)
        while pulses and pulses[0][1] + 10 * tau < t[0]:
            pulses.popleft()
        return v

    def read(self):
        dt, n, m = 1.0 / self.rate, self.n, len(self.ids)
        wait = self.t_next + n * dt - time.perf_counter()
        if wait > 0:
            time.sleep(wait)
        t = self.t_next + np.arange(n) * dt
        self.t_next += n * dt
        v = np.empty(n)
        ch = np.tile(np.array(self.ids, np.int8), n // m)
        for j, tid in enumerate(self.ids):
            v[j::m] = self._wave(tid, t[j::m]) * self.cfg.scales[j]
        return t, v, ch

    def close(self):
        pass


def make_backend(cfg: AcqConfig):
    if cfg.adc == "ADS1115":
        return ADS1115Backend(cfg)
    if cfg.adc in ("MCP3008", "MCP3208"):
        return MCP3x08Backend(cfg)
    return SimBackend(cfg)


def worker_main(cmd_q, out_q):
    """Acquisition process. Commands: ('start', sid, cfg_dict), ('stop',), ('quit',)."""
    try:
        n = os.cpu_count() or 1
        if n > 1:
            os.sched_setaffinity(0, {n - 1})
    except Exception:
        pass
    try:
        os.nice(-10)
    except Exception:
        pass
    backend, sid, dropped = None, None, 0

    def close():
        nonlocal backend
        if backend is not None:
            try:
                backend.close()
            except Exception:
                pass
        backend = None

    while True:
        try:
            cmd = cmd_q.get(timeout=0.1) if backend is None else cmd_q.get_nowait()
        except queue.Empty:
            cmd = None
        if cmd is not None:
            close()
            if cmd[0] == "quit":
                break
            if cmd[0] == "start":
                sid, dropped = cmd[1], 0
                try:
                    backend = make_backend(AcqConfig(**cmd[2]))
                    backend.open()
                    out_q.put(("info", sid, backend.describe()), timeout=1)
                except Exception as e:
                    close()
                    out_q.put(("error", sid, f"{type(e).__name__}: {e}"), timeout=1)
            continue
        if backend is None:
            continue
        try:
            ts, vs, cs = [], [], []
            t_end = time.perf_counter() + CHUNK_S
            while time.perf_counter() < t_end:
                r = backend.read()
                if r is not None:
                    ts.append(r[0])
                    vs.append(r[1])
                    cs.append(r[2])
            if ts:
                msg = ("data", sid, np.concatenate(ts), np.concatenate(vs).astype(np.float32),
                       np.concatenate(cs), dropped)
                try:
                    out_q.put_nowait(msg)
                except queue.Full:
                    dropped += len(msg[2])
        except Exception as e:
            close()
            out_q.put(("error", sid, f"{type(e).__name__}: {e}\n{traceback.format_exc(limit=3)}"),
                      timeout=1)


# =============================================================================
# Pulse detection
# =============================================================================
class PulseDetector:
    """Streaming hysteresis edge detector with sub-sample edge interpolation.

    A pulse starts when the signal goes past level + hyst/2 (positive polarity)
    and ends when it returns past level - hyst/2. Edge times are interpolated
    crossings of `level`. Output tuples:
        (start, end, width, period, peak, gap_flag)
    gap_flag: an edge fell between samples more than 3x the normal spacing
    apart, so its time is uncertain.
    """
    TAIL = 512

    def __init__(self, level=1.0, hyst=0.05, polarity=1, min_width=0.0):
        self.level, self.hyst = float(level), abs(float(hyst))
        self.polarity, self.min_width = (1 if polarity >= 0 else -1), float(min_width)
        self.reset()

    def reset(self):
        self.state = -1
        self.tail_t = np.empty(0)
        self.tail_v = np.empty(0)
        self.start = None
        self.start_flag = False
        self.peak = -np.inf
        self.last_start = None
        self.dt_nom = None
        self.rise_times = []
        self.end_times = []

    def _cross(self, T, V, i, rising, L):
        k = i
        if rising:
            while k > 0 and V[k - 1] >= L:
                k -= 1
        else:
            while k > 0 and V[k - 1] < L:
                k -= 1
        if k == 0:
            return float(T[i]), True
        t0, t1, v0, v1 = T[k - 1], T[k], V[k - 1], V[k]
        frac = (L - v0) / (v1 - v0) if v1 != v0 else 0.5
        flag = self.dt_nom is not None and (t1 - t0) > 3 * self.dt_nom
        return float(t0 + frac * (t1 - t0)), bool(flag)

    def process(self, t, v):
        self.rise_times = []          # pulse-start edges (rising for positive polarity)
        self.end_times = []           # pulse-end edges
        t = np.asarray(t, dtype=float)
        if t.size == 0:
            return []
        p = self.polarity
        vw = np.asarray(v, dtype=float) * p
        L = self.level * p
        up, lo = L + self.hyst / 2, L - self.hyst / 2
        nt = self.tail_t.size
        T = np.concatenate([self.tail_t, t])
        V = np.concatenate([self.tail_v, vw])
        if T.size > 2:
            med = float(np.median(np.diff(T[-4096:])))
            if med > 0:
                self.dt_nom = med if self.dt_nom is None else 0.9 * self.dt_nom + 0.1 * med
        dec = np.full(t.size, -1, dtype=np.int8)
        dec[vw > up] = 1
        dec[vw < lo] = 0
        idx = np.maximum.accumulate(np.where(dec >= 0, np.arange(t.size), -1))
        st = np.where(idx >= 0, dec[np.maximum(idx, 0)], self.state).astype(np.int8)
        prev = np.empty_like(st)
        prev[0] = self.state
        prev[1:] = st[:-1]
        rises = np.nonzero((st == 1) & (prev == 0))[0]
        falls = np.nonzero((st == 0) & (prev == 1))[0]
        events = sorted([(int(i), 1) for i in rises] + [(int(i), 0) for i in falls])
        out = []
        seg = nt
        for il, kind in events:
            i = il + nt
            if kind == 1:
                tc, fl = self._cross(T, V, i, True, L)
                self.start, self.start_flag, self.peak, seg = tc, fl, -np.inf, i
                self.rise_times.append(tc)
            else:
                tc, fl = self._cross(T, V, i, False, L)
                self.end_times.append(tc)
                if self.start is None:
                    continue
                pk = max(self.peak, float(V[seg:i].max()) if i > seg else -np.inf)
                width = tc - self.start
                if width >= self.min_width:
                    per = self.start - self.last_start if self.last_start is not None else np.nan
                    out.append((self.start, tc, width, per, pk * p, self.start_flag or fl))
                    self.last_start = self.start
                self.start, self.peak = None, -np.inf
        if self.start is not None and seg < T.size:
            self.peak = max(self.peak, float(V[seg:].max()))
        self.state = int(st[-1])
        self.tail_t = T[-self.TAIL:]
        self.tail_v = V[-self.TAIL:]
        return out


class RunningStats:
    def __init__(self):
        self.reset()

    def reset(self):
        self.n, self.mean, self.m2 = 0, 0.0, 0.0
        self.min, self.max = math.inf, -math.inf

    def add(self, x):
        x = np.asarray(x, dtype=float)
        if x.size == 0:
            return
        nb, mb = x.size, float(x.mean())
        m2b = float(((x - mb) ** 2).sum())
        n = self.n + nb
        d = mb - self.mean
        self.mean += d * nb / n
        self.m2 += m2b + d * d * self.n * nb / n
        self.n = n
        self.min = min(self.min, float(x.min()))
        self.max = max(self.max, float(x.max()))

    @property
    def std(self):
        return math.sqrt(self.m2 / (self.n - 1)) if self.n > 1 else math.nan


class Trace:
    """Per-trace buffers, detector and statistics (GUI process)."""

    def __init__(self, idx):
        self.idx = idx
        self.blocks = deque()
        self.recent = deque(maxlen=50_000)
        self.rise_log = deque(maxlen=4000)
        self.end_log = deque(maxlen=4000)
        self.wstats, self.pstats = RunningStats(), RunningStats()
        self.nflag = 0
        self.det = PulseDetector()

    def clear_data(self):
        self.blocks.clear()
        self.rise_log.clear()
        self.end_log.clear()

    def clear_stats(self):
        self.recent.clear()
        self.wstats.reset()
        self.pstats.reset()
        self.nflag = 0
        self.det.last_start = None

    def add_pulses(self, pulses):
        if not pulses:
            return
        a = np.asarray(pulses, dtype=float)
        self.recent.extend(pulses)
        self.wstats.add(a[:, 2])
        per = a[:, 3]
        self.pstats.add(per[np.isfinite(per)])
        self.nflag += int(a[:, 5].sum())

    def range_data(self, ta, tb):
        ts, vs = [], []
        for bt, bv in reversed(self.blocks):
            if bt[-1] < ta:
                break
            if bt[0] <= tb:
                ts.append(bt)
                vs.append(bv)
        if not ts:
            return np.empty(0), np.empty(0, np.float32)
        t = np.concatenate(ts[::-1])
        v = np.concatenate(vs[::-1])
        i0, i1 = np.searchsorted(t, ta), np.searchsorted(t, tb, "right")
        return t[i0:i1], v[i0:i1]

    def pulses_in(self, ta, tb):
        out = []
        for p in reversed(self.recent):
            if p[1] < ta:
                break
            if p[0] <= tb:
                out.append(p)
        return out


def fmt_time(s):
    if s is None or not np.isfinite(s):
        return "—"
    a = abs(s)
    if a >= 1:
        return f"{s:.4g} s"
    if a >= 1e-3:
        return f"{s * 1e3:.4g} ms"
    return f"{s * 1e6:.4g} µs"


def fmt_rate(fs):
    if not fs or not np.isfinite(fs):
        return "—"
    return f"{fs / 1000:.3g} kS/s" if fs >= 1000 else f"{fs:.0f} S/s"


# =============================================================================
# GUI
# =============================================================================
from PyQt5 import QtCore, QtGui, QtWidgets   # noqa: E402
import pyqtgraph as pg                       # noqa: E402

ADC_CHOICES = [("ADS1115", "ADS1115  (16-bit, ≤860 S/s)"),
               ("MCP3008", "MCP3008  (10-bit, fast)"),
               ("MCP3208", "MCP3208  (12-bit, fast)"),
               ("SIM", "Simulator")]
ADS_RANGES = [6.144, 4.096, 2.048, 1.024, 0.512, 0.256]
DEFAULT_WINDOW_MS = {"ADS1115": 500.0, "MCP3008": 25.0, "MCP3208": 25.0, "SIM": 25.0}
TRACE_COLORS = ["#ffd400", "#39d0ff", "#ff5fd2", "#40e080"]
C_TRIG, C_BAD, C_CROSS = "#ff8c00", "#ff4040", (235, 235, 235, 170)
QUANTITIES = [("Width", 2, "s"), ("Period", 3, "s"), ("Peak", 4, "V")]
STAT_KEYS = [("n", "Pulses"), ("freq", "Pulse rate"), ("wmean", "Width mean"), ("wstd", "Width σ"),
             ("wmin", "Width min"), ("wmax", "Width max"), ("pmean", "Period mean"),
             ("duty", "Duty cycle"), ("peak", "Peak mean"), ("flag", "Gap-flagged"),
             ("fs", "Sample rate")]


def dspin(lo, hi, val, dec, suffix="", step=None, width=None):
    w = QtWidgets.QDoubleSpinBox()
    w.setRange(lo, hi)
    w.setDecimals(dec)
    w.setValue(val)
    w.setSuffix(suffix)
    w.setKeyboardTracking(False)
    if step:
        w.setSingleStep(step)
    if width:
        w.setFixedWidth(width)
    return w


def hbox(*widgets):
    w = QtWidgets.QWidget()
    h = QtWidgets.QHBoxLayout(w)
    h.setContentsMargins(0, 0, 0, 0)
    for x in widgets:
        h.addWidget(x)
    return w


def color_label(text, col):
    lab = QtWidgets.QLabel(text)
    lab.setStyleSheet(f"color:{col}; font-weight:bold;")
    return lab


class MainWindow(QtWidgets.QMainWindow):
    def __init__(self, cmd_q, out_q, args):
        super().__init__()
        self.setWindowTitle("PulseScope")
        self.cmd_q, self.out_q = cmd_q, out_q
        self.sid = 0
        self.acq_on = False
        self.armed = False
        self.trig = None
        self.capture = None
        self.active = []                   # trace ids in the current/last acquisition
        self.traces = [Trace(k) for k in range(MAX_TRACES)]
        self.rate_log = deque()
        self.dropped = 0
        self.t_origin = None
        self.t_last = None
        self.info_text = ""
        self.view = {}
        self.view_tref = 0.0
        self.mouse_pos = None
        self.hist_mouse = None
        self.table_dirty = True
        self._build_ui()
        self._apply_args(args)
        QtCore.QTimer(self, timeout=self._poll).start(20)
        self.draw_timer = QtCore.QTimer(self, timeout=self._redraw)
        self.draw_timer.start(66)
        QtCore.QTimer(self, timeout=self._update_stats).start(300)

    # ======================================================== layout
    def _build_ui(self):
        central = QtWidgets.QWidget()
        self.setCentralWidget(central)
        hl = QtWidgets.QHBoxLayout(central)
        hl.setContentsMargins(4, 4, 4, 4)
        panel = QtWidgets.QWidget()
        pl = QtWidgets.QVBoxLayout(panel)
        pl.setContentsMargins(0, 0, 4, 0)
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        scroll.setFrameShape(QtWidgets.QFrame.NoFrame)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarAlwaysOff)
        hl.addWidget(scroll)

        # --- ADC ---------------------------------------------------------
        g = QtWidgets.QGroupBox("ADC")
        f = QtWidgets.QFormLayout(g)
        self.cb_adc = QtWidgets.QComboBox()
        for key, label in ADC_CHOICES:
            self.cb_adc.addItem(label, key)
        f.addRow("Converter", self.cb_adc)
        self.st_range = QtWidgets.QStackedWidget()
        self.cb_fs = QtWidgets.QComboBox()
        for fs in ADS_RANGES:
            self.cb_fs.addItem(f"±{fs:g} V (all traces)", fs)
        self.cb_fs.setCurrentIndex(1)
        self.sp_vref = dspin(0.5, 5.5, 3.3, 3, " V")
        for w in (self.cb_fs, self.sp_vref, QtWidgets.QLabel("≈ 0 … 3 V")):
            self.st_range.addWidget(w)
        f.addRow("Range / Vref", self.st_range)
        self.st_if = QtWidgets.QStackedWidget()
        self.cb_addr = QtWidgets.QComboBox()
        for a in (0x48, 0x49, 0x4A, 0x4B):
            self.cb_addr.addItem(f"0x{a:02X}", a)
        self.sp_rdy = QtWidgets.QSpinBox()
        self.sp_rdy.setRange(-1, 27)
        self.sp_rdy.setValue(-1)
        self.sp_rdy.setPrefix("RDY GPIO ")
        self.sp_rdy.setSpecialValueText("RDY: none")
        self.sp_rdy.setKeyboardTracking(False)
        self.sp_rdy.setToolTip("BCM pin wired to ALERT/RDY: exact 860 S/s timestamps when one trace is on.")
        self.cb_ce = QtWidgets.QComboBox()
        self.cb_ce.addItem("CE0", 0)
        self.cb_ce.addItem("CE1", 1)
        self.sp_clk = dspin(0.1, 3.6, 1.35, 2, " MHz", 0.05)
        self.sp_clk.setToolTip("SPI clock. MCP3008 datasheet: 1.35 MHz at 2.7 V, 3.6 MHz at 5 V.\n"
                               "About 2 MHz is usually fine at 3.3 V with a low-impedance source.")
        self.cb_simrate = QtWidgets.QComboBox()
        for r in (860.0, 10_000.0, 40_000.0):
            self.cb_simrate.addItem(f"{fmt_rate(r)} total", r)
        self.cb_simrate.setCurrentIndex(2)
        for w in (hbox(self.cb_addr, self.sp_rdy), hbox(self.cb_ce, self.sp_clk), self.cb_simrate):
            self.st_if.addWidget(w)
        f.addRow("Interface", self.st_if)
        self.lb_expect = QtWidgets.QLabel("")
        self.lb_expect.setWordWrap(True)
        self.lb_expect.setStyleSheet("color:#555;")
        f.addRow("Expected", self.lb_expect)
        pl.addWidget(g)

        # --- Traces --------------------------------------------------------
        g = QtWidgets.QGroupBox("Traces  (a trace that is off is not read)")
        grid = QtWidgets.QGridLayout(g)
        grid.setHorizontalSpacing(6)
        for c, h in enumerate(["", "Input", "Pol.", "Level", "Hyst.", "Scale"]):
            lab = QtWidgets.QLabel(f"<small>{h}</small>")
            grid.addWidget(lab, 0, c)
        self.tw = []
        for k in range(MAX_TRACES):
            col = TRACE_COLORS[k]
            en = QtWidgets.QCheckBox(f"T{k + 1}")
            en.setStyleSheet(f"QCheckBox {{ color:{col}; font-weight:bold; }}")
            en.setChecked(k == 0)
            inp = QtWidgets.QComboBox()
            inp.setMinimumWidth(100)
            pol = QtWidgets.QComboBox()
            pol.addItem("⎍", 1)
            pol.addItem("⎎", -1)
            pol.setToolTip("Pulse polarity: positive-going or negative-going")
            lvl = dspin(-100, 100, 1.0, 3, " V", 0.05, 92)
            hys = dspin(0, 10, 0.05, 3, " V", 0.01, 82)
            scl = dspin(0.001, 1000, 1.0, 3, "×", 0.1, 78)
            scl.setToolTip("Multiply this trace's volts by this (divider / probe factor)")
            for c, w in enumerate((en, inp, pol, lvl, hys, scl)):
                grid.addWidget(w, k + 1, c)
            self.tw.append(dict(en=en, inp=inp, pol=pol, lvl=lvl, hys=hys, scl=scl))
        self.sp_minw = dspin(0, 1e7, 0, 1, " µs", 10)
        self.sp_minw.setToolTip("Ignore pulses narrower than this, on all traces (glitch filter)")
        self.bt_auto = QtWidgets.QPushButton("Auto levels from view")
        grid.addWidget(QtWidgets.QLabel("Min width"), MAX_TRACES + 1, 0, 1, 1)
        grid.addWidget(self.sp_minw, MAX_TRACES + 1, 1, 1, 2)
        grid.addWidget(self.bt_auto, MAX_TRACES + 1, 3, 1, 3)
        pl.addWidget(g)

        # --- Acquisition -----------------------------------------------------
        g = QtWidgets.QGroupBox("Acquisition")
        v = QtWidgets.QVBoxLayout(g)
        self.rb_cont = QtWidgets.QRadioButton("Continuous")
        self.rb_single = QtWidgets.QRadioButton("Single shot")
        self.rb_cont.setChecked(True)
        mode_grp = QtWidgets.QButtonGroup(self)
        mode_grp.addButton(self.rb_cont)
        mode_grp.addButton(self.rb_single)
        v.addWidget(hbox(self.rb_cont, self.rb_single))
        self.bt_run = QtWidgets.QPushButton("▶ Run")
        self.bt_run.setMinimumHeight(40)
        fnt = self.bt_run.font()
        fnt.setPointSize(fnt.pointSize() + 3)
        fnt.setBold(True)
        self.bt_run.setFont(fnt)
        self.bt_force = QtWidgets.QPushButton("Force trigger")
        self.bt_force.setMinimumHeight(40)
        rw = hbox(self.bt_run, self.bt_force)
        rw.layout().setStretch(0, 2)
        rw.layout().setStretch(1, 1)
        v.addWidget(rw)
        f = QtWidgets.QFormLayout()
        self.sp_win = dspin(0.5, 60000, 25, 1, " ms", 5)
        f.addRow("Window", self.sp_win)
        self.sp_pre = QtWidgets.QSpinBox()
        self.sp_pre.setRange(0, 90)
        self.sp_pre.setValue(20)
        self.sp_pre.setSuffix(" %")
        f.addRow("Pre-trigger", self.sp_pre)
        self.cb_src = QtWidgets.QComboBox()
        for k in range(MAX_TRACES):
            self.cb_src.addItem(f"T{k + 1}", k)
        f.addRow("Trigger source", self.cb_src)
        self.cb_edge = QtWidgets.QComboBox()
        self.cb_edge.addItem("Rising  ↑", "rise")
        self.cb_edge.addItem("Falling  ↓", "fall")
        self.cb_edge.addItem("Either  ↕", "both")
        self.cb_edge.setToolTip("Signal edge that triggers, at the source trace's level and hysteresis.\n"
                                "Independent of the trace's pulse polarity.")
        f.addRow("Trigger edge", self.cb_edge)
        v.addLayout(f)
        self.ck_lock = QtWidgets.QCheckBox("Lock display to last trigger edge")
        self.ck_lock.setChecked(True)
        v.addWidget(self.ck_lock)
        pl.addWidget(g)

        # --- Display -----------------------------------------------------------
        g = QtWidgets.QGroupBox("Display")
        v = QtWidgets.QVBoxLayout(g)
        self.rb_overlay = QtWidgets.QRadioButton("Overlay")
        self.rb_separate = QtWidgets.QRadioButton("Separate plots")
        self.rb_overlay.setChecked(True)
        lay_grp = QtWidgets.QButtonGroup(self)
        lay_grp.addButton(self.rb_overlay)
        lay_grp.addButton(self.rb_separate)
        v.addWidget(hbox(self.rb_overlay, self.rb_separate))
        self.ck_cross = QtWidgets.QCheckBox("Crosshair on hover")
        self.ck_cross.setChecked(True)
        self.ck_cross.setToolTip("Dashed cursor lines with values. The horizontal line follows the trace\n"
                                 "selected in the statistics tabs (free cursor on 'Summary').")
        v.addWidget(self.ck_cross)
        pl.addWidget(g)

        # --- Data -------------------------------------------------------------
        g = QtWidgets.QGroupBox("Data")
        v = QtWidgets.QHBoxLayout(g)
        self.bt_save_p = QtWidgets.QPushButton("Save pulses…")
        self.bt_save_w = QtWidgets.QPushButton("Save waveform…")
        self.bt_clear = QtWidgets.QPushButton("Clear stats")
        for b in (self.bt_save_p, self.bt_save_w, self.bt_clear):
            v.addWidget(b)
        pl.addWidget(g)
        pl.addStretch(1)
        sbw = self.style().pixelMetric(QtWidgets.QStyle.PM_ScrollBarExtent)
        scroll.setFixedWidth(max(320, panel.minimumSizeHint().width()) + sbw + 6)

        # --- Plots -------------------------------------------------------------
        right = QtWidgets.QSplitter(QtCore.Qt.Vertical)
        self.glw = pg.GraphicsLayoutWidget()
        self.glw.installEventFilter(self)
        self.p_ov = pg.PlotItem()
        self.p_sep = [pg.PlotItem() for _ in range(MAX_TRACES)]
        self.p_dig = pg.PlotItem()
        self.curve_ov, self.curve_sep = [], []
        self.lvl_ov, self.lvl_sep, self.hys_sep = [], [], []
        for p in [self.p_ov] + self.p_sep:
            p.showGrid(x=True, y=True, alpha=0.25)
            p.getAxis("left").setWidth(70)
            p.getAxis("bottom").setStyle(showValues=False)
            p.setMouseEnabled(x=False, y=True)
            p.setAutoVisible(y=True)
            p.setXLink(self.p_dig)
            p.hideButtons()
        self.p_ov.setLabel("left", "Signal", units="V")
        for k in range(MAX_TRACES):
            col = TRACE_COLORS[k]
            c = self.p_ov.plot(pen=pg.mkPen(col, width=1))
            c.setDownsampling(auto=True, method="peak")
            c.setClipToView(True)
            self.curve_ov.append(c)
            ln = pg.InfiniteLine(angle=0, movable=True, pen=pg.mkPen(col, width=1, style=QtCore.Qt.DashDotLine),
                                 label=f"T{k + 1}", labelOpts={"position": 0.02 + 0.035 * k, "color": col})
            self.p_ov.addItem(ln, ignoreBounds=True)
            ln.sigPositionChangeFinished.connect(lambda l, k=k: self.tw[k]["lvl"].setValue(l.value()))
            self.lvl_ov.append(ln)
            ps = self.p_sep[k]
            ps.setLabel("left", f"T{k + 1}", units="V", color=col)
            c = ps.plot(pen=pg.mkPen(col, width=1))
            c.setDownsampling(auto=True, method="peak")
            c.setClipToView(True)
            self.curve_sep.append(c)
            ln = pg.InfiniteLine(angle=0, movable=True, pen=pg.mkPen(col, width=1.2),
                                 label="level", labelOpts={"position": 0.03, "color": col})
            ps.addItem(ln, ignoreBounds=True)
            ln.sigPositionChangeFinished.connect(lambda l, k=k: self.tw[k]["lvl"].setValue(l.value()))
            self.lvl_sep.append(ln)
            hl2 = [pg.InfiniteLine(angle=0, pen=pg.mkPen(col, width=1, style=QtCore.Qt.DotLine)) for _ in range(2)]
            for x in hl2:
                ps.addItem(x, ignoreBounds=True)
            self.hys_sep.append(hl2)
        self.trig_lines = []
        for p in [self.p_ov] + self.p_sep + [self.p_dig]:
            tl = pg.InfiniteLine(angle=90, pen=pg.mkPen(C_TRIG, width=1, style=QtCore.Qt.DashLine))
            p.addItem(tl, ignoreBounds=True)
            self.trig_lines.append(tl)
        d = self.p_dig
        d.getAxis("left").setWidth(70)
        d.setMouseEnabled(x=False, y=False)
        d.hideButtons()
        d.showGrid(x=True, alpha=0.25)
        d.setLabel("bottom", "Time relative to trigger / newest sample", units="s")
        self.lane_base, self.lane_ok, self.lane_bad = [], [], []
        for k in range(MAX_TRACES):
            self.lane_base.append(d.plot(pen=pg.mkPen(TRACE_COLORS[k], width=1)))
            self.lane_ok.append(d.plot(pen=pg.mkPen(TRACE_COLORS[k], width=2)))
            self.lane_bad.append(d.plot(pen=pg.mkPen(C_BAD, width=2)))
        # crosshair items (one set per plot)
        self.xh = {}
        for p in [self.p_ov] + self.p_sep + [self.p_dig]:
            self.xh[p] = self._make_xh(p)
        self.xh_text = self._scene_text(self.glw.scene())
        self.proxy = pg.SignalProxy(self.glw.scene().sigMouseMoved, rateLimit=60, slot=self._on_mouse)
        right.addWidget(self.glw)

        bottom = QtWidgets.QWidget()
        bl = QtWidgets.QHBoxLayout(bottom)
        bl.setContentsMargins(0, 0, 0, 0)
        # statistics tabs: Summary + one per trace
        self.st_tabs = QtWidgets.QTabWidget()
        self.st_tabs.setFixedWidth(560)
        self.tbl_sum = QtWidgets.QTableWidget(0, 8)
        self.tbl_sum.setHorizontalHeaderLabels(["Trace", "Pulses", "Rate", "Width", "σ", "Period", "Duty", "Peak"])
        self.tbl_sum.verticalHeader().setVisible(False)
        self.tbl_sum.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tbl_sum.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.ResizeToContents)
        self.tbl_sum.horizontalHeader().setStretchLastSection(True)
        self.st_tabs.addTab(self.tbl_sum, "Summary")
        self.lb = []
        for k in range(MAX_TRACES):
            w = QtWidgets.QWidget()
            fl = QtWidgets.QFormLayout(w)
            labs = {}
            for key, name in STAT_KEYS:
                lab = QtWidgets.QLabel("—")
                lab.setTextInteractionFlags(QtCore.Qt.TextSelectableByMouse)
                fl.addRow(name, lab)
                labs[key] = lab
            self.lb.append(labs)
            self.st_tabs.addTab(w, f"T{k + 1}")
            self.st_tabs.tabBar().setTabTextColor(k + 1, QtGui.QColor(TRACE_COLORS[k]).darker(130))
        bl.addWidget(self.st_tabs)

        rv = QtWidgets.QVBoxLayout()
        bar = QtWidgets.QHBoxLayout()
        self.cb_show = QtWidgets.QComboBox()
        self.cb_show.addItem("All traces", -1)
        for k in range(MAX_TRACES):
            self.cb_show.addItem(f"T{k + 1}", k)
        self.cb_qty = QtWidgets.QComboBox()
        for name, _, _ in QUANTITIES:
            self.cb_qty.addItem(name)
        bar.addWidget(QtWidgets.QLabel("Show"))
        bar.addWidget(self.cb_show)
        bar.addSpacing(12)
        bar.addWidget(QtWidgets.QLabel("Histogram of"))
        bar.addWidget(self.cb_qty)
        bar.addStretch(1)
        rv.addLayout(bar)
        self.tabs = QtWidgets.QTabWidget()
        self.p_hist = pg.PlotWidget()
        self.p_hist.setLabel("left", "Count")
        self.p_hist.showGrid(x=True, y=True, alpha=0.25)
        self.p_hist.installEventFilter(self)
        self.hist_items = [self.p_hist.plot([0, 1], [0], stepMode="center", fillLevel=0,
                                            pen=pg.mkPen(TRACE_COLORS[k], width=1.5))
                           for k in range(MAX_TRACES)]
        hp = self.p_hist.getPlotItem()
        self.hist_xh = self._make_xh(hp)[:2] + (self._scene_text(self.p_hist.scene()),)
        self.hist_proxy = pg.SignalProxy(self.p_hist.scene().sigMouseMoved, rateLimit=60,
                                         slot=self._on_hist_mouse)
        self.tbl = QtWidgets.QTableWidget(0, 6)
        self.tbl.setHorizontalHeaderLabels(["Trace", "Start", "Width", "Period", "Peak (V)", "Gap"])
        self.tbl.verticalHeader().setVisible(False)
        self.tbl.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.tbl.horizontalHeader().setSectionResizeMode(QtWidgets.QHeaderView.Stretch)
        self.tabs.addTab(self.p_hist, "Histogram")
        self.tabs.addTab(self.tbl, "Pulse list (newest first)")
        rv.addWidget(self.tabs, 1)
        bl.addLayout(rv, 1)
        right.addWidget(bottom)
        right.setStretchFactor(0, 3)
        right.setStretchFactor(1, 2)
        hl.addWidget(right, 1)

        self.sb_state = QtWidgets.QLabel("Stopped")
        self.sb_adc = QtWidgets.QLabel("")
        self.sb_rate = QtWidgets.QLabel("")
        self.sb_live = QtWidgets.QLabel("")
        self.sb_drop = QtWidgets.QLabel("")
        self.statusBar().addWidget(self.sb_state)
        self.statusBar().addWidget(self.sb_adc, 1)
        for w in (self.sb_rate, self.sb_live, self.sb_drop):
            self.statusBar().addPermanentWidget(w)

        # --- signals ----------------------------------------------------------
        self.cb_adc.currentIndexChanged.connect(self._on_adc_changed)
        for w in (self.cb_fs, self.cb_addr, self.cb_ce, self.cb_simrate):
            w.currentIndexChanged.connect(self._on_acq_param)
        for w in (self.sp_vref, self.sp_clk, self.sp_rdy):
            w.valueChanged.connect(self._on_acq_param)
        for k, t in enumerate(self.tw):
            t["en"].toggled.connect(self._on_acq_param)
            t["inp"].currentIndexChanged.connect(self._on_acq_param)
            t["scl"].valueChanged.connect(self._on_acq_param)
            t["pol"].currentIndexChanged.connect(lambda *_, k=k: self._on_det_param(k))
            t["lvl"].valueChanged.connect(lambda *_, k=k: self._on_det_param(k))
            t["hys"].valueChanged.connect(lambda *_, k=k: self._on_det_param(k))
        self.sp_minw.valueChanged.connect(lambda *_: [self._on_det_param(k) for k in range(MAX_TRACES)])
        self.rb_cont.toggled.connect(self._on_mode)
        self.rb_overlay.toggled.connect(self._rebuild_plots)
        self.ck_cross.toggled.connect(lambda *_: self._update_xh())
        self.bt_run.clicked.connect(self._on_run)
        self.bt_force.clicked.connect(self._on_force)
        self.bt_auto.clicked.connect(self._auto_levels)
        self.bt_save_p.clicked.connect(self._save_pulses)
        self.bt_save_w.clicked.connect(self._save_wave)
        self.bt_clear.clicked.connect(self._clear_all_stats)
        self.cb_show.currentIndexChanged.connect(self._mark_dirty)
        self.cb_qty.currentIndexChanged.connect(self._mark_dirty)
        self.st_tabs.currentChanged.connect(lambda *_: self._update_xh())
        QtWidgets.QShortcut(QtGui.QKeySequence("Space"), self, activated=self._on_run)

    def _apply_args(self, args):
        self.cb_adc.setCurrentIndex(max(0, self.cb_adc.findData(args.adc)))
        self._on_adc_changed()
        for k in range(MAX_TRACES):
            self._sync_level_lines(k)
        self._update_buttons()
        if args.run:
            QtCore.QTimer.singleShot(200, self._on_run)

    # ======================================================== helpers
    def _win_s(self):
        return self.sp_win.value() / 1000.0

    def _pre(self):
        return self.sp_pre.value() / 100.0

    def _single(self):
        return self.rb_single.isChecked()

    def _enabled(self):
        return [k for k in range(MAX_TRACES) if self.tw[k]["en"].isChecked()]

    def _src(self):
        k = self.cb_src.currentData()
        return k if k in self.active else (self.active[0] if self.active else 0)

    def _trig_edges(self, k, starts, ends):
        """Pick trigger edges for trace k from its pulse-start/-end edge times."""
        pos = self.tw[k]["pol"].currentData() > 0
        rising, falling = (starts, ends) if pos else (ends, starts)
        mode = self.cb_edge.currentData()
        if mode == "rise":
            return list(rising)
        if mode == "fall":
            return list(falling)
        return sorted(list(rising) + list(falling))

    def _new_detector(self, k):
        t = self.tw[k]
        return PulseDetector(t["lvl"].value(), t["hys"].value(), t["pol"].currentData(),
                             self.sp_minw.value() * 1e-6)

    def _mark_dirty(self, *_):
        self.table_dirty = True
        self._update_stats()

    def _collect_cfg(self):
        key = self.cb_adc.currentData()
        en = self._enabled()
        return asdict(AcqConfig(
            adc=key, trace_ids=en, inputs=[self.tw[k]["inp"].currentText() for k in en],
            scales=[self.tw[k]["scl"].value() for k in en],
            ads_addr=self.cb_addr.currentData(), ads_fs=self.cb_fs.currentData(),
            ads_rdy_gpio=self.sp_rdy.value(), spi_dev=self.cb_ce.currentData(),
            spi_hz=int(self.sp_clk.value() * 1e6), mcp_vref=self.sp_vref.value(),
            sim_rate=self.cb_simrate.currentData()))

    def _update_expected(self):
        key = self.cb_adc.currentData()
        n = len(self._enabled())
        if n == 0:
            self.lb_expect.setText("no trace enabled")
            return
        tot, per = estimate_rate(key, n, self.sp_clk.value() * 1e6, self.cb_simrate.currentData())
        txt = f"≈ {fmt_rate(per)} per trace × {n}  ({fmt_rate(tot)} total)"
        if key == "ADS1115" and n > 1:
            txt += "<br><small>mux cycling; 1 trace gives 860 S/s</small>"
        self.lb_expect.setText(txt)

    # ======================================================== parameter changes
    def _on_adc_changed(self, *_):
        key = self.cb_adc.currentData()
        if key == "ADS1115":
            items, page = ADS_INPUTS, 0
        elif key in ("MCP3008", "MCP3208"):
            items, page = MCP_INPUTS, 1
        else:
            items, page = ["simulated"], 2
        for k, t in enumerate(self.tw):
            t["inp"].blockSignals(True)
            t["inp"].clear()
            t["inp"].addItems(items)
            t["inp"].setCurrentIndex(k if key != "SIM" else 0)
            t["inp"].setEnabled(key != "SIM")
            t["inp"].blockSignals(False)
        self.st_range.setCurrentIndex(page)
        self.st_if.setCurrentIndex(page)
        self.sp_win.setValue(DEFAULT_WINDOW_MS[key])
        self._on_acq_param()

    def _on_acq_param(self, *_):
        self._update_expected()
        if self.acq_on:
            if self._enabled():
                self._start_acq()
            else:
                self._stop_acq()
                self._update_buttons()
        else:
            self._rebuild_plots()

    def _sync_level_lines(self, k):
        t = self.tw[k]
        L, h = t["lvl"].value(), t["hys"].value()
        self.lvl_ov[k].setValue(L)
        self.lvl_sep[k].setValue(L)
        self.hys_sep[k][0].setValue(L + h / 2)
        self.hys_sep[k][1].setValue(L - h / 2)

    def _on_det_param(self, k):
        self._sync_level_lines(k)
        if self._single() and self.capture is not None:
            if k in self.capture["data"]:
                t, v, _ = self.capture["data"][k]
                self.capture["data"][k] = (t, v, self._new_detector(k).process(t, v))
            self._mark_dirty()
            self._redraw()
        else:
            tr = self.traces[k]
            tr.det = self._new_detector(k)
            tr.clear_stats()
            self.table_dirty = True

    def _on_mode(self, *_):
        self.armed = False
        self.capture = None
        self.trig = None
        if self.acq_on:
            self._stop_acq()
        self._clear_all_stats()
        self.ck_lock.setEnabled(self.rb_cont.isChecked())
        self._update_buttons()

    # ======================================================== run control
    def _start_acq(self):
        en = self._enabled()
        if not en:
            QtWidgets.QMessageBox.information(self, "PulseScope", "Switch on at least one trace.")
            return False
        self.sid += 1
        self.cmd_q.put(("start", self.sid, self._collect_cfg()))
        self.acq_on = True
        self.active = en
        self.rate_log.clear()
        self.dropped = 0
        self.t_origin = self.t_last = None
        self.info_text = "starting…"
        for k, tr in enumerate(self.traces):
            tr.clear_data()
            tr.det = self._new_detector(k)
            if not self._single():
                tr.clear_stats()
        self.table_dirty = True
        self._rebuild_plots()
        return True

    def _stop_acq(self):
        self.sid += 1
        self.cmd_q.put(("stop",))
        self.acq_on = False

    def _on_run(self):
        if not self._single():
            if self.acq_on:
                self._stop_acq()
            else:
                self._start_acq()
        elif self.armed:
            self.armed = False
            self._stop_acq()
        else:
            self.capture, self.trig = None, None
            self._clear_all_stats()
            self.armed = self._start_acq()
        self._update_buttons()

    def _on_force(self):
        if self.armed and self.trig is None and self.t_last is not None:
            self.trig = self.t_last

    def _update_buttons(self):
        if not self._single():
            self.bt_run.setText("■ Stop" if self.acq_on else "▶ Run")
            self.bt_force.setEnabled(False)
            st = "Running" if self.acq_on else "Stopped"
        else:
            self.bt_run.setText("✕ Cancel" if self.armed else "◎ Arm single shot")
            self.bt_force.setEnabled(self.armed)
            st = ("Armed – waiting for edge" if self.armed and self.trig is None else
                  "Triggered – capturing" if self.armed else
                  "Captured" if self.capture is not None else "Stopped")
        self.sb_state.setText(f"<b>{st}</b>")

    # ======================================================== data flow
    def _poll(self):
        deadline = time.perf_counter() + 0.04
        while time.perf_counter() < deadline:
            try:
                msg = self.out_q.get_nowait()
            except queue.Empty:
                break
            if msg[1] != self.sid:
                continue
            if msg[0] == "data":
                self._on_data(*msg[2:])
            elif msg[0] == "info":
                self.info_text = msg[2]
            elif msg[0] == "error":
                self._stop_acq()
                self.armed = False
                self._update_buttons()
                self.info_text = "error"
                QtWidgets.QMessageBox.warning(self, "Acquisition error", msg[2])

    def _on_data(self, t, v, ch, dropped):
        self.dropped = dropped
        if self.t_origin is None:
            self.t_origin = float(t[0])
        self.t_last = float(t[-1])
        self.rate_log.append((float(t[0]), float(t[-1]), len(t)))
        while len(self.rate_log) > 1 and self.rate_log[0][1] < t[-1] - 1.0:
            self.rate_log.popleft()
        keep = max(1.0, 3 * self._win_s())
        single = self._single()
        src = self._src()
        src_rises = []
        for k in self.active:
            m = ch == k
            if not m.any():
                continue
            tk, vk = t[m], v[m]
            tr = self.traces[k]
            tr.blocks.append((tk, vk))
            while tr.blocks and tr.blocks[0][0][-1] < tk[-1] - keep:
                tr.blocks.popleft()
            pulses = tr.det.process(tk, vk)
            tr.rise_log.extend(tr.det.rise_times)
            tr.end_log.extend(tr.det.end_times)
            if k == src:
                src_rises = self._trig_edges(k, tr.det.rise_times, tr.det.end_times)
            if not single:
                tr.add_pulses(pulses)
                if pulses:
                    self.table_dirty = True
        if not (single and self.armed):
            return
        W, pre = self._win_s(), self._win_s() * self._pre()
        if self.trig is None:
            blocks = self.traces[src].blocks
            t_first = blocks[0][0][0] if blocks else math.inf
            for r in src_rises:
                if r - pre >= t_first:
                    self.trig = r
                    self._update_buttons()
                    break
        if self.trig is not None and self.t_last >= self.trig + (W - pre):
            self._finish_capture()

    def _finish_capture(self):
        W, pre = self._win_s(), self._win_s() * self._pre()
        ta, tb = self.trig - pre, self.trig + W - pre
        data = {}
        for k in self.active:
            t, v = self.traces[k].range_data(ta, tb)
            data[k] = (t, v, self._new_detector(k).process(t, v))
        self.capture = dict(trig=self.trig, data=data)
        self.armed = False
        self._stop_acq()
        self._update_buttons()
        self._mark_dirty()
        self._redraw()

    def _clear_all_stats(self):
        for tr in self.traces:
            tr.clear_stats()
        self.table_dirty = True

    # ======================================================== plots
    def _rebuild_plots(self, *_):
        """All plots live in fixed rows (0 overlay, 1-4 separate, 5 pulse lanes);
        unused rows are collapsed to zero height instead of being removed."""
        en = self.active if (self.acq_on or self.capture) else self._enabled()
        lay = self.glw.ci.layout
        if not getattr(self, "_plots_placed", False):
            self.glw.addItem(self.p_ov, row=0, col=0)
            for k in range(MAX_TRACES):
                self.glw.addItem(self.p_sep[k], row=1 + k, col=0)
            self.glw.addItem(self.p_dig, row=MAX_TRACES + 1, col=0)
            lay.setVerticalSpacing(2)
            self._plots_placed = True
        overlay = self.rb_overlay.isChecked() or not en
        shown = {self.p_ov: overlay}
        for k in range(MAX_TRACES):
            shown[self.p_sep[k]] = (not overlay) and k in en
        for r, p in enumerate([self.p_ov] + self.p_sep):
            on = shown[p]
            p.setVisible(on)
            p.setMinimumHeight(60 if on else 0)
            p.setMaximumHeight(1e6 if on else 0)
            lay.setRowStretchFactor(r, (8 if p is self.p_ov else 4) if on else 0)
        lay.setRowStretchFactor(MAX_TRACES + 1, 1)
        n = max(1, len(en))
        self.lane_y = {k: (n - 1 - i) * 1.5 for i, k in enumerate(en)}
        self.p_dig.setMaximumHeight(40 + 26 * n)
        self.p_dig.setMinimumHeight(40 + 26 * n)
        self.p_dig.setYRange(-0.3, (n - 1) * 1.5 + 1.3, padding=0)
        self.p_dig.getAxis("left").setTicks([[(y + 0.5, f"T{k + 1}") for k, y in self.lane_y.items()]])
        for k in range(MAX_TRACES):
            self.lvl_ov[k].setVisible(k in en)
            self.curve_ov[k].setVisible(k in en)
        lay.invalidate()
        self._redraw()

    def _redraw(self):
        t_start = time.perf_counter()
        W, pf = self._win_s(), self._pre()
        cap = self.capture if self._single() else None
        overlay = self.rb_overlay.isChecked()
        if cap:
            tref = cap["trig"]
            ta, tb, show_trig = tref - W * pf, tref + W * (1 - pf), True
        else:
            if self.t_last is None:
                return
            tl = self.t_last
            tref = None
            if not self._single() and self.ck_lock.isChecked():
                post = W * (1 - pf)
                trs = self.traces[self._src()]
                for r in reversed(self._trig_edges(self._src(), trs.rise_log, trs.end_log)):
                    if r + post <= tl:
                        tref = r
                        break
            if tref is None:
                tref, ta, tb, show_trig = tl, tl - W, tl, False
            else:
                ta, tb, show_trig = tref - W * pf, tref + W * (1 - pf), True
        self.view, self.view_tref = {}, tref
        for k in range(MAX_TRACES):
            on = k in self.active
            if on:
                if cap:
                    t, v, pulses = cap["data"].get(k, (np.empty(0), np.empty(0), []))
                else:
                    tr = self.traces[k]
                    t, v = tr.range_data(ta, tb)
                    pulses = tr.pulses_in(ta, tb)
                x = t - tref
                self.view[k] = (x, v)
                (self.curve_ov if overlay else self.curve_sep)[k].setData(x, v)
                (self.curve_sep if overlay else self.curve_ov)[k].setData([], [])
                y0 = self.lane_y.get(k, 0.0)
                self.lane_base[k].setData([ta - tref, tb - tref], [y0, y0])
                for item, sel in ((self.lane_ok[k], [p for p in pulses if not p[5]]),
                                  (self.lane_bad[k], [p for p in pulses if p[5]])):
                    if sel:
                        s = np.array([p[0] for p in sel]) - tref
                        e = np.array([p[1] for p in sel]) - tref
                        xs = np.column_stack([s, s, e, e, np.full_like(s, np.nan)]).ravel()
                        ys = np.tile([y0, y0 + 1, y0 + 1, y0, np.nan], len(sel))
                        item.setData(xs, ys, connect="finite")
                    else:
                        item.setData([], [])
            else:
                for item in (self.curve_ov[k], self.curve_sep[k], self.lane_base[k],
                             self.lane_ok[k], self.lane_bad[k]):
                    item.setData([], [])
        self.p_dig.setXRange(ta - tref, tb - tref, padding=0)
        for tl_ in self.trig_lines:
            tl_.setVisible(show_trig)
            tl_.setValue(0)
        self._update_xh()
        dt = time.perf_counter() - t_start         # keep drawing below ~25 % of one core
        self.draw_timer.setInterval(int(min(250, max(66, 4000 * dt))))

    # ======================================================== crosshair
    def _make_xh(self, plot):
        pen = pg.mkPen(C_CROSS, width=1, style=QtCore.Qt.DashLine)
        v = pg.InfiniteLine(angle=90, movable=False, pen=pen)
        h = pg.InfiniteLine(angle=0, movable=False, pen=pen)
        txt = pg.TextItem(anchor=(0, 1), fill=pg.mkBrush(15, 15, 15, 215), border=pg.mkPen(90, 90, 90))
        for it in (v, h, txt):
            plot.addItem(it, ignoreBounds=True)
            it.setZValue(1000)
            it.hide()
        return v, h, txt

    def eventFilter(self, obj, ev):
        if ev.type() == QtCore.QEvent.Leave:
            if obj is self.glw:
                self.mouse_pos = None
                self._update_xh()
            elif obj is self.p_hist:
                self.hist_mouse = None
                self._update_hist_xh()
        return super().eventFilter(obj, ev)

    def _on_mouse(self, evt):
        self.mouse_pos = evt[0]
        self._update_xh()

    def _value_at(self, k, x):
        if k not in self.view:
            return None
        xs, vs = self.view[k]
        if xs.size == 0 or x < xs[0] or x > xs[-1]:
            return None
        i = int(np.searchsorted(xs, x))
        if i <= 0:
            return float(vs[0])
        if i >= xs.size:
            return float(vs[-1])
        x0, x1 = xs[i - 1], xs[i]
        return float(vs[i - 1] + (vs[i] - vs[i - 1]) * ((x - x0) / (x1 - x0) if x1 > x0 else 0))

    @staticmethod
    def _scene_text(scene):
        """Readout label living directly in the scene, so plot borders do not clip it."""
        txt = pg.TextItem(anchor=(0, 1), fill=pg.mkBrush(15, 15, 15, 225), border=pg.mkPen(90, 90, 90))
        scene.addItem(txt)
        txt.setZValue(10_000)
        txt.hide()
        return txt

    @staticmethod
    def _place_text(plot, txt, x, y):
        """Put the readout beside the cursor on whichever side has room (scene pixels)."""
        p = plot.vb.mapViewToScene(QtCore.QPointF(x, y))
        r = plot.scene().sceneRect()
        br = txt.boundingRect()
        right = (r.right() - p.x()) < br.width() + 12
        below = (p.y() - r.top()) < br.height() + 8
        txt.setAnchor((1.0 if right else 0.0, 0.0 if below else 1.0))
        txt.setPos(p.x() + (-6 if right else 6), p.y() + (6 if below else -6))

    def _update_xh(self):
        for v, h, _ in self.xh.values():
            v.hide()
            h.hide()
        self.xh_text.hide()
        pos = self.mouse_pos
        if pos is None or not self.ck_cross.isChecked():
            return
        plots = [p for p in [self.p_ov] + self.p_sep + [self.p_dig] if p.isVisible()]
        hov = next((p for p in plots if p.vb.sceneBoundingRect().contains(pos)), None)
        if hov is None:
            return
        pt = hov.vb.mapSceneToView(pos)
        x, y = pt.x(), pt.y()
        sel = self.st_tabs.currentIndex() - 1          # -1 = Summary tab
        for p in plots:
            self.xh[p][0].setValue(x)
            self.xh[p][0].show()
        lines = [f"t = {fmt_time(x)}"]
        h, txt = self.xh[hov][1], self.xh_text
        if sel >= 0 and sel in self.active and hov is not self.p_dig:
            val = self._value_at(sel, x)
            col = TRACE_COLORS[sel]
            if val is not None:
                y = val
                h.setPen(pg.mkPen(col, width=1, style=QtCore.Qt.DashLine))
                h.setValue(val)
                h.show()
            lines.append(f"<span style='color:{col}'><b>T{sel + 1} = "
                         f"{'—' if val is None else f'{val:.4g} V'}</b></span>")
        else:
            if hov is not self.p_dig:
                h.setPen(pg.mkPen(C_CROSS, width=1, style=QtCore.Qt.DashLine))
                h.setValue(y)
                h.show()
                lines.append(f"cursor = {y:.4g} V")
            for k in self.active:
                val = self._value_at(k, x)
                if val is not None:
                    lines.append(f"<span style='color:{TRACE_COLORS[k]}'>T{k + 1} = {val:.4g} V</span>")
        txt.setHtml("<div style='color:#eee; font-size:10pt'>" + "<br>".join(lines) + "</div>")
        self._place_text(hov, txt, x, y)
        txt.show()

    def _on_hist_mouse(self, evt):
        self.hist_mouse = evt[0]
        self._update_hist_xh()

    def _update_hist_xh(self):
        v, h, txt = self.hist_xh
        pos = self.hist_mouse
        hp = self.p_hist.getPlotItem()
        if pos is None or not self.ck_cross.isChecked() or not hp.vb.sceneBoundingRect().contains(pos):
            for it in (v, h, txt):
                it.hide()
            return
        pt = hp.vb.mapSceneToView(pos)
        name, _, unit = QUANTITIES[self.cb_qty.currentIndex()]
        xs = fmt_time(pt.x()) if unit == "s" else f"{pt.x():.4g} V"
        v.setValue(pt.x())
        h.setValue(pt.y())
        txt.setHtml(f"<div style='color:#eee'>{name.lower()} = {xs}<br>count = {pt.y():.1f}</div>")
        self._place_text(hp, txt, pt.x(), pt.y())
        for it in (v, h, txt):
            it.show()

    # ======================================================== statistics
    def _trace_summary(self, k):
        tr = self.traces[k]
        if self._single():
            P = np.asarray(self.capture["data"][k][2], float) \
                if self.capture and k in self.capture["data"] and self.capture["data"][k][2] \
                else np.empty((0, 6))
            n = len(P)
            w = P[:, 2]
            per = P[:, 3][np.isfinite(P[:, 3])]
            d = dict(n=n, wmean=w.mean() if n else np.nan, wstd=w.std(ddof=1) if n > 1 else np.nan,
                     wmin=w.min() if n else np.nan, wmax=w.max() if n else np.nan,
                     pmean=per.mean() if per.size else np.nan,
                     peak=P[:, 4].mean() if n else np.nan, nflag=int(P[:, 5].sum()) if n else 0,
                     recent=P[::-1])
        else:
            s, last = tr.wstats, list(islice(reversed(tr.recent), 20000))
            R = np.asarray(last, float) if last else np.empty((0, 6))
            d = dict(n=s.n, wmean=s.mean if s.n else np.nan, wstd=s.std,
                     wmin=s.min if s.n else np.nan, wmax=s.max if s.n else np.nan,
                     pmean=tr.pstats.mean if tr.pstats.n else np.nan,
                     peak=R[:2000, 4].mean() if len(R) else np.nan, nflag=tr.nflag, recent=R)
        pm, wm = d["pmean"], d["wmean"]
        d["freq"] = 1 / pm if np.isfinite(pm) and pm > 0 else np.nan
        d["duty"] = 100 * wm / pm if np.isfinite(pm) and np.isfinite(wm) and pm > 0 else np.nan
        return d

    def _rates(self):
        if not self.rate_log or not self.acq_on:
            return np.nan, np.nan
        nsum = sum(x[2] for x in self.rate_log)
        span = self.rate_log[-1][1] - self.rate_log[0][0]
        tot = (nsum - 1) / span if span > 0 else np.nan
        return tot, tot / max(1, len(self.active))

    def _update_stats(self):
        tot, per_tr = self._rates()
        S = {k: self._trace_summary(k) for k in self.active}
        for k in range(MAX_TRACES):
            labs = self.lb[k]
            d = S.get(k)
            if d is None:
                for lab in labs.values():
                    lab.setText("—")
                continue
            labs["n"].setText(f"{d['n']}")
            labs["freq"].setText(f"{d['freq']:.4g} Hz" if np.isfinite(d["freq"]) else "—")
            for key in ("wmean", "wstd", "wmin", "wmax", "pmean"):
                labs[key].setText(fmt_time(d[key]))
            labs["duty"].setText(f"{d['duty']:.2f} %" if np.isfinite(d["duty"]) else "—")
            labs["peak"].setText(f"{d['peak']:.4g} V" if np.isfinite(d["peak"]) else "—")
            labs["flag"].setText(f"{d['nflag']}")
            labs["fs"].setText(fmt_rate(per_tr) if self.acq_on else "—")
        # summary table
        self.tbl_sum.setRowCount(len(S))
        for r, (k, d) in enumerate(S.items()):
            vals = [f"T{k + 1}", f"{d['n']}",
                    f"{d['freq']:.4g} Hz" if np.isfinite(d["freq"]) else "—",
                    fmt_time(d["wmean"]), fmt_time(d["wstd"]), fmt_time(d["pmean"]),
                    f"{d['duty']:.1f} %" if np.isfinite(d["duty"]) else "—",
                    f"{d['peak']:.3g} V" if np.isfinite(d["peak"]) else "—"]
            for c, txt in enumerate(vals):
                it = QtWidgets.QTableWidgetItem(txt)
                if c == 0:
                    it.setForeground(QtGui.QColor(TRACE_COLORS[k]).darker(130))
                    f = it.font()
                    f.setBold(True)
                    it.setFont(f)
                self.tbl_sum.setItem(r, c, it)
        # histogram
        show = self.cb_show.currentData()
        sel = [k for k in S if show < 0 or k == show]
        name, col_i, unit = QUANTITIES[self.cb_qty.currentIndex()]
        self.p_hist.setLabel("bottom", name, units=unit)
        vals = {}
        for k in sel:
            a = S[k]["recent"][:, col_i] if len(S[k]["recent"]) else np.empty(0)
            vals[k] = a[np.isfinite(a)]
        allv = np.concatenate(list(vals.values())) if vals else np.empty(0)
        for k in range(MAX_TRACES):
            item = self.hist_items[k]
            if k in vals and vals[k].size and allv.size:
                lo, hi = float(allv.min()), float(allv.max())
                if hi - lo < 1e-12:
                    lo, hi = lo - abs(lo) * 0.01 - 1e-9, hi + abs(hi) * 0.01 + 1e-9
                bins = int(min(100, max(10, math.sqrt(allv.size) * 2)))
                cnt, edges = np.histogram(vals[k], bins=bins, range=(lo, hi))
                c = QtGui.QColor(TRACE_COLORS[k])
                c.setAlpha(70)
                item.setData(edges, cnt, stepMode="center", fillLevel=0, brush=c,
                             pen=pg.mkPen(TRACE_COLORS[k], width=1.5))
                item.show()
            else:
                item.hide()
        # pulse list
        if self.tabs.currentIndex() == 1 and self.table_dirty:
            self.table_dirty = False
            rows = []
            for k in sel:
                rows += [(k, p) for p in S[k]["recent"][:300]]
            rows.sort(key=lambda kp: -kp[1][0])
            rows = rows[:300]
            origin = self.capture["trig"] if (self._single() and self.capture) else (self.t_origin or 0.0)
            self.tbl.setRowCount(len(rows))
            for r, (k, p) in enumerate(rows):
                vals_ = [f"T{k + 1}", fmt_time(p[0] - origin), fmt_time(p[2]), fmt_time(p[3]),
                         f"{p[4]:.4f}", "⚠" if p[5] else ""]
                for c, txt in enumerate(vals_):
                    it = QtWidgets.QTableWidgetItem(txt)
                    it.setTextAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)
                    if c == 0:
                        it.setForeground(QtGui.QColor(TRACE_COLORS[k]).darker(130))
                    self.tbl.setItem(r, c, it)
        # status bar
        if self.acq_on and np.isfinite(tot):
            self.sb_rate.setText(f"Fs {fmt_rate(tot)} total · {fmt_rate(per_tr)} per trace")
            dts = [self.traces[k].det.dt_nom for k in self.active if self.traces[k].det.dt_nom]
            if dts and self.rate_log:
                span = self.rate_log[-1][1] - self.rate_log[0][0]
                nsum = sum(x[2] for x in self.rate_log)
                live = 100 * nsum * (np.mean(dts) / len(self.active)) / span if span > 0 else np.nan
                self.sb_live.setText(f"live {min(100.0, live):.1f} %")
            self.sb_drop.setText(f"dropped {self.dropped}" if self.dropped else "")
        elif not self.acq_on:
            self.sb_rate.setText("")
            self.sb_live.setText("")
        self.sb_adc.setText(self.info_text)
        self._update_buttons()

    # ======================================================== tools
    def _auto_levels(self):
        for k, (x, v) in self.view.items():
            if v.size < 4:
                continue
            p2, p98 = np.percentile(v, [2, 98])
            if p98 - p2 <= 0:
                continue
            t = self.tw[k]
            for w in (t["lvl"], t["hys"]):
                w.blockSignals(True)
            t["lvl"].setValue((p2 + p98) / 2)
            t["hys"].setValue(max(0.1 * (p98 - p2), 1e-3))
            for w in (t["lvl"], t["hys"]):
                w.blockSignals(False)
            self._on_det_param(k)

    def _ask_file(self, what):
        name = f"{what}_{time.strftime('%Y%m%d_%H%M%S')}.csv"
        fn, _ = QtWidgets.QFileDialog.getSaveFileName(self, f"Save {what}", name, "CSV (*.csv)")
        return fn

    def _header(self, w):
        cfg = self._collect_cfg()
        w.writerow([f"# PulseScope {time.strftime('%Y-%m-%d %H:%M:%S')} adc={cfg['adc']}"])
        for k in self.active:
            t = self.tw[k]
            w.writerow([f"# T{k + 1}: input={t['inp'].currentText()} scale={t['scl'].value()} "
                        f"level={t['lvl'].value()} hyst={t['hys'].value()} "
                        f"polarity={t['pol'].currentData()} min_width_us={self.sp_minw.value()}"])

    def _save_pulses(self):
        rows = []
        if self._single():
            if self.capture:
                origin = self.capture["trig"]
                for k, (_, _, P) in self.capture["data"].items():
                    rows += [(k, p) for p in P]
        else:
            origin = self.t_origin or 0.0
            for k in self.active:
                rows += [(k, p) for p in self.traces[k].recent]
        if not rows:
            QtWidgets.QMessageBox.information(self, "Save pulses", "No pulses to save.")
            return
        fn = self._ask_file("pulses")
        if not fn:
            return
        rows.sort(key=lambda kp: kp[1][0])
        with open(fn, "w", newline="") as f:
            w = csv.writer(f)
            self._header(w)
            w.writerow(["trace", "start_s", "end_s", "width_s", "period_s", "peak_V", "edge_gap_flag"])
            for k, p in rows:
                w.writerow([f"T{k + 1}", f"{p[0] - origin:.9f}", f"{p[1] - origin:.9f}", f"{p[2]:.9e}",
                            f"{p[3]:.9e}", f"{p[4]:.6f}", int(p[5])])

    def _save_wave(self):
        if not any(x.size for x, _ in self.view.values()):
            QtWidgets.QMessageBox.information(self, "Save waveform", "No waveform to save.")
            return
        fn = self._ask_file("waveform")
        if not fn:
            return
        with open(fn, "w", newline="") as f:
            w = csv.writer(f)
            self._header(w)
            w.writerow(["trace", "t_s", "v_V"])      # long format: traces have their own timestamps
            for k, (x, v) in self.view.items():
                for a, b in zip(x, v):
                    w.writerow([f"T{k + 1}", f"{a:.9f}", f"{b:.6f}"])

    def closeEvent(self, ev):
        self.cmd_q.put(("quit",))
        ev.accept()


def main():
    ap = argparse.ArgumentParser(description="PulseScope – multi-channel pulse timing with ADS1115 / MCP3008")
    ap.add_argument("--adc", choices=["ADS1115", "MCP3008", "MCP3208", "SIM"], default="ADS1115")
    ap.add_argument("--run", action="store_true", help="start acquisition immediately")
    ap.add_argument("--windowed", action="store_true", help="normal window instead of maximised")
    args = ap.parse_args()

    # Start the acquisition process before Qt creates any threads.
    ctx = mp.get_context("fork" if sys.platform.startswith("linux") else "spawn")
    cmd_q, out_q = ctx.Queue(), ctx.Queue(maxsize=512)
    worker = ctx.Process(target=worker_main, args=(cmd_q, out_q), daemon=True, name="pulsescope-acq")
    worker.start()
    try:
        n = os.cpu_count() or 1
        if n > 1:
            os.sched_setaffinity(0, set(range(n - 1)))    # keep the GUI off the acquisition core
    except Exception:
        pass

    app = QtWidgets.QApplication(sys.argv)
    app.setStyle("Fusion")
    pg.setConfigOptions(antialias=False)
    win = MainWindow(cmd_q, out_q, args)
    if args.windowed:
        win.resize(1400, 860)
        win.show()
    else:
        win.showMaximized()
    rc = app.exec_()
    cmd_q.put(("quit",))
    worker.join(2)
    if worker.is_alive():
        worker.terminate()
    sys.exit(rc)


if __name__ == "__main__":
    main()
