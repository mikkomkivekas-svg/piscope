"""Hardware-free tests: run with  python3 -m pytest tests/  (or  python3 tests/test_pulsescope.py)."""
import ctypes
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
import pulsescope as ps  # noqa: E402


def test_spi_struct_and_ioctl():
    assert ctypes.sizeof(ps.SpiIocTransfer) == 32
    assert ps._spi_iow(0, 32) == 0x40206B00        # SPI_IOC_MESSAGE(1)


def test_mcp_commands():
    assert ps.mcp_command("MCP3008", "CH0") == (0x01, 0x80, 0x00)
    assert ps.mcp_command("MCP3008", "CH7") == (0x01, 0xF0, 0x00)
    assert ps.mcp_command("MCP3008", "CH0-CH1") == (0x01, 0x00, 0x00)
    assert ps.mcp_command("MCP3008", "CH1-CH0") == (0x01, 0x10, 0x00)
    assert ps.mcp_command("MCP3008", "CH7-CH6") == (0x01, 0x70, 0x00)
    assert ps.mcp_command("MCP3208", "CH5") == (0x07, 0x40, 0x00)
    assert ps.mcp_command("MCP3208", "CH2-CH3") == (0x04, 0x80, 0x00)


def _pulse_train(fs=50_000, T=2.0, seed=1):
    rng = np.random.default_rng(seed)
    t = np.arange(int(fs * T)) / fs
    starts, widths, s = [], [], 0.003
    while s < T - 0.02:
        w = rng.uniform(0.5e-3, 3e-3)
        starts.append(s)
        widths.append(w)
        s += rng.uniform(5e-3, 12e-3)
    v = rng.normal(0, 0.01, t.size)
    for s0, w in zip(starts, widths):
        v[(t >= s0) & (t < s0 + w)] += 2.0
    return t, v, np.array(starts), np.array(widths), rng


def test_detector_streaming_blocks():
    t, v, starts, widths, rng = _pulse_train()
    det = ps.PulseDetector(level=1.0, hyst=0.1)
    out, i = [], 0
    while i < t.size:
        n = int(rng.integers(1, 3000))
        out += det.process(t[i:i + n], v[i:i + n])
        i += n
    got = np.array(out)
    assert len(got) == len(starts)
    assert np.abs(got[:, 2] - widths).max() < 20e-6          # within one sample (20 us)


def test_detector_negative_polarity():
    t, v, starts, widths, _ = _pulse_train()
    got = np.array(ps.PulseDetector(level=-1.0, hyst=0.1, polarity=-1).process(t, -v))
    assert len(got) == len(starts)
    assert np.abs(got[:, 2] - widths).max() < 20e-6
    assert got[:, 4].mean() < -1.9


def test_edge_times_for_trigger():
    t, v, starts, widths, _ = _pulse_train()
    det = ps.PulseDetector(1.0, 0.1)
    det.process(t, v)
    assert np.abs(np.array(det.rise_times) - starts).max() < 20e-6
    assert np.abs(np.array(det.end_times) - (starts + widths)).max() < 20e-6


def test_gap_flag():
    t, v, starts, _, _ = _pulse_train()
    keep = np.ones(t.size, bool)
    k = np.searchsorted(t, starts[5])
    keep[k - 5:k + 5] = False
    got = np.array(ps.PulseDetector(1.0, 0.1).process(t[keep], v[keep]))
    assert list(np.nonzero(got[:, 5])[0]) == [5]


def test_simulator_multitrace():
    cfg = ps.AcqConfig(adc="SIM", trace_ids=[0, 1, 3], inputs=["s"] * 3, scales=[1, 1, 1], sim_rate=40_000)
    b = ps.SimBackend(cfg)
    b.open()
    t, v, ch = map(np.concatenate, zip(*[b.read() for _ in range(40)]))
    assert set(np.unique(ch)) == {0, 1, 3}
    for k, lvl, w_exp in ((0, 1.0, 2.0e-3), (1, 0.75, 1.0e-3), (3, 1.25, 3.0e-3)):
        m = ch == k
        p = ps.PulseDetector(lvl, 0.1).process(t[m], v[m])
        assert len(p) > 3
        assert abs(np.mean([x[2] for x in p]) - w_exp) < 0.1 * w_exp


def test_rate_estimates():
    assert ps.estimate_rate("ADS1115", 1)[1] == 860.0
    tot, per = ps.estimate_rate("MCP3008", 4, 1.35e6)
    assert 25_000 < tot < 45_000 and abs(per - tot / 4) < 1e-9


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn()
            print("ok ", name)
