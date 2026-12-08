"""Online (causal) filtering of a calibrated wrist force for feedback control.

Why. The calibrated wrist force (gravity, gain and bias compensated on the helper) is a good static measurement
but a poor raw feedback signal while the arm moves: in the 8 Dec 2026 carries it carried ~9 N RMS of vibration
during motion, about 70 % of it above 8 Hz and ~80 % above 4 Hz, against 0.4-1.2 N at rest; the sheet's load at
the grip changes with the hands' motion, below ~2 Hz (experiments/hardware/analysis/ft_online_design.py).
Samples arrive at ~100 Hz with gaps of 20-40 ms.

What. Per sample, in order:
1. Hampel spike rejection per axis over the last `hampel_window` samples: a value further than
   max(hampel_k x 1.4826 x MAD, hampel_floor_n) from the window median is replaced by the median.
2. Resampling onto a fixed `rate_hz` grid by linear interpolation between consecutive samples, so a
   fixed-coefficient digital filter applies to irregular arrivals. A gap longer than `max_gap_s` restarts
   the filter at the new sample (reported in `resets`), instead of interpolating across missing data.
3. A Butterworth low-pass of order `order` at `cutoff_hz` (second-order sections, transposed direct form II),
   started in steady state at the first sample so it does not ring up from zero.

Chosen settings (ft_online_design.py, development runs 105115/105548, four held out): second order at 1.5 Hz,
delay 0.15 s; 1 Hz scored the same on the selection rule with 0.225 s delay. Fourth order lost on delay, and
Hampel rejection made every setting worse (the vibration is not isolated spikes), so it is off (window 1).
Remaining error against a zero-phase reference while moving: ~1.0-1.4 N RMS.

Everything is causal: the output at time t uses only samples up to t. The price is a delay, reported by
`delay_s()` (the low-pass group delay at 0 Hz); the controller treats it as measurement latency.
"""
from collections import deque

import numpy as np
from scipy.signal import butter, group_delay, sosfilt_zi, sos2tf


class WristForceFilter:
    def __init__(self, cutoff_hz=1.5, order=2, rate_hz=100., hampel_window=1, hampel_k=3., hampel_floor_n=1.,
                 max_gap_s=.1, restart_samples=9, settle_s=.3):
        values = [cutoff_hz, rate_hz, hampel_k, hampel_floor_n, max_gap_s]
        if (not np.isfinite(values).all() or min(values) <= 0 or cutoff_hz >= rate_hz/2 or int(order) < 1
                or int(hampel_window) < 1):
            raise ValueError('Invalid wrist force filter settings')
        self.cutoff_hz, self.order, self.rate_hz = float(cutoff_hz), int(order), float(rate_hz)
        self.dt = 1./self.rate_hz
        self.hampel_k, self.hampel_floor = float(hampel_k), float(hampel_floor_n)
        self.max_gap = float(max_gap_s)
        # A (re)start begins from the per-axis median of its first `restart_samples` samples, and the output is not
        # ready until `settle_s` later: one spike at a restart must not become the filter's state (2026-12-08: the
        # first sample after the twin's rebuild gap was the arm's start-up jerk, 10 N, and set the force offset).
        self.restart_samples, self.settle = max(1, int(restart_samples)), float(settle_s)
        self.pending = []
        self.ready_t = None
        self.sos = butter(self.order, self.cutoff_hz, fs=self.rate_hz, output='sos')
        self.zi_unit = sosfilt_zi(self.sos)                 # (sections, 2) steady state for a unit input
        self.window = deque(maxlen=int(hampel_window))
        self.state = None                                   # (sections, 2, 3)
        self.last_t = self.last_x = None                    # last accepted (despiked) sample
        self.grid_t = None                                  # time of the newest filter output
        self.value = None                                   # newest filter output (3,)
        self.samples = self.spikes = self.resets = self.rejected = 0

    def delay_s(self):
        """Low-pass group delay near 0 Hz (s): how far the filtered force trails the true slow load."""
        b, a = sos2tf(self.sos)
        return float(group_delay((b, a), w=[1e-3*self.cutoff_hz], fs=self.rate_hz)[1][0])/self.rate_hz

    def _start(self, t, x):
        self.state = self.zi_unit[:, :, None]*x[None, None, :]
        self.grid_t, self.value = t, x.copy()

    def _step(self, x):
        """One fixed-rate filter step on (3,) input; returns (3,) output."""
        for s, (b0, b1, b2, _, a1, a2) in enumerate(self.sos):
            z = self.state[s]
            y = b0*x+z[0]
            z[0] = b1*x-a1*y+z[1]
            z[1] = b2*x-a2*y
            x = y
        return x

    def update(self, t, force):
        """Add a sample at sensor time t (s) with world vector force (3,). Returns the filtered (3,) or None."""
        x = np.asarray(force, float).reshape(3)
        if not np.isfinite(x).all() or not np.isfinite(t) or (self.last_t is not None and t <= self.last_t):
            self.rejected += 1
            return self.value if self.value is not None and self.last_t >= self.ready_t else None
        self.samples += 1
        self.window.append(x)
        if len(self.window) >= 3:
            w = np.array(self.window)
            median = np.median(w, axis=0)
            scale = np.maximum(self.hampel_k*1.4826*np.median(np.abs(w-median), axis=0), self.hampel_floor)
            spike = np.abs(x-median) > scale
            if spike.any():
                self.spikes += 1
                x = np.where(spike, median, x)
        if self.last_t is None or t-self.last_t > self.max_gap or self.pending:
            if self.last_t is not None and not self.pending:
                self.resets += 1
            self.state = self.value = None
            self.pending.append(x)
            self.last_t, self.last_x = t, x
            if len(self.pending) < self.restart_samples:
                return None
            start = np.median(np.array(self.pending), axis=0)
            self.pending = []
            self._start(t, start)
            self.last_x = start
            self.ready_t = t+self.settle
            return None
        else:
            t0, x0 = self.last_t, self.last_x
            while self.grid_t+self.dt <= t+1e-9:
                self.grid_t += self.dt
                a = (self.grid_t-t0)/(t-t0)
                self.value = self._step((1-a)*x0+a*x)
        self.last_t, self.last_x = t, x
        return self.value if t >= self.ready_t else None

    def stats(self):
        return dict(samples=self.samples, spikes=self.spikes, resets=self.resets, rejected=self.rejected)
