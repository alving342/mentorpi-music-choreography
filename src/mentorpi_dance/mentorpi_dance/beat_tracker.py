"""Real-time beat tracker (numpy only, no ROS) used by beat_listener.

Feed it chunks of mono audio with process(); it returns the beats it found as
(time_s, energy_0_to_1, period_s).

How it works:
1. Onset strength: positive spectral flux of the log spectrum in each 16 ms
   frame, with extra weight on the bass band (kick drum / bass line).
2. Tempo: autocorrelation of the last seconds of onset strength gives the beat
   period (70-180 BPM). The score also checks twice the period, so it does not
   lock on off-beats.
3. Phase: a comb filter (a row of equally spaced "teeth") refines the period
   and finds where the beats fall. Beats are emitted when the predicted time
   arrives, and the prediction is re-checked every second.
4. Energy: loudness (RMS) since the previous beat, normalized against the
   recent beats so quiet and loud parts of the same song can be told apart.
Beats are only emitted while the sound is louder than the noise gate.
"""
from collections import deque

import numpy as np


class BeatTracker:

    def __init__(self, sr=16000, hop=256, win=1024, min_bpm=70.0, max_bpm=180.0,
                 history_s=8.0, gate_rms=0.01, lead=0.0):
        self.sr, self.hop, self.win = sr, hop, win
        self.frame_dt = hop / sr
        self.window = np.hanning(win)
        self.buf = np.zeros(win)
        self.pending = np.zeros(0)
        self.prev_spec = None
        freqs = np.fft.rfftfreq(win, 1.0 / sr)
        self.low = (freqs > 30) & (freqs < 250)
        self.mean_low = 1e-6
        self.mean_all = 1e-6
        self.min_lag = int(np.floor(60.0 / max_bpm / self.frame_dt))
        self.max_lag = int(np.ceil(60.0 / min_bpm / self.frame_dt))
        self.env = deque(maxlen=int(history_s / self.frame_dt))
        self.rms_hist = deque(maxlen=int(0.5 / self.frame_dt))
        self.gate_rms = gate_rms
        self.lead = lead            # emit beats this many seconds early (latency)
        self.frame = 0
        self.period = None          # seconds
        self.next_beat = None       # predicted time of the next beat (s)
        self.last_beat = None
        self.beat_rms = []
        self.recent_beat_rms = deque(maxlen=32)
        self.loud = False
        self.kernel = np.array([1.0, 2.0, 3.0, 2.0, 1.0]) / 9.0

    def now(self):
        return self.frame * self.frame_dt

    # ------------------------------------------------------------- analysis
    def _onset_strength(self, chunk):
        self.buf = np.concatenate([self.buf[self.hop:], chunk])
        spec = np.log1p(100.0 * np.abs(np.fft.rfft(self.buf * self.window)))
        if self.prev_spec is None:
            self.prev_spec = spec
            return 0.0
        diff = np.maximum(spec - self.prev_spec, 0.0)
        self.prev_spec = spec
        f_low = float(diff[self.low].sum())
        f_all = float(diff.sum())
        # running means so both bands count the same regardless of loudness
        self.mean_low = 0.995 * self.mean_low + 0.005 * f_low
        self.mean_all = 0.995 * self.mean_all + 0.005 * f_all
        return 2.0 * f_low / max(self.mean_low, 1e-6) + f_all / max(self.mean_all, 1e-6)

    def _smoothed_env(self):
        e = np.asarray(self.env)
        return np.convolve(e, self.kernel, mode='same')

    def _estimate_period(self):
        e = self._smoothed_env()
        if len(e) < 4 * self.max_lag:  # ~3.5 s of music before the first guess
            return None
        e = e - e.mean()
        if not e.any():
            return None
        ac = np.correlate(e, e, mode='full')[len(e) - 1:]
        lags = np.arange(self.min_lag, self.max_lag + 1)
        double = np.minimum(2 * lags, len(ac) - 1)
        bpm = 60.0 / (lags * self.frame_dt)
        weight = np.exp(-0.5 * (np.log2(bpm / 120.0) / 1.0) ** 2)
        scores = (ac[lags] + 0.5 * ac[double]) * weight
        i = int(np.argmax(scores))
        lag = float(lags[i])
        if 0 < i < len(scores) - 1:
            a, b, c = scores[i - 1], scores[i], scores[i + 1]
            denom = a - 2 * b + c
            if denom != 0:
                lag += float(np.clip(0.5 * (a - c) / denom, -0.5, 0.5))
        return lag * self.frame_dt

    def _comb(self, e, p):
        """Best (score, offset_frames) of a comb with tooth spacing p frames."""
        n = len(e)
        k_max = int((n - 1) / p)
        if k_max < 2:
            return -1.0, 0
        teeth = np.arange(k_max) * p
        best_o, best_s = 0, -1.0
        for o in range(int(np.ceil(p))):
            idx = np.round(n - 1 - o - teeth).astype(int)
            s = float(e[idx].mean())
            if s > best_s:
                best_o, best_s = o, s
        return best_s, best_o

    def _refine(self, period):
        """Sharpen the period and find the last beat time with a comb filter."""
        e = self._smoothed_env()
        p0 = period / self.frame_dt
        best = (-1.0, p0, 0)
        lo = max(p0 - 1.5, float(self.min_lag))
        hi = min(p0 + 1.5, float(self.max_lag))
        for p in np.arange(lo, hi + 0.01, 0.1):
            score, off = self._comb(e, p)
            if score > best[0]:
                best = (score, p, off)
        _, p, off = best
        return p * self.frame_dt, self.now() - off * self.frame_dt

    def _emit(self, t):
        rms = float(np.mean(self.beat_rms)) if self.beat_rms else 0.0
        self.beat_rms = []
        self.recent_beat_rms.append(rms)
        r = np.asarray(self.recent_beat_rms)
        if len(r) >= 4:
            lo, hi = np.percentile(r, 10), np.percentile(r, 90)
            energy = float(np.clip((rms - lo) / max(hi - lo, 1e-9), 0.0, 1.0))
        else:
            energy = 0.5
        self.last_beat = t
        return (t, energy, self.period)

    # ----------------------------------------------------------------- main
    def process(self, samples):
        """samples: float array in [-1, 1]. Returns list of (t, energy, period)."""
        beats = []
        data = np.concatenate([self.pending, np.asarray(samples, dtype=float)])
        n = len(data) // self.hop
        self.pending = data[n * self.hop:]
        every_second = int(round(1.0 / self.frame_dt))
        for k in range(n):
            chunk = data[k * self.hop:(k + 1) * self.hop]
            self.frame += 1
            t = self.now()
            rms = float(np.sqrt(np.mean(chunk ** 2)))
            self.rms_hist.append(rms)
            self.beat_rms.append(rms)
            self.env.append(self._onset_strength(chunk))

            self.loud = float(np.mean(self.rms_hist)) > self.gate_rms
            if not self.loud:
                self.next_beat = None  # wait and re-lock when the music returns
                continue

            if self.frame % every_second == 0:
                p = self._estimate_period()
                if p:
                    if self.period is not None and abs(p - self.period) < 0.15 * self.period:
                        p = 0.5 * (p + self.period)   # same tempo: smooth it
                    self.period, last = self._refine(p)
                    if last is not None:
                        predicted = last + self.period
                        while predicted <= t:
                            predicted += self.period
                        if self.next_beat is None:
                            self.next_beat = predicted
                        else:
                            # wrapped phase error, mostly corrected
                            err = (predicted - self.next_beat + self.period / 2) \
                                % self.period - self.period / 2
                            self.next_beat += 0.8 * err
                        if self.last_beat is not None:
                            # never two beats closer than half a period
                            self.next_beat = max(self.next_beat,
                                                 self.last_beat + 0.5 * self.period)

            if self.next_beat is not None and t >= self.next_beat - self.lead:
                beats.append(self._emit(self.next_beat))
                self.next_beat += self.period
        return beats
