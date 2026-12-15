"""HORIZON BUSINESS CENTER - Stage 09.6 music REV2: three original soundtracks synthesised in Python.

A  Premium Cinematic Techno   F minor, 120 BPM four-on-the-floor, rolling 16th bass, supersaw chords, pluck arp, lead
B  Futuristic Luxury          D major / lydian, 120 BPM half-time, soft additive piano, warm pad, FM glass, sub
C  Dark Cinematic Electronic  D harmonic minor, 120 BPM trailer hybrid, reese drone, 16th ostinato, braams, toms

All sound is generated here (polyBLEP oscillators, TPT state-variable filters, Karplus-Strong strings, additive piano,
synthetic drums, convolution reverb with a synthetic impulse response, kick sidechain, bus compression), with no
samples, loops or third-party recordings. Locked to the approved 33.5 s animation: 3D impact on the beat at 14.0 s,
climax at 27.0 s (statistics card), ending resolved by 33.5 s.

Run with the project venv (numpy, scipy, numba, pedalboard):
  .venv/Scripts/python horizon_bc_music_rev2.py OUT_DIR VIDEO_NO_AUDIO.mp4 [A B C]
Writes per variant a mastered 24-bit 48 kHz WAV (-14 LUFS, true peak <= -1.5 dBTP after AAC) and an MP4 with the
video stream copied (-c:v copy) and AAC 320 kb/s 48 kHz stereo audio, plus HBC_Music_REV2.json.
"""

import json
import math
import os
import re
import shutil
import subprocess
import sys
import time
import wave

import numpy as np
import pedalboard as pb
from numba import njit
from scipy.signal import fftconvolve

SR, DUR, BPM = 48000, 33.5, 120.0
BEAT, BAR = 60.0 / BPM, 4 * 60.0 / BPM
N = int(round(SR * DUR))
TIMELINE = {"intrigue": [0, 9], "tension": [9, 12], "to_3d": [12, 16], "impact_3d": 14.0, "flythrough": [16, 22],
            "build": [22, 27], "climax_reveal": 27.0, "ending": [27, 33.5]}


# =============================================================================
# DSP core
# =============================================================================
def mtof(m):
    return 440.0 * 2.0 ** ((np.asarray(m, float) - 69.0) / 12.0)


def ns(t):
    return int(round(t * SR))


@njit(cache=True)
def _saw(freq, p0):
    n = freq.shape[0]
    out = np.empty(n)
    p = p0
    for i in range(n):
        dt = freq[i] / SR
        p += dt
        if p >= 1.0:
            p -= 1.0
        v = 2.0 * p - 1.0
        if p < dt:
            t = p / dt
            v -= t + t - t * t - 1.0
        elif p > 1.0 - dt:
            t = (p - 1.0) / dt
            v -= t * t + t + t + 1.0
        out[i] = v
    return out


@njit(cache=True)
def _svf(x, fc, q, mode):
    """Zavalishin TPT state-variable filter, per-sample cutoff. mode 0 low, 1 band, 2 high."""
    n = x.shape[0]
    out = np.empty(n)
    ic1 = 0.0
    ic2 = 0.0
    k = 1.0 / q
    for i in range(n):
        f = min(max(fc[i], 20.0), SR * 0.45)
        g = math.tan(math.pi * f / SR)
        a1 = 1.0 / (1.0 + g * (g + k))
        a2 = g * a1
        a3 = g * a2
        v3 = x[i] - ic2
        v1 = a1 * ic1 + a2 * v3
        v2 = ic2 + a2 * ic1 + a3 * v3
        ic1 = 2.0 * v1 - ic1
        ic2 = 2.0 * v2 - ic2
        if mode == 0:
            out[i] = v2
        elif mode == 1:
            out[i] = v1
        else:
            out[i] = x[i] - k * v1 - v2
    return out


@njit(cache=True)
def _ks(f, n, decay, bright, seed):
    """Karplus-Strong plucked string with a one-zero damping filter and fractional delay."""
    np.random.seed(seed)
    L = SR / f
    Li = int(L)
    frac = L - Li
    buf = np.random.uniform(-1.0, 1.0, Li + 2)
    for j in range(1, Li + 2):                       # pluck brightness: pre-filter the excitation
        buf[j] = bright * buf[j] + (1.0 - bright) * buf[j - 1]
    out = np.empty(n)
    m = Li + 2
    prev = 0.0
    for i in range(n):
        a = buf[i % m]
        b = buf[(i + 1) % m]
        y = (1.0 - frac) * a + frac * b
        v = decay * (0.5 * y + 0.5 * prev)
        prev = y
        buf[i % m] = v
        out[i] = y
    return out


def svf(x, fc, q=0.707, mode="lp"):
    fc = np.broadcast_to(np.asarray(fc, float), x.shape).astype(float)
    return _svf(np.ascontiguousarray(x, float), np.ascontiguousarray(fc), float(q),
                {"lp": 0, "bp": 1, "hp": 2}[mode])


def saw(freq, n, phase=None, rng=None):
    f = np.broadcast_to(np.asarray(freq, float), (n,)).astype(float)
    p0 = rng.random() if (phase is None and rng is not None) else (phase or 0.0)
    return _saw(np.ascontiguousarray(f), float(p0))


def env(n, a=0.005, d=0.2, s=0.7, rel_at=None, r=0.3, curve=1.0):
    """ADSR; rel_at in seconds (note-off) within the buffer."""
    t = np.arange(n) / SR
    e = np.where(t < a, (t / max(a, 1e-5)) ** curve, s + (1 - s) * np.exp(-(t - a) / max(d, 1e-5)))
    if rel_at is not None:
        k = ns(rel_at)
        if k < n:
            e[k:] = e[k] * np.exp(-(t[k:] - t[k]) / max(r, 1e-5))
    return e


def ramp(t, t0, t1, v0, v1):
    x = np.clip((t - t0) / (t1 - t0), 0.0, 1.0)
    x = x * x * (3 - 2 * x)
    return v0 + (v1 - v0) * x


class Bus:
    def __init__(self):
        self.x = np.zeros((2, N))

    def add(self, t, buf, gain=1.0, pan=0.0):
        i = ns(t)
        if i >= N or i + len(buf) <= 0:
            return
        if buf.ndim == 1:
            a = (pan + 1.0) * math.pi / 4.0
            buf = np.stack([buf * math.cos(a), buf * math.sin(a)]) * math.sqrt(2)
        j0 = max(0, -i)
        buf = buf[:, j0:N - i]
        i = max(i, 0)
        self.x[:, i:i + buf.shape[1]] += buf * gain


def supersaw(freq, n, rng, voices=7, detune=18.0, width=0.8):
    """Detuned saw stack, stereo spread (cents spread `detune`)."""
    out = np.zeros((2, n))
    for k in range(voices):
        c = (k - (voices - 1) / 2) / ((voices - 1) / 2) * detune
        v = saw(freq * 2 ** (c / 1200.0), n, rng=rng)
        p = (k / (voices - 1) * 2 - 1) * width
        a = (p + 1) * math.pi / 4
        out[0] += v * math.cos(a)
        out[1] += v * math.sin(a)
    return out / voices * 1.6


def noise(n, rng):
    return rng.standard_normal(n)


# ---------------------------------------------------------------- instruments
def kick(kind, rng):
    if kind == "techno":
        n, f0, f1, pd, ad, cl, drv = ns(0.55), 46, 190, 0.032, 0.30, 0.5, 2.2
    elif kind == "soft":
        n, f0, f1, pd, ad, cl, drv = ns(0.45), 52, 120, 0.04, 0.22, 0.12, 1.2
    else:                                                    # trailer: deep, long
        n, f0, f1, pd, ad, cl, drv = ns(1.1), 38, 150, 0.06, 0.55, 0.35, 2.8
    t = np.arange(n) / SR
    f = f0 + (f1 - f0) * np.exp(-t / pd)
    x = np.sin(2 * np.pi * np.cumsum(f) / SR) * np.exp(-t / ad) * (1 - np.exp(-t / 0.0012))
    x += cl * svf(noise(n, rng), 3500, 0.8, "hp") * np.exp(-t / 0.004)
    return np.tanh(drv * x) / np.tanh(drv)


def hat(rng, open_=False, tone=1.0):
    n = ns(0.45 if open_ else 0.09)
    t = np.arange(n) / SR
    ratios = np.array([205.3, 304.4, 369.6, 522.7, 540.0, 800.0]) * 1.4 * tone
    x = sum(np.sign(np.sin(2 * np.pi * r * t + rng.random() * 6.28)) for r in ratios) / 6.0
    x = 0.6 * x + 0.4 * noise(n, rng)
    x = svf(svf(x, 7200, 0.9, "hp"), 11000, 0.6, "lp")
    return x * np.exp(-t / (0.12 if open_ else 0.022))


def clap(rng):
    n = ns(0.35)
    t = np.arange(n) / SR
    e = np.zeros(n)
    for d in (0.0, 0.011, 0.022):
        e += (t >= d) * np.exp(-(t - d).clip(0) / 0.006)
    e += (t >= 0.03) * np.exp(-(t - 0.03).clip(0) / 0.09) * 0.6
    return svf(noise(n, rng), 1400, 1.4, "bp") * e * 2.2


def rim(rng, f=1750.0):
    n = ns(0.12)
    t = np.arange(n) / SR
    return (np.sin(2 * np.pi * f * t) * np.exp(-t / 0.012) + 0.6 * svf(noise(n, rng), 3000, 2, "bp")
            * np.exp(-t / 0.006))


def snare(rng, big=False):
    n = ns(0.9 if big else 0.4)
    t = np.arange(n) / SR
    body = np.sin(2 * np.pi * (175 + 60 * np.exp(-t / 0.02)) * t) * np.exp(-t / 0.06)
    nz = svf(noise(n, rng), 1800 if big else 2400, 0.7, "hp") * np.exp(-t / (0.22 if big else 0.12))
    return np.tanh(1.6 * (0.7 * body + nz))


def shaker(rng):
    n = ns(0.08)
    t = np.arange(n) / SR
    return svf(noise(n, rng), 6500, 1.2, "bp") * np.sin(np.pi * np.clip(t / 0.06, 0, 1)) ** 2


def tom(rng, f=110.0, decay=0.45, drive=1.8):
    n = ns(decay * 4)
    t = np.arange(n) / SR
    ff = f * (0.75 + 0.6 * np.exp(-t / 0.05))
    x = np.sin(2 * np.pi * np.cumsum(ff) / SR) * np.exp(-t / decay)
    x += 0.35 * svf(noise(n, rng), 900, 1, "lp") * np.exp(-t / 0.03)
    return np.tanh(drive * x) / np.tanh(drive)


def impact(rng, size=1.0):
    n = ns(4.0)
    t = np.arange(n) / SR
    sub = np.sin(2 * np.pi * np.cumsum(30 + 45 * np.exp(-t / 0.5)) / SR) * np.exp(-t / (1.2 * size))
    crash = svf(noise(n, rng), 300, 0.7, "hp") * np.exp(-t / (0.9 * size)) * 0.35
    thump = svf(noise(n, rng), 160, 1.0, "lp") * np.exp(-t / 0.08) * 1.2
    return np.tanh(1.5 * (sub + thump)) + crash


def riser(rng, length, f_from=300.0, f_to=9000.0, tonal=None, q=2.0):
    n = ns(length)
    t = np.arange(n) / SR
    x = (t / length)
    fc = f_from * (f_to / f_from) ** x
    out = svf(noise(n, rng), fc, q, "bp") * x ** 2.2
    st = np.stack([out, np.roll(out, 211)])
    if tonal is not None:
        st += supersaw(tonal * 2 ** (2.0 * x), n, rng, voices=5, detune=25) * (x ** 2.5) * 0.35
    return st


def reverse_swell(rng, length):
    n = ns(length)
    t = np.arange(n) / SR
    x = svf(noise(n, rng), 2500, 0.7, "hp") * np.exp((t - length) / (length * 0.35))
    return np.stack([x, np.roll(x, 173)])


def piano(m, dur, vel, rng):
    """Additive piano tone: inharmonic partials, three detuned strings, two-stage decay, hammer, damper."""
    f0 = float(mtof(m))
    n = ns(dur + 1.6)
    t = np.arange(n) / SR
    B = 0.00035 * (f0 / 261.6) ** 0.5
    tau1 = float(np.clip(5.5 * (261.6 / f0) ** 0.6, 1.2, 9.0))
    tilt = 0.55 + 0.25 * vel
    x = np.zeros(n)
    for k in range(1, 17):
        fk = k * f0 * math.sqrt(1 + B * k * k)
        if fk > 15000:
            break
        ak = tilt ** (k - 1) / k ** 0.7
        tk = tau1 / (1 + 0.45 * (k - 1))
        dec = 0.68 * np.exp(-t / (tk * 0.18)) + 0.32 * np.exp(-t / tk)
        for c in (-0.35, 0.0, 0.35):
            x += ak * np.sin(2 * np.pi * fk * 2 ** (c / 1200) * t + rng.random() * 6.28) * dec / 3
    x *= 1 - np.exp(-t / 0.002)
    k = ns(dur)
    x[k:] *= np.exp(-(t[k:] - t[k]) / 0.22)
    ham = svf(noise(ns(0.03), rng), 1800 + 1500 * vel, 1, "lp") * np.exp(-np.arange(ns(0.03)) / SR / 0.004)
    x[:len(ham)] += ham * 0.08 * vel
    return x * vel


def fm_bell(m, dur, rng, ratio=3.5, index=3.0):
    f = float(mtof(m))
    n = ns(dur)
    t = np.arange(n) / SR
    mod = index * np.exp(-t / 0.6)
    x = np.sin(2 * np.pi * f * t + mod * np.sin(2 * np.pi * f * ratio * t)) * np.exp(-t / (dur * 0.35))
    return x * (1 - np.exp(-t / 0.002))


def pluck(m, dur, rng, bright=0.7, decay=0.996):
    n = ns(dur)
    return _ks(float(mtof(m)), n, decay, bright, int(rng.integers(1 << 30))) * env(n, 0.001, 9, 1.0)


def pad_chord(notes, dur, rng, cutoff, q=0.9, detune=14.0, voices=5, attack=0.8, release=1.2, width=0.9):
    n = ns(dur + release * 3)
    out = np.zeros((2, n))
    for m in notes:
        out += supersaw(float(mtof(m)), n, rng, voices=voices, detune=detune, width=width)
    e = env(n, attack, 1.5, 0.85, rel_at=dur, r=release, curve=1.5)
    c = (np.full(n, float(cutoff)) if np.ndim(cutoff) == 0
         else np.pad(np.asarray(cutoff, float)[:n], (0, max(0, n - len(cutoff))), mode="edge"))
    out = np.stack([svf(out[0], c, q), svf(out[1], c, q)]) * e
    return out / max(len(notes), 1) * 1.2


def mono_synth(m, dur, rng, cutoff=900, env_amt=2500, q=2.5, decay=0.12, sub=0.6, glide_from=None, shape="saw"):
    n = ns(dur + 0.25)
    f = float(mtof(m))
    fr = np.full(n, f)
    if glide_from is not None:
        g = float(mtof(glide_from))
        k = min(n, ns(0.06))
        fr[:k] = g * (f / g) ** (np.arange(k) / k)
    x = saw(fr, n, rng=rng)
    if shape == "square":
        x = x - saw(fr, n, phase=0.5)
    x = x + sub * np.sin(2 * np.pi * np.cumsum(fr) / SR)
    t = np.arange(n) / SR
    fc = cutoff + env_amt * np.exp(-t / decay)
    return svf(x, fc, q) * env(n, 0.003, decay * 2, 0.5, rel_at=dur, r=0.05)


def lead(m, dur, rng, cutoff=2400.0, vib=0.12, brass=False, glide_from=None):
    n = ns(dur + 0.6)
    t = np.arange(n) / SR
    f = float(mtof(m)) * 2 ** (vib / 12 * np.sin(2 * np.pi * 5.2 * t) * (1 - np.exp(-t / 0.35)))
    if glide_from is not None:
        g = float(mtof(glide_from))
        k = min(n, ns(0.08))
        f[:k] *= (g / float(mtof(m))) ** (1 - np.arange(k) / k)
    x = supersaw(f, n, rng, voices=3, detune=9, width=0.3).mean(axis=0)
    fc = cutoff * (0.45 + 0.55 * (1 - np.exp(-t / (0.09 if brass else 0.02))))
    x = svf(x, fc, 1.2)
    return x * env(n, 0.04 if brass else 0.012, 0.4, 0.75, rel_at=dur, r=0.18)


def braam(roots, dur, rng, drive=3.0):
    n = ns(dur + 1.5)
    t = np.arange(n) / SR
    x = np.zeros((2, n))
    for m in roots:
        x += supersaw(float(mtof(m)), n, rng, voices=7, detune=22, width=0.7)
    fc = 180 + 2000 * (1 - np.exp(-t / 0.12)) * np.exp(-t / 0.9) + 250
    x = np.stack([svf(x[0], fc, 1.6), svf(x[1], fc, 1.6)])
    x = np.tanh(drive * x / len(roots)) / np.tanh(drive)
    return x * env(n, 0.03, 1.2, 0.55, rel_at=dur, r=0.8)


def reese(m, dur, rng, cutoff=320.0):
    n = ns(dur + 0.6)
    f = float(mtof(m))
    x = saw(f * 1.0035, n, rng=rng) + saw(f * 0.9965, n, rng=rng)
    x = svf(x, cutoff, 1.1) + 0.7 * np.sin(2 * np.pi * f * np.arange(n) / SR)
    return np.tanh(1.4 * x) * env(n, 0.25, 2, 0.9, rel_at=dur, r=0.4)


def ir(rt60, rng, pre=0.02, damp=6000.0, er=12, size=1.0):
    """Synthetic stereo hall impulse response: early reflections + decorrelated, darkening diffuse tail."""
    L = ns(rt60 * 1.3)
    t = np.arange(L) / SR
    out = np.zeros((2, L))
    for c in range(2):
        tail = rng.standard_normal(L) * np.exp(-6.9 * t / rt60)
        bright = svf(tail, damp, 0.6)
        dark = svf(tail, damp * 0.25, 0.6)
        mix = np.exp(-t / (rt60 * 0.3))
        tl = bright * mix + dark * (1 - mix)
        tl[: ns(pre + 0.012 * size)] *= np.linspace(0, 1, ns(pre + 0.012 * size)) ** 2
        tl[: ns(pre)] = 0
        for _k in range(er):
            d = ns(pre + rng.uniform(0.004, 0.05) * size)
            tl[d] += rng.uniform(0.3, 0.8) * (1 if rng.random() > 0.5 else -1)
        out[c] = tl / np.sqrt(np.sum(tl ** 2))
    return out


def convolve(x, h):
    return np.stack([fftconvolve(x[0], h[0])[:N], fftconvolve(x[1], h[1])[:N]])


def sidechain(kick_times, depth=0.5, release=0.16, shape=1.0):
    g = np.ones(N)
    for kt in kick_times:
        i = ns(kt)
        k = min(N - i, ns(0.5))
        if k <= 0:
            continue
        tt = np.arange(k) / SR
        g[i:i + k] *= 1 - depth * np.exp(-(tt / release) ** shape) * np.clip(tt / 0.004, 0, 1)
    return g


def board(x, fx):
    return pb.Pedalboard(fx)(x.astype(np.float32), SR).astype(float)


def section_gain(t, pts):
    """Piecewise smooth gain from (time, value) points."""
    out = np.full(N, pts[0][1], float)
    for (t0, v0), (t1, v1) in zip(pts, pts[1:], strict=False):
        m = (t >= t0)
        out[m] = ramp(t[m], t0, t1, v0, v1)
    return out


T = np.arange(N) / SR


def mixdown(buses, verb_sends, h, master_fx, sc=None, ride=None):
    """buses: name -> Bus; verb_sends: name -> send level; sidechain array applied to names in sc."""
    dry = np.zeros((2, N))
    send = np.zeros((2, N))
    for k, b in buses.items():
        x = b.x * (sc if (sc is not None and k in ("pad", "bass", "keys", "arp", "lead", "drone", "strings"))
                   else 1.0)
        dry += x
        send += x * verb_sends.get(k, 0.0)
    wet = convolve(send, h)
    mix = dry + wet
    mix = board(mix, master_fx)
    if ride:                                                  # macro dynamics: smooth master fader ride (dB points)
        mix = mix * 10.0 ** (section_gain(T, ride) / 20.0)
    fade = np.clip((N - 1 - np.arange(N)) / ns(0.35), 0, 1)
    return mix * np.clip(np.arange(N) / ns(0.01), 0, 1) * fade


# =============================================================================
# A - Premium Cinematic Techno
# =============================================================================
def track_a(rng):
    Fm9, Db, Ab, Eb, Csus = [53, 56, 60, 63, 67], [49, 53, 56, 60, 65], [48, 51, 56, 60, 67], [51, 55, 58, 63, 67], \
        [48, 53, 55, 60, 67]
    roots = {"Fm": 29, "Db": 25, "Ab": 32, "Eb": 27, "C": 24}
    prog = [(0, "Fm", Fm9), (6, "Db", Db), (10, "Eb", Eb), (12, "C", Csus), (14, "Fm", Fm9), (16, "Db", Db),
            (18, "Ab", Ab), (20, "Eb", Eb), (22, "Fm", Fm9), (24, "Db", Db), (25, "Ab", Ab), (26, "C", Csus),
            (27, "Fm", Fm9), (29, "Db", Db), (30, "Eb", Eb), (31, "Fm", Fm9 + [72]), (33.5, None, None)]
    B = {k: Bus() for k in ("drums", "bass", "pad", "arp", "lead", "fx", "tex")}

    def chord_at(tt):
        c = [p for p in prog if p[0] <= tt and p[1]][-1]
        return c

    # pad: supersaw chords, cutoff opens with the story
    for (t0, nm, ch), (t1, _a, _b) in zip(prog, prog[1:], strict=False):
        if nm is None:
            continue
        dur = (DUR - t0) if t0 >= 31 else (t1 - t0)
        tt = t0 + np.arange(ns(dur + 4)) / SR
        cut = (ramp(tt, 0, 9, 500, 1100) + ramp(tt, 9, 12, 0, 700) + ramp(tt, 12, 14, 0, 900)
               + ramp(tt, 22, 27, 0, 2600) - ramp(tt, 31, 33.5, 0, 3200))
        B["pad"].add(t0, pad_chord(ch, dur, rng, cut, q=1.1, detune=16, attack=1.0 if t0 < 14 else 0.25,
                                   release=1.0 if t0 < 31 else 1.8), gain=0.42)
    # rolling bass (16ths, skip the downbeat), filter rides
    for s in np.arange(4.0, 31.0, BEAT / 4):
        pos = int(round((s % BEAT) / (BEAT / 4)))
        if pos == 0 or (12.0 <= s < 14.0) or (25.75 <= s < 27.0):
            continue
        nm = chord_at(s)[1]
        r = roots[nm] + 12 + (12 if pos == 2 and s >= 16 else 0)
        cut = 180 + (s > 9) * 250 + (s >= 14) * 350 + (s >= 22) * min((s - 22) * 120, 600) + (s >= 27) * 300
        B["bass"].add(s, mono_synth(r, BEAT / 4 * 0.9, rng, cutoff=cut, env_amt=900 + (s >= 14) * 1400, q=3.2,
                                    decay=0.07, sub=0.9), gain=min(0.22 + 0.03 * (s - 4), 0.46) + 0.24 * (s >= 14))
    # sub on the beats after the drop
    for s in np.arange(14.0, 31.0, BEAT):
        if 25.75 <= s < 27.0:
            continue
        n_ = ns(BEAT)
        tt = np.arange(n_) / SR
        f = float(mtof(roots[chord_at(s)[1]]))
        B["bass"].add(s + 0.06, np.sin(2 * np.pi * f * tt) * env(n_, 0.02, 0.3, 0.7, rel_at=0.38, r=0.05),
                      gain=0.45)
    # drums
    kicks = [s for s in np.arange(14.0, 25.75, BEAT)] + [s for s in np.arange(27.0, 31.01, BEAT)]
    kicks += [s for s in np.arange(9.0, 12.0, BEAT)]
    kk = kick("techno", rng)
    for s in kicks:
        B["drums"].add(s, kk, gain=0.62 if s < 12 else 0.95)
    for s in np.arange(6.0, 31.0, BEAT / 4):
        if 12.0 <= s < 13.0:
            continue
        acc = 1.0 if int(round(s / (BEAT / 4))) % 2 else 0.55
        lvl = 0.05 + 0.05 * (s > 9) + 0.04 * (s >= 14) + 0.03 * (s >= 27)
        B["drums"].add(s, hat(rng, tone=1.0 + 0.04 * rng.standard_normal()), gain=lvl * acc,
                       pan=0.35 * math.sin(s * 1.7))
    for s in np.arange(14.25, 31.0, BEAT):
        if 25.75 <= s < 27.0:
            continue
        B["drums"].add(s, hat(rng, open_=True), gain=0.11, pan=-0.2)
    for s in np.arange(16.5, 31.0, 2 * BEAT):
        if 25.75 <= s < 27.0:
            continue
        B["drums"].add(s, clap(rng), gain=0.42, pan=0.05)
    for s in (16.875, 17.625, 18.375, 19.125, 19.875, 20.875, 21.375, 22.875, 23.625, 24.375, 28.875, 29.625):
        B["drums"].add(s, rim(rng, 1600 + 300 * rng.random()), gain=0.16, pan=0.5 * rng.choice([-1, 1]))
    # snare roll into the climax (8ths -> 16ths -> 32nds)
    s, step = 25.0, BEAT / 2
    while s < 26.95:
        B["drums"].add(s, snare(rng), gain=0.06 + 0.2 * (s - 25.0) / 2.0, pan=0.1)
        s += step
        if s >= 26.0:
            step = BEAT / 4
        if s >= 26.5:
            step = BEAT / 8
    # pluck arp (16ths) 18-25.75 and 27-31, dotted-8th ping-pong echo
    arp = Bus()
    order = [0, 2, 4, 3, 1, 4, 2, 3]
    for i, s in enumerate(np.arange(18.0, 31.0, BEAT / 4)):
        if 25.75 <= s < 27.0:
            continue
        ch = chord_at(s)[2]
        m = ch[order[i % 8] % len(ch)] + 12
        arp.add(s, pluck(m, 0.6, rng, bright=0.55 + 0.25 * (s > 22), decay=0.994), gain=0.22,
                pan=0.55 if i % 2 else -0.55)
    B["arp"].x = board(arp.x, [pb.Delay(delay_seconds=0.375, feedback=0.38, mix=0.32)])
    # lead hook: 22-25.75 (filtered, first statement), 27-31 (full)
    phrase = [(0.0, 72, 0.45), (0.5, 75, 0.45), (1.0, 77, 0.9), (2.0, 80, 0.45), (2.5, 79, 0.45), (3.0, 77, 0.45),
              (3.5, 75, 0.45)]
    phrase2 = [(0.0, 84, 0.45), (0.5, 82, 0.45), (1.0, 80, 0.9), (2.0, 79, 0.45), (2.5, 77, 0.45), (3.0, 75, 0.9)]
    lead_bus = Bus()
    for base, ph, cut, g in ((22.0, phrase, 1500, 0.16), (27.0, phrase2, 3400, 0.22), (29.0, phrase, 3000, 0.2)):
        prev = None
        for o, m, d in ph:
            if base + o >= 31.0:
                continue
            lead_bus.add(base + o, lead(m, d, rng, cutoff=cut, glide_from=prev), gain=g, pan=0.0)
            prev = m
    B["lead"].x = board(lead_bus.x, [pb.Chorus(rate_hz=0.6, depth=0.2, mix=0.35),
                                     pb.Delay(delay_seconds=0.375, feedback=0.3, mix=0.22)])
    # intrigue texture 0-12: sparse high plucks + air
    pent = [77, 80, 82, 84, 87, 89, 92]
    for _k in range(30):
        s = rng.uniform(0.3, 11.5)
        B["tex"].add(s, pluck(pent[rng.integers(len(pent))], 1.6, rng, bright=0.4, decay=0.998), gain=0.12,
                     pan=rng.uniform(-0.9, 0.9))
    air = svf(noise(N, rng), 900 + 600 * np.sin(2 * np.pi * T / 7.0), 0.8, "bp") * ramp(T, 0, 3, 0, 1) * \
        (1 - ramp(T, 10, 14, 0, 1)) * 0.05
    B["tex"].add(0, np.stack([air, np.roll(air, 337)]))
    # risers / impacts
    B["fx"].add(11.0, riser(rng, 3.0, tonal=110.0), gain=0.35)
    B["fx"].add(12.8, reverse_swell(rng, 1.2), gain=0.25)
    B["fx"].add(14.0, impact(rng, 1.0), gain=0.6)
    B["fx"].add(24.6, riser(rng, 2.4, f_from=400, tonal=146.8), gain=0.26)
    B["fx"].add(25.9, reverse_swell(rng, 1.1), gain=0.16)
    B["fx"].add(27.0, impact(rng, 1.3), gain=0.65)
    B["fx"].add(31.0, impact(rng, 0.8), gain=0.25)
    sc = sidechain(kicks, depth=0.55, release=0.14)
    h = ir(2.6, rng, pre=0.025, damp=7000)
    master = [pb.HighpassFilter(28), pb.LowShelfFilter(110, -3.0, 0.7), pb.PeakFilter(3000, 3.0, 0.7),
              pb.HighShelfFilter(9000, 2.5),
              pb.Compressor(threshold_db=-16, ratio=2.2, attack_ms=25, release_ms=180)]
    sends = {"pad": 0.32, "arp": 0.35, "lead": 0.28, "fx": 0.4, "tex": 0.6, "drums": 0.07, "bass": 0.02}
    ride = [(0, 1.0), (4, -2.0), (9, -0.5), (12, 0.0), (24, 0.0), (26.8, -0.5), (27.0, 1.5), (29, 1.0), (31, 0.0)]
    return mixdown(B, sends, h, master, sc, ride), {"key": "F minor", "bpm": BPM, "groove": "four-on-the-floor techno",
                                             "harmony": "Fm9 - Dbmaj7 - Ab/C - Eb6 - Csus (dominant pull)"}


# =============================================================================
# B - Futuristic Luxury
# =============================================================================
def track_b(rng):
    D9, Bm11, G9, Asus, A = [50, 57, 61, 64, 66], [47, 54, 57, 62, 64], [43, 50, 54, 57, 61], [45, 52, 57, 59, 62], \
        [45, 52, 57, 61, 64]
    roots = {"D": 38, "Bm": 35, "G": 31, "A": 33}
    prog = [(0, "D", D9), (4, "Bm", Bm11), (8, "G", G9), (10, "A", Asus), (12, "Bm", Bm11), (14, "D", D9),
            (16, "Bm", Bm11), (18, "G", G9), (20, "A", A), (22, "D", D9), (24, "Bm", Bm11), (25, "G", G9),
            (26, "A", Asus), (26.5, "A", A), (27, "D", D9), (29, "G", G9), (30, "A", A), (31, "D", D9),
            (33.5, None, None)]
    B = {k: Bus() for k in ("drums", "bass", "pad", "keys", "glass", "fx", "lead")}

    def chord_at(tt):
        return [p for p in prog if p[0] <= tt and p[1]][-1]

    for (t0, nm, ch), (t1, _a, _b) in zip(prog, prog[1:], strict=False):
        if nm is None:
            continue
        dur = (DUR - t0) if t0 >= 31 else (t1 - t0)
        tt = t0 + np.arange(ns(dur + 4)) / SR
        cut = ramp(tt, 0, 12, 700, 1300) + ramp(tt, 14, 22, 0, 600) + ramp(tt, 22, 27, 0, 1800) - \
            ramp(tt, 31, 33.5, 0, 2200)
        B["pad"].add(t0, pad_chord([m + 12 for m in ch[1:]], dur, rng, cut, q=0.7, detune=8, voices=3,
                                   attack=1.2 if t0 < 27 else 0.4, release=1.6), gain=0.24)
    # piano ostinato: broken chord 8ths, right hand; humanised timing and velocity
    pat = [0, 2, 4, 1, 3, 4, 2, 3]
    keys = Bus()
    for i, s in enumerate(np.arange(0.5, 31.0, BEAT / 2)):
        if 13.5 <= s < 14.0 or 26.75 <= s < 27.0:
            continue
        ch = chord_at(s)[2]
        m = ch[1:][pat[i % 8] % 4] + 12
        v = 0.42 + 0.1 * (i % 4 == 0) + 0.06 * rng.standard_normal() + 0.15 * (s >= 22) + 0.1 * (s >= 27)
        keys.add(s + rng.normal(0, 0.004), piano(m, 0.45, float(np.clip(v, 0.2, 0.9)), rng), gain=0.3,
                 pan=float(np.clip((m - 66) / 18, -0.6, 0.6)))
    for (t0, nm, _ch) in [p for p in prog if p[1]]:                 # left hand: soft octave roots
        if t0 < 9:
            continue
        r = roots[nm] + 12
        keys.add(t0, piano(r, 1.4, 0.45, rng) + piano(r + 12, 1.4, 0.3, rng), gain=0.26, pan=-0.3)
    melody = [(22.0, 78, 0.9), (23.0, 76, 0.45), (23.5, 74, 0.45), (24.0, 81, 0.9), (25.0, 79, 0.45),
              (25.5, 78, 0.45), (26.0, 76, 0.9), (27.0, 78, 0.9), (28.0, 76, 0.45), (28.5, 74, 0.45),
              (29.0, 83, 0.9), (30.0, 81, 0.45), (30.5, 79, 0.45), (31.0, 78, 2.0)]
    for s, m, d in melody:
        v = 0.7 if s >= 27 else 0.58
        keys.add(s, piano(m, d, v, rng) + 0.5 * piano(m - 12, d, v * 0.6, rng), gain=0.34, pan=0.15)
    for k_, m in enumerate([50, 57, 62, 66, 69, 74, 78]):          # final rolled Dmaj9 chord
        keys.add(31.0 + 0.045 * k_, piano(m, 2.4, 0.55, rng), gain=0.26, pan=-0.4 + 0.13 * k_)
    B["keys"].x = board(keys.x, [pb.Chorus(rate_hz=0.3, depth=0.12, mix=0.18)])
    # glass FM bells: sparse, high, wide
    for s in list(np.arange(1.0, 13.0, 1.5)) + list(np.arange(27.25, 32.0, 0.75)):
        ch = chord_at(s)[2]
        m = ch[int(rng.integers(1, len(ch)))] + 24
        B["glass"].add(s, fm_bell(m, 2.5, rng, ratio=3.5, index=2.2), gain=0.06, pan=rng.uniform(-0.8, 0.8))
    B["glass"].x = board(B["glass"].x, [pb.Delay(delay_seconds=0.75, feedback=0.45, mix=0.4)])
    # warm pulse 9-14, sub bass from 14
    for s in np.arange(9.0, 13.5, BEAT / 2):
        r = roots[chord_at(s)[1]] + 12
        B["bass"].add(s, mono_synth(r, 0.2, rng, cutoff=260 + 80 * (s - 9), env_amt=500, q=1.2, decay=0.09,
                                    sub=0.4), gain=0.2 + 0.05 * (s - 9))
    bass_rh = [0.0, 0.75, 1.0, 1.5]                                  # syncopated half-time sub line per bar
    for bar in np.arange(14.0, 31.0, BAR):
        for o in bass_rh:
            s = bar + o
            if 26.75 <= s < 27.0 or s >= 31.0:
                continue
            f = float(mtof(roots[chord_at(s)[1]]))
            n_ = ns(0.5)
            tt = np.arange(n_) / SR
            x = np.sin(2 * np.pi * f * tt) + 0.25 * np.sin(4 * np.pi * f * tt)
            B["bass"].add(s, x * env(n_, 0.01, 0.25, 0.6, rel_at=0.4, r=0.05), gain=0.42)
    # half-time beat: kick 1 + 2&, snap on 3, shaker 16ths, hats offbeat from 18
    kk, kicks = kick("soft", rng), []
    for bar in np.arange(14.0, 31.0, BAR):
        for o in (0.0, 0.75) if bar < 22 else (0.0, 0.75, 1.25):
            s = bar + o
            if 26.75 <= s < 27.0 or s >= 31.0:
                continue
            B["drums"].add(s, kk, gain=0.7)
            kicks.append(s)
        for o in (1.0,):
            if bar + o < 31.0 and not (26.0 <= bar + o < 27.0):
                snap = clap(rng) * 0.5
                snap[:ns(0.12)] += rim(rng, 1900) * 0.5
                B["drums"].add(bar + o, snap, gain=0.4)
    for s in np.arange(14.0, 31.0, BEAT / 4):
        if 26.75 <= s < 27.0:
            continue
        sw = 0.012 if int(round(s / (BEAT / 4))) % 2 else 0.0
        B["drums"].add(s + sw, shaker(rng), gain=0.05 + 0.03 * (s >= 22), pan=0.3)
    for s in np.arange(18.25, 31.0, BEAT):
        if 26.75 <= s < 27.0:
            continue
        B["drums"].add(s, hat(rng, tone=1.25), gain=0.05, pan=-0.3)
    # swells and soft impacts
    B["fx"].add(12.2, reverse_swell(rng, 1.8), gain=0.18)
    B["fx"].add(11.5, riser(rng, 2.5, f_from=600, f_to=7000, q=1.2), gain=0.18)
    B["fx"].add(14.0, impact(rng, 0.8) * 0.6, gain=0.45)
    B["fx"].add(24.5, riser(rng, 2.5, f_from=600, f_to=8000, q=1.2), gain=0.2)
    B["fx"].add(25.4, reverse_swell(rng, 1.6), gain=0.24)
    B["fx"].add(27.0, impact(rng, 1.0) * 0.6, gain=0.5)
    sc = sidechain(kicks, depth=0.3, release=0.2)
    h = ir(3.2, rng, pre=0.03, damp=8000, size=1.4)
    master = [pb.HighpassFilter(30), pb.LowShelfFilter(100, -2.5, 0.7), pb.PeakFilter(2500, 2.5, 0.7),
              pb.HighShelfFilter(10000, 2.5), pb.PeakFilter(300, -1.5, 0.8),
              pb.Compressor(threshold_db=-18, ratio=1.8, attack_ms=30, release_ms=250)]
    sends = {"pad": 0.4, "keys": 0.38, "glass": 0.55, "fx": 0.45, "drums": 0.12, "bass": 0.0, "lead": 0.3}
    ride = [(0, -1.5), (9, -1.0), (14, 0.0), (26.9, 0.5), (29, 0.0), (32, 0.0), (33.5, -8.0)]
    return mixdown(B, sends, h, master, sc, ride), {"key": "D major (lydian colour)", "bpm": BPM,
                                             "groove": "half-time, syncopated sub, shaker",
                                             "harmony": "Dmaj9 - Bm11 - Gmaj9(#11) - Asus/A"}


# =============================================================================
# C - Dark Cinematic Electronic
# =============================================================================
def track_c(rng):
    Dm, Bb, Gm, A_ = [50, 53, 57, 62], [46, 50, 53, 58], [43, 50, 55, 58], [45, 49, 52, 57]
    roots = {"Dm": 26, "Bb": 22, "Gm": 19, "A": 21}
    prog = [(0, "Dm", Dm), (8, "Bb", Bb), (10, "Gm", Gm), (12, "A", A_), (14, "Dm", Dm), (16, "Dm", Dm),
            (18, "Bb", Bb), (20, "Gm", Gm), (22, "A", A_), (24, "Dm", Dm), (25, "Bb", Bb), (26, "A", A_),
            (27, "Dm", Dm), (29, "Bb", Bb), (30, "A", A_), (31, "Dm", Dm + [64]), (33.5, None, None)]
    B = {k: Bus() for k in ("drums", "bass", "drone", "strings", "lead", "fx", "tex")}

    def chord_at(tt):
        return [p for p in prog if p[0] <= tt and p[1]][-1]

    # reese drone under the whole piece (root), swelling
    for (t0, nm, _ch), (t1, _a, _b) in zip(prog, prog[1:], strict=False):
        if nm is None:
            continue
        dur = (DUR - t0) if t0 >= 31 else (t1 - t0)
        B["drone"].add(t0, reese(roots[nm] + 12, dur, rng, cutoff=220 + 400 * (t0 >= 14) + 300 * (t0 >= 27)),
                       gain=0.32)
    # ticking clock (intrigue) 0-12, tick-tock alternating
    for i, s in enumerate(np.arange(0.0, 12.0, BEAT / 2)):
        B["tex"].add(s, rim(rng, 2600 if i % 2 else 2100) * 0.6, gain=0.12 + 0.06 * (s / 12),
                     pan=0.45 if i % 2 else -0.45)
    for s in (0.0, 4.0, 8.0, 10.0):                              # distant booms
        B["drums"].add(s, tom(rng, 62, 0.9, 1.3), gain=0.45)
    # 16th ostinato from 5 s (filter opens), pauses before impacts
    osti = [0, 0, 12, 0, 3, 0, 7, 0, 0, 12, 0, 3, 0, 10, 7, 3]
    for i, s in enumerate(np.arange(5.0, 31.0, BEAT / 4)):
        if 13.25 <= s < 14.0 or 26.5 <= s < 27.0:
            continue
        r = roots[chord_at(s)[1]] + 24 + osti[i % 16]
        cut = 220 + 90 * max(0.0, s - 5) * (s < 14) + (s >= 14) * 1300 + (s >= 22) * (s - 22) * 160 + \
            (s >= 27) * 400
        B["bass"].add(s, mono_synth(r, BEAT / 4 * 0.85, rng, cutoff=cut, env_amt=1200, q=3.5, decay=0.05, sub=0.2,
                                    shape="square"), gain=0.22 + 0.08 * (s >= 9) + 0.05 * (s >= 14),
                      pan=0.25 * math.sin(i * 0.7))
    # heartbeat 9-13
    kk = kick("trailer", rng)
    for s in np.arange(9.0, 13.0, 2 * BEAT):
        B["drums"].add(s, kk, gain=0.55)
        B["drums"].add(s + 0.22, kk, gain=0.35)
    # tremolo strings: rising tension 9-14, 22-27, theme support 27-31
    for t0, t1, notes, g in ((9.0, 13.9, [62, 69, 74], 0.13), (14.0, 22.0, [57, 62], 0.07),
                             (22.0, 26.8, [69, 74, 77], 0.14), (27.0, 33.5, [62, 69, 74, 77], 0.12)):
        n_ = ns(t1 - t0 + 1)
        tt = np.arange(n_) / SR
        x = np.zeros((2, n_))
        for m in notes:
            x += supersaw(float(mtof(m)) * (1 + 0.012 * (t0 in (9.0, 22.0)) * tt / (t1 - t0)), n_, rng, voices=5,
                          detune=10, width=0.9)
        trem = 0.65 + 0.35 * np.sin(2 * np.pi * 12 * tt)
        cut = 1200 + 2500 * np.clip(tt / (t1 - t0), 0, 1)
        x = np.stack([svf(x[0], cut, 0.8), svf(x[1], cut, 0.8)]) * trem * env(n_, (t1 - t0) * 0.6, 3, 1,
                                                                               rel_at=t1 - t0, r=0.4, curve=2)
        B["strings"].add(t0, x / len(notes), gain=g * 1.6)
    # Shepard-style riser into 14.0, noise riser into 27.0
    n_ = ns(2.6)
    tt = np.arange(n_) / SR
    sh = np.zeros(n_)
    for o in range(6):
        ph = (o + tt / 2.6 * 1.0) % 6
        f = 55 * 2 ** ph
        a = np.exp(-0.5 * ((ph - 3) / 1.3) ** 2)
        sh += np.sin(2 * np.pi * np.cumsum(f) / SR) * a
    B["fx"].add(11.4, sh * ramp(tt, 0, 2.6, 0.1, 1.0) * 0.25, gain=1.0)
    B["fx"].add(11.6, riser(rng, 2.4, f_from=200, f_to=6000, q=3), gain=0.3)
    B["fx"].add(24.6, riser(rng, 2.25, f_from=250, f_to=9000, q=3, tonal=73.4), gain=0.38)
    B["fx"].add(25.6, reverse_swell(rng, 1.25), gain=0.3)
    # braams + impacts
    B["fx"].add(14.0, braam([26, 38, 45], 2.2, rng), gain=0.55)
    B["fx"].add(14.0, impact(rng, 1.2), gain=0.6)
    B["fx"].add(27.0, braam([26, 38, 45, 50], 3.0, rng, drive=3.5), gain=0.62)
    B["fx"].add(27.0, impact(rng, 1.5), gain=0.7)
    B["fx"].add(31.0, braam([26, 38, 45], 2.0, rng, drive=2.2), gain=0.4)
    # hybrid trailer beat 14-26.5, 27-31: kick 1 & 2&, big snare on 3, 16th metallic hats, tom fills
    kicks = []
    for bar in np.arange(14.0, 31.0, BAR):
        for o in (0.0, 0.75, 1.25):
            s = bar + o
            if 26.5 <= s < 27.0 or s >= 31.0:
                continue
            B["drums"].add(s, kk, gain=0.8)
            kicks.append(s)
        if bar + 1.0 < 31.0 and not (26.5 <= bar + 1.0 < 27.0):
            B["drums"].add(bar + 1.0, snare(rng, big=True), gain=0.42)
    for s in np.arange(16.0, 31.0, BEAT / 4):
        if 26.5 <= s < 27.0:
            continue
        B["drums"].add(s, hat(rng, tone=0.8), gain=0.05 + 0.03 * (int(round(s * 8)) % 2 == 0), pan=0.3)
    toms = []
    for bar in np.arange(15.0, 26.0, 2 * BAR):                     # fill at the end of every 2nd bar
        toms += [(bar + 1.5 + k * BEAT / 4, 140 - 18 * k) for k in range(4)]
    s, step = 22.0, BEAT                                           # accelerating toms 22-26.5
    while s < 26.5:
        toms.append((s, 95 + 25 * ((s * 4) % 2)))
        s += step
        step = BEAT if s < 24 else (BEAT / 2 if s < 25.5 else BEAT / 4)
    for s, f in toms:
        B["drums"].add(s, tom(rng, f, 0.35, 2.2), gain=0.36, pan=float(np.clip((f - 110) / 60, -0.6, 0.6)))
    # theme 27-31 (brass-like lead with low octave)
    theme = [(27.0, 62, 0.9), (28.0, 65, 0.45), (28.5, 64, 0.45), (29.0, 62, 0.9), (30.0, 69, 0.45),
             (30.5, 68, 0.45), (31.0, 69, 1.9)]
    prev = None
    for s, m, d in theme:
        B["lead"].add(s, lead(m, d, rng, cutoff=1800, brass=True, glide_from=prev, vib=0.08), gain=0.3)
        B["lead"].add(s, lead(m - 12, d, rng, cutoff=1200, brass=True, vib=0.05), gain=0.2)
        prev = m
    sc = sidechain(kicks, depth=0.45, release=0.18)
    h = ir(3.6, rng, pre=0.035, damp=5500, size=1.6)
    master = [pb.HighpassFilter(26), pb.LowShelfFilter(100, -3.5, 0.7), pb.PeakFilter(2800, 3.0, 0.7),
              pb.HighShelfFilter(8000, 2.0),
              pb.Compressor(threshold_db=-15, ratio=2.5, attack_ms=20, release_ms=200)]
    sends = {"strings": 0.45, "lead": 0.35, "fx": 0.45, "tex": 0.6, "drums": 0.16, "drone": 0.1, "bass": 0.08}
    ride = [(0, -5.0), (5, -4.0), (9, -2.5), (12, -1.0), (14, 0.0), (25, 0.0), (27, 1.0), (30, 0.5), (31, 0.0),
            (32.2, -3.0), (33.5, -14.0)]
    return mixdown(B, sends, h, master, sc, ride), {"key": "D harmonic minor", "bpm": BPM,
                                             "groove": "trailer hybrid: kick 1 & 2&, snare on 3, tom fills",
                                             "harmony": "Dm - Bb - Gm - A (major dominant)"}


VARIANTS = {"A": ("Premium_Cinematic_Techno", track_a, 1101), "B": ("Futuristic_Luxury", track_b, 2202),
            "C": ("Dark_Cinematic_Electronic", track_c, 3303)}


# =============================================================================
# mastering / mux / analysis
# =============================================================================
def write_wav(path, x, bits=24):
    x = np.clip(x, -1, 1)
    if bits == 24:
        i = np.ascontiguousarray((x.T * 8388607.0).astype("<i4"))
        b = i.view(np.uint8).reshape(-1, 4)[:, :3].tobytes()
    else:
        b = np.ascontiguousarray((x.T * 32767.0).astype("<i2")).tobytes()
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(bits // 8)
        w.setframerate(SR)
        w.writeframes(b)


def ffm(*args):
    return subprocess.run([shutil.which("ffmpeg"), "-hide_banner", "-nostats", "-y", *args], check=True,
                          capture_output=True, text=True)


def loudness(path):
    r = ffm("-i", path, "-af", "ebur128=peak=true", "-f", "null", "-")
    tail = r.stderr[r.stderr.rfind("Summary:"):]
    return {"integrated_lufs": float(re.search(r"I:\s+(-?[0-9.]+) LUFS", tail).group(1)),
            "lra_lu": float(re.search(r"LRA:\s+(-?[0-9.]+) LU", tail).group(1)),
            "true_peak_dbtp": float(re.search(r"Peak:\s+(-?[0-9.]+) dBFS", tail).group(1))}


def per_second(path):
    r = ffm("-i", path, "-af", "ebur128=metadata=1,ametadata=print:key=lavfi.r128.M", "-f", "null", "-")
    vals, t = {}, None
    for ln in r.stderr.splitlines():
        m = re.search(r"pts_time:([0-9.]+)", ln)
        if m:
            t = float(m.group(1))
        m = re.search(r"lavfi.r128.M=(-?[0-9.]+|-inf)", ln)
        if m and t is not None and m.group(1) != "-inf":
            vals.setdefault(int(t), []).append(float(m.group(1)))
    return {k: round(float(np.mean(v)), 1) for k, v in sorted(vals.items())}


def master(raw, out_wav, target_i=-14.0, target_tp=-2.0):
    """Transparent peak limiter, then one linear gain to target_i (true peak verified <= target_tp)."""
    lim = out_wav + ".lim.wav"
    gain_db = target_i - loudness(raw)["integrated_lufs"]
    ceiling = target_tp - 0.8 - gain_db
    for _it in range(5):
        ceiling = min(ceiling, -0.3)
        ffm("-i", raw, "-af", f"highpass=f=20,alimiter=limit={10 ** (ceiling / 20):.4f}:attack=2:release=60:level=0",
            "-c:a", "pcm_s24le", lim)
        m = loudness(lim)
        gain_db = target_i - m["integrated_lufs"]
        excess = m["true_peak_dbtp"] + gain_db - (target_tp - 0.1)
        if excess <= 0:
            break
        ceiling -= excess + 0.2
    ffm("-i", lim, "-af", f"volume={gain_db:.3f}dB", "-ar", str(SR), "-c:a", "pcm_s24le", out_wav)
    os.remove(lim)
    return {"normalization_type": "linear (single gain after peak limiter)",
            "limiter_ceiling_dbfs": round(ceiling, 2), "linear_gain_db": round(gain_db, 2)}


def mux(video, wav, out_mp4):
    ffm("-i", video, "-i", wav, "-map", "0:v:0", "-map", "1:a:0", "-c:v", "copy", "-c:a", "aac", "-b:a", "320k",
        "-ar", str(SR), "-ac", "2", "-shortest", "-movflags", "+faststart", out_mp4)
    r = subprocess.run([shutil.which("ffprobe"), "-v", "error", "-show_entries",
                        "stream=codec_type,codec_name,nb_frames,r_frame_rate,sample_rate,channels,bit_rate:"
                        "format=duration", "-of", "json", out_mp4], check=True, capture_output=True, text=True)
    return json.loads(r.stdout)


def main():
    out, video = os.path.abspath(sys.argv[1]), os.path.abspath(sys.argv[2])
    which = [a for a in sys.argv[3:] if a in VARIANTS] or list(VARIANTS)
    os.makedirs(out, exist_ok=True)
    rep_path = os.path.join(out, "HBC_Music_REV2.json")
    rep = {}
    if os.path.isfile(rep_path):
        with open(rep_path, encoding="utf-8") as fh:
            rep = json.load(fh)
    rep.update({"video_source": os.path.basename(video), "timeline_s": TIMELINE, "sample_rate": SR,
                "duration_s": DUR, "license": "original compositions synthesised by horizon_bc_music_rev2.py; no "
                "samples, loops, presets or third-party recordings"})
    for v in which:
        name, fn, seed = VARIANTS[v]
        t0 = time.time()
        x, info = fn(np.random.default_rng(seed))
        pk = float(np.abs(x).max())
        x = x / pk * 0.89
        raw = os.path.join(out, f"_raw_{v}.wav")
        write_wav(raw, x)
        wav = os.path.join(out, f"HBC_MUSIC_{v}_{name}_48k24.wav")
        mst = master(raw, wav)
        os.remove(raw)
        mp4 = os.path.join(out, f"HORIZON_BC_FINAL_{v}_{name}.mp4")
        probe = mux(video, wav, mp4)
        rep.setdefault("variants", {})[v] = {
            "name": name.replace("_", " "), **info, "seed": seed, "synth_s": round(time.time() - t0, 1),
            "wav": os.path.basename(wav), "mp4": os.path.basename(mp4), "mastering": mst,
            "loudness_wav": loudness(wav), "loudness_mp4_aac": loudness(mp4), "momentary_lufs_per_s": per_second(wav),
            "probe": probe}
        print(v, json.dumps({k: rep["variants"][v][k] for k in ("loudness_wav", "loudness_mp4_aac", "synth_s")}))
    with open(rep_path, "w", encoding="utf-8") as fh:
        json.dump(rep, fh, indent=1)


if __name__ == "__main__":
    main()
