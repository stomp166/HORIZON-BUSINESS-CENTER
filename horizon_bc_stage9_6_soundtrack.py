"""HORIZON BUSINESS CENTER - Stage 09.6 original procedural soundtrack (numpy only, deterministic).

Minimal ambient-techno / cinematic electronic score synthesised from scratch (no samples, no third-party audio),
locked to the approved 33.5 s animation at 120 BPM (beat 0.5 s, bar 2 s), so the key events fall on beats:
  0-9 s     drawing: soft sub pulses, digital ticks and glints, filtered pad
  9-11.5 s  coordination review: 8th-note bass ostinato, rising tension
  11.5-14 s 2D-to-3D: noise / pitch riser into a sub impact at 14.0 s (building becomes 3D)
  14-22 s   approach, descent, interior flythrough: deep kick, offbeat hats, bass line; whooshes at camera moves
  22-27 s   rise and pull-back: arpeggio and filter build, riser into the climax at 27.0 s (statistics card)
  27-33.5 s climax chord, soft ticks as the statistics rows appear (panned right), resolved ending and tail

Usage (Blender's Python has numpy):
  python -I horizon_bc_stage9_6_soundtrack.py OUT_DIR [--mux VIDEO.mp4 OUT.mp4]
Writes the raw mix, then a two-pass FFmpeg loudnorm master HBC_S96_soundtrack_48k24.wav (-14 LUFS integrated,
true peak <= -1 dBTP; -1.5 dBTP target leaves margin for AAC) and, with --mux, a copy of the video with the
soundtrack as AAC 320 kb/s 48 kHz stereo (video stream copied, not re-encoded).
"""

import json
import os
import re
import shutil
import subprocess
import sys
import wave

import numpy as np

SR, DUR, BPM = 48000, 33.5, 120.0
BEAT = 60.0 / BPM
N = int(round(SR * DUR))
T = np.arange(N) / SR
RNG = np.random.default_rng(9606)

# camera / animation events (s) used for sync (from the Stage 09.2-09.6 reports)
EVENTS = {"coordination": 9.0, "transform": 11.5, "impact_3d": 14.0, "descent": 15.5, "interior": 17.0,
          "turn": 19.5, "exit": 20.75, "rise": 22.0, "pullback": 25.0, "climax_stats": 27.0, "settle": 28.0,
          "end": DUR}
STATS_ROWS = [27.35 + 0.14 * i for i in range(5)]
WHOOSH = [(15.4, 1.3, -0.6), (16.6, 0.9, 0.5), (19.3, 1.4, 0.8), (20.7, 1.1, -0.5), (22.9, 1.0, 0.4),
          (24.7, 1.6, -0.3)]          # (centre s, length s, pan)


def note(n):                                  # MIDI -> Hz
    return 440.0 * 2 ** ((n - 69) / 12.0)


# A minor, cinematic: Am(add9) - Fmaj7 - C(add9) - G6, one chord per 2 bars (4 s)
CHORDS = [[45, 57, 60, 64, 71], [41, 57, 60, 64, 69], [48, 55, 62, 64, 67], [43, 55, 59, 62, 64]]
ROOTS = [33, 29, 36, 31]


def chord_at(t):
    return int(np.floor(t / 4.0)) % 4


def env_adsr(t0, a, d, s, r, length):
    """ADSR envelope array for the whole track, note on at t0 for length s."""
    x = T - t0
    e = np.zeros(N)
    on = (x >= 0) & (x < length)
    e[on] = np.where(x[on] < a, x[on] / a, s + (1 - s) * np.exp(-(x[on] - a) / max(d, 1e-4)))
    off = x >= length
    lv = s + (1 - s) * np.exp(-max(length - a, 0) / max(d, 1e-4)) if length > a else length / a
    e[off] = lv * np.exp(-(x[off] - length) / max(r, 1e-4))
    return e


def ramp(t0, t1, v0, v1, smooth=True):
    x = np.clip((T - t0) / (t1 - t0), 0, 1)
    if smooth:
        x = x * x * (3 - 2 * x)
    return v0 + (v1 - v0) * x


def saw(f, harm=12, phase=0.0):
    """Band-limited saw by additive synthesis; f may be an array (instantaneous frequency)."""
    ph = 2 * np.pi * np.cumsum(np.broadcast_to(f, (N,))) / SR + phase
    out = np.zeros(N)
    for k in range(1, harm + 1):
        out += np.sin(k * ph) / k * (np.broadcast_to(f, (N,)) * k < SR * 0.45)
    return out * 0.6


def stft_filter(x, cutoff, order=2, res=0.0, hp=False):
    """Time-varying Butterworth-like low/high-pass in the STFT domain (cutoff: array per sample)."""
    n, hop = 2048, 512
    win = np.hanning(n)
    pad = np.concatenate([np.zeros(n), x, np.zeros(n)])
    frames = (len(pad) - n) // hop + 1
    out = np.zeros(len(pad))
    norm = np.zeros(len(pad))
    fr = np.fft.rfftfreq(n, 1 / SR)
    cpad = np.concatenate([np.full(n, cutoff[0]), cutoff, np.full(n, cutoff[-1])])
    for i in range(frames):
        s = i * hop
        seg = pad[s:s + n] * win
        fc = max(float(cpad[s + n // 2]), 20.0)
        r = fr / fc
        g = 1.0 / np.sqrt(1.0 + r ** (2 * order)) if not hp else 1.0 / np.sqrt(1.0 + (1 / np.maximum(r, 1e-6))
                                                                               ** (2 * order))
        if res > 0:
            g = g * (1 + res * np.exp(-0.5 * ((fr - fc) / (0.15 * fc)) ** 2))
        out[s:s + n] += np.fft.irfft(np.fft.rfft(seg) * g, n) * win
        norm[s:s + n] += win * win
    out = out / np.maximum(norm, 1e-6)
    return out[n:n + len(x)]


def reverb(x, rt60=2.4, wet=0.3, pre=0.018, seed=1):
    """Stereo FFT convolution reverb with decorrelated exponential noise tails."""
    rng = np.random.default_rng(seed)
    L = int(SR * rt60 * 1.1)
    tt = np.arange(L) / SR
    out = []
    for _ch in range(2):
        ir = rng.standard_normal(L) * np.exp(-6.9 * tt / rt60)
        ir = stft_filter(np.concatenate([ir, np.zeros(N - L)]) if L < N else ir[:N],
                         np.full(N if L < N else L, 6500.0))[:L]
        ir[: int(pre * SR)] = 0
        ir /= np.sqrt(np.sum(ir ** 2))
        m = 1 << int(np.ceil(np.log2(len(x) + L)))
        y = np.fft.irfft(np.fft.rfft(x, m) * np.fft.rfft(ir, m), m)[: len(x)]
        out.append(y)
    return np.stack(out) * wet


def pan(x, p):
    """Equal-power pan, p in [-1, 1] (scalar or array)."""
    a = (np.asarray(p) + 1) * np.pi / 4
    return np.stack([x * np.cos(a), x * np.sin(a)])


def kick_at(t0, level=1.0):
    x = T - t0
    m = (x >= 0) & (x < 0.6)
    out = np.zeros(N)
    xm = x[m]
    f = 45 + 75 * np.exp(-xm / 0.035)
    ph = 2 * np.pi * np.cumsum(f) / SR
    out[m] = (np.sin(ph) * np.exp(-xm / 0.22) + 0.25 * np.exp(-xm / 0.004)) * level
    return out


def blip(t0, f, dur=0.06, level=1.0):
    x = T - t0
    m = (x >= 0) & (x < dur * 6)
    out = np.zeros(N)
    xm = x[m]
    out[m] = np.sin(2 * np.pi * f * xm) * np.exp(-xm / dur) * np.minimum(xm / 0.002, 1) * level
    return out


def noise_hit(t0, dur, level, hp_hz=7000.0):
    x = T - t0
    m = (x >= 0) & (x < dur * 6)
    out = np.zeros(N)
    out[m] = RNG.standard_normal(int(m.sum())) * np.exp(-x[m] / dur) * level
    return stft_filter(out, np.full(N, hp_hz), order=3, hp=True)


def compose():
    L = np.zeros((2, N))
    stems = {}

    # ---------------------------------------------------------------- pad (whole piece)
    pad = np.zeros(N)
    for c in range(int(np.ceil(DUR / 4.0)) + 1):
        t0 = c * 4.0 - 0.6
        for n_ in CHORDS[c % 4]:
            for det in (-0.07, 0.0, 0.07):
                f = note(n_) * 2 ** (det / 12)
                pad += saw(np.full(N, f), harm=10, phase=RNG.uniform(0, 6.28)) * env_adsr(t0, 1.4, 2.0, 0.8, 1.6,
                                                                                        4.6) * 0.06
    pad_cut = (ramp(0, 9, 450, 800) + ramp(9, 12, 0, 500) + ramp(12, 14, 0, 900) + ramp(17, 22, 0, 600)
               + ramp(22, 27, 0, 2200) + ramp(27.0, 28.0, 0, 1200) - ramp(30.5, 33.5, 0, 3000))
    pad = stft_filter(pad, np.maximum(pad_cut, 250), order=2, res=0.6)
    pad_gain = ramp(0, 1.2, 0.0, 0.5) + ramp(9, 12, 0, 0.12) + ramp(22, 27, 0, 0.35) + ramp(27, 27.6, 0, 0.3)
    pad_gain *= 1 - ramp(31.8, 33.45, 0, 1)
    stems["pad"] = pad * pad_gain
    L += pan(stems["pad"], np.sin(2 * np.pi * T / 11.0) * 0.25)

    # ---------------------------------------------------------------- sub pulses + digital textures (0-12 s)
    sub = np.zeros(N)
    for b in np.arange(0.0, 12.0, BEAT):
        f = note(ROOTS[chord_at(b)] + 12)
        x = T - b
        m = (x >= 0) & (x < 0.5)
        sub[m] += np.sin(2 * np.pi * f * x[m]) * np.exp(-x[m] / 0.16) * min(1.0, 0.35 + b / 9.0)
    stems["sub_pulse"] = sub * 0.32 * (1 - ramp(11.0, 12.0, 0, 1))
    L += pan(stems["sub_pulse"], 0.0)
    ticks = np.zeros((2, N))
    penta = [81, 84, 86, 88, 91, 93, 96]
    for s16 in np.arange(0.25, 11.5, BEAT / 4):
        dens = 0.25 + 0.45 * min(s16 / 9.0, 1.0)
        if RNG.random() < dens:
            f = note(penta[RNG.integers(len(penta))])
            ticks += pan(blip(s16, f, dur=0.025 + 0.02 * RNG.random(), level=0.12 + 0.07 * RNG.random()),
                         RNG.uniform(-0.8, 0.8))
    for _ in range(26):                                                  # glints: soft high sines
        t0 = RNG.uniform(0.5, 11.0)
        ticks += pan(blip(t0, note(penta[RNG.integers(len(penta))] + 12), dur=0.18, level=0.06),
                     RNG.uniform(-1, 1))
    stems["ticks"] = ticks
    L += ticks

    # ---------------------------------------------------------------- bass ostinato 9-27 s, line to the end
    bass = np.zeros(N)
    for e8 in np.arange(9.0, 31.0, BEAT / 2):
        r = ROOTS[chord_at(e8)] + (12 if int(e8 * 4) % 4 == 2 else 0)
        x = T - e8
        m = (x >= 0) & (x < 0.4)
        f = note(r)
        ph = 2 * np.pi * f * x[m]
        bass[m] += (np.sin(ph) + 0.35 * np.sin(2 * ph) + 0.15 * np.sin(3 * ph)) * np.exp(-x[m] / 0.17)
    bass_cut = ramp(9, 14, 220, 700) + ramp(17, 27, 0, 600)
    bass = stft_filter(bass, bass_cut, order=2, res=0.8)
    bg = ramp(9.0, 10.5, 0, 0.24) + ramp(16, 17, 0, 0.04) + ramp(22, 27, 0, 0.08)
    bg *= 1 - ramp(13.85, 14.0, 0, 0.85) + ramp(14.0, 14.5, 0, 0.85)     # gap before the impact
    bg *= 1 - ramp(29.0, 31.0, 0, 1)
    stems["bass"] = bass * bg
    L += pan(stems["bass"], 0.0)

    # ---------------------------------------------------------------- risers into 14.0 and 27.0
    riser = np.zeros((2, N))
    for t0, t1, lev in ((11.2, 14.0, 0.22), (24.6, 27.0, 0.2)):
        nz = RNG.standard_normal(N) * ramp(t0, t1, 0, 1, smooth=False) ** 2.2 * ((t0 <= T) & (t1 > T))
        cut = np.exp(np.log(300) + (np.log(9000) - np.log(300)) * np.clip((T - t0) / (t1 - t0), 0, 1))
        nzf = stft_filter(nz, cut, order=2, res=1.5)
        f = 110 * 2 ** (3 * np.clip((T - t0) / (t1 - t0), 0, 1))
        tone = saw(f, harm=6) * ramp(t0, t1, 0, 1, smooth=False) ** 2 * ((t0 <= T) & (t1 > T))
        riser += pan(nzf * lev, np.sin(2 * np.pi * T * 0.6) * 0.5) + pan(tone * lev * 0.5, 0)
    stems["risers"] = riser
    L += riser

    # ---------------------------------------------------------------- impacts 14.0 (3D) and 27.0 (climax)
    imp = np.zeros(N)
    for t0, lev in ((14.0, 1.0), (27.0, 0.7)):
        x = T - t0
        m = (x >= 0) & (x < 3.5)
        f = 62 * np.exp(-x[m] / 0.9) + 34
        imp[m] += np.sin(2 * np.pi * np.cumsum(f) / SR) * np.exp(-x[m] / 1.1) * lev
        imp += stft_filter(noise_hit(t0, 0.25, 0.6 * lev, hp_hz=40), np.full(N, 900.0), order=2)
    stems["impacts"] = imp * 0.55
    L += pan(stems["impacts"], 0.0)

    # ---------------------------------------------------------------- beat 15-31 s
    kick = np.zeros(N)
    for b in np.arange(15.0, 31.0, BEAT):
        if b < 16.0 and (b * 2) % 2 > 0.5:
            continue
        lev = 0.55 if b < 16.0 else (0.8 if b < 27.0 else 0.9 * (1 - (b - 27.0) / 4.5))
        kick += kick_at(b, lev)
    stems["kick"] = kick * (0.5 + ramp(22, 27, 0, 0.15))
    hats = np.zeros(N)
    for e8 in np.arange(16.25, 30.0, BEAT):
        hats += noise_hit(e8, 0.018 if e8 < 27 else 0.03, 0.16 * (0.7 + 0.3 * ((e8 * 4) % 2 < 1)))
    stems["hats"] = hats * (1 - ramp(28.5, 30.0, 0, 1))
    snap = np.zeros(N)
    for b in np.arange(18.5, 27.0, 2 * BEAT):
        snap += stft_filter(noise_hit(b, 0.06, 0.18, hp_hz=1200), np.full(N, 5000.0), order=2)
    stems["snap"] = snap
    pump = np.ones(N)                                                    # gentle sidechain on pad and bass
    for b in np.arange(16.0, 31.0, BEAT):
        x = T - b
        m = (x >= 0) & (x < BEAT)
        pump[m] *= 1 - 0.28 * np.exp(-x[m] / 0.12)
    L[0] *= pump
    L[1] *= pump
    L += pan(stems["kick"], 0.0) + pan(stems["hats"], 0.25) + pan(stems["snap"], -0.15)

    # ---------------------------------------------------------------- arpeggio 21.5-31 s
    arp = np.zeros((2, N))
    seq = [0, 2, 1, 3, 4, 3, 1, 2]
    for i, s16 in enumerate(np.arange(21.5, 31.0, BEAT / 4)):
        ch = CHORDS[chord_at(s16)]
        n_ = ch[1:][seq[i % 8] % 4] + 12
        x = T - s16
        m = (x >= 0) & (x < 0.5)
        v = np.zeros(N)
        ph = 2 * np.pi * note(n_) * x[m]
        v[m] = (np.sin(ph) + 0.3 * np.sin(2 * ph) + 0.12 * np.sin(3 * ph)) * np.exp(-x[m] / 0.09)
        arp += pan(v, 0.6 if i % 2 else -0.6)
    arp_cut = ramp(21.5, 27.0, 900, 5200) - ramp(29.0, 31.0, 0, 3500)
    for ch in range(2):
        arp[ch] = stft_filter(arp[ch], arp_cut, order=2, res=0.7)
    d = int(0.375 * SR)                                                  # dotted-8th echo
    echo = np.zeros_like(arp)
    echo[0, d:] = arp[1, :-d] * 0.35
    echo[1, d:] = arp[0, :-d] * 0.35
    ag = ramp(21.5, 24.0, 0, 0.12) + ramp(24.0, 27.0, 0, 0.1)
    stems["arp"] = (arp + echo) * ag
    L += stems["arp"]

    # ---------------------------------------------------------------- whooshes on camera moves
    wh = np.zeros((2, N))
    for c, ln, p in WHOOSH:
        t0 = c - ln / 2
        x = np.clip((T - t0) / ln, 0, 1)
        env = np.sin(np.pi * x) ** 2 * ((t0 <= T) & (t0 + ln > T))
        nz = RNG.standard_normal(N) * env
        cut = 400 + 4200 * np.sin(np.pi * x)
        nzf = stft_filter(nz, cut, order=2, res=2.0)
        wh += pan(nzf * 0.16, p * (2 * x - 1))
    stems["whoosh"] = wh
    L += wh

    # ---------------------------------------------------------------- statistics ticks (panel on the right)
    st = np.zeros((2, N))
    for i, t0 in enumerate(STATS_ROWS):
        st += pan(blip(t0, note(88 + [0, 3, 5, 7, 10][i]), dur=0.05, level=0.22), 0.55)
        st += pan(blip(t0 + 1.35, note(100 + [0, 3, 5, 7, 10][i]), dur=0.08, level=0.08), 0.65)
    stems["stats_ticks"] = st
    L += st

    # ---------------------------------------------------------------- final chord and ending (27 s -> end)
    fin = np.zeros(N)
    for n_ in [45, 52, 57, 60, 64, 71, 76]:
        for det in (-0.05, 0.05):
            fin += saw(np.full(N, note(n_) * 2 ** (det / 12)), harm=8) * env_adsr(27.0, 0.25, 3.0, 0.55, 2.0,
                                                                                    5.0) * 0.06
    fin = stft_filter(fin, ramp(27.0, 28.0, 4000, 2600) - ramp(29.5, 33.5, 0, 2000), order=2)
    fin *= 1 - ramp(32.2, 33.45, 0, 1)
    stems["final_chord"] = fin
    L += pan(fin, 0.0)

    # ---------------------------------------------------------------- space, bus, fades
    mono = L.mean(axis=0)
    L += reverb(mono, rt60=2.6, wet=0.42)
    L = np.stack([stft_filter(L[c], np.full(N, 28.0), order=2, hp=True) for c in range(2)])
    L *= ramp(0.0, 0.25, 0, 1) * (1 - ramp(33.0, 33.5, 0, 1, smooth=False))
    L = np.tanh(1.2 * L / (np.abs(L).max() + 1e-9)) / np.tanh(1.2)       # gentle bus saturation, peak ~1
    return L * 0.89, stems


def write_wav24(path, x):
    x = np.clip(x, -1, 1)
    i = np.ascontiguousarray((x.T * 8388607.0).astype("<i4"))
    b = i.view(np.uint8).reshape(-1, 4)[:, :3].tobytes()
    with wave.open(path, "wb") as w:
        w.setnchannels(2)
        w.setsampwidth(3)
        w.setframerate(SR)
        w.writeframes(b)


def ffm(*args):
    return subprocess.run([shutil.which("ffmpeg"), "-hide_banner", "-nostats", "-y", *args], check=True,
                          capture_output=True, text=True)


def loudness(path):
    r = ffm("-i", path, "-af", "ebur128=peak=true", "-f", "null", "-")
    tail = r.stderr[r.stderr.rfind("Summary:"):]
    i = float(re.search(r"I:\s+(-?[0-9.]+) LUFS", tail).group(1))
    lra = float(re.search(r"LRA:\s+(-?[0-9.]+) LU", tail).group(1))
    tp = float(re.search(r"Peak:\s+(-?[0-9.]+) dBFS", tail).group(1))
    return {"integrated_lufs": i, "lra_lu": lra, "true_peak_dbtp": tp}


LIMIT = "alimiter=limit=0.56:attack=3:release=80:level=0"     # transient peaks only (-5 dBFS), before loudnorm


def master(raw, out_wav, target_i=-14.0, target_tp=-1.5):
    """Peak limiter + two-pass linear loudnorm (linear keeps the dynamics; it needs peak-to-loudness headroom)."""
    lim = os.path.join(os.path.dirname(out_wav), "_limited.wav")
    ffm("-i", raw, "-af", LIMIT, "-c:a", "pcm_s24le", lim)
    raw = lim
    r = ffm("-i", raw, "-af", f"loudnorm=I={target_i}:TP={target_tp}:LRA=11:print_format=json", "-f", "null", "-")
    js = json.loads(r.stderr[r.stderr.rfind("{"):r.stderr.rfind("}") + 1])
    af = (f"loudnorm=I={target_i}:TP={target_tp}:LRA=11:measured_I={js['input_i']}:measured_TP={js['input_tp']}:"
          f"measured_LRA={js['input_lra']}:measured_thresh={js['input_thresh']}:offset={js['target_offset']}:"
          "linear=true")
    r2 = ffm("-i", raw, "-af", af + ":print_format=json", "-ar", str(SR), "-c:a", "pcm_s24le", out_wav)
    js2 = json.loads(r2.stderr[r2.stderr.rfind("{"):r2.stderr.rfind("}") + 1])
    os.remove(lim)
    return {"limiter": LIMIT, "first_pass": {k: js[k] for k in ("input_i", "input_tp", "input_lra", "target_offset")},
            "normalization_type": js2.get("normalization_type"), "target": {"I": target_i, "TP": target_tp}}


def mux(video, wav, out_mp4):
    ffm("-i", video, "-i", wav, "-map", "0:v:0", "-map", "1:a:0", "-c:v", "copy", "-c:a", "aac", "-b:a", "320k",
        "-ar", str(SR), "-ac", "2", "-shortest", "-movflags", "+faststart", out_mp4)
    r = subprocess.run([shutil.which("ffprobe"), "-v", "error", "-show_entries",
                        "stream=codec_type,codec_name,width,height,r_frame_rate,nb_frames,sample_rate,channels,"
                        "bit_rate:format=duration", "-of", "json", out_mp4], check=True, capture_output=True,
                       text=True)
    return json.loads(r.stdout)


def main():
    out = os.path.abspath(sys.argv[1])
    os.makedirs(out, exist_ok=True)
    x, stems = compose()
    p = os.path.join(out, "HBC_S96_soundtrack_raw_48k24.wav")
    write_wav24(p, x)
    rms = {k: round(float(20 * np.log10(np.sqrt(np.mean(np.asarray(v) ** 2)) + 1e-12)), 1) for k, v in stems.items()}
    info = {"file": os.path.basename(p), "sample_rate": SR, "channels": 2, "bits": 24, "duration_s": DUR,
            "bpm": BPM, "events_s": EVENTS, "stats_row_ticks_s": STATS_ROWS, "whooshes": WHOOSH,
            "stem_rms_dbfs": rms, "seed": 9606,
            "license": "original procedural composition synthesised by horizon_bc_stage9_6_soundtrack.py "
                       "(numpy oscillators, noise and filters); no samples, loops or third-party recordings"}
    wav = os.path.join(out, "HBC_S96_soundtrack_48k24.wav")
    info["mastering"] = master(p, wav)
    info["master_file"] = os.path.basename(wav)
    info["master_loudness"] = loudness(wav)
    if "--mux" in sys.argv:
        k = sys.argv.index("--mux")
        video, out_mp4 = os.path.abspath(sys.argv[k + 1]), os.path.abspath(sys.argv[k + 2])
        info["mux"] = {"video_in": os.path.basename(video), "file": os.path.basename(out_mp4),
                       "probe": mux(video, wav, out_mp4), "loudness_after_aac": loudness(out_mp4)}
    with open(os.path.join(out, "HBC_S96_soundtrack.json"), "w", encoding="utf-8") as fh:
        json.dump(info, fh, indent=1)
    print("SOUNDTRACK", json.dumps({k: info[k] for k in ("master_loudness", "mastering") if k in info}))


if __name__ == "__main__":
    main()
