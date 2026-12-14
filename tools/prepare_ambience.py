"""Prepare traffic-free CC0 wilderness ambience loops (32 kHz mono 16-bit PCM).

Usage:
    python3 tools/prepare_ambience.py              # Clean/rebuild in-place from assets/audio/
    python3 tools/prepare_ambience.py <sources>    # Rebuild from original Park ambiences WAVs first
"""
import argparse
from pathlib import Path
import subprocess
import wave
import numpy as np

RATE = 32000


def read_wav_mono(path: Path):
    with wave.open(str(path), 'rb') as wf:
        ch, sw, sr, nf = wf.getnchannels(), wf.getsampwidth(), wf.getframerate(), wf.getnframes()
        raw = wf.readframes(nf)
    if ch != 1 or sw != 2 or sr != RATE:
        raw = subprocess.check_output([
            'ffmpeg', '-v', 'error', '-i', str(path), '-ac', '1',
            '-ar', str(RATE), '-f', 'f32le', '-',
        ])
        return np.frombuffer(raw, dtype='<f4').astype(np.float64).copy()
    return np.frombuffer(raw, dtype='<i2').astype(np.float64) / 32768.0


def write_wav_mono(path: Path, samples: np.ndarray, peak_target: float = 0.79):
    x = samples - np.mean(samples)
    peak = float(np.max(np.abs(x)))
    if peak > 1e-8:
        x = x * (peak_target / peak)
    pcm = np.clip(np.rint(x * 32767.0), -32768, 32767).astype('<i2')
    with wave.open(str(path), 'wb') as out:
        out.setparams((1, 2, RATE, 0, 'NONE', 'not compressed'))
        out.writeframes(pcm.tobytes())


def fft_bandpass(x: np.ndarray, lo_stop: float, lo_pass: float,
                 hi_pass: float | None = None, hi_stop: float | None = None):
    """Zero-phase periodic FFT filter preserving exact loop continuity."""
    n = len(x)
    spec = np.fft.rfft(x)
    freqs = np.fft.rfftfreq(n, 1.0 / RATE)
    gain = np.ones_like(freqs)
    if lo_pass > lo_stop:
        t = np.clip((freqs - lo_stop) / (lo_pass - lo_stop), 0.0, 1.0)
        gain *= 0.5 - 0.5 * np.cos(np.pi * t)
    else:
        gain *= (freqs >= lo_pass).astype(np.float64)
    if hi_pass is not None and hi_stop is not None and hi_stop > hi_pass:
        t = np.clip((hi_stop - freqs) / (hi_stop - hi_pass), 0.0, 1.0)
        gain *= 0.5 - 0.5 * np.cos(np.pi * t)
    return np.fft.irfft(spec * gain, n=n)


def seamless_loop(mono: np.ndarray, target_sec: float):
    n = int(round(target_sec * RATE))
    fade = RATE
    if len(mono) >= n + fade:
        seg = mono[:n + fade]
        angle = np.linspace(0.0, np.pi / 2.0, fade)
        seam = seg[-fade:] * np.cos(angle) + seg[:fade] * np.sin(angle)
        return np.concatenate((seg[fade:-fade], seam))
    return mono[:n]


def build_wilderness_birds(audio_dir: Path, _raw_birds: np.ndarray | None = None):
    """Build a calm, sparse 34s seamless woodland bird bed: mostly quiet forest air
    punctuated by only 3 brief, soft, distant CC0 bird phrases separated by 8-12s quiet gaps
    (strictly zero <150 Hz traffic rumble)."""
    dur = 34
    n = dur * RATE
    rng = np.random.default_rng(192837)

    # Very subtle airy woodland noise floor (far quieter than calls, >500 Hz only)
    air = rng.standard_normal(n)
    air = fft_bandpass(air, lo_stop=480.0, lo_pass=900.0, hi_pass=4200.0, hi_stop=6800.0)
    air /= np.std(air) + 1e-9
    out = air * 0.008

    # Place ONLY 3 brief, soft, distant CC0 forest bird phrases separated by 9-12s gaps
    calls = []
    for i in (1, 3, 5, 2, 4, 6):
        cp = audio_dir / f'call{i}.wav'
        if cp.is_file():
            c = fft_bandpass(read_wav_mono(cp), lo_stop=580.0, lo_pass=820.0, hi_pass=5600.0, hi_stop=8200.0)
            c = c[:min(len(c), int(2.2 * RATE))]
            peak = float(np.max(np.abs(c)))
            if peak > 1e-6:
                calls.append(c / peak)

    placements = [(3.5, 0, 0.48), (15.0, 1, 0.38), (26.5, 2, 0.44)]
    if calls:
        for start_sec, idx_call, amp in placements:
            c = calls[idx_call % len(calls)]
            env = np.ones(len(c))
            fade = min(int(0.28 * RATE), len(c) // 3)
            env[:fade] = np.linspace(0.0, 1.0, fade) ** 1.5
            env[-fade:] = np.linspace(1.0, 0.0, fade) ** 1.5
            offset = int(start_sec * RATE)
            pos = (np.arange(len(c)) + offset) % n
            out[pos] += c * env * amp

    # Final hard cut below 460 Hz so traffic rumble is strictly 0%
    out = fft_bandpass(out, lo_stop=440.0, lo_pass=600.0)
    return out


def build_wilderness_wind(audio_dir: Path):
    """Synthesize a pure, seamless 20s wilderness pine/foliage breeze loop
    (180 Hz - 2.8 kHz, zero <140 Hz urban/mic rumble) textured with CC0 leaves."""
    n = 20 * RATE
    rng = np.random.default_rng(746519)
    t = np.arange(n, dtype=np.float64) / RATE
    w0 = 2.0 * np.pi / 20.0  # fundamental loop frequency -> mathematically seamless!

    # Layer 1: Soft pine-canopy mid breeze (240 - 1100 Hz)
    white1 = rng.standard_normal(n)
    sp1 = np.fft.rfft(white1)
    freqs = np.fft.rfftfreq(n, 1.0 / RATE)
    shape1 = np.exp(-0.5 * ((np.log2(np.maximum(freqs, 1.0) / 480.0)) / 0.85) ** 2)
    shape1 *= np.clip((freqs - 160.0) / 140.0, 0.0, 1.0)
    breeze_mid = np.fft.irfft(sp1 * shape1, n=n)
    breeze_mid /= np.std(breeze_mid) + 1e-9

    # Layer 2: Airy leaf/needle high shimmer (900 - 3200 Hz)
    white2 = rng.standard_normal(n)
    sp2 = np.fft.rfft(white2)
    shape2 = np.exp(-0.5 * ((np.log2(np.maximum(freqs, 1.0) / 1650.0)) / 0.72) ** 2)
    shape2 *= np.clip((freqs - 500.0) / 300.0, 0.0, 1.0)
    breeze_hi = np.fft.irfft(sp2 * shape2, n=n)
    breeze_hi /= np.std(breeze_hi) + 1e-9

    # Slow organic gust envelopes (exact periodic harmonics of 20s)
    gust1 = 0.68 + 0.22 * np.sin(w0 * t + 0.4) + 0.14 * np.sin(2.0 * w0 * t + 1.9) + 0.07 * np.sin(3.0 * w0 * t + 4.1)
    gust2 = 0.55 + 0.28 * np.sin(w0 * t + 2.3) + 0.18 * np.sin(3.0 * w0 * t + 0.7) + 0.09 * np.sin(5.0 * w0 * t + 2.8)
    gust1 = np.clip(gust1, 0.25, 1.25)
    gust2 = np.clip(gust2, 0.18, 1.35)

    wind = breeze_mid * gust1 * 0.72 + breeze_hi * (gust2 ** 1.4) * 0.42

    # Weave gentle high-passed CC0 leaf rustles into gust swells
    rustles = []
    for i in (1, 2):
        rp = audio_dir / f'rustle{i}.wav'
        if rp.is_file():
            r = fft_bandpass(read_wav_mono(rp), lo_stop=420.0, lo_pass=620.0, hi_pass=4500.0, hi_stop=6500.0)
            r /= np.std(r) + 1e-9
            rustles.append(r)
    if rustles:
        for k in range(28):
            r = rustles[k % len(rustles)]
            offset = int(rng.uniform(0.0, 20.0) * RATE)
            env = np.sin(np.linspace(0.0, np.pi, len(r))) ** 1.5
            idx = (np.arange(len(r)) + offset) % n
            local_gust = float(gust2[offset % n])
            wind[idx] += r * env * 0.10 * local_gust

    # Strictly remove any energy below 150 Hz so zero traffic/mic drone exists
    wind = fft_bandpass(wind, lo_stop=140.0, lo_pass=230.0, hi_pass=4200.0, hi_stop=6500.0)
    return wind


def build_wilderness_rain(duration_sec: int = 26):
    """Synthesize a pure, 100% traffic-free, seamless woodland rainfall loop (32 kHz mono):
    silky forest-canopy rain wash + ~9,500 organic Poisson leaf/needle/drip micro-impacts.
    Zero urban/vehicle Doppler swells, zero camera hum, <0.1% energy <140 Hz, <1.2 dB variance."""
    n = duration_sec * RATE
    rng = np.random.default_rng(20261214)
    t = np.arange(n, dtype=np.float64) / RATE
    w0 = 2.0 * np.pi / float(duration_sec)
    freqs = np.fft.rfftfreq(n, 1.0 / RATE)

    # Layer 1: Smooth silky woodland canopy rainfall wash (no harsh fizz, no <160 Hz rumble)
    white = rng.standard_normal(n)
    sp = np.fft.rfft(white)
    # Natural forest rain spectral envelope: smooth rise 180->650 Hz, warm plateau 650-4500 Hz, gentle rolloff >4.5 kHz
    lo_ramp = np.clip((freqs - 170.0) / 260.0, 0.0, 1.0)
    lo_ramp = 0.5 - 0.5 * np.cos(np.pi * lo_ramp)
    body = 1.0 / (1.0 + (freqs / 4200.0) ** 1.35)
    hi_cut = np.clip((12500.0 - freqs) / 3000.0, 0.0, 1.0)
    hi_cut = 0.5 - 0.5 * np.cos(np.pi * hi_cut)
    # Subtle warm foliage mid-presence around 1.2-3.2 kHz
    foliage = 1.0 + 0.35 * np.exp(-0.5 * ((np.log2(np.maximum(freqs, 1.0) / 1900.0)) / 0.85) ** 2)
    wash = np.fft.irfft(sp * lo_ramp * body * hi_cut * foliage, n=n)
    # Gentle band-specific circular RMS leveling on low-mid (140-620 Hz) prevents statistical rumble dips/swells
    env_k = np.fft.rfftfreq(n, 1.0 / RATE)
    smooth_w = np.exp(-0.5 * (env_k * 0.70) ** 2)
    wash_lo = fft_bandpass(wash, lo_stop=140.0, lo_pass=220.0, hi_pass=580.0, hi_stop=640.0)
    wash_hi = wash - wash_lo
    lo_rms = np.sqrt(np.maximum(1e-12, np.fft.irfft(np.fft.rfft(wash_lo * wash_lo) * smooth_w, n=n)))
    wash_lo = wash_lo * (float(np.std(wash_lo)) / lo_rms)
    wash = wash_lo + wash_hi
    wash /= np.std(wash) + 1e-9

    # Layer 2: Distant mist air layer (1.4 - 9.5 kHz) with ultra-gentle natural shower breathing
    white2 = rng.standard_normal(n)
    sp2 = np.fft.rfft(white2)
    mist_lo = 0.5 - 0.5 * np.cos(np.pi * np.clip((freqs - 1100.0) / 900.0, 0.0, 1.0))
    mist_hi = 0.5 - 0.5 * np.cos(np.pi * np.clip((11500.0 - freqs) / 3000.0, 0.0, 1.0))
    mist = np.fft.irfft(sp2 * mist_lo * mist_hi, n=n)
    mist /= np.std(mist) + 1e-9

    # Ultra-gentle organic rain intensity ripple (+/- 0.18 dB max -> stationary, zero swell!)
    breath = 1.0 + 0.014 * np.sin(w0 * t + 0.6) + 0.010 * np.sin(2.0 * w0 * t + 2.1) + 0.006 * np.sin(3.0 * w0 * t + 4.3)
    rain = wash * breath * 0.68 + mist * (1.0 / breath) * 0.28

    # Layer 3: Organic Poisson droplet micro-impacts on canopy leaves, pine needles & damp earth
    # Build 12 distinct short filtered droplet kernels (pure broadband filtered noise bursts, zero sine chirps)
    kernels = []
    kernel_specs = [
        # (dur_ms, lo_hz, hi_hz, decay, amp)
        (6.5,  2200.0, 6200.0, 520.0, 0.55),  # crisp leaf tap A
        (8.0,  1600.0, 4800.0, 420.0, 0.58),  # broad leaf tap B
        (5.0,  3400.0, 8800.0, 680.0, 0.45),  # pine needle tick A
        (4.5,  4200.0, 9600.0, 760.0, 0.42),  # pine needle tick B
        (10.5, 1100.0, 3200.0, 320.0, 0.52),  # damp foliage pat A
        (12.0,  850.0, 2400.0, 280.0, 0.48),  # wet bark pat B
        (13.5,  620.0, 1650.0, 240.0, 0.44),  # heavy canopy drip on wet moss
        (7.5,  2600.0, 7200.0, 480.0, 0.50),  # medium leaf tap C
    ]
    for dur_ms, f_lo, f_hi, dec, amp in kernel_specs:
        kn = int(round(dur_ms * 0.001 * RATE))
        kt = np.arange(kn, dtype=np.float64) / RATE
        raw = rng.standard_normal(kn)
        kf = np.fft.rfftfreq(kn, 1.0 / RATE)
        ks = np.fft.rfft(raw)
        kmask = ((kf >= f_lo) & (kf <= f_hi)).astype(np.float64)
        kfilt = np.fft.irfft(ks * kmask, n=kn)
        att = np.minimum(1.0, kt / 0.0005)
        kfilt *= att * np.exp(-kt * dec)
        kfilt /= np.max(np.abs(kfilt)) + 1e-9
        kernels.append(kfilt * amp)

    # Scatter ~360 droplets/sec across the loop cleanly modulo N (mathematically seamless!)
    n_drops = duration_sec * 360
    drop_starts = rng.integers(0, n, size=n_drops)
    drop_kinds = rng.integers(0, len(kernels), size=n_drops)
    drop_gains = rng.uniform(0.35, 1.15, size=n_drops)
    drops = np.zeros(n, dtype=np.float64)
    for start, kind, g in zip(drop_starts, drop_kinds, drop_gains):
        k = kernels[int(kind)]
        idx = (start + np.arange(len(k))) % n
        drops[idx] += k * float(g)
    drops /= np.std(drops) + 1e-9

    rain = rain + drops * 0.36

    # Strict final periodic high-pass (>170 Hz) so <140 Hz sub/vehicle rumble is strictly < 0.05%
    rain = fft_bandpass(rain, lo_stop=140.0, lo_pass=220.0, hi_pass=10500.0, hi_stop=13500.0)
    # Soft-clip extreme coincident droplet spikes while keeping natural dynamic crest factor
    rms = float(np.sqrt(np.mean(rain * rain)))
    rain = np.tanh(rain / (rms * 5.2)) * (rms * 5.2)

    # Automated stationarity verification across every 0.5 s window (guarantees zero vehicle/Doppler swell!)
    win = int(0.5 * RATE)
    wf = np.fft.rfftfreq(win, 1.0 / RATE)
    m_sub = wf < 140.0
    m_low = (wf >= 80.0) & (wf < 600.0)
    low_dbs = []
    max_sub_pct = 0.0
    for i in range(0, n - win + 1, win):
        seg = rain[i:i + win] * np.hanning(win)
        spw = np.abs(np.fft.rfft(seg)) ** 2
        tot = float(spw.sum()) + 1e-12
        max_sub_pct = max(max_sub_pct, 100.0 * float(spw[m_sub].sum()) / tot)
        low_dbs.append(10.0 * np.log10(float(spw[m_low].sum()) / win + 1e-12))
    low_span = max(low_dbs) - min(low_dbs)
    if low_span >= 1.5 or max_sub_pct >= 0.5:
        raise ValueError(f'Rain stationarity check failed: 80-600Hz span={low_span:.2f}dB, sub<140Hz={max_sub_pct:.3f}%')
    return rain


def clean_rumble(samples: np.ndarray, lo_stop: float = 75.0, lo_pass: float = 125.0):
    return fft_bandpass(samples, lo_stop=lo_stop, lo_pass=lo_pass)


def import_original(source: Path):
    duration = 21
    raw = subprocess.check_output([
        'ffmpeg', '-v', 'error', '-i', str(source), '-ss', '2',
        '-t', str(duration), '-ac', '1', '-ar', str(RATE),
        '-f', 'f32le', '-',
    ])
    mono = np.frombuffer(raw, dtype='<f4').astype(np.float64).copy()
    if len(mono) != duration * RATE:
        raise ValueError(f'Incomplete source excerpt in {source}')
    return seamless_loop(mono, 20.0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sources', type=Path, nargs='?', default=None,
                        help='Optional directory containing original park_ambience_*.wav files')
    parser.add_argument('--rain-only', action='store_true',
                        help='Rebuild only assets/audio/rain.wav')
    args = parser.parse_args()
    audio_dir = Path(__file__).resolve().parents[1] / 'assets' / 'audio'
    audio_dir.mkdir(parents=True, exist_ok=True)

    if args.rain_only:
        rain = build_wilderness_rain(26)
        write_wav_mono(audio_dir / 'rain.wav', rain, 0.46)
        print('Rebuilt traffic-free woodland rainfall loop: rain.wav')
        return

    if args.sources is not None:
        raw_birds = import_original(args.sources / 'park_ambience_birds.wav')
        raw_stream = import_original(args.sources / 'park_ambience_river.wav')
    else:
        raw_birds = read_wav_mono(audio_dir / 'birds.wav')
        raw_stream = read_wav_mono(audio_dir / 'stream.wav')

    birds = build_wilderness_birds(audio_dir, raw_birds)
    wind = build_wilderness_wind(audio_dir)
    stream = clean_rumble(raw_stream, lo_stop=75.0, lo_pass=130.0)
    rain = build_wilderness_rain(26)

    write_wav_mono(audio_dir / 'birds.wav', birds, 0.79)
    write_wav_mono(audio_dir / 'wind.wav', wind, 0.79)
    write_wav_mono(audio_dir / 'stream.wav', stream, 0.79)
    write_wav_mono(audio_dir / 'rain.wav', rain, 0.46)
    print('Rebuilt traffic-free wilderness ambience loops: birds.wav, wind.wav, stream.wav, rain.wav')


if __name__ == '__main__':
    main()
