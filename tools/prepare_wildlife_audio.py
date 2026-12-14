"""Rebuild additional sampled audio with FFmpeg, 7z and NumPy.

Pass a temporary cache directory. Original files will be downloaded there.
Existing originals can be placed in the cache using the names in SOURCES.
"""
import argparse
from pathlib import Path
import subprocess
from urllib.request import Request, urlopen
import wave

import numpy as np


OGA = 'https://opengameart.org/sites/default/files/'
SOURCES = {
    'reports.wav': OGA + 'Unkown.wav',
    'reports2.wav': OGA + 'Black%20Powder.wav',
    'rain.mp3': OGA + 'amb_rain2_0.mp3',
    'insects.mp3': OGA + 'cricketsounds090613_0.mp3',
    'chirps.7z': OGA + 'forest_birds.7z',
    'leaves.ogg': OGA + 'moving%20leaves%20stereo.ogg',
    'stag.ogg': 'https://upload.wikimedia.org/wikipedia/commons/' +
                '9/9b/Red_Deer_%28Cervus_elaphus%29_%28W1CDR0001424_BD3%29.ogg',
    'boar.mp3': 'https://cdn.freesound.org/previews/612/612995_1661766-hq.mp3',
    'thunder.mp3': OGA + 'thunder_-_lightning_-_i_-_without_rain_wind_background_noise.mp3',
}
RATE = 32000


def original(cache, name, url):
    target = cache / name
    if target.is_file():
        return
    temporary = target.with_suffix('.part')
    request = Request(url, headers={'User-Agent': 'AlderBeckAudioImporter/1.0'})
    with urlopen(request, timeout=60) as response, temporary.open('wb') as out:
        while block := response.read(65536):
            out.write(block)
    temporary.replace(target)


def excerpt(source, output, start, duration, loop=False, af=None):
    cmd = ['ffmpeg', '-v', 'error', '-i', str(source), '-ss', str(start), '-t', str(duration)]
    if af:
        cmd += ['-af', af]
    cmd += ['-ac', '1', '-ar', str(RATE), '-f', 'f32le', '-']
    raw = subprocess.check_output(cmd)
    sound = np.frombuffer(raw, '<f4').copy()
    if len(sound) < RATE / 15:
        raise ValueError(f'Empty excerpt in {source}')
    sound -= sound.mean()
    if loop:
        if len(sound) < duration * RATE - RATE / 20:
            raise ValueError(f'Truncated loop in {source}')
        fade = RATE
        angle = np.linspace(0, np.pi / 2, fade)
        seam = sound[-fade:] * np.cos(angle) + sound[:fade] * np.sin(angle)
        sound = np.concatenate((sound[fade:-fade], seam))
    else:
        if output.name.startswith('report'):
            onset = np.flatnonzero(abs(sound) > np.max(abs(sound)) * .055)[0]
            sound = sound[max(0, onset - int(.006 * RATE)):]
        attack = min(90, len(sound) // 8)
        tail = min(RATE // 12, len(sound) // 6)
        sound[:attack] *= np.linspace(0, 1, attack)
        sound[-tail:] *= np.linspace(1, 0, tail)
    pcm = np.rint(sound * (.84 * 32767 / np.max(abs(sound)))).astype('<i2')
    with wave.open(str(output), 'wb') as out:
        out.setparams((1, 2, RATE, 0, 'NONE', 'not compressed'))
        out.writeframes(pcm.tobytes())


def main(cache):
    cache.mkdir(parents=True, exist_ok=True)
    for name, url in SOURCES.items():
        original(cache, name, url)
    subprocess.run(['7z', 'x', '-y', f'-o{cache}', str(cache / 'chirps.7z')],
                   check=True, stdout=subprocess.DEVNULL)
    output = Path(__file__).resolve().parents[1] / 'assets' / 'audio'
    clips = [
        ('rain', 'rain.mp3', 18, 30, True),
        ('insects', 'insects.mp3', 3, 24, True),
        ('rustle1', 'leaves.ogg', 0, .66, False),
        ('rustle2', 'leaves.ogg', .55, .82, False),
        ('stag1', 'stag.ogg', .25, 2.4, False),
        ('stag2', 'stag.ogg', 11.6, 4.5, False),
        ('boar1', 'boar.mp3', .85, 2.0, False),
        ('boar2', 'boar.mp3', 11.95, 2.25, False),
        ('thunder', 'thunder.mp3', 0, 12, False),
        ('report1', 'reports.wav', .1, 1.07, False),
        ('report2', 'reports.wav', 2.15, 1.03, False),
        ('report3', 'reports2.wav', .0, .74, False),
        ('report4', 'reports2.wav', 2.05, .78, False),
    ]
    for i, index in enumerate((1, 3, 5, 6, 7, 9), start=1):
        clips.append((f'call{i}', f'Forest Birds/Forest Birds {index}.wav', 0, 4.5, False))
    for name, source, start, duration, loop in clips:
        excerpt(cache / source, output / f'{name}.wav', start, duration, loop)
    deer_eq = 'highpass=f=130,lowpass=f=7200,equalizer=f=480:t=q:w=1.0:g=2.0,equalizer=f=1050:t=q:w=1.2:g=1.5'
    boar_eq = 'highpass=f=95,lowpass=f=6800,equalizer=f=310:t=q:w=1.0:g=2.5,equalizer=f=760:t=q:w=1.2:g=1.2'
    lure_clips = [
        ('lure_deer1', 'stag.ogg', 35.98, 1.32, deer_eq),
        ('lure_deer2', 'stag.ogg', 33.26, 1.18, deer_eq),
        ('lure_boar1', 'boar.mp3', 1.33, 0.96, boar_eq),
        ('lure_boar2', 'boar.mp3', 12.45, 1.38, boar_eq),
    ]
    for name, source, start, duration, af in lure_clips:
        excerpt(cache / source, output / f'{name}.wav', start, duration, False, af)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cache', type=Path)
    main(parser.parse_args().cache.resolve())
