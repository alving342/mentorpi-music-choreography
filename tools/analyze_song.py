#!/usr/bin/env python3
"""Analyze a song and write the beat timeline used by dance_node.

Runs on the laptop (not on the robot). Needs: pip install librosa numpy

    python3 analyze_song.py song.mp3 -o beats.json

Output (beats.json):
    {"tempo_bpm": 120.0, "duration": 180.3,
     "beats": [{"t": 0.52, "energy": 0.41, "level": "medium"}, ...]}

level is one of: rest, low, medium, high (from the loudness around each beat).
"""
import argparse
import json

import librosa
import numpy as np

HOP = 512


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('audio', help='song file (wav, mp3, ogg, flac)')
    parser.add_argument('-o', '--output', default='beats.json')
    args = parser.parse_args()

    y, sr = librosa.load(args.audio, sr=22050, mono=True)
    duration = len(y) / sr

    tempo, beat_frames = librosa.beat.beat_track(y=y, sr=sr, hop_length=HOP)
    tempo = float(np.atleast_1d(tempo)[0])
    if len(beat_frames) < 2:
        raise SystemExit('No beats found: try a song with a clearer rhythm.')
    beat_times = librosa.frames_to_time(beat_frames, sr=sr, hop_length=HOP)

    # Loudness (RMS) of the audio between each beat and the next one
    rms = librosa.feature.rms(y=y, hop_length=HOP)[0]
    edges = list(beat_frames) + [len(rms)]
    raw = np.array([rms[edges[i]:max(edges[i + 1], edges[i] + 1)].mean()
                    for i in range(len(beat_frames))])

    # Normalize to 0..1 using the 5th-95th percentiles (robust to outliers)
    lo, hi = np.percentile(raw, 5), np.percentile(raw, 95)
    energy = np.clip((raw - lo) / max(hi - lo, 1e-9), 0.0, 1.0)
    quiet = 0.15 * np.median(raw)

    beats = []
    for t, e, r in zip(beat_times, energy, raw):
        if r < quiet:
            level = 'rest'
        elif e < 0.33:
            level = 'low'
        elif e < 0.66:
            level = 'medium'
        else:
            level = 'high'
        beats.append({'t': round(float(t), 3), 'energy': round(float(e), 3), 'level': level})

    with open(args.output, 'w') as f:
        json.dump({'source': args.audio, 'tempo_bpm': round(tempo, 1),
                   'duration': round(duration, 2), 'beats': beats}, f, indent=1)

    counts = {lv: sum(b['level'] == lv for b in beats) for lv in ('rest', 'low', 'medium', 'high')}
    print(f'{args.audio}: {duration:.1f} s, {tempo:.1f} BPM, {len(beats)} beats')
    print('levels:', ', '.join(f'{k} {v}' for k, v in counts.items()))
    print(f'written to {args.output}')


if __name__ == '__main__':
    main()
