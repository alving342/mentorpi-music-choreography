#!/usr/bin/env python3
"""MentorPi A1 (Ackermann) music choreography.

Adapted for one HiWonder MentorPi A1 from dance_attempt.py ("Advanced JetRover
AI Choreography Engine") in:
    https://github.com/abhiramvishal/music-aware-robot-choreography-ros2
    (Macquarie University project, academic and educational use)

Kept from the original:
  - full-song analysis with librosa before dancing (tempo, beats, RMS energy,
    spectral brightness, onset strength), each beat normalized by the median
  - the movement vocabulary and the classifier that picks a movement from
    energy / brightness / onset (same thresholds and probabilities)
  - tempo-based speed scaling, the --energy scale factor
  - pre-planned timeline, buffer before start, the robot plays the song itself
  - stop with Ctrl+C, the 'S' key or /dance/stop_command, safety timeout,
    start with --start or /dance/start_command
Changed for the MentorPi:
  - no arm: the 8 arm movements become base gestures of different size/speed
  - Ackermann cannot spin in place: each spin becomes an arc at the minimum
    turning radius, bigger for bigger spins
  - every gesture drives out and then back along the same arc, so the robot
    stays where it started (replaces the original return-to-origin and
    3-second forward limit)
  - one robot on /controller/cmd_vel (no robot_1/2/3 namespaces)
  - LiDAR safety: a gesture is skipped if something is closer than 0.3 m
  - the analysis is saved next to the song, so the second run starts at once
"""

import argparse
import json
import math
import os
import random
import select
import shutil
import subprocess
import sys
import termios
import threading
import time
import tty

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

ANALYSIS_VERSION = 1

# Ackermann version of the original movement vocabulary.
#   beats: beats driving out (the same number driving back)
#   speed: m/s before tempo / energy scaling
#   radius: arc radius in m (None = straight, 'min' = tightest turn)
# GESTURES = {
#     # originally arm movements
#     'gentle_wave':     {'beats': 1, 'speed': 0.12, 'radius': None},
#     'subtle_sway':     {'beats': 1, 'speed': 0.12, 'radius': 1.0},
#     'deep_pulse':      {'beats': 1, 'speed': 0.16, 'radius': None},
#     'flowing_reach':   {'beats': 2, 'speed': 0.16, 'radius': 0.7},
#     'bright_sparkle':  {'beats': 1, 'speed': 0.20, 'radius': 0.5},
#     'energetic_wave':  {'beats': 2, 'speed': 0.20, 'radius': 0.5},
#     'dramatic_sweep':  {'beats': 2, 'speed': 0.24, 'radius': 0.45},
#     'powerful_strike': {'beats': 1, 'speed': 0.28, 'radius': None},
#     # originally spins in place
#     'quarter_turn':    {'beats': 2, 'speed': 0.20, 'radius': 'min'},
#     'half_spin':       {'beats': 3, 'speed': 0.22, 'radius': 'min'},
#     'full_spin':       {'beats': 4, 'speed': 0.24, 'radius': 'min'},
#     'double_spin':     {'beats': 4, 'speed': 0.28, 'radius': 'min'},
#     'pause':           {'beats': 1, 'speed': 0.0, 'radius': None},
# }

GESTURES = {
    'gentle_wave':     {'beats': 3, 'speed': 0.16, 'radius': 'min'},
    'subtle_sway':     {'beats': 3, 'speed': 0.18, 'radius': 'min'},
    'deep_pulse':      {'beats': 2, 'speed': 0.16, 'radius': None},
    'flowing_reach':   {'beats': 4, 'speed': 0.20, 'radius': 'min'},
    'bright_sparkle':  {'beats': 4, 'speed': 0.22, 'radius': 'min'},
    'energetic_wave':  {'beats': 5, 'speed': 0.24, 'radius': 'min'},
    'dramatic_sweep':  {'beats': 6, 'speed': 0.24, 'radius': 'min'},
    'powerful_strike': {'beats': 4, 'speed': 0.24, 'radius': 'min'},

    'quarter_turn':    {'beats': 4, 'speed': 0.22, 'radius': 'min'},
    'half_spin':       {'beats': 6, 'speed': 0.24, 'radius': 'min'},
    'full_spin':       {'beats': 8, 'speed': 0.24, 'radius': 'min'},
    'double_spin':     {'beats': 10, 'speed': 0.24, 'radius': 'min'},

    'pause':           {'beats': 1, 'speed': 0.0, 'radius': None},
}


# ----------------------------------------------------------------- analysis
def analyze_song(path, log):
    """Whole-song analysis (original analyze_complete_song, without the
    MFCC / chroma / tonnetz features the choreography never used)."""
    import librosa
    log(f'Analyzing {path} (this can take a minute on the Raspberry Pi)...')
    y, sr = librosa.load(path, sr=22050)
    duration = len(y) / sr
    tempo, beats = librosa.beat.beat_track(y=y, sr=sr)
    tempo = float(np.atleast_1d(tempo)[0])
    beat_times = librosa.frames_to_time(beats, sr=sr)
    onset_env = librosa.onset.onset_strength(y=y, sr=sr)
    rms = librosa.feature.rms(y=y, frame_length=2048, hop_length=512)[0]
    centroid = librosa.feature.spectral_centroid(y=y, sr=sr)[0]
    e_med = float(np.median(rms)) or 1e-9
    b_med = float(np.median(centroid)) or 1e-9

    segments = []
    for i in range(len(beat_times) - 1):
        start, end = float(beat_times[i]), float(min(beat_times[i + 1], duration))
        if start >= duration or end - start < 0.05:
            continue
        a, b = int(start * sr / 512), max(int(end * sr / 512), int(start * sr / 512) + 1)
        segments.append({
            'start': round(start, 3), 'end': round(end, 3),
            'energy': float(np.mean(rms[a:b])) / e_med,
            'brightness': float(np.mean(centroid[a:b])) / b_med,
            'onset': float(np.mean(onset_env[a:b])),
        })
    return {'version': ANALYSIS_VERSION, 'tempo': tempo, 'duration': duration,
            'segments': segments}


def load_or_analyze(path, log, use_cache=True):
    cache = path + '.choreo.json'
    if use_cache and os.path.isfile(cache) and os.path.getmtime(cache) >= os.path.getmtime(path):
        with open(cache) as f:
            data = json.load(f)
        if data.get('version') == ANALYSIS_VERSION:
            log(f'Using saved analysis {cache}')
            return data
    data = analyze_song(path, log)
    try:
        with open(cache, 'w') as f:
            json.dump(data, f)
    except OSError:
        pass
    return data


def tempo_speed_scale(tempo):
    """Original calculate_tempo_speed_scale."""
    if tempo < 80:
        return 0.6
    if tempo < 100:
        return 0.8
    if tempo < 120:
        return 1.0
    if tempo < 140:
        return 1.3
    if tempo < 160:
        return 1.6
    return 2.0


def classify(seg, rng):
    """Original classify_movement_type: same thresholds and probabilities.
    Returns (movement, side) with side +1 left, -1 right, 0 any."""
    energy, brightness, onset = seg['energy'], seg['brightness'], seg['onset']
    r = rng.random()
    if energy > 1.8 and brightness > 1.5:
        if onset > 0.8 and r < 0.3:
            return 'double_spin', (1 if brightness > energy else -1)
        return 'powerful_strike', 0
    if energy > 1.5 and brightness > 1.5:
        if onset > 0.7 and r < 0.25:
            return 'full_spin', (1 if brightness > energy else -1)
        return 'dramatic_sweep', 0
    if energy > 1.2 and brightness > 1.2:
        if onset > 0.6 and r < 0.2:
            return 'half_spin', (1 if brightness > 1.3 else -1)
        return 'energetic_wave', 0
    if energy > 1.2:
        if onset > 0.7 and r < 0.15:
            return 'quarter_turn', (1 if brightness > energy else -1)
        return 'bright_sparkle', 0
    if energy > 1.0 and brightness > 1.2:
        if onset > 0.6 and r < 0.15:
            return 'quarter_turn', (1 if onset > 0.5 else -1)
        return 'flowing_reach', 0
    if energy > 1.0 and brightness < 0.8:
        if onset > 0.7 and r < 0.1:
            return 'pause', 0
        return 'deep_pulse', 0
    if energy > 1.0:
        return 'dramatic_sweep', 0
    if brightness > 1.3:
        if onset > 0.5 and r < 0.1:
            return 'quarter_turn', -1
        return 'bright_sparkle', 0
    if energy > 0.8 and brightness > 0.8:
        return 'flowing_reach', 0
    if brightness > 1.0:
        return 'subtle_sway', 0
    return 'gentle_wave', 0


def plan_choreography(data, args, seed):
    """Timeline of (start, end, v, w, name) driving phases, out and back."""
    rng = random.Random(seed)
    segs = data['segments']
    if not segs:
        return []
    beat_t = [s['start'] for s in segs] + [segs[-1]['end']]
    scale = tempo_speed_scale(data['tempo']) * args.energy
    phases = []
    alternate = 1
    i = 0
    while i < len(segs):
        name, side = classify(segs[i], rng)
        g = GESTURES[name]
        k = g['beats']
        if i + 2 * k > len(segs):  # not enough beats left to go and come back
            break
        if name == 'pause':
            i += 2 * k
            continue
        v = min(g['speed'] * scale, args.max_speed)
        radius = args.min_radius if g['radius'] == 'min' else g['radius']
        if radius is None:
            w = 0.0
        else:
            if side == 0:
                side = alternate
                alternate = -alternate
            w = side * v / max(radius, args.min_radius)
        t_out = beat_t[i]
        t_back = beat_t[i + k]
        dur = args.duty * (t_back - t_out)
        dur_back = args.duty * (beat_t[i + 2 * k] - t_back)
        dur = min(dur, dur_back)  # same time out and back = same distance
        phases.append((t_out, t_out + dur, v, w, name, 'out'))
        phases.append((t_back, t_back + dur, -v, -w, name, 'back'))
        i += 2 * k
    return phases


# ------------------------------------------------------------------- node
class ChoreographyNode(Node):

    def __init__(self, args):
        super().__init__('mentorpi_choreography')
        self.args = args
        self.cmd_pub = self.create_publisher(Twist, args.cmd_vel_topic, 10)
        self.create_subscription(Bool, '/dance/stop_command', self.stop_cb, 10)
        self.create_subscription(Bool, '/dance/start_command', self.start_cb, 10)
        self.front = math.inf
        self.rear = math.inf
        self.last_scan = None
        if not args.no_lidar:
            self.create_subscription(LaserScan, args.scan_topic, self.scan_cb,
                                     qos_profile_sensor_data)

        self.data = load_or_analyze(args.audio, self.get_logger().info, not args.reanalyze)
        self.phases = plan_choreography(self.data, args, args.seed)
        counts = {}
        for p in self.phases[::2]:
            counts[p[4]] = counts.get(p[4], 0) + 1
        self.get_logger().info(
            f"{self.data['duration']:.1f} s song, {self.data['tempo']:.1f} BPM, "
            f"{len(self.data['segments'])} beats -> {len(self.phases) // 2} moves")
        self.get_logger().info('Moves: ' + ', '.join(f'{k} {v}' for k, v in sorted(counts.items())))

        self.start_requested = threading.Event()
        self.stop_requested = threading.Event()
        self.t0 = None
        self.idx = 0
        self.blocked_pair = None
        self.audio_process = None
        self.finished = False
        self.timer = self.create_timer(0.02, self.tick)

    # ---------------------------------------------------------- callbacks
    def scan_cb(self, scan):
        half = math.radians(20.0)
        front, rear = math.inf, math.inf
        for i, r in enumerate(scan.ranges):
            if math.isnan(r) or math.isinf(r) or r < scan.range_min or r > scan.range_max:
                continue
            a = scan.angle_min + i * scan.angle_increment
            a = math.atan2(math.sin(a), math.cos(a))
            if abs(a) <= half:
                front = min(front, r)
            elif abs(a) >= math.pi - half:
                rear = min(rear, r)
        self.front, self.rear = front, rear
        self.last_scan = time.monotonic()

    def stop_cb(self, msg):
        if msg.data:
            self.get_logger().warn('Stop command received')
            self.stop_requested.set()

    def start_cb(self, msg):
        if msg.data:
            self.start_requested.set()

    # ------------------------------------------------------------- audio
    def audio_command(self):
        player, path = self.args.player, self.args.audio
        if player == 'none':
            return None
        if shutil.which(player) is None:
            self.get_logger().error(
                f'Audio player "{player}" not found. Install it, or use --player aplay '
                'or --player none (play the song from the laptop).')
            return None
        dev = self.args.audio_device
        if player == 'aplay':
            if not path.lower().endswith('.wav'):
                path = self.wav_copy()
            return ['aplay', '-q'] + (['-D', dev] if dev else []) + [path]
        if player == 'mpg123':
            return ['mpg123', '-q'] + (['-o', 'alsa', '-a', dev] if dev else []) + [path]
        if player == 'ffplay':
            return ['ffplay', '-nodisp', '-autoexit', '-loglevel', 'quiet', path]
        return [player, path]

    def wav_copy(self):
        """aplay only plays WAV: decode the song once and keep a WAV beside it."""
        wav = self.args.audio + '.dance.wav'
        if not os.path.isfile(wav):
            import librosa
            import soundfile as sf
            self.get_logger().info('Converting the song to WAV for aplay...')
            y, sr = librosa.load(self.args.audio, sr=44100, mono=True)
            sf.write(wav, y, sr, subtype='PCM_16')
        return wav

    # ------------------------------------------------------------ dance
    def begin(self):
        cmd = self.audio_command()
        buffer = self.args.buffer
        self.get_logger().info(f'Starting in {buffer:.1f} s...')
        if cmd is None and self.args.player == 'none':
            self.get_logger().info('>>> PLAY THE SONG NOW <<< (in %.1f s)' % buffer)
        start_at = time.monotonic() + buffer
        if cmd is not None:
            def play():
                time.sleep(max(0.0, start_at - time.monotonic()))
                try:
                    self.audio_process = subprocess.Popen(
                        cmd,
                        stdin=subprocess.DEVNULL,
                        stdout=subprocess.DEVNULL,
                        stderr=subprocess.DEVNULL
                    )
                    self.audio_process.wait()
                except OSError as e:
                    self.get_logger().error(f'Audio playback error: {e}')
            threading.Thread(target=play, daemon=True).start()
        self.t0 = start_at + self.args.offset

    def lidar_ok(self, v):
        if self.args.no_lidar or v == 0.0:
            return True
        if self.last_scan is None or time.monotonic() - self.last_scan > 0.5:
            self.get_logger().warn('No LiDAR data: holding still', throttle_duration_sec=2.0)
            return False
        if (v > 0 and self.front < self.args.stop_distance) or \
           (v < 0 and self.rear < self.args.stop_distance):
            self.get_logger().warn('Obstacle too close: skipping move', throttle_duration_sec=1.0)
            return False
        return True

    def tick(self):
        if self.finished:
            return
        if self.stop_requested.is_set():
            self.finish('Stopped')
            return
        if self.t0 is None:
            if self.start_requested.is_set():
                self.begin()
            return
        t = time.monotonic() - self.t0
        limit = self.data['duration'] + 3.0
        if t > limit:
            self.finish('Safety timeout')
            return
        while self.idx < len(self.phases) and t >= self.phases[self.idx][1]:
            self.idx += 1
        if self.idx >= len(self.phases):
            self.publish(0.0, 0.0)
            if self.audio_process is None or self.audio_process.poll() is not None \
                    or t > self.data['duration']:
                self.finish('Song finished')
            return
        start, _, v, w, name, part = self.phases[self.idx]
        if t < start:
            self.publish(0.0, 0.0)
            return
        pair = self.idx // 2
        if part == 'out' and getattr(self, '_logged', -1) != pair:
            self._logged = pair
            self.get_logger().info(f'{t:6.1f}s  move {pair + 1}/{len(self.phases) // 2}: {name}')
        if pair == self.blocked_pair or not self.lidar_ok(v):
            if part == 'out':
                self.blocked_pair = pair  # skip the way back too
            self.publish(0.0, 0.0)
            return
        self.publish(v, w)

    def publish(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def finish(self, why):
        self.finished = True
        self.stop_robot()
        if self.audio_process is not None and self.audio_process.poll() is None:
            self.audio_process.terminate()
        self.get_logger().info(f'{why}: robot stopped')

    def stop_robot(self):
        for _ in range(5):
            self.publish(0.0, 0.0)
            time.sleep(0.02)


def keyboard_thread(node):
    """Enter starts the dance, S stops it (as in the original)."""
    fd = sys.stdin.fileno()
    is_tty = sys.stdin.isatty()
    old = termios.tcgetattr(fd) if is_tty else None
    try:
        if is_tty:
            tty.setcbreak(fd)
        while rclpy.ok() and not node.finished:
            if not select.select([sys.stdin], [], [], 0.2)[0]:
                continue
            ch = sys.stdin.read(1)
            if ch == '':
                return
            if ch in ('\n', '\r') and node.t0 is None:
                node.start_requested.set()
            elif ch.lower() == 's':
                node.get_logger().warn("'S' pressed")
                node.stop_requested.set()
                return
    finally:
        if old is not None:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def parse_args(argv):
    p = argparse.ArgumentParser(description='MentorPi A1 music choreography '
                                '(adapted from music-aware-robot-choreography-ros2)')
    p.add_argument('--audio', required=True, help='song file (mp3, wav, ...)')
    p.add_argument('--player', default='aplay',
                   choices=['aplay', 'mpg123', 'ffplay', 'paplay', 'none'],
                   help='program that plays the song on the robot; none = play it elsewhere')
    p.add_argument('--audio-device', default='',
                   help='ALSA device of the speaker, e.g. plughw:1,0 (aplay / mpg123)')
    p.add_argument('--buffer', type=float, default=2.0, help='seconds before the song starts')
    p.add_argument('--energy', type=float, default=0.85,
                   help='movement scale (0.1-1.5): lower = gentler')
    p.add_argument('--start', action='store_true', help='start without waiting for Enter')
    p.add_argument('--offset', type=float, default=0.0,
                   help='seconds to delay the moves (+) or advance them (-) to match the audio')
    p.add_argument('--cmd-vel-topic', default='/controller/cmd_vel')
    p.add_argument('--scan-topic', default='/scan_raw')
    p.add_argument('--no-lidar', action='store_true', help='disable the LiDAR safety stop')
    p.add_argument('--stop-distance', type=float, default=0.3)
    p.add_argument('--max-speed', type=float, default=0.35, help='m/s')
    p.add_argument('--min-radius', type=float, default=0.4, help='tightest arc in m')
    p.add_argument('--duty', type=float, default=0.9, help='part of each beat spent moving')
    p.add_argument('--seed', type=int, default=7, help='same seed = same dance for a song')
    p.add_argument('--reanalyze', action='store_true', help='ignore the saved analysis')
    args, _ = p.parse_known_args(argv)
    args.audio = os.path.abspath(os.path.expanduser(args.audio))
    if not os.path.isfile(args.audio):
        p.error(f'audio file not found: {args.audio}')
    return args


def main():
    args = parse_args(sys.argv[1:])

    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()

    node = ChoreographyNode(args)

    if args.start:
        node.start_requested.set()
    else:
        node.get_logger().info(
            'Ready. Press Enter to start (S to stop, Ctrl+C to quit).'
        )

    fd = sys.stdin.fileno()
    old_terminal = termios.tcgetattr(fd) if sys.stdin.isatty() else None

    keyboard = threading.Thread(
        target=keyboard_thread,
        args=(node,),
        daemon=True
    )
    keyboard.start()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)

    except KeyboardInterrupt:
        node.get_logger().warn('Ctrl+C')
        node.finish('Stopped')

    finally:
        try:
            if not node.finished:
                node.finish('Stopped')

            keyboard.join(timeout=1.0)

            node.destroy_node()

            if rclpy.ok():
                rclpy.shutdown()

        finally:
            if old_terminal is not None:
                termios.tcsetattr(fd, termios.TCSADRAIN, old_terminal)


if __name__ == '__main__':
    main()
