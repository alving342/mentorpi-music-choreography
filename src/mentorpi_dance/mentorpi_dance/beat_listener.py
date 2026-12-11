"""Listens to the microphone and publishes every beat of the music on /beat.

Audio is read with `arecord` (ALSA), so no extra Python audio library is needed.
Each message is a std_msgs/Float32MultiArray with data = [energy, period]:
    energy: 0..1, how loud this beat is compared with the recent ones
    period: seconds between beats (60 / BPM)

At start-up it listens for a couple of seconds to measure the room noise
(keep the music off), and only reports beats when the sound is clearly louder.
"""
import subprocess
import threading

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from mentorpi_dance.beat_tracker import BeatTracker

CHUNK = 1024  # samples per read (64 ms at 16 kHz)


class BeatListener(Node):

    def __init__(self):
        super().__init__('beat_listener')
        self.device = self.declare_parameter('audio_device', 'default').value
        self.sr = self.declare_parameter('sample_rate', 16000).value
        self.gate_rms = self.declare_parameter('gate_rms', -1.0).value
        self.gate_factor = self.declare_parameter('gate_factor', 3.0).value
        self.calibration_s = self.declare_parameter('calibration_time', 2.0).value
        self.latency = self.declare_parameter('latency_compensation', 0.1).value

        self.pub = self.create_publisher(Float32MultiArray, '/beat', 10)
        self.count = 0
        self.running = True
        self.proc = None
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()

    def open_mic(self):
        cmd = ['arecord', '-q', '-D', self.device, '-f', 'S16_LE', '-r', str(self.sr),
               '-c', '1', '-t', 'raw']
        try:
            return subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        except FileNotFoundError:
            self.get_logger().error('arecord not found: install alsa-utils')
            return None

    def read_chunk(self):
        raw = self.proc.stdout.read(CHUNK * 2)
        if not raw:
            return None
        return np.frombuffer(raw, dtype='<i2').astype(np.float32) / 32768.0

    def mic_failed(self):
        err = self.proc.stderr.read().decode(errors='replace').strip()
        self.get_logger().error(
            f'Microphone stopped ({self.device}): {err or "no data"}. '
            'If it says "Device or resource busy", close the voice/LLM program.')

    def loop(self):
        self.proc = self.open_mic()
        if self.proc is None:
            return

        # 1. Measure the room noise
        self.get_logger().info(
            f'Calibrating noise for {self.calibration_s:.0f} s: keep the music OFF...')
        levels = []
        n_chunks = int(self.calibration_s * self.sr / CHUNK)
        for _ in range(n_chunks):
            x = self.read_chunk()
            if x is None:
                self.mic_failed()
                return
            levels.append(float(np.sqrt(np.mean(x ** 2))))
        noise = float(np.median(levels)) if levels else 0.0
        gate = self.gate_rms if self.gate_rms > 0 else max(self.gate_factor * noise, 1e-3)
        self.get_logger().info(
            f'Noise level {noise:.4f} -> gate {gate:.4f}. Play the music now.')

        # 2. Track beats
        tracker = BeatTracker(sr=self.sr, gate_rms=gate, lead=self.latency)
        status_every = int(2.0 * self.sr / CHUNK)
        k = 0
        while self.running and rclpy.ok():
            x = self.read_chunk()
            if x is None:
                if self.running:
                    self.mic_failed()
                return
            for _, energy, period in tracker.process(x):
                self.count += 1
                msg = Float32MultiArray()
                msg.data = [float(energy), float(period)]
                self.pub.publish(msg)
                self.get_logger().info(
                    f'beat {self.count} | {60.0 / period:5.1f} BPM | energy {energy:.2f}')
            k += 1
            if k % status_every == 0:
                level = float(np.mean(tracker.rms_hist)) if tracker.rms_hist else 0.0
                if not tracker.loud:
                    self.get_logger().info(
                        f'Waiting for music (level {level:.4f} < gate {gate:.4f})')
                elif tracker.period is None:
                    self.get_logger().info('Music detected, finding the tempo...')

    def close(self):
        self.running = False
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()


def main(args=None):
    rclpy.init(args=args)
    node = BeatListener()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
