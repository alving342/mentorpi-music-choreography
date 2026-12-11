"""Makes the MentorPi (Ackermann) dance to a beat timeline made by analyze_song.py.

Every 2 beats form one move: on the first beat the robot drives forward, on the
second it drives back along the same arc, so it returns to where it started.
The loudness of the music picks the move:
    rest   -> stay still
    low    -> short straight step forward / back
    medium -> arc left or right (alternating), slow
    high   -> arc left or right (alternating), fast
The robot only moves during the first part of each beat (duty), so the motion
"hits" on the beat. The LiDAR stops it if something is too close.
"""
import bisect
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

SPEED = {'rest': 0.0, 'low': 0.08, 'medium': 0.12, 'high': 0.18}  # m/s


class DanceNode(Node):

    def __init__(self):
        super().__init__('dance_node')
        beats_file = self.declare_parameter('beats_file', 'beats.json').value
        cmd_topic = self.declare_parameter('cmd_vel_topic', '/controller/cmd_vel').value
        scan_topic = self.declare_parameter('scan_topic', '/scan_raw').value
        self.speed_scale = self.declare_parameter('speed_scale', 1.0).value
        self.min_radius = self.declare_parameter('min_radius', 0.5).value
        self.duty = self.declare_parameter('duty', 0.7).value
        self.stop_distance = self.declare_parameter('stop_distance', 0.3).value
        self.use_lidar = self.declare_parameter('use_lidar', True).value
        self.start_offset = self.declare_parameter('start_offset', 0.0).value
        self.countdown = self.declare_parameter('countdown', 3).value

        with open(beats_file) as f:
            data = json.load(f)
        self.beats = data['beats']
        self.beat_times = [b['t'] for b in self.beats]
        self.get_logger().info(
            f"{beats_file}: {len(self.beats)} beats, {data.get('tempo_bpm', 0):.1f} BPM, "
            f"{data.get('duration', 0):.1f} s")

        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.front = math.inf
        self.rear = math.inf
        self.last_scan = None
        if self.use_lidar:
            self.create_subscription(LaserScan, scan_topic, self.scan_callback,
                                     qos_profile_sensor_data)

        self.t0 = None
        self.last_beat = -1
        self.blocked_move = -1  # move skipped because of an obstacle
        self.finished = False
        self.timer = self.create_timer(0.02, self.tick)

    # ------------------------------------------------------------------ LiDAR
    def scan_callback(self, scan):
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

    # ------------------------------------------------------------------ start
    def start(self):
        for n in range(int(self.countdown), 0, -1):
            self.get_logger().info(f'{n}...')
            time.sleep(1.0)
        self.get_logger().info('>>> PLAY THE SONG NOW <<<')
        self.t0 = time.monotonic() + self.start_offset

    # ------------------------------------------------------------------ dance
    def command_for(self, t):
        """Twist (linear, angular) for time t (s) since the song started."""
        i = bisect.bisect_right(self.beat_times, t) - 1
        if i < 0:
            return 0.0, 0.0, i
        if i >= len(self.beats) - 1:
            return None, None, i  # song is over
        interval = self.beat_times[i + 1] - self.beat_times[i]
        if (t - self.beat_times[i]) > self.duty * interval:
            return 0.0, 0.0, i  # rest between hits

        move = i // 2
        level = self.beats[2 * move]['level']
        v = SPEED[level] * self.speed_scale
        if i % 2 == 1:
            v = -v if v else 0.0  # second beat of the move: come back along the same arc
        curvature = 0.0 if level in ('rest', 'low') else 1.0 / self.min_radius
        side = 1.0 if move % 2 == 0 else -1.0
        return v, v * curvature * side, i

    def safe(self, v, w, i):
        if not self.use_lidar or v == 0.0:
            return v, w
        if self.last_scan is None or time.monotonic() - self.last_scan > 0.5:
            self.get_logger().warn('No LiDAR data: stopped', throttle_duration_sec=2.0)
            return 0.0, 0.0
        move = i // 2
        if move == self.blocked_move:
            return 0.0, 0.0  # first half was skipped: skip the way back too
        if (v > 0 and self.front < self.stop_distance) or \
           (v < 0 and self.rear < self.stop_distance):
            self.blocked_move = move
            self.get_logger().warn('Obstacle too close: skipping move',
                                   throttle_duration_sec=1.0)
            return 0.0, 0.0
        return v, w

    def publish(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

    def tick(self):
        if self.t0 is None or self.finished:
            return
        t = time.monotonic() - self.t0
        v, w, i = self.command_for(t)
        if v is None:
            self.publish(0.0, 0.0)
            self.finished = True
            self.get_logger().info('Song finished: robot stopped')
            return
        v, w = self.safe(v, w, i)
        if i != self.last_beat and i >= 0:
            self.last_beat = i
            self.get_logger().info(
                f"beat {i + 1}/{len(self.beats)} | {self.beats[i]['level']:6s} | "
                f'v={v:+.2f} w={w:+.2f}')
        self.publish(v, w)

    def stop(self):
        for _ in range(5):
            self.publish(0.0, 0.0)
            time.sleep(0.02)


def main(args=None):
    # Handle Ctrl+C ourselves so the stop command can still be published
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init(args=args)
    node = DanceNode()
    try:
        input('Press Enter to start the countdown...')
        node.start()
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
