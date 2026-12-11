"""Makes the MentorPi (Ackermann) dance to live music: one step per /beat.

Same moves as dance_node, but driven by the beats that beat_listener hears:
every 2 beats form one move. On the first beat the robot drives forward, on
the second it drives back along the same arc, so it returns to where it
started. The loudness (energy) of the first beat picks the move:
    low    -> short straight step forward / back
    medium -> arc left or right (alternating), slow
    high   -> arc left or right (alternating), fast
The robot only moves during the first part of each beat (duty). If the next
beat never comes (music stopped), it still drives back so it does not drift.
The LiDAR stops it if something is too close.
"""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray

SPEED = {'low': 0.08, 'medium': 0.12, 'high': 0.18}  # m/s


def level_of(energy):
    if energy < 0.33:
        return 'low'
    if energy < 0.66:
        return 'medium'
    return 'high'


class LiveDanceNode(Node):

    def __init__(self):
        super().__init__('live_dance_node')
        cmd_topic = self.declare_parameter('cmd_vel_topic', '/controller/cmd_vel').value
        scan_topic = self.declare_parameter('scan_topic', '/scan_raw').value
        self.speed_scale = self.declare_parameter('speed_scale', 1.0).value
        self.min_radius = self.declare_parameter('min_radius', 0.5).value
        self.duty = self.declare_parameter('duty', 0.7).value
        self.stop_distance = self.declare_parameter('stop_distance', 0.3).value
        self.use_lidar = self.declare_parameter('use_lidar', True).value

        self.cmd_pub = self.create_publisher(Twist, cmd_topic, 10)
        self.create_subscription(Float32MultiArray, '/beat', self.beat_callback, 10)
        self.front = math.inf
        self.rear = math.inf
        self.last_scan = None
        if self.use_lidar:
            self.create_subscription(LaserScan, scan_topic, self.scan_callback,
                                     qos_profile_sensor_data)

        self.beat_count = 0
        self.cmd = (0.0, 0.0)
        self.cmd_end = 0.0
        self.pending_return = None   # (v, w, duration) of the way back
        self.return_deadline = 0.0
        self.create_timer(0.02, self.tick)
        self.get_logger().info('Waiting for beats on /beat ...')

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

    def lidar_ok(self):
        if not self.use_lidar:
            return True
        if self.last_scan is None or time.monotonic() - self.last_scan > 0.5:
            self.get_logger().warn('No LiDAR data: stopped', throttle_duration_sec=2.0)
            return False
        return True

    def path_clear(self, v):
        if not self.use_lidar:
            return True
        if (v > 0 and self.front < self.stop_distance) or \
           (v < 0 and self.rear < self.stop_distance):
            self.get_logger().warn('Obstacle too close: skipping move',
                                   throttle_duration_sec=1.0)
            return False
        return True

    # ------------------------------------------------------------------ dance
    def start_step(self, v, w, duration):
        self.cmd = (v, w)
        self.cmd_end = time.monotonic() + duration

    def do_return(self):
        v, w, duration = self.pending_return
        self.pending_return = None
        if self.lidar_ok() and self.path_clear(v):
            self.start_step(v, w, duration)

    def beat_callback(self, msg):
        if len(msg.data) < 2:
            return
        energy, period = float(msg.data[0]), float(msg.data[1])
        k = self.beat_count
        self.beat_count += 1

        if self.pending_return is not None:
            # second beat of the move: come back along the same arc
            v, w, _ = self.pending_return
            self.do_return()
            self.get_logger().info(f'beat {k + 1} | back      | v={v:+.2f} w={w:+.2f}')
            return

        # first beat of a new move
        level = level_of(energy)
        v = SPEED[level] * self.speed_scale
        curvature = 0.0 if level == 'low' else 1.0 / self.min_radius
        side = 1.0 if (k // 2) % 2 == 0 else -1.0
        w = v * curvature * side
        duration = self.duty * period
        if not (self.lidar_ok() and self.path_clear(v)):
            self.get_logger().info(f'beat {k + 1} | {level:6s} | skipped')
            return
        self.start_step(v, w, duration)
        self.pending_return = (-v, -w, duration)
        self.return_deadline = time.monotonic() + 2.0 * period
        self.get_logger().info(f'beat {k + 1} | {level:6s} | v={v:+.2f} w={w:+.2f}')

    def tick(self):
        now = time.monotonic()
        if self.pending_return is not None and now > self.return_deadline \
                and now >= self.cmd_end:
            self.get_logger().info('No more beats: driving back')
            self.do_return()
        v, w = self.cmd if now < self.cmd_end else (0.0, 0.0)
        if v != 0.0 and not (self.lidar_ok() and self.path_clear(v)):
            v, w = 0.0, 0.0
            self.cmd_end = now
        self.publish(v, w)

    def publish(self, v, w):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pub.publish(msg)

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
    node = LiveDanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
