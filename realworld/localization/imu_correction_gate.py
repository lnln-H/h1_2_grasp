"""Forward LIO corrections only when their IMU integration interval is covered."""
from bisect import bisect_left, bisect_right
from collections import deque
import math
import time


class CorrectionGate:
    def __init__(self):
        self.imu = deque(maxlen=4000)
        self.last_correction = None
        self.last_imu_received = -math.inf
        self.faulted = False

    def add_imu(self, stamp, now):
        if not math.isfinite(stamp) or not math.isfinite(now):
            self.faulted = True
            return
        if self.imu and (stamp <= self.imu[-1] or stamp - self.imu[-1] > 0.25 or
                         now - self.last_imu_received > 0.25):
            self.faulted = True
        self.imu.append(stamp)
        self.last_imu_received = now

    def accept(self, stamp, now):
        if self.faulted or not math.isfinite(stamp) or not math.isfinite(now) or now - self.last_imu_received > 0.25:
            return False
        samples = list(self.imu)
        if not samples or samples[0] >= stamp or samples[-1] < stamp + 0.02:
            return False
        if self.last_correction is not None:
            if stamp <= self.last_correction:
                return False
            if bisect_left(samples, stamp) <= bisect_right(samples, self.last_correction):
                return False
        self.last_correction = stamp
        return True


def main():
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu

    class NodeGate(Node):
        def __init__(self):
            super().__init__('h1_imu_correction_gate')
            self.gate = CorrectionGate()
            self.consumer_since = None
            self.pub = self.create_publisher(Odometry, '/h1/lio/imu_correction', qos_profile_sensor_data)
            self.create_subscription(Imu, '/livox/imu', self.on_imu, qos_profile_sensor_data)
            self.create_subscription(Odometry, '/lio_sam/mapping/odometry_incremental', self.on_odom, qos_profile_sensor_data)

        @staticmethod
        def stamp(msg):
            return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        def on_imu(self, msg):
            was_faulted = self.gate.faulted
            self.gate.add_imu(self.stamp(msg), time.monotonic())
            if self.gate.faulted and not was_faulted:
                self.get_logger().error('IMU timestamp invalid, reversed, or interrupted; corrections stopped until restart')

        def on_odom(self, msg):
            if not self.pub.get_subscription_count():
                self.consumer_since = None
                self.gate.last_correction = None
                return
            if self.consumer_since is None:
                self.consumer_since = self.get_clock().now().nanoseconds * 1e-9
                return
            if (self.stamp(msg) > self.consumer_since + 0.05 and
                    self.gate.accept(self.stamp(msg), time.monotonic())):
                self.pub.publish(msg)

    rclpy.init()
    node = NodeGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
