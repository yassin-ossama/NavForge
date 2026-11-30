import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32, Int8

ENC_MIN = -32768                        # lowest value the encoder counter reaches
ENC_MAX = 32767                         # highest value before it wraps
ENC_RANGE = ENC_MAX - ENC_MIN + 1       # 65536 counts per full wrap
# If your counter instead resets to 0 after 32768, use: ENC_RANGE = 32768

# Low/high wrap zones: the bottom 30% and top 30% of the counter range.
# A wrap is only detected when the counter jumps from one zone to the other.
LOW_WRAP = int(ENC_RANGE * 0.3 + ENC_MIN)
HIGH_WRAP = int(ENC_RANGE * 0.7 + ENC_MIN)

# Motion states published on /motion
MOTION_STRAIGHT = 0
MOTION_RIGHT = 1
MOTION_LEFT = 2


class EncoderImuTracker(Node):

    def __init__(self):
        super().__init__('encoder_imu_tracker')

        self.meters_per_tick = 0.001  # it may change depending on the encoder structure

        self.prev_raw = None      # last raw value from the encoder
        self.prev_total = 0       # last effective ticks (wrap- and rotation-corrected)
        self.wrap_count = 0       # +1 for every forward wrap, -1 for every backward wrap

        # Rotation compensation state
        self.motion = MOTION_STRAIGHT
        self.rot = 0              # ticks accumulated while rotating (to be removed)
        self.start_rot = 0        # full_ticks at the moment rotation began
        self.prev_rot = 0         # rot accumulated before the current rotation

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_imu_time = None

        self.gyro_z = 0.0
        self.accel_x = 0.0
        self.accel_y = 0.0
        self.accel_z = 0.0

        self.ticks_sub = self.create_subscription(
            Int32, '/ticks', self.ticks_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self.imu_callback, 10
        )
        self.motion_sub = self.create_subscription(
            Int8, '/motion', self.motion_callback, 10
        )

        self.get_logger().info('Encoder + IMU Tracker Node Started.')

    def motion_callback(self, msg: Int8):
        """Save motion state (0=straight, 1=right, 2=left)."""
        self.motion = msg.data

    def imu_callback(self, msg: Imu):
        self.accel_x = msg.linear_acceleration.x
        self.accel_y = msg.linear_acceleration.y
        self.accel_z = msg.linear_acceleration.z

        self.gyro_z = msg.angular_velocity.z

        current_time = self.get_clock().now()
        if self.last_imu_time is not None:
            dt = (current_time - self.last_imu_time).nanoseconds / 1e9
            self.theta += self.gyro_z * dt
            self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        self.last_imu_time = current_time

    def ticks_callback(self, msg: Int32):
        raw = msg.data

        # First message: just remember it
        if self.prev_raw is None:
            self.prev_raw = raw
            self.prev_total = raw
            self.start_rot = raw
            return

        # Wrap check using low/high zones: a wrap is a jump between the
        # extreme ends of the range, not just any large step.
        if raw < LOW_WRAP and self.prev_raw > HIGH_WRAP:
            self.wrap_count += 1         # e.g. 32767 -> -32768: wrapped forward
        elif raw > HIGH_WRAP and self.prev_raw < LOW_WRAP:
            self.wrap_count -= 1         # e.g. -32768 -> 32767: wrapped backward
        self.prev_raw = raw

        # Total ticks = raw value + completed wraps
        full_ticks = raw + self.wrap_count * ENC_RANGE

        # Rotation compensation: ticks counted while turning don't move the robot
        if self.motion in (MOTION_RIGHT, MOTION_LEFT):   # rotating
            self.rot = (full_ticks - self.start_rot) + self.prev_rot
        else:                                            # straight motion
            self.start_rot = full_ticks
            self.prev_rot = self.rot

        # Effective ticks (excluding rotation)
        total_ticks = full_ticks - self.rot
        delta_ticks = total_ticks - self.prev_total
        self.prev_total = total_ticks

        if delta_ticks > 0:
            direction = 'FORWARD'
        elif delta_ticks < 0:
            direction = 'BACKWARD'
        else:
            direction = 'STOPPED'

        distance = delta_ticks * self.meters_per_tick
        self.x += distance * math.cos(self.theta)
        self.y += distance * math.sin(self.theta)

        motion_names = {MOTION_STRAIGHT: 'STRAIGHT', MOTION_RIGHT: 'RIGHT', MOTION_LEFT: 'LEFT'}
        self.get_logger().info(
            f'Dir: {direction:8s} | Motion: {motion_names.get(self.motion, "?"):8s} | '
            f'Wraps: {self.wrap_count} | Rot ticks: {self.rot} | '
            f'Pos: (x={self.x:.3f}m, y={self.y:.3f}m) | '
            f'Heading: {math.degrees(self.theta):.1f} deg | '
            f'Gyro Z: {self.gyro_z:.2f} rad/s | '
            f'Accel: (x={self.accel_x:.2f}, y={self.accel_y:.2f}) m/s^2'
        )


def main(args=None):
    rclpy.init(args=args)
    node = EncoderImuTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
