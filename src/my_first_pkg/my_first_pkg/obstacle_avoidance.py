import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math
from geometry_msgs.msg import Twist


class ObstacleAvoidance(Node):
    def __init__(self):
        super().__init__('obstacle_avoidance')

        # Publisher for velocity commands
        self.cmd_vel_publisher = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # Timer for control loop (10 Hz)
        self.timer = self.create_timer(0.1, self.control_loop)

        # Subscriber for LiDAR
        self.scan_subscriber = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Distance storage
        self.front_distance = float('inf')
        self.left_distance = float('inf')
        self.right_distance = float('inf')

        self.get_logger().info('Obstacle Avoidance Node Started')
        self.get_logger().info('Listening to /scan topic...')

    # ---------------------------------------------------
    # LiDAR callback
    # ---------------------------------------------------
    def scan_callback(self, msg):

        front_min = float('inf')
        left_min = float('inf')
        right_min = float('inf')

        for i, distance in enumerate(msg.ranges):
            if math.isinf(distance) or math.isnan(distance):
                continue

            angle = msg.angle_min + i * msg.angle_increment
            angle_deg = math.degrees(angle)

            # Front sector
            if -30.0 <= angle_deg <= 30.0:
                front_min = min(front_min, distance)

            # Left sector
            elif 30.0 < angle_deg <= 90.0:
                left_min = min(left_min, distance)

            # Right sector
            elif -90.0 <= angle_deg < -30.0:
                right_min = min(right_min, distance)

        self.front_distance = front_min
        self.left_distance = left_min
        self.right_distance = right_min

        self.get_logger().info(
            f'Front: {self.front_distance:.2f} m | '
            f'Left: {self.left_distance:.2f} m | '
            f'Right: {self.right_distance:.2f} m',
            throttle_duration_sec=2.0
        )

    # ---------------------------------------------------
    # Control logic (reactive + local)
    # ---------------------------------------------------
    def control_loop(self):

        SAFE_DISTANCE = 0.8      # meters
        EMERGENCY_STOP = 0.3     # meters
        FORWARD_SPEED = 0.25     # m/s
        TURN_SPEED = 0.6         # rad/s

        cmd = Twist()

        # ---------- Emergency stop ----------
        if self.front_distance < EMERGENCY_STOP:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_vel_publisher.publish(cmd)

            self.get_logger().warn(
                'EMERGENCY STOP! Obstacle too close!',
                throttle_duration_sec=1.0
            )
            return

        # ---------- Normal avoidance ----------
        if self.front_distance > SAFE_DISTANCE:
            # Path clear → move forward
            cmd.linear.x = FORWARD_SPEED
            cmd.angular.z = 0.0

            self.get_logger().info(
                'Path clear → moving forward',
                throttle_duration_sec=2.0
            )

        else:
            # Obstacle ahead → stop and turn
            cmd.linear.x = 0.0

            if self.left_distance > self.right_distance:
                cmd.angular.z = TURN_SPEED   # turn left
                direction = 'left'
            else:
                cmd.angular.z = -TURN_SPEED  # turn right
                direction = 'right'

            self.get_logger().info(
                f'Obstacle ahead → turning {direction}',
                throttle_duration_sec=1.0
            )

        self.cmd_vel_publisher.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidance()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info('Shutting down obstacle avoidance node')

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
