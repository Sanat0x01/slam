import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
import math
import numpy as np

class FourWSOdometry(Node):
    def __init__(self):
        super().__init__('four_ws_odometry')

        # Rover Physical Parameters (Tune these!)
        self.wheel_radius = 0.15  # meters
        self.wheelbase = 1.0      # meters (L)
        self.track_width = 0.8    # meters (W)

        # State Variables
        self.x = 0.0
        self.y = 0.0
        self.th = 0.0
        self.last_time = self.get_clock().now()

        # Subscribers and Publishers
        self.subscription = self.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10)
        self.odom_pub = self.create_publisher(Odometry, '/wheel_odom', 10)

    def joint_state_callback(self, msg):
        current_time = self.get_clock().now()
        dt = (current_time - self.last_time).nanoseconds / 1e9

        if dt <= 0:
            return

        # Extract joint states (Ensure these names match your URDF/hardware!)
        try:
            # Steering angles (delta)
            fl_steer = msg.position[msg.name.index('fl_steer_joint')]
            fr_steer = msg.position[msg.name.index('fr_steer_joint')]
            rl_steer = msg.position[msg.name.index('rl_steer_joint')]
            rr_steer = msg.position[msg.name.index('rr_steer_joint')]

            # Drive wheel angular velocities (omega)
            fl_drive_w = msg.velocity[msg.name.index('fl_drive_joint')]
            fr_drive_w = msg.velocity[msg.name.index('fr_drive_joint')]
            rl_drive_w = msg.velocity[msg.name.index('rl_drive_joint')]
            rr_drive_w = msg.velocity[msg.name.index('rr_drive_joint')]
        except ValueError:
            self.get_logger().warn("Waiting for all 8 joint states...", throttle_duration_sec=2.0)
            return

        # 1. Calculate linear speeds of each wheel
        v_fl = fl_drive_w * self.wheel_radius
        v_fr = fr_drive_w * self.wheel_radius
        v_rl = rl_drive_w * self.wheel_radius
        v_rr = rr_drive_w * self.wheel_radius

        # 2. Decompose into X and Y components
        v_fl_x = v_fl * math.cos(fl_steer)
        v_fl_y = v_fl * math.sin(fl_steer)
        
        v_fr_x = v_fr * math.cos(fr_steer)
        v_fr_y = v_fr * math.sin(fr_steer)
        
        v_rl_x = v_rl * math.cos(rl_steer)
        v_rl_y = v_rl * math.sin(rl_steer)
        
        v_rr_x = v_rr * math.cos(rr_steer)
        v_rr_y = v_rr * math.sin(rr_steer)

        # 3. Average to find robot center velocities
        vx = (v_fl_x + v_fr_x + v_rl_x + v_rr_x) / 4.0
        vy = (v_fl_y + v_fr_y + v_rl_y + v_rr_y) / 4.0

        # 4. Calculate angular velocity (omega_z)
        wz_x = ((v_fr_x - v_fl_x) + (v_rr_x - v_rl_x)) / (2.0 * self.track_width)
        wz_y = ((v_fl_y - v_rl_y) + (v_fr_y - v_rr_y)) / (2.0 * self.wheelbase)
        wz = (wz_x + wz_y) / 2.0

        # 5. Integrate to get Pose
        delta_x = (vx * math.cos(self.th) - vy * math.sin(self.th)) * dt
        delta_y = (vx * math.sin(self.th) + vy * math.cos(self.th)) * dt
        delta_th = wz * dt

        self.x += delta_x
        self.y += delta_y
        self.th += delta_th

        # 6. Publish Odometry
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # Set position
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        
        # Convert theta to Quaternion
        odom.pose.pose.orientation = self.euler_to_quaternion(0, 0, self.th)

        # Set velocity
        odom.twist.twist.linear.x = vx
        odom.twist.twist.linear.y = vy
        odom.twist.twist.angular.z = wz

        # Add generic covariance (will be tuned in EKF)
        odom.pose.covariance = np.eye(6).flatten().tolist()
        odom.twist.covariance = np.eye(6).flatten().tolist()

        self.odom_pub.publish(odom)
        self.last_time = current_time

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = np.sin(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) - np.cos(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        qy = np.cos(roll/2) * np.sin(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.cos(pitch/2) * np.sin(yaw/2)
        qz = np.cos(roll/2) * np.cos(pitch/2) * np.sin(yaw/2) - np.sin(roll/2) * np.sin(pitch/2) * np.cos(yaw/2)
        qw = np.cos(roll/2) * np.cos(pitch/2) * np.cos(yaw/2) + np.sin(roll/2) * np.sin(pitch/2) * np.sin(yaw/2)
        return Quaternion(x=qx, y=qy, z=qz, w=qw)

def main(args=None):
    rclpy.init(args=args)
    node = FourWSOdometry()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
