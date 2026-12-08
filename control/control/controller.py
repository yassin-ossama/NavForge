#!/usr/bin/env python3
import rclpy
import math
import time

from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


class Controller (Node): 
    def __init__(self):
        super().__init__("controller")  

        #parameter
        self.declare_parameter("target_x",0.0)
        self.declare_parameter("target_y",0.0)

        # Linear PID gains
        self.declare_parameter("kp_linear",0.8)
        self.declare_parameter("ki_linear",0.0)
        self.declare_parameter("kd_linear",0.0)

        # Angular PID gains
        self.declare_parameter("kp_angular",0.8)
        self.declare_parameter("ki_angular",0.0)
        self.declare_parameter("kd_angular",0.0)

        #Robot position
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.odom_received = False

        # PID memory
        self.ed_integral = 0.0
        self.etheta_integral = 0.0
        
        self.prev_ed = None
        self.prev_etheta = None
        
        self.prev_time = time.time()


        self.odom_sub = self.create_subscription(
            Odometry,
            "/odom"
            ,self.odom_callback,10
        )


        self.cmd_pub = self.create_publisher(
            Twist,
            "/cmd_vel",
            10
        )

        self.create_timer(
            0.1,
            self.control_callback
        )

    def odom_callback(self,msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        q = msg.pose.pose.orientation

        # theta = atan2(2(w*z + x*y), 1 - 2(y^2 + z^2))
        self.theta = math.atan2(
            2.0 * (q.w*q.z + q.x*q.y),
            1.0 - 2.0 * (q.y**2 + q.z**2)
        )

        self.odom_received = True

    def control_callback(self):
        if not self.odom_received:
            self.cmd_pub.publish(Twist())
            return

        # Get parameters
        target_x = self.get_parameter("target_x").value
        target_y = self.get_parameter("target_y").value

        # Linear gains
        kp_linear = self.get_parameter("kp_linear").value
        ki_linear = self.get_parameter("ki_linear").value
        kd_linear = self.get_parameter("kd_linear").value

        # Angular gains
        kp_angular = self.get_parameter("kp_angular").value
        ki_angular = self.get_parameter("ki_angular").value
        kd_angular = self.get_parameter("kd_angular").value

        ed = math.sqrt((target_x - self.x)**2+(target_y - self.y)**2)

        # Check if the robot reached the target and stops the robot
        if ed <= 0.10:
            self.cmd_pub.publish(Twist())
            return

        theta_goal = math.atan2(target_y - self.y, target_x - self.x)

        e_theta = math.atan2(
            math.sin(theta_goal - self.theta), 
            math.cos(theta_goal - self.theta)
        )


        # Calculate time difference
        current_time = time.time()
        dt = current_time - self.prev_time

        if dt <= 0.0:
            return

        self.prev_time = current_time

        # Integral terms
        self.ed_integral += ed * dt
        self.etheta_integral += e_theta * dt

        # Derivative terms
        if self.prev_ed is None:
            ed_derivative = 0.0
            etheta_derivative = 0.0
        else:
            ed_derivative = (ed - self.prev_ed) / dt
            etheta_derivative = (e_theta - self.prev_etheta) / dt

        # Update previous errors
        self.prev_ed = ed
        self.prev_etheta = e_theta

        # Linear PID
        linear_velocity = (
            kp_linear * ed +
            ki_linear * self.ed_integral +
            kd_linear * ed_derivative
        )

        # Angular PID
        angular_velocity = (
            kp_angular * e_theta +
            ki_angular * self.etheta_integral +
            kd_angular * etheta_derivative
        )

        # If the heading error exceeds 0.5 rad (approximately 28.6 degrees),
        # stop forward movement and allow the robot to rotate in place.
        if abs(e_theta) > 0.5:
            linear_velocity = 0.0

        # Limit velocities
        linear_velocity = max(0.0, min(linear_velocity, 0.30))
        angular_velocity = max(-1.0, min(angular_velocity, 1.0))

        cmd = Twist() # Velocity command
        cmd.linear.x = linear_velocity
        cmd.angular.z = angular_velocity
        self.cmd_pub.publish(cmd) #publish to cmd_vel

        


def main(args=None):
    rclpy.init(args=args)
    node= Controller()  
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()