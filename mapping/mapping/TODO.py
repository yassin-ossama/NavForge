
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid

import math
import numpy as np


class MiniMapper(Node):

    def __init__(self):
        super().__init__('mini_mapper')

        # 1. Map parameters
        self.declare_parameter('map_size', )    #complete
        self.declare_parameter('resolution', )  #complete

        self.map_size = self.get_parameter().value  #complete
        self.resolution = self.get_parameter().value    #complete

        # 2. Initialize the map
        self.map = np.zeros(
            (self.map_size, self.map_size),
            dtype=np.int8
        )

        self.center = self.map_size // 2

        # 3. Create subscriber
        self.sub = self.create_subscription(
            # TODO 1: Choose the message type

            # TODO 2: Choose the topic name

            # TODO 3: Choose the callback function

            10
        )

        # 4. Create publisher
        self.pub = self.create_publisher(
            # TODO 4: Choose the message type

            # TODO 5: Choose the topic name

            10
        )

        self.get_logger().info('MiniMapper started!')

    def scan_callback(self, msg: LaserScan):

        # 5. Process LiDAR measurements
        for i, r in enumerate(msg.ranges):

            # TODO 6: Skip invalid measurements
            # Hint: math.isinf() and math.isnan()


            # TODO 7: Calculate the angle
            # angle = angle_min + index * angle_increment


            # 6. Convert polar coordinates to map coordinates

            # TODO 8: Calculate x
            # Hint: use self.center, r, math.cos(), angle,
            # and self.resolution


            # TODO 9: Calculate y
            # Hint: use self.center, r, math.sin(), angle,
            # and self.resolution


            # TODO 10: Convert x and y to integers


            # 7. Update the map
            # TODO 11: Check that x and y are within map boundaries


                # TODO 12: Mark the cell as occupied
                # Hint: self.map[y, x] = 100


        # 8. Create OccupancyGrid message
            grid = OccupancyGrid()  # no indentation just to remove error

        grid.header.frame_id = 'base_link'

        # TODO 13: Set map resolution


        # TODO 14: Set map width


        # TODO 15: Set map height


        # 9. Set map origin
        grid.info.origin.position.x = 0.0
        grid.info.origin.position.y = 0.0
        grid.info.origin.position.z = 0.0

        # TODO 16: Convert the map into a list
        # Hint: flatten() and tolist()


        # TODO 17: Publish the map


        self.get_logger().info('Published updated map.')


def main():

    rclpy.init()
    node = MiniMapper()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
