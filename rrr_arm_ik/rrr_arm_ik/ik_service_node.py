import rclpy
from rclpy.node import Node
import numpy as np
from std_msgs.msg import Float64MultiArray
from rrr_arm_msgs.srv import ComputeIK

# 3R Arm Link Lengths
L1, L2, L3 = 0.5, 0.4, 0.3

class IKServiceNode(Node):
    def __init__(self):
        super().__init__('ik_service_node')
        # 1. Create the Service Server to listen to the terminal
        self.srv = self.create_service(ComputeIK, '/compute_ik', self.compute_ik_callback)
        # 2. Create the Publisher to talk to Gazebo Harmonic
        self.publisher = self.create_publisher(Float64MultiArray, '/joint_position_controller/commands', 10)
        self.get_logger().info('IK Service Ready! Waiting for target XYZ...')

    def compute_ik_callback(self, request, response):
        self.get_logger().info(f'Target Received: X={request.target_x}, Y={request.target_y}, Z={request.target_z}')

        try:
            # --- Analytical IK Math ---
            px, py, pz = request.target_x, request.target_y, request.target_z

            # Base Yaw
            theta1 = np.arctan2(py, px)

            # Radius and Height
            r = np.sqrt(px**2 + py**2)
            s = pz

            # Law of Cosines
            D = (r**2 + s**2 - L1**2 - L2**2) / (2 * L1 * L2)

            if abs(D) > 1.0:
                self.get_logger().error('Target is OUT OF REACH!')
                response.success = False
                return response

            # Elbow Up Pitch Angles
            theta3 = np.arctan2(np.sqrt(1 - D**2), D)
            theta2 = np.arctan2(s, r) - np.arctan2(L2 * np.sin(theta3), L1 + L2 * np.cos(theta3))

            angles = [float(theta1), float(theta2), float(theta3)]

            # --- Publish to Gazebo ---
            msg = Float64MultiArray()
            msg.data = angles
            self.publisher.publish(msg)

            # --- Respond to Terminal ---
            response.joint_angles = angles
            response.success = True
            self.get_logger().info(f'Arm Moving to Angles: {angles}')

        except Exception as e:
            self.get_logger().error(f'IK Math Error: {e}')
            response.success = False

        return response

def main(args=None):
    rclpy.init(args=args)
    node = IKServiceNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()