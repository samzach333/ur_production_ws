import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math
import time

# --- HELPER: DEGREES TO RADIANS ---
def to_rad(deg_list):
    return [math.radians(x) for x in deg_list]

# --- UPDATED POSES (RADIANS) ---
# Note: "Up" uses -86 for wrist_2 to match "Down" orientation safely
POSE_HOME     = to_rad([90,  -90, 60,  -60,  -90, 0])
POSE_APPROACH = to_rad([32,  -70, 34,  -84,  -84, 31])
POSE_DOWN     = to_rad([33,  -71, 63,  -88,  -86, 31])
POSE_UP       = to_rad([33,  -72, 35,  -88,  -86, 31]) 
POSE_TRAVEL   = to_rad([273, -90, 45,  -90,  -90, 15])
POSE_POSITION = to_rad([270, -76, 111, -119, -95, 6])

class PickPlaceReal(Node):
    def __init__(self):
        super().__init__('pick_place_real')
        
        # ROBOT MOVEMENT PUBLISHER
        topic_name = '/scaled_joint_trajectory_controller/joint_trajectory'
        self.arm_pub = self.create_publisher(JointTrajectory, topic_name, 10)

        # GRIPPER PUBLISHER
        self.gripper_pub = self.create_publisher(Int32MultiArray, '/gripper_control', 10)

        self.get_logger().info('>>> REAL HARDWARE MODE READY <<<')
        
        # Give publisher time to connect
        time.sleep(2.0)
        
        print("Starting Mission in 3 seconds...")
        time.sleep(3.0)

        self.run_mission()

    def run_mission(self):
        self.get_logger().info('--- STARTING SEQUENCE ---')

        # 1. HOME
        self.get_logger().info('1. Moving to Home...')
        self.move_arm(POSE_HOME, duration=8.0)

        # 2. APPROACH
        self.get_logger().info('2. Approaching...')
        self.move_arm(POSE_APPROACH, duration=6.0)

        # 3. DOWN (Ready to Pick)
        self.get_logger().info('3. Going Down...')
        self.move_arm(POSE_DOWN, duration=5.0)

        # 4. PICK (Gripper Action)
        self.get_logger().info('4. GRIPPING (Pick)...')
        self.control_gripper(255, 150, 5) # Close
        time.sleep(2.0) # Wait for grip to finish

        # 5. UP
        self.get_logger().info('5. Moving Up...')
        self.move_arm(POSE_UP, duration=5.0)

        # 6. TRAVEL
        self.get_logger().info('6. Traveling to Destination...')
        self.move_arm(POSE_TRAVEL, duration=10.0) # Slow for safety

        # 7. POSITION (Pre-Place)
        self.get_logger().info('7. Positioning for Place...')
        self.move_arm(POSE_POSITION, duration=6.0)

        # 8. PLACE (Gripper Action)
        self.get_logger().info('8. RELEASING (Place)...')
        self.control_gripper(0, 150, 5) # Open
        time.sleep(2.0)

        # Optional: Return Home or Retract
        self.get_logger().info('9. Retracting/Home...')
        self.move_arm(POSE_HOME, duration=8.0)

        self.get_logger().info('>>> MISSION COMPLETE <<<')

    def move_arm(self, joint_positions, duration=5.0):
        msg = JointTrajectory()
        msg.joint_names = [
            'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
        ]
        point = JointTrajectoryPoint()
        point.positions = joint_positions
        point.time_from_start = Duration(sec=int(duration), nanosec=0)
        msg.points.append(point)
        
        self.arm_pub.publish(msg)
        # Sleep ensures the code waits for the robot to finish moving
        time.sleep(duration + 0.5)

    def control_gripper(self, pos, speed, force):
        msg = Int32MultiArray()
        msg.data = [int(pos), int(speed), int(force)]
        self.gripper_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = PickPlaceReal()
    # Note: We destroy the node after the mission function finishes
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
