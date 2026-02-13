import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration
import math
import time

# --- SPEED SETTINGS ---
# Reduced to 0.18 to match the "perfect" speed you saw at the end.
SPEED_LIMIT_RAD_PER_SEC = 0.18

# --- WAIT TIMES ---
GRIP_CLOSE_WAIT = 3.0  # Wait time after Picking
GRIP_OPEN_WAIT  = 3.0  # Wait time after Placing
HOME_PAUSE      = 3.0  # Stand still at the end

def to_rad(deg_list):
    return [math.radians(x) for x in deg_list]

# --- POSITIONS ---
P_HOME        = to_rad([90, -90, 60, -60, -90, 0])

# Sequence 1: Pick A
P_APPROACH_1  = to_rad([32, -70, 34, -84, -84, 31])
P_PICK_1      = to_rad([33, -71, 63, -88, -86, 31])

# Sequence 2: Place A
P_LIFT_1      = to_rad([33, -72, 35, -88, -86, 31])
P_TRAVEL_1    = to_rad([273, -90, 45, -90, -90, 15])
P_PLACE_1     = to_rad([270, -76, 111, -119, -95, 6])

# Transition
P_SAFETY_UP   = to_rad([273, -90, 45, -90, -90, 15]) 
P_INTERMEDIATE= to_rad([0, -90, 0, -90, 0, 0]) 
P_APPROACH_2  = to_rad([270, -90, 90, -90, -90, 6])

# Sequence 3: Pick B
P_PICK_2      = to_rad([270, -76, 111, -119, -95, 6])

# Sequence 4: Place B
P_LIFT_2      = to_rad([270, -90, 90, -90, -90, 6])
P_TRAVEL_2    = to_rad([37, -79, 40, -74, -86, 31])
P_PLACE_2     = to_rad([33, -71, 63, -88, -86, 31])

# End
P_LIFT_3      = to_rad([37, -79, 40, -74, -86, 31])
P_FINAL       = to_rad([0, -90, 0, -90, 0, 0])


class FinalMission(Node):
    def __init__(self):
        super().__init__('final_mission_node')
        
        self.arm_pub = self.create_publisher(JointTrajectory, '/scaled_joint_trajectory_controller/joint_trajectory', 10)
        self.gripper_pub = self.create_publisher(Int32MultiArray, '/gripper_control', 10)

        self.get_logger().info('>>> FINAL MODE: ACTIVE <<<')
        self.get_logger().info(f'Speed Limit: {SPEED_LIMIT_RAD_PER_SEC} rad/s (Consistent Slow Speed)')
        time.sleep(2.0)
        self.run_mission()

    def run_mission(self):
        self.get_logger().info('--- STARTING SEQUENCE ---')

        # 1. Start -> Pick 1
        self.get_logger().info('1. Moving to Pick 1...')
        self.move_batch([P_HOME, P_APPROACH_1, P_PICK_1])
        
        # --- PICK 1 ---
        self.control_gripper(255, 150, 10) # Close
        self.get_logger().info(f'Gripper Closed. Waiting {GRIP_CLOSE_WAIT}s...')
        time.sleep(GRIP_CLOSE_WAIT) 

        # 2. Lift -> Travel -> Place 1
        self.get_logger().info('2. Moving to Place 1...')
        self.move_batch([P_LIFT_1, P_TRAVEL_1, P_PLACE_1])
        
        # --- PLACE 1 ---
        self.control_gripper(0, 150, 10) # Open
        self.get_logger().info(f'Gripper Opened. Waiting {GRIP_OPEN_WAIT}s...')
        time.sleep(GRIP_OPEN_WAIT) 

        # 3. Safety Up -> Intermediate -> Approach 2 -> Pick 2
        self.get_logger().info('3. Moving to Pick 2...')
        self.move_batch([P_SAFETY_UP, P_INTERMEDIATE, P_APPROACH_2, P_PICK_2])

        # --- PICK 2 ---
        self.control_gripper(255, 150, 10) # Close
        self.get_logger().info(f'Gripper Closed. Waiting {GRIP_CLOSE_WAIT}s...')
        time.sleep(GRIP_CLOSE_WAIT)

        # 4. Lift -> Travel -> Place 2
        self.get_logger().info('4. Moving to Place 2...')
        self.move_batch([P_LIFT_2, P_TRAVEL_2, P_PLACE_2])

        # --- PLACE 2 ---
        self.control_gripper(0, 150, 10) # Open
        self.get_logger().info(f'Gripper Opened. Waiting {GRIP_OPEN_WAIT}s...')
        time.sleep(GRIP_OPEN_WAIT)

        # 5. Return Home
        self.get_logger().info('5. Finishing (Return to 0,-90,0,-90,0,0)...')
        self.move_batch([P_LIFT_3, P_FINAL])

        # --- FINAL PAUSE ---
        self.get_logger().info(f'Mission Done. Standing still for {HOME_PAUSE}s...')
        time.sleep(HOME_PAUSE)
        self.get_logger().info('>>> ROBOT STOPPED <<<')

    def move_batch(self, points):
        msg = JointTrajectory()
        msg.joint_names = ['shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
                           'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint']

        cumulative_time = 0.0

        for i in range(len(points)):
            point = JointTrajectoryPoint()
            point.positions = points[i]
            
            duration_segment = 0.0
            
            if i == 0:
                # First point of batch: 4.0s to align safely
                duration_segment = 4.0
            else:
                # Calculate max distance
                max_diff = 0.0
                prev = points[i-1]
                curr = points[i]
                for j in range(6):
                    diff = abs(curr[j] - prev[j])
                    if diff > max_diff:
                        max_diff = diff
                
                # Time = Distance / Speed Limit
                duration_segment = max_diff / SPEED_LIMIT_RAD_PER_SEC
                
                # Minimum time per move (keeps it smooth, prevents snapping)
                if duration_segment < 3.0:
                    duration_segment = 3.0

            cumulative_time += duration_segment
            
            point.time_from_start = Duration(sec=int(cumulative_time), nanosec=int((cumulative_time % 1)*1e9))
            point.velocities = [] 
            point.accelerations = []
            msg.points.append(point)

        self.get_logger().info(f'Executing Batch... Total Time: {cumulative_time:.1f}s')
        self.arm_pub.publish(msg)
        time.sleep(cumulative_time + 0.2)

    def control_gripper(self, pos, speed, force):
        msg = Int32MultiArray()
        msg.data = [pos, speed, force]
        self.gripper_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = FinalMission()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
