import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration

import queue
import sounddevice as sd
import json
import math
from vosk import Model, KaldiRecognizer

# --- CONVERSION HELPER ---
def to_rad(deg_list):
    return [math.radians(x) for x in deg_list]

# --- DEFINED POSES (RADIANS) ---
# NOTE: "Pick" and "Place" are now actions, so they are removed from this movement list
# to avoid confusion. We use "down" and "position" for the locations.
POSES = {
    "home":     to_rad([90, -90, 60, -60, -90, 0]),
    "approach": to_rad([32, -70, 34, -84, -84, 31]),
    "down":     to_rad([33, -71, 63, -88, -86, 31]),
    # User wrote 86 for Wrist 2 in "up", but -86 in "down". 
    # Changed to -86 to prevent dangerous 170-degree wrist flip.
    "up":       to_rad([33, -72, 35, -88, -86, 31]), 
    "travel":   to_rad([273, -90, 45, -90, -90, 15]),
    "position": to_rad([270, -76, 111, -119, -95, 6]),
}

class VoicePoseControl(Node):

    def __init__(self):
        super().__init__('voice_pose_control')

        # ROBOT JOINT PUBLISHER
        self.arm_pub = self.create_publisher(
            JointTrajectory,
            '/scaled_joint_trajectory_controller/joint_trajectory',
            10
        )

        # GRIPPER PUBLISHER
        self.gripper_pub = self.create_publisher(
            Int32MultiArray,
            '/gripper_control',
            10
        )

        # VOSK MODEL SETUP
        model_path = "/home/ubuntu/vosk-model-small-en-in-0.4"
        try:
            self.model = Model(model_path)
        except Exception as e:
            self.get_logger().error(f"Failed to load model from {model_path}. Error: {e}")
            return

        # Added "home", "down", "up", "position" to grammar
        grammar = '["home", "approach", "down", "pick", "up", "travel", "position", "place", "grasp", "release"]'
        self.rec = KaldiRecognizer(self.model, 16000, grammar)

        self.q = queue.Queue()

        self.get_logger().info("Voice Pose Control Node Started")
        self.get_logger().info("Commands: Home, Approach, Down, Pick (Grip), Up, Travel, Position, Place (Release)")

        # AUDIO STREAM
        self.stream = sd.RawInputStream(
            samplerate=16000,
            blocksize=8000,
            dtype='int16',
            channels=1,
            callback=self.audio_callback
        )
        self.stream.start()

        self.create_timer(0.1, self.process_audio)

    def audio_callback(self, indata, frames, time, status):
        if status:
            print(f"Audio Status: {status}")
        self.q.put(bytes(indata))

    def process_audio(self):
        if self.q.empty():
            return

        data = self.q.get()

        if self.rec.AcceptWaveform(data):
            result = json.loads(self.rec.Result())
            text = result.get("text", "")

            if text:
                self.get_logger().info(f"I heard: {text}")
                self.process_command(text)

    def process_command(self, text):
        cmd = text.lower().strip()

        if not cmd:
            return

        # --- MOVEMENT COMMANDS ---
        if cmd in POSES:
            self.get_logger().info(f"Moving robot to: {cmd}")
            
            # SLOW DOWN for safety
            move_duration = 6  # Default safe speed
            
            if cmd in ["travel", "home"]: 
                move_duration = 10 # Go extra slow for big moves
            elif cmd in ["up", "down", "position"]:
                move_duration = 5  # Slower moves for precision

            self.move_arm(POSES[cmd], duration=move_duration)

        # --- GRIPPER COMMANDS ---
        # "pick" OR "grasp" closes the gripper
        elif cmd == "pick" or cmd == "grasp":
            self.get_logger().info("Executing PICK (Gripper Closing)")
            # Pos=255 (Closed), Speed=150, Force=5 (Light force as requested)
            self.control_gripper(255, 150, 5)

        # "place" OR "release" opens the gripper
        elif cmd == "place" or cmd == "release":
            self.get_logger().info("Executing PLACE (Gripper Opening)")
            # Pos=0 (Open), Speed=150, Force=5
            self.control_gripper(0, 150, 5)

    def move_arm(self, joint_positions, duration=6):
        msg = JointTrajectory()
        msg.joint_names = [
            'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
            'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint'
        ]

        point = JointTrajectoryPoint()
        point.positions = joint_positions
        # Using int(duration) ensures the message is valid
        point.time_from_start = Duration(sec=int(duration))
        msg.points.append(point)

        self.arm_pub.publish(msg)

    def control_gripper(self, pos, speed, force):
        msg = Int32MultiArray()
        # Ensure data is standard Python integers
        msg.data = [int(pos), int(speed), int(force)]
        self.gripper_pub.publish(msg)


def main():
    rclpy.init()
    node = VoicePoseControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
