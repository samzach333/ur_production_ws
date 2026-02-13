import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import subprocess
import os


class RobotExecutor(Node):

    def __init__(self):
        super().__init__('robot_executor')

        self.create_subscription(
            String,
            '/robot_command',
            self.command_callback,
            10
        )

        self.commands = {
            "pick": os.path.expanduser("~/ur_production_ws/src/pickplace2.py"),
            "home": os.path.expanduser("~/ur_production_ws/src/updated_code.py"),
        }

        self.last_command = None
        self.get_logger().info("Robot executor ready")

    def run_script(self, script_path):
        try:
            subprocess.Popen(["python3", script_path])
        except Exception as e:
            self.get_logger().error(f"Failed to start script: {e}")

    def command_callback(self, msg):
        command = msg.data.strip().lower()

        if command == self.last_command:
            return

        self.last_command = command
        self.get_logger().info(f"Received command: {command}")

        if command in self.commands:
            self.run_script(self.commands[command])

        elif command == "stop":
            self.get_logger().warn("STOP command received")

        else:
            self.get_logger().warn(f"Unknown command: {command}")


def main():
    rclpy.init()
    node = RobotExecutor()
    rclpy.spin(node)
    rclpy.shutdown()
