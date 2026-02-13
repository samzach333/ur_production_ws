import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import queue
import sounddevice as sd
import json
from vosk import Model, KaldiRecognizer


class VoiceVoskNode(Node):

    def __init__(self):
        super().__init__('voice_vosk_node')

        self.publisher_ = self.create_publisher(String, '/robot_command', 10)

        model_path = "/home/user/voice_assistant_project/vosk-model-small-en-in-0.4"

        self.model = Model(model_path)

        self.q = queue.Queue()
        self.rec = KaldiRecognizer(self.model, 16000, '["pick", "home", "stop"]')


        self.get_logger().info("Voice recognition ready")

        with sd.RawInputStream(
            samplerate=16000,
            blocksize=8000,
            dtype='int16',
            channels=1,
            callback=self.audio_callback
        ):
            while True:
                data = self.q.get()
                if self.rec.AcceptWaveform(data):
                    result = json.loads(self.rec.Result())
                    text = result.get("text", "")
                    self.process_text(text)

    def audio_callback(self, indata, frames, time, status):
        self.q.put(bytes(indata))

    def process_text(self, text):
        text = text.lower()

        if "pick" in text:
            self.publish("pick")
        elif "home" in text:
            self.publish("home")
        elif "stop" in text:
            self.publish("stop")

    def publish(self, cmd):
        msg = String()
        msg.data = cmd
        self.publisher_.publish(msg)
        self.get_logger().info(f"Published: {cmd}")


def main():
    rclpy.init()
    node = VoiceVoskNode()
    rclpy.spin(node)
    rclpy.shutdown()
