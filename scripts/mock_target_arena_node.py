#!/usr/bin/env python3

import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float64, String


class MockTargetArena(Node):
    def __init__(self):
        super().__init__("mock_target_arena")
        self.state = {
            "depth": 0.0,
            "drum_visible": False,
            "drum_color": "unknown",
            "drum_offset_x": 0.0,
            "drum_offset_y": 0.0,
            "drum_range": 2.0,
            "pinger_detected": False,
            "pinger_bearing_deg": 0.0,
            "drop_confirmed": False,
        }

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.pub_depth = self.create_publisher(Float64, "/mock/depth", qos)
        self.pub_drum_visible = self.create_publisher(Bool, "/mock/drum_visible", qos)
        self.pub_drum_color = self.create_publisher(String, "/mock/drum_color", qos)
        self.pub_drum_offset_x = self.create_publisher(Float64, "/mock/drum_offset_x", qos)
        self.pub_drum_offset_y = self.create_publisher(Float64, "/mock/drum_offset_y", qos)
        self.pub_drum_range = self.create_publisher(Float64, "/mock/drum_range", qos)
        self.pub_pinger_detected = self.create_publisher(Bool, "/mock/pinger_detected", qos)
        self.pub_pinger_bearing = self.create_publisher(Float64, "/mock/pinger_bearing_deg", qos)
        self.pub_drop_confirmed = self.create_publisher(Bool, "/mock/drop_confirmed", qos)

        self.create_subscription(Twist, "/mission/cmd_vel", self.on_cmd_vel, 10)
        self.create_subscription(Bool, "/mission/drop_ball", self.on_drop_ball, 10)
        self.create_subscription(String, "/mission/status", self.on_status, 10)
        self.create_timer(0.05, self.publish_state)

        print("\nSAUVC Task 2 mock target arena")
        self.print_menu()

    def publish_state(self):
        self.pub_depth.publish(Float64(data=self.state["depth"]))
        self.pub_drum_visible.publish(Bool(data=self.state["drum_visible"]))
        self.pub_drum_color.publish(String(data=self.state["drum_color"]))
        self.pub_drum_offset_x.publish(Float64(data=self.state["drum_offset_x"]))
        self.pub_drum_offset_y.publish(Float64(data=self.state["drum_offset_y"]))
        self.pub_drum_range.publish(Float64(data=self.state["drum_range"]))
        self.pub_pinger_detected.publish(Bool(data=self.state["pinger_detected"]))
        self.pub_pinger_bearing.publish(Float64(data=self.state["pinger_bearing_deg"]))
        self.pub_drop_confirmed.publish(Bool(data=self.state["drop_confirmed"]))

    def on_cmd_vel(self, msg):
        total = abs(msg.linear.x) + abs(msg.linear.y) + abs(msg.linear.z) + abs(msg.angular.z)
        if total > 0.01:
            print(
                f"cmd_vel surge={msg.linear.x:+.2f} sway={msg.linear.y:+.2f} "
                f"heave={msg.linear.z:+.2f} yaw={msg.angular.z:+.2f}"
            )

    def on_drop_ball(self, msg):
        if msg.data:
            print("drop_ball command received")
            self.state["drop_confirmed"] = True

    def on_status(self, msg):
        if msg.data != "RUNNING":
            print(f"MISSION STATUS: {msg.data}")

    def set_state(self, **kwargs):
        self.state.update(kwargs)
        self.print_state()

    def print_state(self):
        print(
            "state "
            f"depth={self.state['depth']:.2f} "
            f"drum_visible={self.state['drum_visible']} "
            f"color={self.state['drum_color']} "
            f"offset=({self.state['drum_offset_x']:+.0f},{self.state['drum_offset_y']:+.0f}) "
            f"range={self.state['drum_range']:.2f} "
            f"pinger={self.state['pinger_detected']} "
            f"bearing={self.state['pinger_bearing_deg']:+.1f} "
            f"drop_confirmed={self.state['drop_confirmed']}"
        )

    def print_menu(self):
        print(
            "\nMenu:\n"
            "  1  depth 1.0m\n"
            "  2  blue drum visible, offset\n"
            "  3  blue drum centered\n"
            "  4  red pinger detected\n"
            "  5  pinger bearing zero + red drum visible\n"
            "  6  hide drums/pinger\n"
            "  r  reset\n"
            "  a  auto demo\n"
            "  q  quit\n"
        )

    def reset(self):
        self.state.update(
            depth=0.0,
            drum_visible=False,
            drum_color="unknown",
            drum_offset_x=0.0,
            drum_offset_y=0.0,
            drum_range=2.0,
            pinger_detected=False,
            pinger_bearing_deg=0.0,
            drop_confirmed=False,
        )
        self.print_state()

    def auto_demo(self):
        steps = [
            (0, dict(
                depth=0.0,
                drum_visible=False,
                drum_color="unknown",
                drum_offset_x=0.0,
                drum_offset_y=0.0,
                drum_range=2.0,
                pinger_detected=False,
                pinger_bearing_deg=0.0,
                drop_confirmed=False,
            )),
            (2, dict(depth=0.4)),
            (4, dict(depth=0.8)),
            (5, dict(depth=1.0)),
            (8, dict(pinger_detected=True, pinger_bearing_deg=18.0)),
            (11, dict(pinger_bearing_deg=5.0)),
            (13, dict(drum_visible=True, drum_color="red", drum_offset_x=60.0, drum_offset_y=-30.0, drum_range=1.0)),
            (15, dict(drum_offset_x=20.0, drum_offset_y=-10.0, drum_range=0.70)),
            (17, dict(drum_offset_x=0.0, drum_offset_y=0.0, drum_range=0.55)),
        ]
        start = time.time()
        for delay, update in steps:
            while time.time() - start < delay:
                time.sleep(0.1)
            print(f"AUTO t={delay}s")
            self.set_state(**update)


def input_thread(node):
    while rclpy.ok():
        cmd = input("> ").strip()
        if cmd == "1":
            node.set_state(depth=1.0)
        elif cmd == "2":
            node.set_state(
                drum_visible=True,
                drum_color="blue",
                drum_offset_x=90.0,
                drum_offset_y=-40.0,
                drum_range=1.1,
            )
        elif cmd == "3":
            node.set_state(
                drum_visible=True,
                drum_color="blue",
                drum_offset_x=0.0,
                drum_offset_y=0.0,
                drum_range=0.55,
            )
        elif cmd == "4":
            node.set_state(pinger_detected=True, pinger_bearing_deg=20.0)
        elif cmd == "5":
            node.set_state(
                pinger_detected=True,
                pinger_bearing_deg=0.0,
                drum_visible=True,
                drum_color="red",
                drum_offset_x=0.0,
                drum_offset_y=0.0,
                drum_range=0.55,
            )
        elif cmd == "6":
            node.set_state(drum_visible=False, pinger_detected=False)
        elif cmd == "r":
            node.reset()
        elif cmd == "a":
            threading.Thread(target=node.auto_demo, daemon=True).start()
        elif cmd == "q":
            rclpy.shutdown()
            break
        else:
            node.print_menu()


def main():
    rclpy.init()
    node = MockTargetArena()
    threading.Thread(target=input_thread, args=(node,), daemon=True).start()
    rclpy.spin(node)


if __name__ == "__main__":
    main()
