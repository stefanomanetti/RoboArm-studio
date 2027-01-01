#!/usr/bin/env python3
"""Ponte MoveIt -> mechArm 270 M5 reale (ROS2), con movimento fluido.

Modalita' (parametro "mode"):
  fluido  (default) aspetta che la traiettoria simulata finisca, poi invia
          UNA sola posa finale: il firmware fa un unico movimento morbido.
  stream  segue la traiettoria durante l'esecuzione, ma al massimo
          "rate" comandi al secondo e solo se un giunto cambia di almeno
          "deadband" gradi.

- /gripper        (std_msgs/Int32): 0 = apri, 1 = chiudi
- /gripper_value  (std_msgs/Int32): apertura 0-100

Avvio:
  python3 /root/slider_gripper.py --ros-args -p port:=/dev/ttyACM0
  python3 /root/slider_gripper.py --ros-args -p port:=/dev/ttyACM0 -p mode:=stream
"""
import math
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int32
from pymycobot import MechArm270

ARM_JOINTS = [
    "joint1_to_base",
    "joint2_to_joint1",
    "joint3_to_joint2",
    "joint4_to_joint3",
    "joint5_to_joint4",
    "joint6_to_joint5",
]
GRIPPER_TYPE = 4      # 1 = adattiva, 4 = flessibile
GRIPPER_SPEED = 70    # 0-100


class SliderGripper(Node):
    def __init__(self):
        super().__init__("control_slider_gripper")
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("mode", "fluido")     # fluido | stream
        self.declare_parameter("speed", 30)          # velocita' braccio 0-100
        self.declare_parameter("rate", 10.0)         # comandi/s in stream
        self.declare_parameter("deadband", 0.5)      # gradi minimi di variazione
        self.declare_parameter("settle", 0.3)        # s di quiete = fine moto

        port = self.get_parameter("port").value
        baud = self.get_parameter("baud").value
        self.mode = self.get_parameter("mode").value
        self.speed = int(self.get_parameter("speed").value)
        self.rate = float(self.get_parameter("rate").value)
        self.deadband = float(self.get_parameter("deadband").value)
        self.settle = float(self.get_parameter("settle").value)

        self.get_logger().info(
            f"Connessione a {port} @ {baud} | modo={self.mode} speed={self.speed}"
        )
        self.mc = MechArm270(port, baud)
        time.sleep(0.05)
        # fluido: comandi in coda (movimento completo); stream: vince l'ultimo
        self.mc.set_fresh_mode(1 if self.mode == "stream" else 0)
        time.sleep(0.05)

        self.latest = None        # ultima posa letta da /joint_states (gradi)
        self.last_sent = None     # ultima posa inviata al braccio
        self.last_change = 0.0    # istante dell'ultima variazione significativa

        self.create_subscription(JointState, "joint_states", self.on_joints, 10)
        self.create_subscription(Int32, "gripper", self.on_gripper, 10)
        self.create_subscription(Int32, "gripper_value", self.on_gripper_value, 10)

        period = 1.0 / self.rate if self.mode == "stream" else 0.05
        self.create_timer(period, self.tick)
        self.get_logger().info(
            "Pronto. /gripper: 0 apri, 1 chiudi  |  /gripper_value: 0-100"
        )

    @staticmethod
    def max_diff(a, b):
        if a is None or b is None:
            return float("inf")
        return max(abs(x - y) for x, y in zip(a, b))

    def on_joints(self, msg: JointState):
        pos = dict(zip(msg.name, msg.position))
        if not all(j in pos for j in ARM_JOINTS):
            return
        angles = [round(math.degrees(pos[j]), 2) for j in ARM_JOINTS]
        if self.max_diff(angles, self.latest) > 0.05:
            self.last_change = time.monotonic()
        self.latest = angles

    def tick(self):
        if self.latest is None:
            return
        if self.max_diff(self.latest, self.last_sent) < self.deadband:
            return
        if self.mode == "fluido":
            # invia solo quando la simulazione e' ferma da "settle" secondi
            if time.monotonic() - self.last_change < self.settle:
                return
        self.last_sent = list(self.latest)
        self.mc.send_angles(self.last_sent, self.speed)
        if self.mode == "fluido":
            self.get_logger().info(f"Posa inviata: {self.last_sent}")

    def on_gripper(self, msg: Int32):
        flag = 1 if msg.data else 0
        self.get_logger().info("Pinza: " + ("chiudi" if flag else "apri"))
        self.mc.set_gripper_state(flag, GRIPPER_SPEED, GRIPPER_TYPE)

    def on_gripper_value(self, msg: Int32):
        value = max(0, min(100, msg.data))
        self.get_logger().info(f"Pinza: valore {value}")
        self.mc.set_gripper_value(value, GRIPPER_SPEED, GRIPPER_TYPE)


def main(args=None):
    rclpy.init(args=args)
    node = SliderGripper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
