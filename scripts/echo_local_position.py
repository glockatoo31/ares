#!/usr/bin/env python3
"""Print PX4's local position (NED) twice a second, plus altitude = -z.

Usage (after sourcing ROS 2 and ~/ares/ros2_ws/install/setup.bash):
    python3 ~/ares/scripts/echo_local_position.py [log_file]

PX4 frame (NED): x = North [m], y = East [m], z = DOWN [m]. Altitude above the
start point is therefore -z: while climbing, z becomes more negative.
"""
import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from px4_msgs.msg import VehicleLocalPosition


class Echo(Node):
    def __init__(self, log_path=None):
        super().__init__("echo_local_position")
        # PX4 publishes with BEST_EFFORT reliability; a RELIABLE subscriber would get nothing.
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=1)
        self.sub = self.create_subscription(
            VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self.cb, qos)
        self.last_print = 0.0
        self.log = open(log_path, "w") if log_path else None
        if self.log:
            self.log.write("t_s,x_north,y_east,z_down,vz_down,z_valid\n")

    def cb(self, m):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.log:
            self.log.write(f"{now:.2f},{m.x:.3f},{m.y:.3f},{m.z:.3f},{m.vz:.3f},{int(m.z_valid)}\n")
            self.log.flush()
        if now - self.last_print >= 0.5:
            self.last_print = now
            print(f"N(x)={m.x:+7.2f}  E(y)={m.y:+7.2f}  Down(z)={m.z:+7.2f}  "
                  f"-> altitude(-z)={-m.z:5.2f} m   vz(down)={m.vz:+6.2f} m/s", flush=True)


def main():
    rclpy.init()
    node = Echo(sys.argv[1] if len(sys.argv) > 1 else None)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
