# ARES setpoint, ENU world frame ("odom": x = East, y = North, z = Up), SI units.
# Sent to ares_bridge on /cmd/setpoint_safe (later: raw -> reference governor -> safe).
# Only the parts flagged in `active` are controlled; the bridge ignores the rest.
std_msgs/Header header

uint8 POSITION = 1   # position (m) is active
uint8 VELOCITY = 2   # velocity (m/s) is active (alone = velocity control, with POSITION = feed-forward)
uint8 YAW      = 4   # yaw (rad) is active
uint8 active         # bitmask of the flags above

geometry_msgs/Point position    # [m]   East, North, Up in the odom frame
geometry_msgs/Vector3 velocity  # [m/s] East, North, Up
float32 yaw                     # [rad] 0 = East, counter-clockwise positive (ROS convention)
