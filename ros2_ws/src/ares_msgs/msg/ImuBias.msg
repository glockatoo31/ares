# GROUND TRUTH of the bias that ares_virtual_sensors' imu_relay added to the IMU. Evaluation tools only.
std_msgs/Header header                 # stamp = same as the IMU sample it belongs to
geometry_msgs/Vector3 gyro_bias        # [rad/s]   added to the gyro,          FLU body axes
geometry_msgs/Vector3 accel_bias       # [m/s^2]   added to the accelerometer, FLU body axes
