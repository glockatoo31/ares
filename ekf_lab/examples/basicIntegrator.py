from ekf_lab.dataset import Run

#Init run

run = Run("datasets/hover_perfect.npz")
print(run.name)
print(run.meta)

#pull imu data
imu = run.group("imu")

t = imu["t_stamp"]
#s
accel = imu["accel_flu"]
#m/s^2
gyro = imu["gyro_flu"]
#rad/s body frame

#initalize state
def craft(x, y, z, u, v, w, t):
    return [x, y, z, u, v, w, t]

ares = craft(0, 0, 0, 0, 0, 0, 0)

print(t)



