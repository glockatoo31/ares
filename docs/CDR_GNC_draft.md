### 3.x Guidance, Navigation, and Control (GNC)

#### 3.x.1 Functional Decomposition

Guidance, Navigation, and Control (GNC) is the loop by which the drone determines where it is, decides where it should be, and moves there. Navigation estimates the position, velocity, and attitude of the vehicle. Guidance converts a mission goal into a time history of position and heading setpoints. Control converts the difference between the setpoint and the estimate into motor commands. Figure C.x shows the data flow, and Table 3.x gives the input and output of each block.

| **Block** | **Input** | **Output** | **Runs on** |
|---|---|---|---|
| Visual-inertial odometry | Camera images (30 Hz), IMU (250 Hz) | Pose estimate | Companion computer |
| State estimator | Visual pose, lidar height, IMU | Position, velocity, attitude | Flight controller |
| Guidance | Mission goal, current state | Position and yaw setpoints | Companion computer |
| Control | Setpoints, estimated state | Motor commands | Flight controller |
| Safety | Setpoint stream and vehicle state | Rejected setpoint or landing | Companion computer and flight controller |

#### 3.x.2 Navigation Requirements

Navigation is the most difficult part of the loop to carry out on Mars. A typical drone fuses gyroscopes, accelerometers, a magnetometer, a barometer, and a Global Navigation Satellite System (GNSS) receiver such as GPS. Integrating the accelerometer and gyroscope alone gives an error that grows without bound, and GNSS normally corrects this drift with periodic position measurements. Mars has no GNSS constellation and no global magnetic field that can serve as a compass reference, and its thin atmosphere makes barometric altitude unreliable at the scale of a low-altitude drone. ARES must therefore navigate using only onboard measurements of its surroundings. Table 3.x lists the resulting requirements.

| **ID** | **Requirement** | **Target** | **Result in simulation** |
|---|---|---|---|
| N1 | No use of GNSS, magnetometer, or barometer | 0 % fused | 0 % in flight logs |
| N2 | Horizontal position error | Below 0.5 m over 60 s | 0.056 to 0.126 m RMS; 0.262 m maximum in the first run |
| G1 | Fly a commanded route and land autonomously | All runs complete | All test flights with real visual odometry landed cleanly |
| N3 | Image processing in real time | Below 33 ms per frame | 10.3 ms mean on a desktop computer; flight hardware untested |

#### 3.x.3 Navigation Design

Four approaches were considered. GNSS is unavailable on Mars. Inertial dead reckoning needs no external reference but drifts too quickly to be used alone. Scanning-lidar mapping can localize without GNSS but adds mass and power draw. Visual-inertial odometry (VIO) combines a camera, which observes motion relative to the ground, with an IMU, which measures motion between images. VIO was selected because it uses light, low-cost sensors. The Ingenuity Mars Helicopter also relied on a camera, an IMU, and a laser altimeter (Balaram et al., 2018).

The sensor suite consists of a RealSense D435i-class depth camera pitched 45 degrees downward, an IMU, and a downward single-point lidar with a modeled range of 0.1 to 40 m. These specifications are placeholders until the hardware is selected.

The IMU measurements are modeled as the true value plus a slowly varying bias and random noise:

ω<sub>m</sub> = ω + b<sub>g</sub> + n<sub>g</sub>

a<sub>m</sub> = Rᵀ(a − g) + b<sub>a</sub> + n<sub>a</sub>

where R rotates body coordinates into world coordinates. The state is propagated by integrating the corrected measurements:

Ṙ = R [ω<sub>m</sub> − b<sub>g</sub>]<sub>×</sub>, v̇ = R(a<sub>m</sub> − b<sub>a</sub>) + g, ṗ = v

The state therefore includes position p, velocity v, attitude R, and the sensor biases. An extended Kalman filter (EKF) predicts this state and its covariance from the IMU, then corrects both when a measurement z arrives:

x̂⁻<sub>k</sub> = f(x̂<sub>k−1</sub>, u<sub>k</sub>), P⁻<sub>k</sub> = F P<sub>k−1</sub> Fᵀ + Q

K = P⁻<sub>k</sub> Hᵀ (H P⁻<sub>k</sub> Hᵀ + R<sub>z</sub>)⁻¹

x̂<sub>k</sub> = x̂⁻<sub>k</sub> + K(z<sub>k</sub> − h(x̂⁻<sub>k</sub>)), P<sub>k</sub> = (I − KH) P⁻<sub>k</sub>

Here F and H are the Jacobians of the process model f and measurement model h, and Q and R<sub>z</sub> are the process and measurement noise covariances. The prototype uses the EKF2 estimator of the PX4 autopilot (Meier et al., 2015), configured to fuse horizontal position and yaw from VIO and height from the lidar. VIO is computed with OpenVINS (Geneva et al., 2020).

For level ground, the lidar range r relates to height h by h = r cos φ cos θ, where φ and θ are roll and pitch. The error of the stereo depth camera grows with the square of distance z:

σ<sub>z</sub> = z² σ<sub>d</sub> / (f B)

where σ<sub>d</sub> is the disparity error, f the focal length in pixels, and B the stereo baseline. With σ<sub>d</sub> = 0.08 px, f = 446.8 px, and B = 50 mm, the error is about 1.4 cm at 2 m and 20 cm at 7.4 m. This growth is why the long-range lidar is the height reference.

#### 3.x.4 Guidance

The intended mission is to take off, fly to the supply cache, retrieve a kit, fly to the crew member, deliver, and return. Each leg is generated as a smooth profile between two points over a duration T:

p(t) = p<sub>0</sub> + (p<sub>1</sub> − p<sub>0</sub>)(3τ² − 2τ³), τ = t / T

The speed is zero at both ends and peaks at 1.5 times the average speed. The prototype has flown takeoff, hover, square, figure-eight, vertical-step, and 50 m out-and-back profiles. Obstacle avoidance, payload pickup, and the connection to the crew-health triggers have not yet been implemented.

#### 3.x.5 Control

The vehicle is controlled by the cascaded loops of PX4: position, velocity, attitude, and body rate, followed by a mixer that distributes thrust among the four motors. The loops act on the rigid-body dynamics of a quadcopter:

m v̇ = m g + R [0, 0, T]ᵀ, J ω̇ = τ − ω × Jω

where m is the mass, T the total thrust, J the inertia matrix, and τ the body torque. This form neglects aerodynamic drag. Each feedback loop is a form of proportional-integral-derivative control:

u = K<sub>p</sub> e + K<sub>i</sub> ∫e dt + K<sub>d</sub> ė

The PX4 controllers were selected because they are open source and widely used, which let the team concentrate on navigation without GNSS. A custom estimator and controller are future work. As a safety measure, the software link to the autopilot rejects invalid setpoints and commands a landing when it is shut down.

#### 3.x.6 Computational Prototype

The GNC system was prototyped with PX4, the Gazebo simulator, and ROS 2. The simulation includes Mars-styled terrain, a model of the depth camera, and error models for the sensors. Figure C.x shows the simulator, the onboard camera view, and the software architecture.

#### 3.x.7 Results and Verification

Testing was done in two stages. First, an emulated VIO with prescribed noise, drift, and latency was used on five flight profiles. The horizontal RMS error of the estimator was 0.09 to 0.14 m, and the yaw RMS error was 0.2 to 0.6 degrees. In these flights, the figure-eight tracking error averaged 0.43 m with a maximum of 1.07 m. Tracking error is the distance from the setpoint and is separate from estimation error.

Second, the emulator was replaced with OpenVINS operating on rendered camera images. Table 3.x shows three figure-eight flights.

| **Run** | **Assumed vision delay** | **VIO RMS error** | **EKF2 RMS error** |
|---|---|---|---|
| 1 | 50 ms | 0.082 m | 0.126 m |
| 2 | 5 ms | 0.079 m | 0.082 m |
| 3 | 5 ms | 0.053 m | 0.056 m |

All three runs meet the 0.5 m target. With the delay set to 5 ms, the EKF2 error was within 3 mm of the VIO error, compared with 44 mm at 50 ms. This indicates that VIO drift is the main source of position error and that correct timing is important, although three flights are not enough to determine the best delay.

#### 3.x.8 Limitations and Next Steps

The results apply to simulation only. The simulator uses Earth gravity and does not model Mars aerodynamics. The rendered images have no motion blur, lighting changes, or calibration error, and the flights lasted only 35 to 76 s, so drift on hardware is expected to be larger. Next semester, the team will test VIO dropouts and featureless terrain, measure processing time on the selected flight computer, and conduct hardware flight tests.

#### References for this section

Balaram, B., Canham, T., Duncan, C., Golombek, M., Grip, H. F., Johnson, W., Maki, J., Quon, A., Stern, R., & Zhu, D. (2018). Mars helicopter technology demonstrator. *2018 AIAA Atmospheric Flight Mechanics Conference* (AIAA 2018-0023).

Geneva, P., Eckenhoff, K., Lee, W., Yang, Y., & Huang, G. (2020). OpenVINS: A research platform for visual-inertial estimation. *2020 IEEE International Conference on Robotics and Automation*, 4666–4672.

Meier, L., Honegger, D., & Pollefeys, M. (2015). PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms. *2015 IEEE International Conference on Robotics and Automation*, 6235–6240.
