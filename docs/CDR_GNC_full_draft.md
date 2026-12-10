### 3.x Guidance, Navigation, and Control (GNC)

*Ideas version: longer than the page budget allows. Items marked [PROPOSED] are my suggestions for the team to confirm, and [VERIFY] means check before submitting. Cut to fit.*

#### 3.x.1 Overview and Functional Decomposition

Guidance, Navigation, and Control (GNC) is the loop that lets ARES fly to a crew member without a person steering it. Navigation answers "where am I and how am I moving?" Guidance answers "where should I be next?" Control answers "what do the motors need to do to get there?" The three run continuously and feed each other: the estimate from navigation closes the control loop, and guidance moves the target the control loop chases.

GNC is a prerequisite for the rest of ARES. The crew-health software (Section 3.x) forecasts about 12 minutes of warning before a heat limit, and the drone must reach the crew member and deliver within that window. Every payload delivery therefore depends on GNC completing a round trip safely and without operator input.

**Figure C.x (GNC architecture).** Left to right: camera and IMU feed visual-inertial odometry (VIO); VIO, lidar, and IMU feed the state estimator; the mission goal feeds guidance; guidance setpoints and the estimated state feed the position, velocity, attitude, and rate controllers; the mixer drives four motors. A safety monitor sits across the setpoint link. Mark which blocks run on the companion computer and which on the flight controller.

| **Block** | **Input** | **Output** | **Runs on** |
|---|---|---|---|
| Visual-inertial odometry | Camera images (30 Hz), IMU (250 Hz) | Pose estimate | Companion computer |
| State estimator | VIO pose, lidar height, IMU | Position, velocity, attitude, sensor biases | Flight controller |
| Guidance | Mission goal, current state | Position and yaw setpoints | Companion computer |
| Control | Setpoints, estimated state | Motor commands | Flight controller |
| Safety | Setpoint stream, vehicle state | Rejected setpoint, or landing | Companion computer and flight controller |

#### 3.x.2 Requirements

The requirements follow from the Mars environment and from the delivery mission. [PROPOSED] The targets are mine; the team should confirm them.

| **ID** | **Requirement** | **Target** | **Rationale** | **Status** |
|---|---|---|---|---|
| N1 | Navigate without GNSS, magnetometer, or barometer | 0 % use | None is available or reliable on Mars | Met in simulation |
| N2 | Horizontal position error | Below 0.5 m over 60 s | Lands the kit within arm's reach of the crew member | Met: 0.056 to 0.126 m RMS |
| N3 | Heading error | Below 2 degrees | Keeps the camera pointed at the ground track | Met: 0.2 to 0.6 degrees RMS (emulated VIO) |
| N4 | Image processing in real time | Below 33 ms per frame | Camera runs at 30 Hz | Desktop 10.3 ms mean; flight computer untested |
| G1 | Fly a commanded route and land without operator input | All runs complete | Mission goal | Met in simulation |
| G2 | Complete a delivery round trip inside the forecast warning | Under 12 minutes | Crew-health software lead time | Not yet tested |
| S1 | Fail safe if navigation is lost | Land or hold | Crew and vehicle safety | Designed, not tested |

#### 3.x.3 The Navigation Problem on Mars

A typical drone navigates by fusing gyroscopes, accelerometers, a magnetometer, a barometer, and Global Navigation Satellite System (GNSS) receiver. The accelerometer and gyroscope measure motion, but integrating them accumulates error without bound, so a velocity error of 0.1 m/s becomes a 10 m position error after 100 s. GNSS normally removes this drift by supplying an absolute position.

On Mars each of these helpers is missing:

- **No GNSS.** No satellite constellation orbits Mars.
- **No magnetometer.** Mars has no global magnetic field, only weak patches in the crust, so a compass cannot give heading.
- **No reliable barometer.** The atmosphere is about 0.6 percent of Earth's surface pressure, and the pressure varies with weather and season, so it is a poor height reference.

ARES therefore navigates only from what it can sense on board: a camera, an inertial measurement unit (IMU), and a downward rangefinder. This is the same class of sensors used by the Ingenuity Mars Helicopter, which flew with a camera, an IMU, and a laser altimeter (Balaram et al., 2018). [VERIFY]

#### 3.x.4 Navigation Concept Selection

Four navigation approaches were compared against five criteria: works without external infrastructure, accuracy over a minute of flight, mass and power, maturity of software, and cost. Scores run from 1 (poor) to 5 (excellent). [PROPOSED] The scores are the author's judgement, not measurements.

| **Criterion (weight)** | **GNSS + IMU** | **IMU dead reckoning** | **Scanning lidar SLAM** | **Visual-inertial odometry** |
|---|---|---|---|---|
| Works on Mars (30 %) | 1 | 4 | 5 | 5 |
| Accuracy over 60 s (25 %) | 5 | 1 | 5 | 4 |
| Mass and power (20 %) | 5 | 5 | 2 | 4 |
| Software maturity (15 %) | 5 | 5 | 3 | 4 |
| Cost (10 %) | 5 | 5 | 1 | 4 |
| **Weighted score** | **3.8** | **3.7** | **3.7** | **4.3** |

GNSS scores well overall but fails the first criterion outright, because there is no GNSS on Mars, so it is excluded regardless of total. Among the rest, VIO has the highest score. The totals are weighted sums (for VIO: 0.30×5 + 0.25×4 + 0.20×4 + 0.15×4 + 0.10×4 = 4.3), and a small change in the weights could swap dead reckoning and lidar SLAM, so the ranking between those two should not be over-read.

Visual-inertial odometry (VIO) was chosen. A camera observes the ground moving past, which provides a velocity cue that the IMU alone lacks, while the IMU fills in the motion between images and supplies the gravity direction. Its main weakness is dependence on visible texture, so a featureless surface or poor lighting will make it drift. That weakness is covered by the downward lidar for height and by the safety monitor for loss of tracking.

#### 3.x.5 Sensor Suite

| **Sensor** | **Measures** | **Rate** | **Frame** | **Notes** |
|---|---|---|---|---|
| RealSense D435i-class camera | Color and depth images | 30 Hz | Pitched 45° down, 0.34 m ahead of the center | Used for VIO |
| IMU | Angular rate, specific force | 250 Hz | Body | White noise 0.00087 rad/s, 0.0065 m/s² per sample |
| Single-point lidar | Range to the ground | 50 Hz | Pointing down | 0.1 to 40 m, 2 cm noise (placeholder specs) |

The IMU and lidar numbers are placeholders until the hardware is chosen. The camera is pitched 45 degrees downward so that it sees both the ground below and the direction of travel, which helps VIO track features during forward flight.

**Sensor errors modeled.** The IMU adds a turn-on bias and a random walk. The VIO emulator adds white noise (5 mm), a random-walk drift (0.02 m/√s horizontally, giving about 0.2 m after 100 s), a latency, and short dropouts. Depth-camera error grows with distance squared:

σ<sub>z</sub> = z² σ<sub>d</sub> / (f B)

where z is the distance, σ<sub>d</sub> the disparity error, f the focal length in pixels, and B the stereo baseline. With σ<sub>d</sub> = 0.08 px, f = 446.8 px, and B = 50 mm, the error is 1.4 cm at 2 m and 20 cm at 7.4 m. This growth is why the lidar, not the depth camera, sets the height.

#### 3.x.6 State Estimation

**Models.** The IMU measures angular rate ω<sub>m</sub> and specific force a<sub>m</sub>, each equal to the true value plus a bias and noise:

ω<sub>m</sub> = ω + b<sub>g</sub> + n<sub>g</sub>

a<sub>m</sub> = Rᵀ(a − g) + b<sub>a</sub> + n<sub>a</sub>

R rotates body into world coordinates and g is gravity. Integrating the bias-corrected measurements gives the kinematics:

Ṙ = R [ω<sub>m</sub> − b<sub>g</sub>]<sub>×</sub>,  v̇ = R(a<sub>m</sub> − b<sub>a</sub>) + g,  ṗ = v

The state vector is therefore x = [p, v, q, b<sub>g</sub>, b<sub>a</sub>], that is, position, velocity, attitude (as a quaternion), and the two sensor biases. The attitude ordinarily uses a quaternion to avoid the singularity of Euler angles.

**Filter.** An extended Kalman filter (EKF) predicts the state and its covariance P using the IMU, then corrects them with each measurement z:

x̂⁻ = f(x̂, u),  P⁻ = F P Fᵀ + Q

K = P⁻Hᵀ (H P⁻ Hᵀ + R<sub>z</sub>)⁻¹

x̂ = x̂⁻ + K (z − h(x̂⁻)),  P = (I − K H) P⁻

F and H are the Jacobians of the motion model f and measurement model h, Q is the process noise, and R<sub>z</sub> is the measurement noise. When R<sub>z</sub> is large, K is small, so the filter trusts a noisy sensor less.

**Measurement models used.**

- VIO supplies horizontal position and yaw.
- The lidar supplies height. For level ground the range r relates to height by h = r cos φ cos θ, with roll φ and pitch θ.
- The measurement must be applied at the time the sensor observed it, not the time it arrived. The estimator holds a buffer of recent states and applies each measurement to the state at the delayed time. The delay is a configured parameter.

**Implementation.** The prototype uses the EKF2 estimator in the PX4 autopilot (Meier et al., 2015), configured for ARES: barometer, GNSS, and magnetometer fusion switched off, height from the lidar, and external vision (VIO) fused for horizontal position and yaw. The VIO itself comes from OpenVINS (Geneva et al., 2020), running on half-resolution images with 150 tracked points. A fuller discussion of a custom estimator is future work.

**Alternatives considered.** An error-state EKF (the estimate is the nominal state plus a small error, which keeps quaternion handling clean), a complementary filter (simpler, but cannot weight sensors by uncertainty), and a factor-graph smoother (more accurate, but heavier). The EKF was kept as the best balance of maturity and computing cost.

#### 3.x.7 Guidance

**Mission sequence.** The delivery is a sequence of modes: arm, take off to a set height, transit to the cache, descend and retrieve, climb and transit to the crew member, deliver, return, land. **Figure C.x** shows this as a state machine, with a failure transition from every state to Land.

**Trajectory generation.** Each leg between points p<sub>0</sub> and p<sub>1</sub> over duration T uses a smoothstep profile:

p(t) = p<sub>0</sub> + (p<sub>1</sub> − p<sub>0</sub>)(3τ² − 2τ³),  τ = t / T

Velocity and acceleration start and end smoothly, which avoids sudden tilting. The peak speed is 1.5 times the average speed, so a leg flown at an average 1 m/s reaches 1.5 m/s. At 1 m/s a 50 m route takes about 50 s plus climb and landing; a measured 50 m out-and-back flight took 76 s in total.

**Delivery timing.** The 12-minute warning is 720 s. If the cache is within a few hundred metres at 1 to 3 m/s, transit takes a fraction of the window, leaving margin for pickup and hover. [PROPOSED] The cache distance and cruise speed need to be fixed before this is claimed; the current simulation tested distances up to 50 m.

**Built.** Takeoff, hover, square, figure-eight with continuous yaw, vertical steps, and a 50 m out-and-back profile.

**Not built.** Obstacle avoidance, payload pickup and release logic, and automatic dispatch from the crew-health triggers.

#### 3.x.8 Control

Control is carried out by the cascaded loops in PX4, from slow outer loops to fast inner loops: position error gives a velocity setpoint, velocity error gives a thrust vector, thrust direction gives an attitude setpoint, attitude error gives a body-rate setpoint, and a rate loop gives torques. A mixer converts total thrust and the three torques into the four motor commands. **Figure C.x** shows the cascade with the estimated state fed back into every loop.

The loops act on the rigid-body dynamics:

m v̇ = m g + R [0, 0, −T]ᵀ,  J ω̇ = τ − ω × (J ω)

where m is the mass, T the total thrust, J the inertia matrix, and τ the body torque. This neglects aerodynamic drag, which is small at the speeds flown. Each loop applies a proportional-integral-derivative law:

u = K<sub>p</sub> e + K<sub>i</sub> ∫ e dt + K<sub>d</sub> ė

**Mars effect on control.** Thrust scales with air density. Mars has about 1 percent of Earth's density, so the rotors must be much larger or faster, and the authority of the controller changes. The prototype flies in Earth air, and Mars control gains must be re-tuned after the Mars propulsion design is fixed. Gravity is also 38 percent of Earth's (3.71 m/s²), which lowers the thrust needed to hover but does not lower the rotor demand caused by density.

**Why PX4's controllers.** They are open source, widely tested, and run on common flight hardware, which lets the team concentrate on GNSS-free navigation. A custom estimator and controller are planned as future work.

**Safety.** The software interface to the autopilot rejects a setpoint that contains a missing value, requires a continuous setpoint stream before arming, and commands a landing when the stream stops or the software is shut down. Proposed addition [PROPOSED]: land or hold if the VIO is silent beyond a set time or its uncertainty exceeds a set limit.

#### 3.x.9 Computational Prototype

The GNC stack was prototyped in simulation. It uses PX4 as the autopilot, the Gazebo simulator, and ROS 2 for communication. The simulated world has Mars-styled terrain. The camera is modeled on a RealSense D435i, and the sensor error models are configurable in one file. A program records every flight, and evaluation scripts compare the estimate to ground truth. Ground truth is used only to generate sensor data and to score results, never as an input to the autopilot, and a script checks this rule. A test found that ground truth had been reaching the estimator through a simulator plugin; it was removed, and a check now fails if more than one vision source exists.

**Figures C.x:** simulator screenshot, onboard camera view, and the software node diagram.

#### 3.x.10 Results and Verification

**Stage 1: emulated VIO.** The first flights used the emulated VIO with the prescribed noise, drift, and latency, over five profiles. Table 3.x lists the estimator error against ground truth.

| **Profile** | **Horizontal RMS [m]** | **Horizontal max [m]** | **Yaw RMS [°]** |
|---|---|---|---|
| Figure-eight | 0.140 | 0.228 | 0.28 |
| Hover | 0.105 | 0.167 | 0.46 |
| 50 m out-and-back | 0.112 | 0.248 | 0.57 |
| Square | 0.089 | 0.231 | 0.21 |
| Vertical steps | 0.123 | 0.237 | 0.17 |

Because the autopilot trusts the VIO, the estimate error is about equal to the VIO error, and the vehicle's true path wanders by that amount. When all sensor errors are set to zero, the horizontal RMS falls to 0.006 to 0.033 m, so the remaining error comes from the sensor models and not from the estimator.

**Stage 2: real VIO.** The emulator was then replaced by OpenVINS processing rendered images. Table 3.x lists three figure-eight flights.

| **Run** | **Assumed vision delay** | **VIO RMS [m]** | **EKF2 RMS [m]** | **Difference [m]** |
|---|---|---|---|---|
| 1 | 50 ms | 0.082 | 0.126 | +0.044 |
| 2 | 5 ms | 0.079 | 0.082 | +0.003 |
| 3 | 5 ms | 0.053 | 0.056 | +0.003 |

**Reading the results.**

1. All runs are inside the 0.5 m target (N2), by a factor of four or more.
2. The VIO error varied from 0.053 to 0.082 m between nearly identical runs, because processing order and timing are not deterministic. Absolute numbers should therefore be quoted as a range, not as a single value.
3. The difference column removes that variation. With the delay set to 50 ms the estimator was 44 mm worse than the VIO that fed it; at 5 ms it matched it to 3 mm. Three flights are not a sweep, so the 5 ms value is supported but not proven.
4. The initial gyro bias estimated by OpenVINS (0.0045, −0.0006, −0.0055 rad/s) matched the bias that was injected (about 0.005, 0, −0.006), which supports the IMU error model.
5. Tracking error is a different quantity from estimation error: the figure-eight trajectory tracking error averaged 0.43 m with a maximum of 1.07 m, because the vehicle lags the moving setpoint. The 50 m out-and-back maximum was 0.52 m. These flights used the emulated VIO.

**Compute.** OpenVINS used a mean of 10.3 ms per frame (95th percentile 15.7 ms, maximum 38.6 ms) on a desktop computer, with 0.3 percent of frames above the 33 ms camera period. A Jetson-class board is estimated to be three to five times slower, which would be 30 to 50 ms, so the original Jetson Nano may not keep up at 30 Hz with these settings. This is an estimate, not a measurement. The design response is to reduce frame rate, tracked points, or image size, or to choose a faster board.

**Requirement status.** N1, N2, N3, and G1 are met in simulation. N4 and G2 are open until hardware and cache distances are fixed.

#### 3.x.11 Risks and Limitations

| **Risk** | **Effect** | **Mitigation / test** |
|---|---|---|
| Featureless or shadowed terrain | VIO loses tracking and drifts | Lidar holds height; safety monitor lands; test with a textureless floor and low light |
| Real camera effects (blur, exposure changes, rolling shutter) | More drift than simulated | Hardware flight tests; global-shutter camera |
| Companion computer too slow | Dropped frames, higher latency | Measure on hardware; reduce frame rate or points |
| Earth gravity in the simulator | Thrust-to-weight and tuning do not match Mars | Re-tune after Mars propulsion design |
| Dust in Mars air | Degrades camera and lidar | Out of scope; list for future work |
| Short flights (35 to 76 s) | Drift on longer flights is unmeasured | Run longer flights; compare with drift model |

#### 3.x.12 Next Steps

1. Test VIO dropout and featureless terrain in simulation.
2. Measure OpenVINS on the chosen flight computer.
3. Sweep the vision delay (0, 5, 20, 50 ms) with several flights each.
4. Fix the cache distance and cruise speed, and test delivery inside the 12-minute window.
5. Run a hardware hover and short flight on Earth.
6. Develop and compare a custom estimator and controller with the PX4 baseline.

#### References for this section [VERIFY each]

Balaram, B., Canham, T., Duncan, C., Golombek, M., Grip, H. F., Johnson, W., Maki, J., Quon, A., Stern, R., & Zhu, D. (2018). Mars helicopter technology demonstrator. *2018 AIAA Atmospheric Flight Mechanics Conference* (AIAA 2018-0023).

Geneva, P., Eckenhoff, K., Lee, W., Yang, Y., & Huang, G. (2020). OpenVINS: A research platform for visual-inertial estimation. *2020 IEEE International Conference on Robotics and Automation*, 4666–4672.

Meier, L., Honegger, D., & Pollefeys, M. (2015). PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms. *2015 IEEE International Conference on Robotics and Automation*, 6235–6240.
