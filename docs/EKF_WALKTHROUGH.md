# EKF walkthrough: from zero to a filter you can defend in an interview

This is a study plan with checkpoints, not an answer sheet. Per `CLAUDE.md` you write all estimator math in `ekf_lab/filters/`; I write the harnesses around it. Stuck? Ask for a hint and I climb the ladder: (1) name the concept or equation, (2) point at the line and what's wrong, (3) pseudo-code only if you say "show me".

Rough time at ~10 h/week: Phases 0-3 about 3 weeks (you already have a 2-DOF Kalman filter, so Phase 2 is an audit, not a build), Phases 4-8 about 8-10 weeks, Phase 9 about 2 weeks. Do not skip a checkpoint: each one is a "you can't continue until" gate, and each leaves one artifact for your portfolio.

Frames used everywhere: ENU world, FLU body, quaternions (x, y, z, w), Hamilton, body to world (`docs/filter_inputs.md`).

---

## Phase 0: Set up your lab (half a day)
1. Create `ekf_lab/filters/` with an `__init__.py`, and a scratch `notebooks/` or `ekf_lab/toy/` folder for the toy problems.
2. Load a run and look at it before you model anything:
   `run = Run('datasets/hover_perfect.npz')`. Plot IMU accel/gyro, lidar range, VIO position, truth position against `t_stamp`.
3. Write down (one page, your own words): what each sensor measures, its rate, its latency, its failure modes. Source: `docs/sensors.md`, `datasets/README.md`.

**Checkpoint:** you can explain why accel reads +9.8 on z at rest, and why `t_stamp` and `t_bag` differ.
**Portfolio artifact:** the sensor one-pager with plots.

## Phase 1: Math you need (1-2 weeks, in parallel with Phase 2)
Your Kalman filter covers the probability basics, so spend the time on the rotation, quaternion and Jacobian parts, which are the real gap between your tracker and the ARES filter. Study just enough, with a small numpy exercise for each:
- Mean, covariance, multivariate Gaussian; what happens to a Gaussian under a linear map (this one fact IS the Kalman filter).
- Matrix calculus basics: Jacobian of a vector function; first-order Taylor expansion.
- Rotation matrices, axis-angle, quaternions (product, conjugate, rotating a vector), small-angle rotations, the skew-symmetric (cross-product) matrix.

Exercise: rotate a vector with a quaternion and with the equivalent matrix, and check they agree. Compose two rotations both ways.

**Checkpoint:** you can state, without notes, what a 3-sigma ellipse is and why a quaternion has 4 numbers but 3 degrees of freedom.
**Read:** Barfoot ch. 1-3 (free PDF); Sola Sections 1-2.

## Phase 2: Refresh the linear Kalman filter (2-3 days; you already built a 2-DOF tracker)
You don't rebuild it. You audit it with the tools you'll use on the real filter.
1. Refresher in one paragraph: predict pushes the state through the model and grows `P` by `Q`; update compares the measurement to its prediction (the **innovation**) and the gain, a ratio of prior uncertainty to `R`, decides how much to believe it. The EKF swaps the constant matrices for Jacobians F and H, valid only for small errors (which is why attitude gets an error-state formulation).
2. Run your existing filter over 100 Monte Carlo runs on synthetic data and compute NEES (`ekf_lab.metrics.nees`). The average should sit near the state dimension (2 for a 2-state filter).
3. Plot the innovation with its predicted 3-sigma bounds. It should be zero-mean, white and inside the bounds.
4. Experiments, predicting the result first: double `R`, halve `Q`, drop measurements for 3 s, inject one outlier.
5. Answer these without notes:
   - What happens to `P` after 5 s without measurements, and why?
   - What does the gain do as `R` goes to zero? As `Q` goes to zero?
   - Why is the innovation the right consistency check, and not the state error?
   - You measure only position. What does the update do to velocity?
   - What changes when a measurement arrives 50 ms late? (This is the subject of Phase 7.)

**Checkpoint:** NEES about 2, innovations white, and you can answer all five questions (a rough idea for the last is enough).
**Portfolio artifact:** a notebook of the audit with the NEES histogram and innovation plot.

## Phase 3: Rigid-body kinematics and the IMU (1 week)
1. Read what an accelerometer and gyro actually measure (specific force, not acceleration). Read the noise density and random-walk bias terms in `docs/sensors.md`.
2. On `hover_perfect`, look at the stationary pre-takeoff window: mean and spread of accel and gyro. What do they tell you about gravity, bias and noise level?
3. Convert the per-sample variance in the dataset to a continuous-time noise density (you'll need this for `Q` later; work out how sample rate enters).

**Checkpoint:** from the stationary window alone, you can estimate roll and pitch and say why you can't estimate yaw.

## Phase 4: Strapdown propagation, no filter yet (1 week)
Goal: dead-reckon the IMU alone and see how fast it fails. This is what your filter's predict step builds on.
1. Create `ekf_lab/filters/` code that, given a state (position, velocity, attitude) and one IMU sample plus `dt`, produces the next state. Decide how you integrate attitude and why.
2. Run it over `hover_perfect`, then `figure8_perfect`, then `figure8_noisy`. Compare against truth with `position_error` and `yaw_error`.
3. Plot the drift. In perfect runs only the simulator's white noise remains, in noisy runs the injected bias grows the error much faster. Verify that against `truth_imu_bias`.

**Checkpoint:** you can predict, from the bias size, roughly how many seconds until position is off by 1 m, and the plot agrees.
**Portfolio artifact:** a drift plot and a derivation of the bias to position error growth.
**Gate:** don't move on until perfect-run drift is understood, not just small.

## Phase 5: Error-state formulation and covariance propagation (1-2 weeks)
This is the conceptual core. Study Sola (the error-state sections) before coding.
1. Decide your state: nominal state (position, velocity, quaternion, accel bias, gyro bias) and the error state, and what the attitude error means (which frame, which side).
2. Derive, on paper, how each error-state component evolves. Write F and the noise mapping yourself. Check dimensions and a few entries against intuition (if there's no velocity error, what should position error do?).
3. Implement covariance propagation and the inject-and-reset step. Keep `P` symmetric.
4. Test with no measurements: `P` should grow, and its growth should match the Monte Carlo spread of your Phase 4 drift across runs.

**Checkpoint:** a numerical test comparing your analytic F against a finite-difference Jacobian (ask me for a test harness for this; it's tooling, so I can write it).
**Gate:** if the finite-difference check fails, stop and fix F first.

## Phase 6: Your first update: lidar height (1 week)
The simplest measurement, so you learn the update machinery without other complications.
1. Work out the measurement model: the beam points straight down from the vehicle, so what does a body tilt do to the reading? Derive H.
2. Handle `±inf`, outliers (0.2 percent in noisy runs) and the 10 ms latency. Add an innovation gate (Mahalanobis distance; pick a threshold from a chi-square value, don't guess).
3. Remember the lidar measures height above the terrain. Over flat ground this is height above the start; over the `out_and_back` terrain it is not.

**Checkpoint:** on `hover_perfect` with lidar only, z and vertical velocity converge and the NEES for z is sane. Horizontal states still drift (why? this is your first observability result).

## Phase 7: VIO pose update, delay and lever arm (2-3 weeks, the hard one)
1. Lever arm: the VIO gives the pose of `camera_link`, not the body. Use `Run.lever('camera_link')`. Work out the measurement model for position and attitude, and the Jacobians.
2. Delay: measurements are about 50 ms old. Choose a strategy (state and covariance history buffer with re-propagation, or similar) and implement it. Use `t_stamp` for where the update belongs, `t_bag` for when you may apply it.
3. Dropouts: the VIO is silent for 12-13 s and 40-41.5 s into noisy runs. Observe what `P` does and what the estimate does when it comes back.
4. Drift: the VIO is wrong by about 0.1 m in noisy runs. Think about what your filter should believe, and how its `R` expresses that.
5. Bring up in order: `hover_perfect`, `figure8_perfect` (no drift, no delay problems left to hide), then `noisy`.

**Checkpoint:** on perfect runs, horizontal RMS is at or below PX4's baseline in `datasets/README.md` (hover about 0.008 m, figure8 about 0.033 m). In noisy runs you should land near the VIO's own error; to beat PX4 here you need good `Q`/`R` and good bias estimation.
**Gate:** NEES in the perfect runs near the state dimension, innovations white and within bounds.

## Phase 8: Depth range, then tune (2 weeks)
1. Depth range is slant range along a camera axis tilted 45 degrees, so it needs attitude to become a height. Derive it, check the dataset's noise growth with range, and the `±inf` cases.
2. Tuning method: change one of `Q` or `R` at a time, run all ten datasets, record RMSE and NEES in a table. Keep the table, it is your lab notebook.
3. Evaluate with `ekf_lab/metrics.py`: RMSE, yaw error, NEES, and NIS from your own innovations (no truth needed).
4. Test failure cases deliberately: kill the lidar for 5 s, lose VIO for 10 s, inject an outlier. The filter must degrade gracefully.

**Checkpoint:** a results table over all ten runs, your filter versus PX4, with a plain statement of where you win, where you lose and why.

## Phase 9: Make it live and finish (2 weeks)
1. Wrap the filter in a ROS 2 node with no filter logic in the node (I can write this wrapper; ask me). It subscribes to the four sensor topics with `use_sim_time:=true` and publishes `/ekf/odom`.
2. Run `./run_camera_demo.sh -p mission:=est_figure8`, record your output, and check that live results match the offline run.
3. Confirm no truth topics are used: `scripts/check_truth_use.sh`.
4. Write the project up (see below).

**Checkpoint:** live and offline estimates agree to numerical noise.

---

## Turning this into a career pivot
- **Keep a public-quality repo:** clean commits (one per checkpoint), tests, a README with the results table and plots. Hiring managers read the table first.
- **Be able to explain, unprompted:** why error-state, how you handled the delay, what is observable and what isn't, how you verified F, what NEES told you. These are the standard interview questions.
- **Write one technical post** or a 2-page report per major result (Phases 4, 7 and 8 are the best ones).
- **Show judgment, not just success:** a clearly diagnosed failure (for example VIO dropout behavior) is worth more than a clean plot you can't explain.
- **Know the neighbors:** read PX4 EKF2 (`PX4-Autopilot/src/modules/ekf2/`) to compare designs after you've built yours, not before.

## References
- Sola, *Quaternion kinematics for the error-state Kalman filter* (arXiv, free)
- Barfoot, *State Estimation for Robotics* (free PDF)
- Bar-Shalom et al., *Estimation with Applications to Tracking and Navigation* (NEES/NIS)
- This repo: `docs/filter_inputs.md`, `docs/sensors.md`, `datasets/README.md`, `LEARN_THIS_ON_YOUR_OWN.md` Stage 11

## Tooling I can build for you (not estimator math)
Offline runner and plots, the finite-difference Jacobian checker, a synthetic-data and Monte Carlo/NEES harness (Phase 2 and later), the ROS 2 wrapper and launch files. Ask whenever you reach the phase that needs one.
