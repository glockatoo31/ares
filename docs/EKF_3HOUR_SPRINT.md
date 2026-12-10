# EKF in 3 hours (intermediate): a scoped sprint

Honest scope: 3 hours will not get you the finished filter in `docs/EKF_WALKTHROUGH.md` (that is ~12 weeks). It gets you a **working error-state EKF on the perfect datasets with IMU + lidar + VIO position**, and a clear list of what is left. Depth range, VIO delay, dropouts and noisy-run tuning are deliberately out of scope.

Assumes you know: linear Kalman filter, basic quaternions/rotation matrices, numpy. Per `CLAUDE.md` you write all estimator math in `ekf_lab/filters/`. I write harnesses. Stuck? Ask and I climb the hint ladder (concept, then line, then pseudo-code only on "show me").

Frames: ENU world, FLU body, quaternion (x, y, z, w), Hamilton, body to world (`docs/filter_inputs.md`).

## Sensors in scope

| Sensor | Use in sprint | Notes |
|---|---|---|
| IMU, 250 Hz | propagation (the predict step) | specific force, not acceleration |
| Lidar, downward | height update | measures range along body -z, so tilt matters |
| VIO (camera_link) | position update | lever arm to body; ~50 ms old, **ignore delay today** on perfect runs |
| Depth range | **out of scope** | 45 deg slant; Phase 8 of the walkthrough |

Use `hover_perfect` first, then `figure8_perfect`. Evaluate with `ekf_lab/metrics.py` (RMSE, yaw error, NEES). PX4 baselines are in `datasets/README.md`.

## Timeboxes

**0:00-0:20 Orient (read, no code)**
- Open a run: `Run('datasets/hover_perfect.npz')`; plot IMU, lidar, VIO, truth vs `t_stamp`.
- Skim Sola Sections 1-2 and the headings of the error-state sections (arXiv, free).
- Decide on paper: nominal state, error state, which frame the attitude error lives in.
- *Gate:* explain in one sentence why you filter an error state instead of the quaternion itself.

**0:20-1:05 Strapdown propagation (no filter)**
- In `ekf_lab/filters/`, write nominal-state propagation from one IMU sample plus `dt`.
- Run it open-loop on `hover_perfect`, then `figure8_perfect`; plot error vs truth (I can supply the runner/plots on request).
- *Gate:* drift is understood, not just small. Gravity sign and quaternion convention are the usual culprits.

**1:05-1:50 Covariance propagation**
- On paper, derive how each error-state component evolves; write F and the noise mapping. Sanity check: with no velocity error, what should position error do?
- Implement P propagation with the inject-and-reset step; keep P symmetric.
- *Gate:* finite-difference check of your F passes (ask me for that harness; it is tooling). Don't proceed if it fails.

**1:50-2:25 Lidar height update**
- Work out the measurement model (what does tilt do to the reading?) and H.
- Add a chi-square innovation gate; skip `inf` readings.
- *Gate:* on `hover_perfect`, z and vertical velocity converge. Horizontal states still drift. Say why (observability).

**2:25-2:50 VIO position update**
- Measurement is camera_link position: use `Run.lever('camera_link')` for the lever arm. Position only today, no attitude update, no delay handling.
- *Gate:* hover RMS near PX4's ~0.008 m; figure8 within a small multiple of ~0.033 m. NEES near state dimension.

**2:50-3:00 Wrap**
- Record RMSE/NEES in a table. Write down the three things you'd do next.

## If you run over
Cut in this order: figure8 (keep hover), then NEES plots, then VIO. Never cut the F finite-difference gate; every later bug hides behind a wrong F.

## What the sprint leaves for later
1. VIO delay: state/covariance history buffer and re-propagation (Phase 7).
2. VIO attitude update and yaw observability.
3. Depth range update (Phase 8).
4. Dropouts and noisy-run tuning of Q/R, bias estimation.
5. ROS 2 wrapper for live use (Phase 9; I can write the wrapper).

## Tooling I can build now (not estimator math)
Offline runner + drift plots, finite-difference Jacobian checker, results-table script, test harness for the gates above. Say which and I'll do it.

Full plan: `docs/EKF_WALKTHROUGH.md`. Background: `docs/LEARN_THIS_ON_YOUR_OWN.md` Stage 11.
