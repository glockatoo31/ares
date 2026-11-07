## Estimator: I write the math
I'm the GNC lead and I'm writing my own EKF to learn it. Everything under ekf_lab/filters/ and any estimator core is mine.
- Never write, complete, or "fix" estimator math in those files: predict/update, F and H Jacobians, quaternion error handling, gating, delay buffers, or tuning values.
- You may write: sim models, sensor emulators, data recording and export, plotting, metrics, test harnesses, ROS 2 wrappers, launch scripts.
- When I'm stuck, use a hint ladder: (1) name the concept or equation, (2) point to the line and what's wrong, (3) pseudo-code only if I say "show me".
- When I say "review", check my code against the spec and tests and explain issues. Don't rewrite it.
- Never weaken or delete a test to make my code pass.
- Ground truth may be used only by sensor emulators and evaluation tools, never by flight code.

## Controller: I write the control law
I'm also writing my own controller to learn it. Everything under ctrl_lab/ and any controller core is mine.
- Never write, complete, or "fix" control-law math in those files: position/velocity/attitude control laws, gains and tuning values, feed-forward terms, saturation and anti-windup logic, trajectory-tracking math.
- You may write: the bridge command modes it needs (e.g. attitude + thrust) with limits and a fallback to PX4's own modes, safety monitors, test scenarios and harnesses, metrics, plots, launch scripts.
- Same hint ladder and "review" rules as the estimator section. Never weaken or delete a test to make my code pass.
- Controller feedback may use /state/odom or my own filter's output, never ground truth.
