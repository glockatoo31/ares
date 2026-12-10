# ARES – PX4 + Gazebo on WSL2: Setup Log

## Environment (verified 2026-11-05)
- Host: Windows 10, WSL2 (`wsl -l -v` shows VERSION 2), kernel 6.18.54.1-microsoft-standard-WSL2, WSLg 1.0.79
- Distro: Ubuntu 24.04.5 LTS (NOT 22.04 as originally planned; PX4 v1.17 docs list both 22.04 and 24.04 as supported, so we continue)
- RAM visible to WSL: 7.6 GiB (+2 GiB swap), 20 logical CPUs, ~910 GB disk free
- GPU: NVIDIA GeForce RTX 3050 Ti Laptop (4 GB), Windows driver 592.82, `/dev/dxg` present (GPU passthrough available)
- PX4 target: latest stable release tag **v1.17.0** (GitHub "latest" release, published 2026-05-13)
- Docs used: https://docs.px4.io/v1.17/en/dev_setup/dev_env_linux_ubuntu.html , https://docs.px4.io/v1.17/en/sim_gazebo_gz/ , https://docs.px4.io/v1.17/en/dev_setup/dev_env_windows_wsl.html

## Commands
| # | Command | Why |
|---|---------|-----|
| 1 | `lsb_release -a; uname -r; free -h; ls -l /dev/dxg; nvidia-smi; echo $DISPLAY $WAYLAND_DISPLAY` | Check Ubuntu version, that we are on WSL2, RAM, GPU passthrough, and that WSLg display variables exist. |
| 2 | `git ls-remote --tags --refs https://github.com/PX4/PX4-Autopilot.git` and GitHub `releases/latest` API | Find the latest stable (non-rc) PX4 tag instead of guessing. |
| 3 | `cd ~/ares && git clone https://github.com/PX4/PX4-Autopilot.git --recursive --branch v1.17.0` | Download PX4 source at the pinned stable tag, with all submodules (Gazebo plugins, MAVLink, etc.). Verified with `git describe --tags` -> v1.17.0. |

### Notes
- `sudo` needs a password, which the assistant cannot enter. Any step using sudo (apt installs, `ubuntu.sh`) must be run by you in your own WSL terminal.
| 4 | `sudo apt update && sudo apt install -y x11-apps mesa-utils` (run by user in a Windows Ubuntu terminal) | Provides `xeyes`/`glxinfo` to test WSLg GUI + OpenGL. |
| 5 | `bash ~/ares/PX4-Autopilot/Tools/setup/ubuntu.sh` (run by user) | Official PX4 script: installs toolchain, Python deps and Gazebo. Result: Gazebo Harmonic (gz-sim8 8.15.0). |
| 6 | `wsl.exe --shutdown`, then reopen Ubuntu | Docs say to restart after the script so new group/env settings apply. User approved. |
| 7 | `cd ~/ares/PX4-Autopilot && make px4_sitl_default` | Compile PX4 SITL (1141 steps, exit 0). |
| 8 | `make px4_sitl gz_x500` | Start PX4 SITL + Gazebo Harmonic 8.15.0 with the x500 quad. Gives the `pxh>` console. |
| 9 | `param set NAV_DLL_ACT 0` (in pxh>) | Arming was denied ("No connection to the GCS"). This disables the data-link-loss check in the sim so the console test can fly before QGC is attached. Stored in the sim's parameters.bson; revert with `param set NAV_DLL_ACT 2`. |
| 10 | `commander takeoff`, then `commander land` (in pxh>) | Armed, climbed to ~2.4 m (default takeoff height), then landed. |

### Observations
- Default OpenGL renderer after restart is `llvmpipe` (CPU), not the RTX GPU. Frame rate not yet measured.
- `uxrce_dds_client` messages in the PX4 log are harmless; no DDS agent is installed (by design).
| 11 | `mkdir -p ~/ares/qgc && curl -fL -o ~/ares/qgc/QGroundControl-x86_64.AppImage https://d176tv9ibo4jno.cloudfront.net/latest/QGroundControl-x86_64.AppImage` | Download Linux QGroundControl (187 MB) into the Linux filesystem. |
| 12 | `chmod +x QGroundControl-x86_64.AppImage && APPIMAGE_EXTRACT_AND_RUN=1 ./QGroundControl-x86_64.AppImage` | Run QGC inside WSL via WSLg. EXTRACT_AND_RUN avoids needing libfuse2 (and sudo). It listens on UDP 14550, where PX4 SITL sends MAVLink, so no IP/port setup is needed. |
| 13 | `param set NAV_DLL_ACT 2` (in pxh>) | Restore the stock data-link-loss setting now that QGC provides the GCS link. |

### QGC notes
- Harmless QGC warnings: missing "C" locale translations, GeoClue positioning, text-to-speech engine.
- After QGC attached, PX4 logged `Ready for takeoff!`.

### Custom home location (optional)
Launch with home at Rutgers Busch Student Center (40.52333, -74.45886, 30 m):
`PX4_HOME_LAT=40.52333 PX4_HOME_LON=-74.45886 PX4_HOME_ALT=30 make px4_sitl gz_x500`
(Only the simulated GPS moves; the Gazebo world is still the stock empty ground plane.)

## Rendering / performance (step 6)
- Gazebo GUI worked with the default renderer: Mesa **llvmpipe** (CPU software GL). No black window or crash, so no troubleshooting was needed.
- Sim speed: `gz topic -e -t /stats` real_time_factor ≈ 0.85-1.2 (average ~1.0) = real time. GUI frames/s was not measured numerically (Gazebo shows FPS only in its own panel).
- Cost of CPU rendering: QGC and Gazebo ruby processes use a lot of CPU (QGC ~300%).
- **GPU rendering (now the default in run_sim.sh):** `GALLIUM_DRIVER=d3d12` alone picks the Intel iGPU; adding `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` selects the RTX 3050 Ti. Tested with the full sim (Gazebo + QGC), x500 flying after `commander takeoff`: real_time_factor mean **0.994** (8 samples, range 0.976-1.006) = real time. nvidia-smi showed 27% GPU use / 240 MiB. CPU load fell versus llvmpipe (QGC ~60% vs ~320%).
- CPU-rendering override: `USE_GPU=0 ~/ares/run_sim.sh`.
- Fallbacks if the GUI ever goes black/crashes, in order: GPU driver (above) -> `LIBGL_ALWAYS_SOFTWARE=1` -> `HEADLESS=1 make px4_sitl gz_x500`.

## Versions
- PX4-Autopilot v1.17.0 | Gazebo Harmonic (gz-sim 8.15.0) | Ubuntu 24.04.5 LTS | WSL2, kernel 6.18.54.1, WSLg 1.0.79
- QGroundControl: latest Linux AppImage as of 2026-11-05 | NVIDIA driver 592.82 | Mesa 25.2.8 in WSL
- Phase 2: ROS 2 **Jazzy** (`ros-jazzy-desktop` 0.11.0, Python 3.12.3) | colcon via `ros-dev-tools` | `ros-jazzy-ros-gz` 1.0.24 (Gazebo Harmonic) | `px4_msgs` tag **v1.17.0** (235 messages identical to firmware) | Micro XRCE-DDS Agent **v2.4.3** (v3.x is incompatible with PX4 v1.17's client) | pyulog (installed by PX4's setup script) for reading flight logs

## How to relaunch (stock simulator only, Phase 1)
```
~/ares/run_sim.sh
```
Starts QGC (if not running) and PX4 + Gazebo x500 with the interactive `pxh>` console. Options: `USE_GPU=0` (CPU), `HEADLESS=1`, `BUSCH=1`. Stop with `shutdown` at `pxh>`. If PX4 says "server already running for instance 0", an old `px4` is alive: `pgrep -a px4`, `kill` it. (For the ROS 2 offboard demo use the Phase 2 command below instead.)

---------------------------------------------------------------------------
# Phase 2: ROS 2 Jazzy + Micro XRCE-DDS + offboard control
---------------------------------------------------------------------------

## Concepts (short glossary for beginners)
- **ROS 2**: a framework of small programs ("nodes") that talk to each other by publishing/subscribing to named **topics** carrying typed **messages**. Jazzy is the ROS 2 release for Ubuntu 24.04.
- **colcon**: the build tool for ROS 2 workspaces (`colcon build`).
- **ros_gz**: bridges between Gazebo's topics and ROS 2 topics (we install it for later; PX4 itself does not need it).
- **Micro XRCE-DDS Agent**: PX4 speaks DDS through a small "client" built into the firmware; the agent is a program on the PC that translates it to ROS 2 so PX4's uORB topics show up as ROS topics under `/fmu/...`.
- **px4_msgs**: the ROS message definitions for PX4's topics. Must match the firmware version.

## Documentation used (Phase 2)
- ROS 2 Jazzy install: source of https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html read from the `jazzy` branch of github.com/ros2/ros2_documentation (the website itself blocked automated access with a bot check), plus its included `_Ubuntu-Set-Locale.rst`, `_Apt-Repositories.rst`, `_Apt-Upgrade-Admonition.rst`.
- ros_gz: github.com/gazebosim/ros_gz README (jazzy branch): Jazzy + Harmonic is supported from packages.ros.org (`ros-jazzy-ros-gz`).
- PX4 ROS 2 guide: https://docs.px4.io/v1.17/en/ros2/user_guide.html and the v1.17.0 docs inside the cloned repo (`PX4-Autopilot/docs/en/middleware/uxrce_dds.md`).
- NOTE: the PX4 v1.17 guide says its *recommended* ROS 2 platform is Humble on Ubuntu 22.04. Jazzy on 24.04 is not the documented main path, but the PX4 agent docs do list Jazzy (agent v2.4.3), and you chose Jazzy because Ubuntu is 24.04.

## Version findings (verified, not from memory)
- px4_msgs has branch `release/1.17` and tag `v1.17.0` -> use tag **v1.17.0** to match firmware v1.17.0.
- PX4 v1.17 uxrce_dds docs: "PX4 Micro XRCE-DDS Client is based on version v2.x which is not compatible with the latest v3.x Agent". Latest agent tag is v3.0.2, so we must use **Micro-XRCE-DDS-Agent v2.4.3** (the docs' Jazzy version).

## Task A: ROS 2 Jazzy, colcon, ros_gz
| # | Command | Why |
|---|---------|-----|
| A1 | `grep Suites /etc/apt/sources.list.d/ubuntu.sources` | Jazzy docs warn `ros-dev-tools` can fail on 24.04 unless apt includes `noble-updates` and `noble-backports`. Checked: it does. |
| A2 | `bash ~/ares/scripts/install_ros2_jazzy.sh` (run by user, needs sudo) | Follows the official docs: set UTF-8 locale, enable `universe`, add the ROS 2 apt repo (ros2-apt-source), `apt upgrade`, install `ros-dev-tools` (colcon), `ros-jazzy-desktop`, `ros-jazzy-ros-gz`. |
| A3 | `source /opt/ros/jazzy/setup.bash && ros2 run demo_nodes_cpp talker` and, in a second terminal, `ros2 run demo_nodes_py listener` | Talker/listener demo. A *talker* node publishes "Hello World: N" on the `/chatter` topic once per second; a *listener* node subscribes and prints "I heard: [Hello World: N]". Seeing matching numbers proves ROS 2 nodes can exchange messages. User confirmed it works. |
| A4 | `source /opt/ros/jazzy/setup.bash` | "Sourcing" adds ROS to the current terminal's PATH and environment. Every new terminal needs it (we will do it inside our launch scripts rather than editing `~/.bashrc`). |

Task A result: ROS 2 Jazzy (`ros-jazzy-desktop` 0.11.0), colcon (`ros-dev-tools`), `ros-jazzy-ros-gz` 1.0.24, Gazebo Harmonic gz-harmonic 1.0.0 unchanged, Python 3.12.3. No errors during install.

## Task B: Micro XRCE-DDS Agent + PX4 topics in ROS 2
| # | Command | Why |
|---|---------|-----|
| B1 | `mkdir -p ~/ares/src_deps && cd ~/ares/src_deps && git clone -b v2.4.3 https://github.com/eProsima/Micro-XRCE-DDS-Agent.git` | Get the agent at **v2.4.3**. PX4 v1.17's client is Micro XRCE-DDS v2.x and is NOT compatible with the newest v3.x agent (PX4 docs warning). |
| B2 | `cd Micro-XRCE-DDS-Agent && mkdir build && cd build && cmake .. && make -j8` | Build the agent (downloads/builds its own Fast DDS + Micro-CDR dependencies). No errors, exit 0. |
| B3 | `sudo make install` then `sudo ldconfig /usr/local/lib/` (run by user) | PX4 docs method: put `MicroXRCEAgent` on the PATH (`/usr/local/bin`) and refresh the shared-library cache. |
| B4 | `MicroXRCEAgent udp4 -p 8888` | Start the agent. PX4 SITL's built-in client automatically connects to UDP port 8888 on localhost and the agent turns PX4's internal (uORB) topics into ROS 2 topics. |
| B5 | start sim (`make px4_sitl gz_x500`), then `source /opt/ros/jazzy/setup.bash && ros2 topic list` | Check the connection. PX4 log shows `uxrce_dds_client successfully created ... data writer`; the agent log shows `datawriter created`. |

Result: **65 `/fmu/...` topics** appeared with no fixes needed. `/fmu/in/*` = messages we send TO PX4 (e.g. `offboard_control_mode`, `trajectory_setpoint`, `vehicle_command`); `/fmu/out/*` = messages PX4 publishes to us (e.g. `vehicle_attitude`, `vehicle_odometry`).
- **Gotcha for later:** in v1.17 some topics have a versioned name: `/fmu/out/vehicle_local_position_v1`, `/fmu/out/vehicle_status_v1`, `/fmu/out/battery_status_v1`, `/fmu/out/home_position_v1`, `/fmu/out/failsafe_flags`. The `px4_msgs` package must be built from the matching v1.17.0 tag so the message types match these topics.
- Ran the agent with `ros2 daemon stop` first so the topic list is not stale.

## Task C: ros2_ws, px4_msgs, and reading the vehicle position
Concepts: a ROS 2 **workspace** is a folder with `src/` (source packages); `colcon build` compiles into `install/`; **sourcing** `install/setup.bash` makes the new packages visible to that terminal. PX4 publishes with QoS "best effort", so subscribers must also use best effort (the `ros2 topic echo` command adapts automatically; our Python helper sets it explicitly).

| # | Command | Why |
|---|---------|-----|
| C1 | `mkdir -p ~/ares/ros2_ws/src && cd ~/ares/ros2_ws/src && git clone --branch v1.17.0 --depth 1 https://github.com/PX4/px4_msgs.git` | Message definitions pinned to the firmware tag v1.17.0 (the PX4 docs say px4_msgs must match the firmware). |
| C2 | compare `px4_msgs/msg/*.msg` with `PX4-Autopilot/msg/*.msg` and `msg/versioned/*.msg` | Prove the match: 235 of 235 definitions byte-identical. (First attempt compared only `msg/` and looked wrong, because v1.17 keeps versioned messages in `msg/versioned/`.) |
| C3 | `cd ~/ares/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release` | Build px4_msgs (generates C++ and Python message code). Took 7 min 46 s, exit 0. |
| C4 | `source ~/ares/ros2_ws/install/setup.bash && ros2 topic echo --once --field z /fmu/out/vehicle_local_position_v1` | Read one field of PX4's local position. Rate is ~50 Hz (`ros2 topic hz`). |
| C5 | `python3 ~/ares/scripts/echo_local_position.py [log.csv]` | Our helper: prints N/E/Down and altitude = -z twice a second, optionally recording a CSV. |

### The NED frame (what the numbers mean)
PX4 uses **NED**: x = **N**orth, y = **E**ast, z = **D**own (metres from the point where the estimator started, normally the takeoff spot). Because z points **down**, climbing makes z **negative**: altitude = -z. ROS normally uses **ENU** (East, North, Up), where up is positive, so values must be converted (done in one function in Task D). Rule of thumb: z < 0 means above the start point.

### Measured while the user flew from QGC (recorded CSV, ~300 s)
- z_down ranged from +0.06 (on ground, sensor noise) to **-30.00** at the peak: altitude 30.0 m. z returned to -0.05 after landing.
- x_north reached -19.2 (i.e. ~19 m SOUTH) and y_east reached +18.3 (~18 m east): the horizontal axes moved as expected after a "go to".
- vz (down): -3.0 m/s fastest climb (negative = rising), +1.5 m/s fastest descent.
- Note: the CSV timestamps use the wall clock and show a ~2400 s span for a 300 s recording (~15k samples at 50 Hz), so WSL's clock probably jumped (time sync). Use the sample count, not the timestamps, for durations.
- The `ExternalShutdownException` at the end of `echo_c.out` is just the 300 s `timeout` stopping the helper.
- User confirmed the flight worked and the numbers behaved.

## Task D: `ares_offboard` package (arm -> offboard -> hover / square -> land)
Docs used: https://docs.px4.io/v1.17/en/ros2/offboard_control.html (and the v1.17.0 copy in `PX4-Autopilot/docs/en/ros2/offboard_control.md`); message definitions from `px4_msgs` v1.17.0.

### Concepts
- **Offboard mode**: a PX4 flight mode where YOUR program sends position targets live (about 20 per second); PX4 still does the fast stabilisation. If the stream stops for more than ~1 s PX4 treats it as lost and fails over (RTL/land/hold).
- **Heartbeat**: `OffboardControlMode` tells PX4 "I am sending position setpoints"; `TrajectorySetpoint` carries the target itself. PX4 will only enter offboard mode (and arm in it) if both are already streaming, so the node streams from the start, waits 1 s (20 cycles), then asks for offboard mode (`VehicleCommand` DO_SET_MODE, param1=1, param2=6) and arm (command 400, param1=1), and keeps streaming until the end.
- **ENU in, NED out**: the node's parameters and trajectory code use ENU relative to the start point (x East, y North, z Up, yaw 0 = East). The ONLY place that converts to PX4's NED is the function `_publish_setpoint_enu()` in `offboard_mission.py` (clearly marked): North = n + start_north, East = e + start_east, Down = start_down - up, yaw_ned = pi/2 - yaw_enu.

### Files (all in `~/ares/ros2_ws/src/ares_offboard/`)
- `ares_offboard/trajectory.py` : pure ENU mission planner (takeoff, hover, square legs, smoothstep motion). No ROS, no NED.
- `ares_offboard/offboard_mission.py` : the ROS 2 node (state machine WAIT_DATA -> PREFLIGHT -> ARMING -> FLYING -> LANDING -> DONE).
- `tests/test_ares_offboard.py` : 7 unit tests (planner + the ENU->NED function). Run: `cd ~/ares/ros2_ws/src/ares_offboard && python3 -m pytest -q tests`

### ROS parameters (ENU / SI units)
| name | default | meaning |
|------|---------|---------|
| `mission` | `hover` | `hover` or `square` |
| `height` | 5.0 | m above the start point (limits 0.5-50) |
| `takeoff_duration` | 5.0 | s to climb (smooth ramp) |
| `hover_time` | 10.0 | s to hold after the climb |
| `square_side` | 10.0 | m side length (1-100) |
| `speed` | 1.0 | m/s average along square legs (0.2-5) |
| `settle_time` | 3.0 | s hold after the square |
| `yaw` | pi/2 | rad, ENU (pi/2 = facing North) |

Square path (ENU, relative to start): East `side`, then North `side`, then West, then South back to the start, at constant `height`.

### Commands
| # | Command | Why |
|---|---------|-----|
| D1 | `cd ~/ares/ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select ares_offboard` | Build the new package (5 s). `--symlink-install` means edits to the Python files take effect without rebuilding. |
| D2 | `source ~/ares/ros2_ws/install/setup.bash && ros2 run ares_offboard offboard_mission --ros-args -p mission:=hover -p height:=3.0 -p takeoff_duration:=4.0 -p hover_time:=6.0` | Hover test: reached 2.98 m (target 3.0), held 2.70-2.98 m, <0.2 m horizontal drift, landed and disarmed by itself. |
| D3 | same with `-p mission:=hover -p height:=4.0 -p hover_time:=60.0`, then send SIGINT (what Ctrl+C sends) while hovering | Shutdown test: node logs "Stop requested: landing", keeps streaming, PX4 lands, node exits only after "Landed and disarmed". |
| D4 | `ros2 run ares_offboard offboard_mission --ros-args -p mission:=square -p height:=5.0 -p square_side:=8.0 -p speed:=1.0 -p takeoff_duration:=5.0 -p hover_time:=40.0` | Square test (clean run, see below). |

### Safety behaviour built into the node
- Ctrl+C / SIGTERM => land, wait for disarm, then exit (a second Ctrl+C exits immediately, PX4 then fails over by itself).
- If PX4 leaves offboard mode (someone changes mode in QGC, or a failsafe) the node stops and does NOT fight it.
- If arming/offboard is not confirmed within 15 s it gives up with a message (check the PX4 console for "Arming denied"; QGC must be connected).
- Parameter limits are enforced at startup.

### Problems found and fixed (read this, it will bite again)
1. **WSL2's wall clock steps backwards ~0.74 s every ~32 s, which broke the offboard stream (two separate effects, both fixed).**
   Measured with `scripts/diag_clock_steps.py` (120 s watcher): steps of -0.739, -0.734, -0.747, -0.743 s; net drift -2.96 s per 2 minutes.
   Symptom: mid-mission PX4 logged `Failsafe activated: switching to RTL` (the drone flew a line, then climbed and flew diagonally home and landed). Flag `offboard_control_signal_lost` went to 1. PX4 declares the heartbeat lost if it is older than `COM_OF_LOSS_T` (1 s).
   - **Root cause (reproduced without the sim, `scripts/diag_timer_gap.py`):** a normal rclpy timer runs on the system wall clock. When the clock steps back, a 20 Hz timer stalls: longest gap **1.17 s** (at 32 s, 65 s, 97 s), versus **0.05 s** for a timer on the steady (monotonic) clock. A 1.1 s hole in the heartbeat is longer than PX4's 1 s limit. **Fix:** `create_timer(..., clock=Clock(clock_type=ClockType.STEADY_TIME))`. The node also now warns if its own stream has a gap over 0.5 s.
   - **Secondary effect:** stamping messages with the stepping wall clock also makes them look old to PX4. **Fix:** the node sends `timestamp = 0`; PX4's generated DDS code replaces a 0 timestamp with its own arrival time (`if (topic.timestamp == 0) topic.timestamp = hrt_absolute_time();`, see `build/.../uORB/ucdr/offboard_control_mode.h`). All node timing uses `time.monotonic()`.
   - History, for honesty: the timestamp change alone did NOT fix it (the square was cut short again by RTL at ~27 s). Only after the timer was moved to the steady clock did long flights stay in offboard (a 169 s flight crossing 5 clock steps and a later one both had no failsafe).
   - (A first battery theory was wrong: the sim battery only drains to `SIM_BAT_MIN_PCT` = 50 % and `warning` stayed 0.)
1b. **Landing took ~90 s** (PX4 detected touchdown only when the node exited). Cause: after sending the land command the node kept streaming "hold at height" setpoints. `/fmu/in/trajectory_setpoint` feeds the same internal PX4 topic that Land mode writes its own descent setpoints to, so the two fought. PX4 logged `Disarming denied: not landed` when our 90 s timeout fired. **Fix:** once PX4 reports Land mode (`nav_state` = AUTO_LAND) the node stops streaming; landing now takes ~11 s from 5 m. The `offboard_control_signal_lost` flag going to 1 at that point is expected and harmless (PX4 is in Land mode).
2. **Gazebo GUI memory leak.** After ~2 h and many flights the `gz sim -g` process held 6.2 GB of the 7.6 GB RAM, load average was 19 and the sim crawled (telemetry showed ~7 s of data for a 2-minute run). Measured growth: the largest Gazebo process grew 596 -> 766 MiB in 100 s (~6 GB/hour). **Workaround:** restart the whole sim every session (about every hour at most), or run `HEADLESS=1`. Free memory with `free -m`. Raising WSL's RAM limit needs a Windows `.wslconfig` change (not done; ask first).
3. Do not start QGC twice: the second instance shows an `xmessage` popup ("A second instance of QGroundControl is already running"). `run_sim.sh` checks `pgrep` before starting it.
4. Shell tip: `pgrep -f offboard_mission` also matches the shell running that very command (you can kill yourself). Use anchored patterns (e.g. `pgrep -f '^gz sim'`) or PIDs.

### Final verification runs (square, height 5 m, side 8 m, speed 1 m/s)
(First clean run, hover 40 s, before the timer/landing fixes; passed by luck of timing. Final run, hover 10 s, after both fixes: below.)
- Node log: takeoff -> hover -> square_leg_1..4 -> settle -> "Landed and disarmed".
- PX4 ulog (`19_12_49.ulg`): armed by external command, takeoff, "Landing at current position", disarmed by landing; no failsafe or RTL messages.
- Telemetry (~131 s, 6547 samples): max altitude 5.03 m; positions (North, East): (0,0) -> (0,8) -> (8,8) -> (8,0) -> (0,0). First leg goes East, second North, as designed.

### Final run after all fixes (hover 10 s)
- Node log: takeoff -> hover -> square_leg_1..4 -> settle -> landing -> "Landed and disarmed", landing took 10.8 s.
- PX4 ulog (`19_27_22.ulg`): armed, takeoff, "Landing at current position", "Landing detected", disarmed; no failsafe/RTL/denied messages.
- Telemetry: max altitude 5.04 m; North/East extremes 8.3 / 8.0 m; path East -> North -> West -> South back to the start; final altitude 0.01 m.

## Task E: one-command launcher `~/ares/run_offboard_demo.sh`
```
~/ares/run_offboard_demo.sh                                   # default: square, 5 m height, 8 m sides, 10 s hover
~/ares/run_offboard_demo.sh -p mission:=hover -p height:=3.0 -p hover_time:=8.0
USE_GPU=0 ~/ares/run_offboard_demo.sh                         # CPU rendering;  HEADLESS=1: no Gazebo window;  BUSCH=1: start at Busch Student Center
```
Anything after the script name is passed to the node as ROS parameters (table in Task D).

What it does, in order: (1) refuses to start if an old simulator/agent is running, warns if free RAM < 3 GB; (2) starts the Micro XRCE-DDS Agent; (3) starts QGroundControl unless it is already open (PX4 will not arm without a GCS link) and leaves a QGC you opened yourself alone; (4) starts a FRESH PX4 SITL + Gazebo x500 and waits for "Ready for takeoff" and for the `/fmu` topics to appear in ROS 2; (5) runs the `ares_offboard` node and shows its log; (6) tears everything down and checks nothing is left. It sources ROS 2 and the workspace itself, so it works from a brand-new terminal. Logs: `~/ares/logs/demo_{agent,qgc,sim,node}.log`.

Stopping: **Ctrl+C once** = the node lands and disarms the drone, then everything is closed. **Ctrl+C twice** = close everything immediately (drone not landed; the sim just ends). Ctrl+C during startup = clean shutdown.

It starts a new simulator every time on purpose: Gazebo's GUI leaks memory (~6 GB/hour), so long-lived sims end up thrashing WSL (see Task D, problem 2).

### Tests run (all from a bare environment made with `env -i`, i.e. nothing sourced, like a new terminal)
| # | Scenario | Result |
|---|----------|--------|
| 1 | Full run, no interruption | Square flown, "Landed and disarmed", script exit code 0, no leftover processes, RAM back to ~6.6 GB free, PX4 log has no failsafe. |
| 2 | Ctrl+C (SIGINT) during square leg 3 | "asking the drone to land" -> node landed and disarmed in 11 s -> exit code 0 -> "Clean: nothing left running". |
| 3 | Ctrl+C during startup (before the node exists) | Clean shutdown, nothing left. |
| 4 | Ctrl+C twice in flight | Node exited immediately (exit code 2, "without landing"), everything closed, nothing left. |
Caveat: "fresh terminal" was emulated with `env -i`; run it once from a genuinely new terminal window yourself to be sure.

### Bugs found while building the script (so the team does not repeat them)
1. ROS's `setup.bash` reads unset variables and crashes under `set -u` ("AMENT_TRACE_SETUP_FILES: unbound variable"). Fix: `set +u` around the two `source` lines.
2. A bash function returns the status of its LAST command: my `wait_for` loop ended with a test that is false on normal passes, so it reported failure whenever it had to wait, and the script quit right after PX4 became ready. Fix: explicit `return 0`.
3. Start the node's executable directly, not through `ros2 run`: the script must signal and wait on the REAL node process, otherwise a wrapper could exit on Ctrl+C while the drone is still landing.
4. Test-harness pitfall: `setsid cmd &` forks, so `$!` is a wrapper that has already exited; signalling it does nothing. Find the real PID with an anchored pattern, e.g. `pgrep -f '^bash --noprofile --norc /home/build/ares/run_offboard_demo.sh'`. Also never use an unanchored `pgrep -f name` in the same command line as `name` (it matches your own shell).

## Task 3-A: Mars-like (Jezero-flavoured) world in `~/ares/sim` (PX4 tree untouched)
Docs used: PX4 v1.17.0 `docs/en/sim_gazebo_gz/index.md` (shipped in the tree; sections "Adding a World", env-var list, Standalone Mode), plus `ROMFS/.../px4-rc.gzsim` and `src/modules/simulation/gz_bridge/gz_env.sh.in`. Also read docs.px4.io main + v1.17 `sim_gazebo_gz` through a fetch agent, but it returned only summaries, so the local v1.17.0 copy is what this relies on.

### Mechanism (how Gazebo/PX4 find our files without editing the PX4 tree)
- The docs: "As long as the world file and the model file are in the Gazebo search path (`GZ_SIM_RESOURCE_PATH`) it is not necessary to add them to the PX4 world and model directories. However, `make px4_sitl gz_<model>_<world>` won't work with them."
- `gz_env.sh` (sourced by PX4 only when it starts Gazebo itself) OVERWRITES `PX4_GZ_WORLDS`/`PX4_GZ_MODELS`, so those variables cannot redirect PX4-started Gazebo to our world. So **we start `gz sim` ourselves first**; `px4-rc.gzsim` then says `gazebo already running world: ares_mars`, and spawns `file://$PX4_GZ_MODELS/<model>/model.sdf` into it (stock `x500` now; our `ares_x500` in Task 3-B via `ARES_MODELS=1`).
- Files: `sim/ares_env.sh` (sources PX4's built `gz_env.sh` read-only for server config/plugins, then puts `~/ares/sim/{models,worlds}` first on `GZ_SIM_RESOURCE_PATH`), `sim/launch_sim.sh` (`MODEL=x500|ares_x500`, `WORLD=ares_mars`, `HEADLESS=1`, `USE_GPU=0`). PX4 is started like `make` does: `PX4_SIM_MODEL=gz_<model> GZ_IP=127.0.0.1 bin/px4` from the gz_bridge build dir, with `PX4_SYS_AUTOSTART=4001`.

### The world (`sim/worlds/ares_mars.sdf`, world name `ares_mars`)
- Physics step/gravity/magnetic field/GPS origin copied from PX4's `default.sdf` (PX4 tuning assumes them). Gravity left at Earth 9.8 on purpose.
- Terrain: 256 m heightmap (`models/ares_mars_terrain`, 513 px, z -4..+8.75 m, 5 cm per 8-bit level, pixel 80 = z 0) with a flat takeoff pad (12 m radius, fading to relief by 34 m). Features: 4 m sinuous escarpment NW (delta-front-like), six craters 8-22 m with rims, dune ripple fields, rolling plains (median slope 4 deg, max ~33 deg). Same heightmap drives collision. Flat far-field ring (`models/ares_mars_ground`) to the horizon.
- Textures: tileable reddish albedo + normal map, 24 m tile (12 m tile repetition was too obvious from altitude). Low orange sun, butterscotch sky.
- 9 hand-placed rocks near the pad + 70 generated boulders (power-law sizes 0.2-1.4 m, half-buried, clustered on steep ground; none within 9 m of the pad). **`parth`**: astronaut in an EVA suit built from primitives, ~1.8 m, at (4.8 E, 1.4 N) = 5.0 m from takeoff, facing the drone.
- Generators (seeded, deterministic): `sim/tools/make_mars_textures.py` -> `make_mars_terrain.py` -> `build_mars_world.py`. The 20 MB texture PNGs are gitignored; `launch_sim.sh` regenerates the albedo/normal/rock textures if missing (run `make_mars_terrain.py` and `build_mars_world.py` by hand to regenerate terrain and boulders).

### Checked
- Rendered with a temporary camera sensor and inspected the images (texture tiles, rocks, Parth, craters, scarp all render). Stock x500 spawned on the pad at z = 0.04 m and PX4 attached (`gz_bridge ... model: x500_0`). User confirmed the look in the Gazebo GUI.
- Known cosmetic flaws: faint stair-step contours on the scarp (8-bit heightmap; 16-bit is not read by Gazebo's image loader as far as I know, not tested), sparkle on one crater floor (likely normal-map aliasing), thin dark seam at the heightmap edge 128 m out, some texture repetition visible from altitude.

### Problems found (read this)
1. SDF `<pose>` needs 6 values (x y z roll pitch yaw) or the whole world fails to load, and then `gz service` calls just time out. Check `~/ares/logs/ares_gz_server.log`.
2. `gz_env.sh` uses an unset `$GZ_SIM_RESOURCE_PATH`; sourcing it under `set -u` fails, so `launch_sim.sh` wraps the source in `set +u`.
3. The Gazebo GUI window can miss a model that PX4 spawns after the GUI started (`gz sim -g` log: `Unable to move to target. Target: 'x500_0' not found`) and then shows no drone. Fix: restart just the GUI (`pkill -f '^gz sim -g'; gz sim -g`). Camera control without the mouse (WSLg sometimes hides the cursor): `gz service -s /gui/move_to --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 3000 --req 'data: "x500_0"'` and `/gui/follow` (+ `/gui/follow/offset`, `gz.msgs.Vector3d`).
4. `gz sdf -k` cannot resolve `model://` via `GZ_SIM_RESOURCE_PATH` (it uses `SDF_PATH`); validate by loading the world instead.

## Task 3-B: `ares_x500` with a D435i-like color + depth camera
### Single config: `~/ares/sim/camera_spec.yaml` (the ONLY place camera numbers live)
Mount pose on `base_link`, housing size/mass, and per-stream width/height/rate/hfov(deg)/near/far/offset, plus Gazebo topic prefix and frame-id prefix. After editing run `python3 ~/ares/sim/tools/build_ares_x500.py`, which regenerates `sim/models/ares_d435i/model.sdf` and `sim/models/ares_x500/model.sdf` (marked GENERATED, do not hand-edit). Later tasks (bridge, static TF, launch files) must read the same yaml.

| Stream | Size | Rate | HFOV | Clip | Gazebo topic |
|---|---|---|---|---|---|
| color (`camera`, R8G8B8) | 1280x720 | 30 Hz | 69 deg = 1.2043 rad | 0.1-100 m | `/ares/camera/color/image_raw` (+`/camera_info`) |
| depth (`depth_camera`, R_FLOAT32 metres) | 848x480 | 30 Hz | 87 deg = 1.5184 rad | 0.28-10 m | `/ares/camera/depth/image_rect_raw` (+`/camera_info`, `/points`) |

Mount: camera_link at (0.12, 0, +0.045) m from base_link, rpy 0 (level, looking forward along +x FLU), 12 cm forward on the top plate. Color sensor is offset 15 mm to the right (y -0.015, approximate D435 baseline); depth sensor at the camera_link origin. Image headers carry `camera_color_optical_frame` / `camera_depth_optical_frame`.
Not modelled (not requested): the D435i's IMU, depth noise, IR projector, depth-to-color alignment.

### How it is built (PX4's x500_depth pattern, reused)
PX4 `x500_depth` = merged include of stock `x500` + a camera model + a fixed `CameraJoint` to `base_link`. `ares_x500` does the same with our own camera model `ares_d435i`; the stock `x500` is found on the resource path (PX4 tree untouched). `x500_base` has a model-level pose z = 0.24, so the camera include uses `<pose relative_to="base_link">`; verified from Gazebo poses: base_link z 0.24, camera_link (0.12, 0, 0.285) in the model frame. Spawned with `MODEL=ares_x500 ~/ares/sim/launch_sim.sh` (sets `ARES_MODELS=1` so `PX4_GZ_MODELS` points at `~/ares/sim/models`; airframe 4001 is reused, PX4_SIM_MODEL=gz_ares_x500 -> model `ares_x500_0`).

### Result
Verified published sizes/formats/frame ids on the Gazebo topics (color 1280x720 RGB_INT8, depth 848x480 R_FLOAT32). Offboard square (height 5 m, side 8 m, speed 1, hover 5 s) in the Mars world with ares_x500: ulog `22_06_40.ulg`: armed, takeoff, "Landing at current position", "Landing detected", disarmed by landing; no failsafe/RTL messages. Max altitude 5.00 m, N -0.17..8.07, E -0.13..8.03, final -0.03 m; Gazebo truth z after landing -0.013 m. Camera topic RATES and real-time factor are measured in Task 3-F.

### Problems found (read this, it will bite again)
1. **Gazebo's `<heightmap>` COLLISION does not match the visual heightmap** (gz-sim 8.15 / DART). The collision surface was ~4 m above the visual (= terrain + the 4 m `<pos>` z offset; drops at several points settled at terrain + ~4 m). A drone spawned underneath that surface flew up through it and later stopped in mid-air at z = 4.4 m on landing ("Landing detected" at 4.4 m, disarmed, hanging; PX4 happily reports a landing). Found because the first square ended with the drone floating. **Fix:** collision is now a triangle mesh `terrain_collision.obj` generated from the same pixels (`make_mars_terrain.py`); the heightmap is visual only. Checked by teleporting the drone above 8 points and reading where it settles: within ~0.05 m of the expected terrain height on flat/gentle ground (on 8-11 deg slopes it slid downhill). Pad rest height z ~ -0.01..0.0 vs +0.04 on a plane.
2. The collision mesh needs per-vertex normals in the OBJ (`vn`, faces `a//a`): without them Gazebo discards the submesh and ODE aborts (`assertion "vertices" failed in buildData()`), killing the server. The OBJ is 36 MB and gitignored; `launch_sim.sh` regenerates it if missing.
3. `pgrep -f`/`pkill -f` pitfalls again: `pgrep -f 'QGroundControl'` in the same command line matched my own shell (QGC never started); `pkill -f launch_sim.sh` killed my own shell (exit 144) and left stale `px4`/`gz sim`, so the next launch said `ERROR: simulator already running`. Use anchored patterns (`'^gz sim'`, `'^bash /home/build/ares/sim/launch_sim.sh'`).
4. `gz_frame_id` inside `<sensor>` triggers harmless "not defined in SDF" warnings in the server log (PX4's own models do the same).

## Task 3-C: Gazebo camera -> ROS 2 (`ros_gz_bridge`) with realsense2_camera names
Docs used: realsense-ros README (`raw.githubusercontent.com/IntelRealSense/realsense-ros/ros2-master/README.md`, via a fetch agent), `ros_gz_bridge` Jazzy config-file format (checked by running it). The README confirms: default `camera_namespace:=camera`, `camera_name:=camera`, so topics are `/camera/camera/...`: `color/image_raw`, `color/camera_info`, `depth/image_rect_raw`, `depth/camera_info`, `aligned_depth_to_color/image_raw`, `depth/color/points`, `imu`; static TF on `/tf_static`. It does NOT state message encodings or most frame names: depth as **16UC1 millimetres** and the frame names `camera_link`, `camera_depth_frame`, `camera_depth_optical_frame`, `camera_color_frame`, `camera_color_optical_frame` are from memory of the real driver, not verified against the docs.

### What runs (`ros2 launch ares_camera camera.launch.py`, package `~/ares/ros2_ws/src/ares_camera`)
- `ros_gz_bridge parameter_bridge` with `sim/camera_bridge.yaml` (GENERATED from `camera_spec.yaml` by `build_ares_x500.py`, so topic names/prefixes also live in the one config).
- `camera_shim` node (`ares_camera/camera_shim.py`), because Gazebo and the real driver differ in two ways that would force code changes later:
  1. Depth: Gazebo gives float32 metres, the driver gives 16UC1 mm. The bridge puts Gazebo's depth on the internal topic `/ares_gz/depth_metres`; the shim republishes it as `/camera/camera/depth/image_rect_raw` (16UC1, mm, 0 = no data, values outside 0.28-10 m dropped).
  2. Point cloud: Gazebo's depth point cloud is in an x-forward frame but is labelled with the optical frame (z forward), so it would be wrong. The shim builds `/camera/camera/depth/color/points` from the depth image: XYZRGB in `camera_depth_optical_frame`, colour sampled from the colour image through the depth->colour offset. Decimated (every 2nd pixel) and limited to 10 Hz (launch args `cloud_rate_hz`, `cloud_decimation`, `publish_cloud`) because plain numpy is the costly part.

| ROS topic | Type | Notes |
|---|---|---|
| `/camera/camera/color/image_raw` | sensor_msgs/Image | rgb8, 1280x720, frame `camera_color_optical_frame` (direct from Gazebo) |
| `/camera/camera/color/camera_info` | CameraInfo | fx 931.2, cx 640, plumb_bob, zero distortion |
| `/camera/camera/depth/image_rect_raw` | Image | 16UC1 mm, 848x480, `camera_depth_optical_frame` (shim) |
| `/camera/camera/depth/camera_info` | CameraInfo | fx 446.8, cx 424, cy 240 |
| `/camera/camera/depth/color/points` | PointCloud2 | XYZRGB, optical frame (shim) |
Not provided (the real driver has them): `aligned_depth_to_color`, `imu`, `extrinsics/*`, `metadata`.
Header stamps are Gazebo SIM time (seconds since sim start), not wall time; fine for static TF/RViz, but a consumer that compares stamps to `now()` would need `/clock` + `use_sim_time`.

### Measured rates (drone parked on the pad, headless sim, first look; proper numbers in Task 3-F)
Per sim-second (from message stamps; this is what the sensors are actually set to): color 29.9 Hz, depth 30.0 Hz, camera_info 30.0 Hz, cloud 9.5 Hz. Per wall-second via a counting script: 23.9 / 23.1 / 24.0 / 7.3 Hz, because the simulator was running at only ~0.8 real-time while measuring. `ros2 topic hz` (5 run in parallel): color 17.1, depth 20.2, camera_info 28.2 / 28.1, points 6.8 Hz: UNDER-reads, because `ros2 topic hz` itself deserialises 2.7 MB images in Python (load average ~10). Treat these as a warning, not a result: **the real-time factor with cameras on looked ~0.8-0.95 even with the drone idle** and is the main thing Task 3-F must diagnose (measure with one lightweight subscriber at a time, stamps vs wall time, GPU/CPU load) before changing anything. `sim/tools/topic_rates.py` is the counting script.

### Checked
Contents verified with a subscriber: sizes, encodings, frame ids, camera_info matches Gazebo's, cloud z range 2.5-9.98 m (drone on the ground, level view) with 60 % of points coloured (the rest fall outside the colour image's narrower FOV).

## Task 3-D: static transforms `base_link` -> camera frames (incl. optical frames)
`camera_tf` node (`ares_camera/camera_tf.py`, started by `camera.launch.py`) publishes once on `/tf_static`; every number comes from `sim/camera_spec.yaml` (mount pose, depth/colour offsets) so there is nothing to keep in sync by hand.
```
base_link --(mount: 0.12, 0, 0.045, level)--> camera_link
   camera_link --(depth offset 0)--------> camera_depth_frame  --(optical rot)--> camera_depth_optical_frame
   camera_link --(colour offset 0,-0.015,0)-> camera_color_frame --(optical rot)--> camera_color_optical_frame
```
Frame names follow the real realsense2_camera driver (from memory; the README does not list them, see Task 3-C). `camera_link` sits at the depth sensor origin like the real driver (whose origin is the left IR imager). The 15 mm colour offset is an approximate D435 baseline, not a calibrated value.

### Why optical frames differ from the body frame
Two conventions for "which way is each axis", and each is right for its job:
- **Body frames** (`base_link`, `camera_link`, `*_frame`; ROS REP-103) describe a physical object: **x forward, y left, z up**. This is how a robot/drone is reasoned about (forward speed is +x, yaw is rotation about up).
- **Optical frames** (`*_optical_frame`) describe the image: **z forward out of the lens, x right, y down**. This is the pinhole-camera convention: pixel column u grows to the right (x), pixel row v grows downward (y), and depth is the distance along the viewing axis (z). Intrinsics `K`, depth values, `camera_info` and point clouds are all expressed this way, so `X = (u-cx) Z/fx`, `Y = (v-cy) Z/fy` just works.
Same lens, same position, only the axes are relabelled: optical x = -body y, optical y = -body z, optical z = body x. As roll/pitch/yaw that is (-90 deg, 0, -90 deg), as a quaternion (x,y,z,w) = (-0.5, 0.5, -0.5, 0.5); it is a pure rotation, no translation. Mixing them up is the classic bug: a cloud labelled with a body frame appears rotated 90 deg (forward points shown going "up"). Image headers and the cloud therefore carry the `*_optical_frame`, and TF turns them into `base_link`/world coordinates. (This is also why Gazebo's own depth point cloud, x-forward but labelled optical, was not used, see Task 3-C.)

### Checked (python tf2 listener against the running node)
A point 1 m ahead of the depth lens (optical z = 1) -> `base_link` (1.12, 0, 0.045) = mount + 1 m forward. Optical x = 1 (image right) -> (0.12, -1.0, 0.045): -y = right. Optical y = 1 (image down) -> (0.12, 0, -0.955): -z = down. Colour optical origin -> (0.12, -0.015, 0.045).
Bug found while building it: `geometry_msgs` quaternion/translation fields must be Python floats; integers from yaml (`0`, `1`) crash the node with `Assertion PyFloat_Check(field) failed` (a C-level assertion, not a Python exception), so everything is wrapped in `float()`.

## Task 3-E: see it live: rqt_image_view (colour) + RViz2 (colour image, depth cloud, TF), then fly the square
Files: `sim/ares.rviz` (RViz config; Fixed Frame `base_link`; displays: Grid, TF with names/axes, Image `/camera/camera/color/image_raw`, PointCloud2 `/camera/camera/depth/color/points` coloured RGB8, orbit camera behind the drone; window 1100x820 at x=780), `sim/tools/rqt_view.py` (starts the stock `rqt_image_view` plugin and sizes/places its window 740x480 at the left; WSLg has no xdotool/wmctrl), `sim/tools/xwd_to_png.py` (capture a window with `xwd -id <id> -silent` and convert, so I can look at windows without seeing the screen; ids from `xwininfo -root -tree`), `sim/tools/rtf.py` (average real-time factor over N s).
Run by hand: sim (`MODEL=ares_x500 sim/launch_sim.sh`), `MicroXRCEAgent udp4 -p 8888`, QGC, `ros2 launch ares_camera camera.launch.py`, `python3 sim/tools/rqt_view.py /camera/camera/color/image_raw`, `rviz2 -d ~/ares/sim/ares.rviz`, then the offboard node (Task 3-G wraps all of it). Square used for the camera demo: `-p height:=2.0 -p square_side:=8.0 -p speed:=1.0 -p hover_time:=6.0`.

### Why the demo flies at 2 m, not 5 m
The camera is level and the depth range is 10 m. At 5 m altitude the ground only enters range at the very bottom edge of the frame (vertical depth FOV +-28 deg; ground within 10 m is >=26 deg below horizontal): measured 0.37 % valid depth pixels, an almost empty cloud. At 2 m the ground band 3.8-10 m is in view and the cloud shows a textured ground patch, rocks and Parth. (Colour is fine at any height.) Tilting the camera down would also work but departs from the "level" spec.

### Problems found and fixed during this task (read this)
1. **Visual terrain was ~0.4 m above the collision surface (drone looked "underground")**. Gazebo's renderer normalises a heightmap by the image's ACTUAL min/max pixel (here 1..232), not 0..255, so every height was off (pad at +0.4 m). Found by probing with cameras at several heights. **Fix:** `make_mars_terrain.py` stretches heights (above ground ~15 %, below ~1 %) so the PNG spans exactly 0..255. Verified: the drone's feet now sit on the visible ground (side-on render). The collision mesh is built from the same pixels, so both agree.
2. **rqt colour feed "not updating"** was a hidden window: rqt_image_view reopens as a tiny 200x102 window (saved geometry) that sat BEHIND the large RViz window, and I had also left stale copies open. With `rqt_view.py` the window is 740x480 and updates (about 20 % of pixels change between captures taken 2-3 s apart while flying). RViz's own colour panel also updates.
3. **A dark grey "slab" at the right edge of the colour image = the front-right propeller disc.** The camera was mounted at x = 0.12 m, inside the rotor footprint (rotor discs reach x = 0.31 m). **Fix:** mount moved to x = 0.34 m on a nose bracket (`camera_spec.yaml`, visual-only boom in the model; the bracket's mass is not modelled, the camera's 72 g at 0.34 m shifts the CG ~1 cm forward). 0.0 % grey pixels in all recorded frames over a full square afterwards.
4. **Real-time factor ~0.5 when launched from a shell with ROS 2 sourced.** With ROS sourced, `LD_LIBRARY_PATH`/`GZ_CONFIG_PATH`/`GZ_SIM_RESOURCE_PATH` point `gz` at ROS's VENDORED Gazebo under `/opt/ros/jazzy/opt/gz_*_vendor` instead of the system Gazebo Harmonic install; the sim then ran at RTF 0.51-0.55 with the camera stack on (even with no viewers, and also at times with the cameras off), versus 0.99-1.00 with the system Gazebo (same world, same camera stack, same viewers). Found by diffing `/proc/<pid>/environ` of a slow server against a fast one. **Fix:** `sim/launch_sim.sh` now strips the ROS variables and `/opt/ros` from PATH before starting Gazebo and PX4 (ROS nodes still run with ROS sourced). This is the diagnosis for the "RTF < 0.9" question in Task 3-F. Start order also now: server, then (15 s settle), PX4, then everything else, Gazebo GUI last. (A 15 s settle between server and PX4 turned out not to matter; kept, harmless.)
5. **Gazebo GUI segfaults in the NVIDIA D3D12 driver** (`libnvwgf2umx.so`, "Address not mapped") when it starts at the same time as other GL clients (RViz/rqt) or in a stack with duplicate camera bridges; a crashed GUI plus a duplicate camera stack gave RTF ~0.1. Starting the GUI LAST (after PX4, camera nodes and viewers are up) and with the system Gazebo was stable. Also: always check for duplicate stacks (`ps -eo pid,args | grep -E 'parameter_bridge|camera_shim'`); a missed `kill` left a second bridge+shim running for several runs.
6. `xwd`-based window captures show whatever pixels are on screen, so a covered window captures the covering window; they also come out striped when a window is resizing. Fine for checking, not for pixel-exact analysis.
7. `pkill -f` / `pgrep -f` of my own command line again killed my shell twice (exit 144); use `ps -eo pid,args | grep -E '^ *[0-9]+ <exact start of args>'`.

### Result
Full stack (Gazebo with GUI, XRCE agent, QGC, camera bridge/shim/TF, RViz2, rqt_image_view) with the 2 m square: RTF 1.00 throughout, "Landed and disarmed", PX4 log clean. User confirmed seeing the point cloud; feed/underground issues above were reported by the user and fixed.

## Task 3-F: performance with the camera on and the drone flying the square
Method: `sim/tools/perf_monitor.py N csv` samples once per second for N s while the offboard square runs (2 m height, 8 m sides, 1 m/s, 6 s hover, takeoff to landing ~55 s; 75 s window): RTF from `/world/ares_mars/stats` (delta sim_time / delta real_time per second), per-process CPU (psutil, 100 = one of 20 cores), GPU utilisation and memory (`nvidia-smi`, whole GPU), load average, and camera topic rates. Rates come from RAW (non-deserialising) subscriptions: a normal Python subscriber deserialising 2.7 MB images itself drops frames and under-reads (it showed colour at 19-20 Hz when the true rate was 30). Two rates are reported: per wall-second, and per SIM-second from header stamps (the sensor's real setting). Host: 20 logical CPUs, RTX 3050 Ti (4 GB) through D3D12, Gazebo started by `sim/launch_sim.sh` (ROS-free environment, see Task 3-E problem 4).

### Results (one flight each)
| Configuration | RTF mean / min / p5 | seconds with RTF < 0.9 | colour / depth / cloud Hz (sim time) | CPU % of a core: gz server / px4 / bridge / shim | GPU util mean (max), mem |
|---|---|---|---|---|---|
| **A** cameras idle (bridge + shim stopped, nothing subscribes, so no rendering) | 0.990 / 0.946 / 0.972 | 0 of 53 | n/a | 137 / 51 / - / - (total sampled 201 %) | 33 % (36), 281 MiB |
| **B** cameras on, bridge + shim + TF, no viewers, no Gazebo GUI | 0.979 / 0.746 / 0.936 | 2 of 54 | 29.9 / 29.7 / 9.9 | 152 / 54 / 36 (max 123) / 36 (total 292 %) | 35 % (52), 281 MiB |
| **C** full demo: B + Gazebo GUI + RViz2 (image, cloud, TF) + rqt_image_view | 0.992 / 0.863 / 0.946 | 1 of 53 | 30.0 / 30.0 / 10.0 (wall 30.4 / 30.4 / 10.1) | 179 / 65 / 51 / 46 (+ gz GUI 98, RViz 99, rqt 10; total 566 %) | 36 % (60), 606 MiB |
All streams also published camera_info at 30.0 Hz. Load average 9.8 on 20 cores in C (5.0 in A). QGC ~10 %, XRCE agent ~5 %.

### Reading it
- **Real-time factor stays at ~0.98-0.99 on average in every configuration; it never sat below 0.9.** The only samples under 0.9 are isolated 1-2 s dips (minimum 0.746 in B, 0.863 in C). They are not where the viewers are: B (no viewers) had the worst dip, and the dips fall at different points of the flight in different runs (t = 39-42 s in one C run, ~30 s in another), so they are not tied to a particular view. They coincide with CPU spikes in the bridge (max 123 % in B). With cameras idle (A) there were none. So: camera rendering plus the bridge makes RTF a little noisier; it does not reduce it. **No settings were changed for RTF** (the proposal rule did not trigger). If it ever matters, the options in order of effect: lower colour resolution/rate in `camera_spec.yaml` (colour 1280x720 is the heaviest: 2.7 MB x 30 Hz to the bridge), raise `cloud_decimation` or lower `cloud_rate_hz`, drop the Gazebo GUI, set RViz/the GUI frame-rate limit; the big structural fix was already found in Task 3-E (ROS-free Gazebo launch: RTF 0.5 -> 1.0).
- **Cost of the cameras (A -> B):** gz server +15 CPU points, bridge ~36 + shim ~36, so about +90 points of one core in total, GPU memory 281 MiB shared with the display, GPU utilisation unchanged (~33-35 %, rendering is light at these resolutions).
- **Cost of the viewers (B -> C):** Gazebo GUI and RViz2 each pin about one full core (98-99 %), rqt ~10 %; GPU memory 281 -> 606 MiB; GPU still only ~36 % mean (max 60 %). Total sampled CPU 566 % of a 2000 % machine.
- **Memory:** `free -m` showed ~4-5 GB available throughout (the Gazebo server is ~1.1 GB RSS); the Gazebo GUI leak (Task D problem 2) still applies to long sessions.

### A bug this found and fixed (our own code)
`camera_shim` published `/camera/camera/depth/image_rect_raw` at only 26-27 Hz per sim-second while the bridge delivered 30.0 Hz: it built the point cloud inside the same callback, which blocked the depth conversion so frames were dropped from its input queue. Confirmed by measuring `/ares_gz/depth_metres` (30.0) against the shim output (26.3). Fix: the cloud is built in a worker thread that keeps only the newest depth frame (depth conversion never waits), and the input queue is larger. Also: the 10 Hz cloud gate was time-based and quantised to 7.5 Hz on 33 ms frames; it now counts frames (every 3rd). After the fix: depth 30.0, cloud 10.0 Hz per sim-second.

### Other findings
- ~~"RTF is 0.5-0.8"~~ from Task 3-C was the ROS-vendored Gazebo problem (Task 3-E problem 4), not the cameras.
- `ros2 topic hz` still under-reads image topics (Python deserialisation); use `sim/tools/perf_monitor.py`, or `gz topic -hz` at the Gazebo side.
- The monitor must wait ~3 s for DDS discovery before counting (otherwise a short run reports 0 messages).

## Task 3-G: one-command camera demo `~/ares/run_camera_demo.sh`
```
~/ares/run_camera_demo.sh                                   # default: square, 2 m height, 8 m sides, 1 m/s, 6 s hover
~/ares/run_camera_demo.sh -p mission:=hover -p height:=3.0 -p hover_time:=20.0
GUI=0 ~/ares/run_camera_demo.sh                             # no Gazebo window
VIEWERS=0 ~/ares/run_camera_demo.sh                         # no RViz2 / rqt_image_view
USE_GPU=0 | BUSCH=1 | CLOUD_RATE=10.0 CLOUD_DECIMATION=2     # CPU rendering | Busch start | point-cloud load
```
Anything after the script name is passed to the node as ROS parameters (table in Task D). It sources ROS 2 and the workspace itself, so it works from a brand-new terminal.

Order (each step waits for the previous one): (1) Micro XRCE-DDS Agent; (2) QGroundControl unless already open (PX4 will not arm without a GCS link; one you opened yourself is left alone); (3) `sim/launch_sim.sh` with `MODEL=ares_x500`, no GUI: Mars world, PX4 SITL, waits for "Ready for takeoff" and the `/fmu` topics in ROS 2; (4) `ros2 launch ares_camera camera.launch.py` (bridge + realsense shim + static TF), waits for `/camera/camera/color/image_raw` and the cloud topic; (5) `sim/tools/rqt_view.py` (colour feed, left, 740x480) and `rviz2 -d sim/ares.rviz` (right: depth image, colour image, colour depth cloud, TF; Fixed Frame `base_link`); (6) the Gazebo window LAST (`sim/gz_gui.sh`, ROS-free), then points its camera at the drone (follows from 4 m behind, 2 m above); (7) the `ares_offboard` node (arm, takeoff, hover, square, land), with its log on screen. Logs: `~/ares/logs/camera_demo_{agent,qgc,sim,camera,rqt,rviz,gui,node}.log`.

Stopping: **Ctrl+C once** = the node lands and disarms the drone, then everything is closed. **Ctrl+C twice** = close everything immediately (node exits with code 2, no landing). Ctrl+C during startup = clean shutdown. A QGC it started itself is closed too.

### Tests (all from a bare environment: `env -i` / a pseudo-terminal, nothing sourced, like a new terminal)
| # | Scenario | Result |
|---|----------|--------|
| 1 | Full run, no interruption (`env -i`) | Square flown, "Landed and disarmed", node exit 0, "Clean: nothing left running". All four windows came up (Gazebo, RViz2, rqt, QGC). |
| 2 | Real Ctrl+C keystroke (pty) during square leg 2 | "asking the drone to land" -> landed and disarmed in ~7 s -> node exit 0 -> script exit 0 -> clean. |
| 3 | Ctrl+C right after the simulator starts loading | Clean shutdown, nothing left, exit 1. |
| 4 | Ctrl+C twice in flight (pty, 2 s apart) | "Second stop request: exiting NOW without landing", node exit 2, everything closed, nothing left. |
| 5 | A failed start (camera shim crashed): script waited its 40 s limit, printed the reason, shut everything down cleanly. | (this is how bug 1 below was found) |
Final scripted run with `perf_monitor.py` attached (55 s window): RTF mean 0.975, min 0.936, 0 of 28 samples below 0.9; colour 29.9 / depth 30.0 / camera_info 30.0 Hz and cloud 10.0 Hz per sim-second (wall 30.9 / 30.9 / 31.0 / 10.3); GPU 30 % mean (36 max), 613 MiB; sampled CPU 799 % of 20 cores (gz server 230, px4 120, QGC 91 right after start-up, RViz 99, gz GUI 115, bridge 68, shim 58, rqt 9).
Caveat: "fresh terminal" was emulated with `env -i`/pty; please run it once from a genuinely new terminal window yourself.

### Bugs found while building it (so the team does not repeat them)
1. **`ros2 launch ... cloud_rate_hz:=10` crashed the shim**: a launch argument `10` arrives as an INTEGER and the node had declared a DOUBLE (`InvalidParameterTypeException`, node exit 1; only the log shows it). Fix: the shim declares these parameters with `dynamic_typing=True`, and the script passes `10.0`.
2. **`wait_for` counted loop iterations, not seconds**: each check (`ros2 topic list`, ~2-5 s) made a "40 s" timeout last minutes. It now compares `$SECONDS`.
3. **Testing Ctrl+C**: a process started in the background from a non-interactive shell (or a Python harness launched that way) inherits "SIGINT ignored", and ignored-on-entry signals cannot be trapped, so `kill -INT` and a naive harness do nothing (a real terminal Ctrl+C is fine). The tests above use a pseudo-terminal with `signal.SIGINT` reset to default in the child.
4. **A "leftover processes" false alarm**: an unanchored `pgrep -f` matched the shell running my monitoring command (its text contained `bin/px4`, `parameter_bridge`...). All patterns in the script are anchored to the START of the command line.
5. **rqt window placement**: `rqt_view.py` re-applies its size for the first 15 s (the window appears at a variable time and rqt restores its own saved geometry, which had been 1908x987 and covered RViz).
6. Bash prints "Killed ..." for every group leader the cleanup KILLs; started groups are `disown`ed (except the node, which the script `wait`s on).

## HOW TO RELAUNCH (current: camera demo in the Mars world)
```
~/ares/run_camera_demo.sh
```
(Stop with Ctrl+C: once = land first, twice = quit now.) Options and what it starts: Task 3-G above.
Change the camera or its mount: edit `~/ares/sim/camera_spec.yaml`, run `python3 ~/ares/sim/tools/build_ares_x500.py`, relaunch (Task 3-B). Regenerate the terrain/boulders: `python3 sim/tools/make_mars_terrain.py && python3 sim/tools/build_mars_world.py` (the texture and collision-mesh files are generated and gitignored; `launch_sim.sh` regenerates them if missing).
Before the first run on a new machine: Tasks A-E above (ROS 2 Jazzy, XRCE agent, `colcon build` of `px4_msgs`, `ares_offboard`, `ares_camera` in `~/ares/ros2_ws`), then `python3 ~/ares/sim/tools/make_mars_textures.py`, `make_mars_terrain.py`, `build_mars_world.py`, `build_ares_x500.py`.
Earlier, simpler launchers still work: `~/ares/run_offboard_demo.sh` (stock x500, default world, no camera) and `~/ares/run_sim.sh` (stock simulator + QGC only).

### Unresolved / things to know
- The Gazebo window can still crash in the NVIDIA D3D12 driver on some starts (it is started last on purpose); the demo continues without it, the viewers do not depend on it. Gazebo's GUI also leaks memory over long sessions.
- RViz2 and the Gazebo GUI each use a full core; `GUI=0` / `VIEWERS=0` if the machine is busy.
- The depth image in RViz is drawn with a fixed 0.3-6 m grey scale; pixels with no data (sky, beyond 10 m) are black.
- Not modelled vs the real D435i: IMU, depth noise, IR projector, aligned-depth stream; frame names and depth encoding for the real driver are from memory (Task 3-C).
- A level camera at 5 m sees almost no depth data (Task 3-E), hence the 2 m default height.

## Task 5 pre-check: our camera topics vs the real realsense-ros driver (2026-11-07)
Sources read (branch `ros2-master`, raw.githubusercontent.com/IntelRealSense/realsense-ros/ros2-master/): `README.md`, and in `realsense2_camera/`: `src/base_realsense_node.cpp`, `src/rs_node_setup.cpp`, `src/pointcloud_filter.cpp`, `src/sensor_params.cpp`, `include/constants.h`, `include/base_realsense_node.h`. (Fetched through a fetch agent; one tail section of the README and of base_realsense_node.cpp came back only as a summary and was not relied on.)
Findings, replacing the "from memory" caveat in Task 3-C:
- Topics: defaults `camera_namespace:=camera camera_name:=camera` -> `/camera/camera/color/image_raw`, `color/camera_info`, `depth/image_rect_raw`, `depth/camera_info`, `depth/color/points`, `aligned_depth_to_color/image_raw`, `imu`. **Ours match.**
- Frames: macros build `<camera_name>_<stream>_frame` and `<camera_name>_<stream>_optical_frame`; depth image and cloud use `camera_depth_optical_frame`; colour uses `camera_color_optical_frame`. **Ours match.** (README: `camera_link` = camera_name + `_link`, origin at the left IR sensor.) Not confirmed from source: the STREAM_NAME strings and the default camera_name, so the `depth`/`color` stream words are inferred from the macro pattern.
- Depth encoding: Z16 -> `TYPE_16UC1`, `ROS_DEPTH_SCALE = 0.001` and `fix_depth_scale` convert to millimetres. **Ours match** (16UC1 mm).
- Colour: RGB8 or BGR8 depending on the negotiated format; ours is rgb8.
- Cloud: `xyz` float32 in metres, plus `rgb` when a colour texture is used, frame `camera_depth_optical_frame`, only z>0 points when unordered. **Ours match.**
- Remaining known differences (unchanged): we do not publish `aligned_depth_to_color`, `imu`, `extrinsics/*`, `metadata`. The real IMU frame on the unified `~/imu` topic is `camera_imu_optical_frame`.
Result: no code change needed.

## Task 5, step 1: `ares_msgs` + `ares_bridge` (the only node that talks to PX4)
Docs used: PX4 v1.17 `ros2/user_guide.html` and `ros2/offboard_control.html` (via a fetch agent; the long pages came back mostly as summaries, so the facts below were cross-checked against the px4_msgs v1.17.0 `.msg` files in our workspace and PX4's `dds_topics.yaml`). The v1.17 docs say: PX4 uses NED/FRD "unless explicitly specified", "there is no implicit conversion between frame types", ENU->NED needs a pi/2 rotation about Z then a pi rotation about X, FLU->FRD is a pi rotation about X, offboard needs an `OffboardControlMode` stream of at least ~2 Hz before and during offboard, and Gazebo (via GZBridge) is the single time source for PX4 and ROS 2 in SITL. Not on those pages (taken from `TrajectorySetpoint.msg` in px4_msgs): "setting a value to NaN means the state should not be controlled".

### Concepts
- **Architecture**: `client --/cmd/setpoint_safe--> ares_bridge --/fmu/in/*--> PX4`, and `PX4 --/fmu/out/vehicle_odometry--> ares_bridge --/state/odom--> everyone`. Nothing else may publish to `/fmu/in/*`. A reference governor will later sit between client and bridge (`/cmd/setpoint_raw` -> governor -> `/cmd/setpoint_safe`); not built yet.
- **ENU vs NED (world frames)**: ROS uses ENU (x East, y North, z Up). PX4 uses NED (x North, y East, z Down). Position/velocity: `NED = (n, e, -u)` i.e. swap x and y, flip z. Yaw: ENU yaw is 0 at East, counter-clockwise positive; NED yaw is 0 at North, clockwise positive, so `yaw_ned = pi/2 - yaw_enu` (wrap to -pi..pi).
- **FLU vs FRD (body frames)**: ROS body = Forward-Left-Up, PX4 body = Forward-Right-Down. They differ by a 180 degree turn about the forward axis: `(x, y, z)_FLU = (x, -y, -z)_FRD`. Angular velocity converts the same way.
- **Quaternions**: PX4's `VehicleOdometry.q` is (w, x, y, z), Hamilton, rotating FRD-body vectors into the NED world. ROS wants FLU-body into ENU-world. The bridge builds the rotation matrix `R_enu_flu = R_enu_ned * R_ned_frd * R_frd_flu` (change the world frame on the left, the body frame on the right) and converts back to a quaternion. Unit tests check: level + nose North in PX4 is yaw +90 degrees in ENU; nose-up stays nose-up; yaw sent (ENU->NED) and read back (quaternion) agree.
- **Twist frame**: `nav_msgs/Odometry.twist` is expressed in `child_frame_id` (the body, FLU), not in the world. So the bridge rotates PX4's NED velocity into the body frame. Pose is `odom -> base_link`, ENU.
- **Offboard heartbeat**: PX4 only stays in offboard if it keeps receiving `OffboardControlMode` + a setpoint; the bridge now owns that (20 Hz, steady clock, timestamp 0: lessons of Task D kept).
- **Covariance**: PX4 gives variances only, so the 6x6 matrices are diagonal. Position variance is reordered N,E,D -> E,N,U. Orientation variance (body axes) is copied to roll/pitch/yaw, an approximation (ROS wants it about world axes). Velocity variance is rotated into the body frame (`R^T S R`). Angular-rate covariance is not provided by PX4, so its diagonal is -1 (= unknown). NaN variances become 1e4.

### Files
- `ares_msgs/msg/Setpoint.msg`: header, `active` bitmask (POSITION=1, VELOCITY=2, YAW=4), position (Point), velocity (Vector3), yaw. ENU, frame `odom`. Position+velocity together = velocity feed-forward (not yet flight-tested).
- `ares_bridge/conversions.py` (pure math, no ROS; `enu_setpoint_to_ned()` is THE ONE marked conversion function), `px4_odom.py` (the estimate path, own class; parameter `estimate_source` is the switch for a future estimator), `bridge_node.py` (command path + state machine). Tests: `ares_bridge/tests/test_conversions.py` (15).
- `ares_offboard/square_client.py`: the old mission planner (`trajectory.py` unchanged) as a client that only publishes `/cmd/setpoint_safe`. `offboard_mission.py` was deleted (git history has it); its two converter tests moved to `ares_bridge/tests`. `docs/WRITE_THE_NODE_BY_HAND.md` still describes the old node.
- Both `run_offboard_demo.sh` and `run_camera_demo.sh` now start the bridge (`exit_after_land:=true`) and the client. Ctrl+C stops the client; the bridge sees the setpoints stop and lands (cmd timeout 1 s). A second Ctrl+C quits at once.

### Bridge behaviour
States `WAIT_CMD -> PREFLIGHT -> ARMING -> ACTIVE -> LANDING -> IDLE` published on `/bridge/state` (transient-local). The bridge arms only after the first setpoint arrives (the client chooses when the flight begins) and re-arms only for a new command stream after the old one went silent. Setpoints with NaN in an active field are rejected. SIGINT/SIGTERM on the bridge: land, disarm, exit.

### Bridge test results (stock x500, headless, 2026-11-07)
- Hover (3 m, 6 s): WAIT_CMD -> PREFLIGHT -> ARMING -> ACTIVE in 1.1 s; client stops, "No setpoint for 1.0 s: landing", "Landed and disarmed" 8 s later, bridge exits 0, nothing left running.
- Square (5 m, 8 m sides, 1 m/s; same parameters as Task D): segments takeoff/hover/leg_1..4/settle, then landing took ~10.9 s (Task D: 10.8 s). `/state/odom` (via `scripts/check_bridge_tracking.py`): frames `odom -> base_link`, max z 5.07 m (Task D: 5.04 m), x (East) 0..8.1 m and y (North) 0..8.1 m, East leg first then North as before, yaw within 0.2 rad of the commanded +90 degrees (ENU, facing North) while flying, odom rate ~100 Hz, pos x variance 0.011 m^2. Max horizontal tracking error 1.7 m is the smoothstep profile (peak 1.5 m/s) lagging the setpoint, same flight as before. (The tool's 5 m "height error" is the landing phase, where the last setpoint stays at 5 m while PX4's Land mode descends; not a tracking error.)
- Ctrl+C on `run_offboard_demo.sh` during a hover: client stops, bridge lands in ~10 s, disarms, exits, everything cleaned up.
- Odometry header stamps are PX4's `timestamp_sample`. In this stock x500 world they are epoch-like (1.79e9 s), NOT Gazebo sim seconds, so they will NOT match the camera stamps (sim time since start) as-is. To be checked in the Mars world before Part D relies on one clock; `odom_stamp_source:=ros` is the fallback.
- ~~Not yet tested in flight: VELOCITY / POSITION+VELOCITY setpoints; a second flight with a persistent bridge~~ Tested 2026-11-10, see "Bridge path test" at the end of this file.

## Task 5-A: ground truth `/sim/ground_truth/odom`
Docs used: Gazebo Sim 8 (Harmonic) `OdometryPublisher` source and API page (`raw.githubusercontent.com/gazebosim/gz-sim/gz-sim8/src/systems/odometry_publisher/OdometryPublisher.cc/.hh`, `gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1OdometryPublisher.html`), `ros_gz_bridge` Jazzy README (`.../ros_gz/jazzy/ros_gz_bridge/README.md`). Plugin library name checked on disk (`libgz-sim8-odometry-publisher-system.so`).

### What it is and how it is made
- A Gazebo `OdometryPublisher` plugin inside the generated `ares_x500` model (added by `sim/tools/build_ares_x500.py`): `dimensions 3`, `odom_frame odom`, `robot_base_frame base_link`, 100 Hz in sim time, gz topic `/sim/ground_truth/odom`.
- `sim/sim_bridge.yaml` (generated) bridges it with `ros_gz_bridge` to `nav_msgs/Odometry` `/sim/ground_truth/odom`, plus `/clock`. Start with `ros2 launch ares_virtual_sensors sim_bridges.launch.py` (new package `ares_virtual_sensors`; `run_camera_demo.sh` starts it).
- The bridge copies Gazebo's header data into `frame_id: odom`, `child_frame_id: base_link` (checked by echoing). Pose = the model's WORLD pose from the physics engine: exact, no drift, ENU (Gazebo world x East, y North, z Up), orientation FLU body -> ENU world. No covariance (zeros).
- Gotchas from the source: (1) the twist is finite-differenced from successive poses, smoothed over 10 samples, and expressed in the BODY frame, so truth velocity lags a little. For evaluation prefer differentiating truth positions yourself. (2) The `gaussian_noise` option only perturbs the twist, not the pose; we leave it at 0.
- The truth pose is the Gazebo world pose and `/state/odom` is relative to PX4's start point. They coincide because the drone spawns at the world origin with yaw 0 (checked at rest: x,y within 1 cm, z -0.013 vs -0.020 m). If you ever set `PX4_GZ_MODEL_POSE`, evaluation must subtract the spawn pose.
- Heading: at rest PX4's yaw estimate differs from truth by about -0.1 rad (-5.7 degrees; truth 0.002 rad). This is the EKF's magnetometer-based heading, not a frame bug (the ENU/NED yaw conversion is unit-tested), though I did not isolate the cause further. Worth remembering when you compare estimators.

### One clock: sim time
Measured: Gazebo-origin stamps (truth, cameras) are sim seconds since sim start (e.g. 238.8), while PX4's `timestamp_sample` arrives through the DDS agent as wall-clock epoch (1.79e9). They cannot be compared. Decision: every ROS node in the sim stack runs with `use_sim_time:=true`, `/clock` is bridged from Gazebo, and `ares_bridge` stamps `/state/odom` with the node clock at receipt (`odom_stamp_source:=ros`, default; `px4` keeps the epoch value). Check: truth and `/state/odom` stamps differ by ~4 ms on the sim clock. Limitation: that stamp is the arrival time, a few ms after the estimate's true time. `run_camera_demo.sh` passes `use_sim_time:=true` to the bridge and client (that script's full run with the new bridge step has NOT been re-tested yet).

### `scripts/check_truth_use.sh`
Runs `ros2 topic info -v` on every `/sim/ground_truth/*` topic, prints the subscribing nodes and exits 1 if one does not match the allowlist (`ares_virtual_sensors*`, `virtual_*`, `ares_eval*`, `ares_record*`, `rosbag2_recorder`, `ares_truth_check`). Tested: allowed-only -> PASS (exit 0); adding a node named `evil_estimator` -> FORBIDDEN, FAIL (exit 1); no subscribers -> PASS. Limit: it checks the live graph by node NAME, so it cannot catch a forbidden node that renames itself or one that is not running at the time. Run it after launching the full stack.

## Task 5-B: raw sensors on ROS 2
Details, units, frames and timestamp meaning are in `docs/sensors.md`. Tools: `scripts/sensor_rates.py` (per-topic rate by wall clock and by stamps, max gap, stamp vs sim clock). Docs used: PX4 v1.17 message definitions in px4_msgs (SensorCombined, SensorBaro, VehicleAirData), PX4's `dds_topics.yaml` (what is exported), the SDF of PX4's `x500_base` (noise models).
- IMU `/fmu/out/sensor_combined`: FRD, rad/s and m/s^2, ~100 Hz but **decimated** (8/12 ms spacing, each message is one 4 ms sample), stamps in wall-clock epoch. Gravity at rest reads z = -9.81 (specific force, FRD).
- Barometer: **not exported by PX4 over DDS** (no sensor_baro/vehicle_air_data in dds_topics.yaml, PX4 tree untouched). Bridged the Gazebo air-pressure sensor as `/sim/sensors/air_pressure` (FluidPressure, Pa, 50.0 Hz exactly, sim stamps, sigma 3 Pa).
- Camera IMU: none in our model.
- Found while measuring: ground truth was publishing at 83.3 Hz, not 100 Hz (publish period 10 ms is not a multiple of the 4 ms physics step); set to 250 Hz (every step). The Gazebo IMU message carries world orientation, so it is deliberately not bridged raw.
- Concepts: *specific force* = what an accelerometer measures (acceleration minus gravity), hence -9.81 on z when level in a down-positive frame. *Decimation* = dropping samples; integrating a decimated stream as if contiguous loses rotation.

## Task 5-C: downward rangefinder, plus the full-rate IMU relay decided in 5-B
Docs/sources used: PX4 v1.17 tree files `Tools/simulation/gz/models/x500_lidar_down/model.sdf` and `.../LW20`, `ROMFS/.../airframes/4016_gz_x500_lidar_down`, `src/modules/simulation/gz_bridge/GZBridge.cpp` (the topic it subscribes to and how it fills `distance_sensor`), `src/modules/ekf2/EKF2.cpp` and `params_range_finder.yaml`; Gazebo Harmonic sensors tutorial (gpu_lidar, via fetch agent); `ros_gz_bridge` Jazzy README (`sensor_msgs/Range` <-> `gz.msgs.LaserScan`). PX4 tree not modified.
- PX4 v1.17 **does** ship a downward-lidar x500 (`x500_lidar_down`, airframe 4016). We reused its pattern in `ares_x500` (generated by `sim/tools/build_ares_x500.py` from the new single config `sim/rangefinder_spec.yaml`): 0.1-40 m, 50 Hz, sigma 0.02 m noise (placeholders).
- ROS: `ros_gz_bridge` -> `sensor_msgs/Range` `/sim/sensors/range_down`; static TF `base_link -> rangefinder_link` from the same yaml (launch file computes the orientation). Everything starts with `ros2 launch ares_virtual_sensors sim_bridges.launch.py`.
- PX4: confirmed from the ulog of a real 5 m hover (via `run_camera_demo.sh`, bridge + client): `distance_sensor` 49.8 Hz, min/max 0.1/40, `orientation 25` = DOWNWARD_FACING, and EKF2 fused it (`estimator_aid_src_rng_hgt` fused 99 %). Why orientation matters: EKF2 ignores any distance sensor whose orientation is not `ROTATION_DOWNWARD_FACING`; PX4's gz bridge classifies it from the sensor's world orientation.
- IMU relay: `ares_virtual_sensors/imu_relay` (details in `docs/sensors.md` section 5): `/sim/sensors/imu` 250 Hz, FLU, orientation stripped, accel z +9.80 at rest.
- Measured during the hover with cameras on: stamps are exact (IMU 250.0 Hz, truth 250.0 Hz, range 50.0 Hz, baro 50.0 Hz) but wall-clock rates were only ~64 % of that because the sim ran at real-time factor ~0.64 with the cameras enabled; camera colour came at 14.8 Hz by stamps instead of 30 Hz (frames dropped at the subscriber). Earlier perf work (Task 3-F) found the same kind of load; for datasets we should record with the camera streams off unless they are needed.
- `run_camera_demo.sh` (with the new sim-bridge step and `use_sim_time`) was run end to end once (hover, no GUI/viewers): it took off, hovered, landed and shut down clean, exit 0.

## Task 5 decision: the RealSense depth camera is the height and position sensor (user, 2026-11-07)
- Camera mount changed in the one config, `sim/camera_spec.yaml`: `mount.rpy` is now `[0, 0.7854, 0]` = pitched **down 45 degrees** (positive pitch about y is nose-down in FLU); it was level. `build_ares_x500.py` regenerated the model/bridge; `camera_tf` reads the same yaml, so the TF follows (checked: `base_link -> camera_depth_optical_frame` t = (0.34, 0, 0.045), q = (0.653, -0.653, 0.271, -0.271)).
- Why 45 degrees: one camera does forward-looking visual odometry (features ahead and below) and ground depth for height. Vertical FOV of the depth stream is about 57 degrees, so the image spans roughly 17 to 73 degrees below the horizon: no sky, and the middle ray hits flat ground at `height_of_camera / sin(45 deg)` = 1.41 x height.
- Checked on the pad (drone on the ground): centre-pixel depth 384.5 mm; predicted from the lidar (flat, level) 381 mm. Depth image 848x480 16UC1, 85 % valid pixels. Pixels nearer than the 0.28 m clip are empty (bottom of the image on the pad).
- Consequences to remember: (1) usable height range from the depth camera is about 0.2 m to ~7 m for the middle ray (10 m depth limit x sin 45), against 40 m for the lidar; (2) the bumpy Mars terrain and the tilt mean a flat-ground height model is only approximate; (3) the nose-bracket visual boom in `ares_d435i` is drawn in the camera frame so it tilts with the camera (cosmetic, sits behind the camera, not in view).
- Lidar: kept as in Part C (PX4 still fuses it, no PX4 parameter changed); it becomes the reference height for judging the depth-camera height. Interpreted from the answer "keep a single-point lidar sensor"; tell me if you meant something else.
- Effect on Part D: `/virtual/range` models the DEPTH CAMERA's range to the ground (slant range along the tilted optical axis, depends on height, pitch and roll), not the lidar. `/virtual/vio/odom` is the camera pose (lever arm and the 45-degree rotation from TF).

## Task 5-D: virtual sensors (`ares_virtual_sensors`)
Full reference, defaults and their sources: `docs/sensors.md` section 7. Code: `ares_virtual_sensors/{geometry,models,virtual_sensors_node}.py` (pure math in the first two, 10 unit tests), config `config/virtual_sensors.yaml`, launch `virtual_sensors.launch.py [perfect:=true]`, message `ares_msgs/BaroAltitude`. Evaluation tool: `scripts/check_virtual_sensors.py` (node name `ares_eval_check`, allowed to read truth).
### Concepts
- **White noise vs random walk**: white noise is a new independent error each sample (averages out); a random walk adds an independent step each sample, so the error is the running sum and its spread grows like sqrt(time). VIO drift and baro drift are modelled as random walks.
- **Measurement time vs publication time**: real sensors have latency (processing, transport). The header stamp must say when the world was measured; the message arrives later. The node holds each message in a queue and publishes it `latency` seconds after the stamp, so a delay buffer in an estimator sees realistic ordering.
- **Stereo depth error grows with distance squared**: depth = focal*baseline/disparity, so a fixed disparity error (subpixel RMS) gives `sigma_z = z^2 * sigma_d / (focal*baseline)`.
- **REP-117 range convention**: a `sensor_msgs/Range` outside [min, max] is reported as +inf (too far) or -inf (too near), not dropped.
- **Slant range**: the depth camera measures along its optical axis, tilted 45 degrees down; true height above ground is `range * sin(pitch)` for a level drone, and the node computes the exact ray/terrain intersection from the full attitude and the Mars heightmap.
### Findings
- Gazebo's ground at the pad is 0.24 m below the terrain model's z = 0 (found by comparing the virtual range with Gazebo's own depth image); corrected with `ground.z_offset_m`. The pad rocks and craters are not in the range model (heightmap only).
- Running two node instances (default + perfect) side by side works with ROS remapping and is how the flight was verified; the perfect instance must be named `ares_virtual_sensors*` to pass `check_truth_use.sh`.
- The calibration of the new node stack ran inside `run_camera_demo.sh` with `VIEWERS=0 GUI=0` three times; cleanup was clean each time. Stale `camera_shim`/`camera_tf` processes from my own earlier test blocked one start (the script's guard caught it).

## Task 5-E: flight profiles for estimation (`ares_offboard/profiles.py`, flown by `square_client` through `ares_bridge`)
Code: `profiles.py` (pure, 19 unit tests: continuous, feasible accelerations, shape/duration checks), client `mission:=est_hover | est_square | est_figure8 | est_steps | est_out_and_back` (old `hover`/`square` unchanged). Any parameter can still be overridden with `-p`. `est_*` profiles send velocity feed-forward too (`feedforward:=auto`). Run: `VIEWERS=0 GUI=0 ./run_camera_demo.sh -p mission:=est_figure8`.
### The profiles (all start with a 5 s smooth takeoff; the bridge lands at the end)
| Profile | Motion | Duration |
|---|---|---|
| `est_hover` | 4 m, hold 30 s | 35 s |
| `est_square` | 4 m, 10 m sides at 1.5 m/s, smoothstep legs, constant yaw | 40 s |
| `est_figure8` | 4 m, lemniscate 12 m x 6 m (A = 6 m, period 24 s, 2 loops), amplitude ramps over 5 s at both ends; **yaw turns continuously at 0.26 rad/s (about 15 deg/s, ~1.9 turns) independent of the path** | 59 s |
| `est_steps` | straight up and down through 2, 4, 6, 4, 2 m (8 s holds, 4 s smooth transitions), no horizontal motion | 64 s |
| `est_out_and_back` | 5 m, 50 m **West** at 2 m/s cruise (trapezoid, 0.5 m/s^2), 6 s turn-around (yaw +180 deg), 2 s dwell, 50 m back. West chosen because its terrain varies only 0.9 m over 50 m (East 3 m, North 4.7 m); `heading_deg` changes it | 76 s |
### Which states each profile excites (and what it cannot tell you)
Notation: p position, v velocity, attitude (roll, pitch, yaw), b_g gyro bias, b_a accel bias. Remember that the simulated IMU has **no real bias**, so b_g/b_a only become testable if a bias is injected (not done yet; ask).
- **est_hover**: accelerometer reads only gravity, so roll/pitch are observable and the gyro reads b_g directly (b_g observable). Static ambiguity: a constant horizontal b_a looks exactly like a constant tilt, and z b_a like a gravity-magnitude error, so b_a is NOT separable here. Yaw is invisible to the IMU (only VIO orientation constrains it). Zero velocity makes it the baseline for steady-state covariance, noise levels of range/lidar/VIO, VIO drift over 30 s, and pure IMU dead-reckoning drift (position error grows ~ t^2 from b_a, ~ t^3 from tilt/gyro error).
- **est_square**: horizontal acceleration at the corners (up to ~1 m/s^2) and constant-speed legs: excites v and p, makes the VIO pose update and its **50 ms latency** matter (1.5 m/s x 50 ms = 7.5 cm along-track), and tilts the drone a few degrees, which tilts the camera so the range changes with pitch (range needs attitude). Yaw is held constant, so body x/y stay aligned with East/North and a body-fixed b_a still moves together with a world-fixed tilt error: b_a vs tilt stays only weakly separable.
- **est_figure8 with continuous yaw**: horizontal accelerations in every direction (up to 0.9 m/s^2) while the body keeps turning. A body-fixed b_a rotates in the world frame as yaw turns while a tilt error stays fixed in the world, so **b_a (x, y) separates from tilt/attitude error**. This is the profile for accelerometer bias. It also exercises yaw wrapping (the commanded yaw goes from 1.57 to 13.3 rad, crossing +-pi several times), the camera sweeping in yaw, and VIO yaw drift against a yaw that is otherwise only constrained by VIO.
- **est_steps**: vertical channel only (peak ~0.75 m/s^2 up and down). Separates z b_a from the gravity magnitude (known vertical motion from baro/range/VIO), checks that the lidar (absolute w.r.t. ground, straight down), the depth-camera range (slant) and VIO height agree, and shows the range noise growing with range^2 (2.8 to 8.5 m). The horizontal channels stay at rest, so any horizontal drift in your filter during this profile is cross-coupling from your own equations.
- **est_out_and_back**: long constant-velocity cruise (~21 s each way): the accelerometer carries almost no information during cruise (only gravity), so v and p rely on VIO; VIO drift accumulates over 100 m of travel and ~100 s, and the vehicle returns to the exact start, so the **final position error of your estimate is directly the accumulated drift** (no loop closure to hide it). The 2 m/s cruise makes the 50 ms VIO delay a steady 10 cm lag unless your filter compensates (delay buffer test). Terrain varies 0.9 m, so range-derived height above ground and the start-relative height from VIO/IMU disagree slightly (terrain coupling). The 180 deg turn is a large yaw excursion at one place. In the default config a VIO dropout of 1.5 s fell during the return cruise (3 m of dead reckoning).
### Results (Mars world, camera on, `run_camera_demo.sh`, default + perfect virtual sensors side by side)
- Everything flew, landed and shut down clean (exit 0). Ranges (virtual) stayed between 0.4 and 9.9 m, i.e. inside the 0.28-10 m limits.
- **Figure 8**: x -6.3..6.8 m, y -3.5..3.6 m as designed (A = 6, A/2 = 3); max horizontal tracking error 1.07 m (mean 0.43 m), yaw follows. **Out-and-back**: x -50.28..0.26 m, y within 0.4 m, max height 5.16 m, max horizontal tracking error 0.52 m. **Steps**: max horizontal excursion 0.2 m, max height 6.19 m (6 m commanded; the "height error" numbers printed by `check_bridge_tracking.py` include the landing phase, ignore them).
- The perfect virtual range matched Gazebo's real depth image everywhere: out-and-back mean -0.74 cm, std 0.56 cm, max 4.2 cm over 1781 samples. **This also confirms the -0.24 m ground offset holds over the 50 m route** (terrain up to +0.9 m), not just on the pad.
- Both scheduled VIO dropouts were seen (1.03 s at ~23 s, 1.53 s at ~68 s after the node started; windows are relative to the virtual node's first truth sample, so the timing relative to the flight depends on start order).
### Problems found and fixed in this part
1. **Profile clock was wall time, the sim ran at ~0.65 x real time** with cameras on, so the vehicle saw the profile ~1.5 x too fast and lagged the figure-8 setpoint by up to 4.6 m. The client now times the profile with the ROS clock (= sim time when `use_sim_time:=true`, which the camera demo passes). Max lag fell to 1.07 m. (Without `/clock`, e.g. `run_offboard_demo.sh` in the stock world, it falls back to wall time as before.)
2. **Velocity feed-forward through the bridge (position + velocity together) was never flown before**; the ulog shows PX4 received finite velocity setpoints (peak 2.22 m/s) and tracking improved, so that path now works end to end. The velocity-only mode is still untested.
3. The camera load lowers the real-time factor; datasets should be recorded with the camera streams off unless needed (the virtual sensors need only the camera TF).

## Decision (user, 2026-11-07): no barometer; sensor suite = RealSense, gyro, accelerometer, single-point lidar
Reason: Mars has no usable air pressure. Removed everything barometric that this task added: the `/virtual/baro` output and its YAML block in `ares_virtual_sensors`, the `ares_msgs/BaroAltitude` message, the `/sim/sensors/air_pressure` bridge entry, and the baro parts of `scripts/check_virtual_sensors.py`; docs updated (`docs/sensors.md` section 2, `docs/filter_inputs.md`). Earlier log sections that mention the baro (Task 5-B/5-D) are history and are superseded by this entry. Not removed: the Gazebo air-pressure sensor inside the stock x500 model (PX4 consumes it). Consequence: PX4's EKF2 baseline (`/state/odom`) still has barometric height aiding that the real suite will not have, see "Open question" in `docs/sensors.md`. The node was rebuilt and unit tests pass; a flight with the trimmed node is still to be run (first in Part F).

## Task 5 follow-up (user decisions 2026-11-07): virtual lidar, IMU bias, baro-free PX4 baseline
Details, defaults and sources: `docs/sensors.md` sections 8, 9, 10.
- **`/virtual/lidar`** added to `ares_virtual_sensors` (`lidar:` block; ground model moved to a shared top-level `ground:` block). Verified against Gazebo's own lidar: mean diff 0.01 cm, std 2.01 cm (Gazebo's noise), so mount, beam direction and terrain offset are right.
- **IMU bias** (gyro and accel turn-on bias + random walk) added to `imu_relay`, truth on `/sim/ground_truth/imu_bias` (`ares_msgs/ImuBias`). Defaults are assumptions. The simulator's own IMU white noise cannot be switched off by `perfect:=true` (it lives in the x500 SDF). This makes the bias-separation argument of the figure-8 profile testable.
- **PX4 baseline**: `sim/px4_params.txt` (applied through PX4's shell, tree untouched): `EKF2_BARO_CTRL 0`, `EKF2_RNG_CTRL 2`, `EKF2_HGT_REF 2`. The ulog of a full vertical-steps flight shows baro height fused 0 %, range height 99 %. GNSS (pos, vel, **height**) and magnetometer are still fused (95 % / 94 %): not Mars-valid yet. Note the original default height reference was GNSS (1), not the baro (0).
- Flight test (`est_steps`, Mars world, default + perfect sensors): flew and landed clean (exit 0), horizontal excursion 0.24 m, max z 6.20 m; depth range vs Gazebo depth image mean -0.6 cm, std 0.23 cm; relay exactness 8.9e-16.
- Not re-run after these changes: `scripts/check_truth_use.sh` (new truth topics `/sim/ground_truth/imu_raw` and `/imu_bias`; allowed readers are the relay and `ares_eval*`/recorders).
- Concept: **turn-on bias vs in-run drift**: a MEMS sensor has a constant offset that is different every power-up (turn-on bias) plus a slow wander while running (modelled as a random walk). A filter estimates the sum as one bias state.

## Task 5 follow-up: fully Mars-valid PX4 baseline (user "yes", 2026-11-07)
- New: `ares_bridge/vio_forward.py` + node parameter `forward_vio` (publishes the camera->base_link moved, NED/FRD-converted VIO to `/fmu/in/vehicle_visual_odometry`; still the only node publishing to `/fmu/in`), `conversions.position_enu_to_ned` / `quat_px4_from_enu_flu` (2 new tests, 17 pass), `sim/px4_params_mars.txt` and `px4_params_partial.txt` (the earlier `px4_params.txt` renamed), `BASELINE=mars|partial` in `run_camera_demo.sh`, which now also starts the virtual sensors before the bridge (PX4 needs the VIO to initialise). Docs: `docs/sensors.md` section 10.
- Result: PX4 flew est_square on VIO + lidar + IMU only, ulog flags: baro 0 %, GNSS 0 %, mag 0 %, EV pos/yaw 96 %, range height 94 %. Estimate vs truth: RMS 0.357 m, yaw RMS 0.43 deg. Virtual lidar matched Gazebo's (std 2.00 cm).
- Concept: **external vision (EV) fusion**: PX4's EKF2 can take a position/orientation measurement from outside (here the VIO) in place of GNSS and magnetometer; it needs the measurement's delay (`EKF2_EV_DELAY`) and a frame it can align to. **The flight follows the sensor it trusts**: with VIO as the only horizontal reference, the vehicle's real path inherits the VIO drift.
- Not done: `check_truth_use.sh` re-run with the full stack; a long VIO dropout test; the second scheduled dropout (70 s) was not reached.

## Task 5-F: datasets (`scripts/record_dataset.sh`, `scripts/export_npz.py`, `scripts/validate_dataset.py`, `ekf_lab/`)
Docs: `datasets/README.md` (generated from the exporter's schema: every array, conventions, quirks, the PX4 baseline table). Output: ten runs, `~/ares/datasets/{hover,square,figure8,steps,out_and_back}_{perfect,noisy}.npz` plus raw bag (mcap) and PX4 ulog in `datasets/raw/<run>/` (git-ignored; README is tracked). Each run: fresh sim, `run_camera_demo.sh` with `CAMERA=0 BASELINE=mars RECORD_DIR=...`, `ros2 bag record --use-sim-time` of `scripts/dataset_topics.txt` (no camera images, no barometer), ulog copied at shutdown, exporter writes one npz with every topic as its own time-stamped arrays (no resampling) plus selected ulog topics (innovations, test ratios, aiding sources) and `meta_json`. About 3 minutes per run. `ekf_lab/dataset.py` (loader + replay in arrival order) and `ekf_lab/metrics.py` (RMSE, yaw error, NEES) are the evaluation side; `ekf_lab/filters/` is yours and does not exist yet.
### Results
- All ten runs pass `validate_dataset.py` (flight lengths 35/40/59/64/76 s match the profiles; IMU 250 Hz, truth 250 Hz, lidar 50 Hz, depth range 30 Hz; VIO latency 53 ms noisy / 7 ms perfect; noisy runs have IMU bias and 2 VIO dropouts, perfect runs none; PX4 had exactly one visual-odometry source; baro/GNSS/mag fusion 0 %).
- PX4 baseline (VIO + lidar + IMU only): noisy 0.09-0.14 m horizontal RMS, perfect 0.006-0.033 m, yaw 0.1-0.6 deg (table in `datasets/README.md`).
### Problems found and fixed (read this)
1. **GROUND TRUTH WAS REACHING PX4** (the most important one). PX4's `gz_bridge` subscribes to `/model/<name>/odometry_with_covariance` and turns it into `vehicle_visual_odometry`; the OdometryPublisher plugin from Task 5-A publishes that very topic by default, so once external vision was enabled EKF2 fused truth, not the VIO. Found because PX4's error vs truth in a noisy hover (6 mm) was smaller than the noisy VIO's own error (12 cm). Fixed by renaming the plugin's covariance topic; guarded by the ulog check (exactly one visual-odometry publisher). The first batch of datasets (and the first Mars-baseline numbers in `docs/sensors.md`) were discarded and re-recorded. Lesson: `check_truth_use.sh` only sees ROS; PX4 and Gazebo have their own channels.
2. **PX4 was never "ready" without the VIO.** Once truth stopped leaking, "Preflight Fail: ekf2 missing data" persisted because the script started the virtual sensors and the VIO-forwarding bridge only after waiting for PX4. `run_camera_demo.sh` now starts virtual sensors and the bridge first, then waits for "Ready for takeoff".
3. **Client profile clock race**: with `use_sim_time`, the client read ROS time 0 before the first `/clock` message and the profile jumped to its end (one run took off and landed within a second). The client now waits for a valid clock. `validate_dataset.py` catches this class of failure (flight length vs profile length).
4. **Dropout windows** were measured from the virtual-sensor node start (35+ s before takeoff, so random relative to the flight); now from takeoff start (bridge ACTIVE): 12-13 s and 40-41.5 s.
5. **Perfect runs used a 50 ms EV delay** although the perfect VIO is only ~6 ms late; they now use `sim/px4_params_mars_perfect.txt` (6 ms).
6. PX4's z with a lidar height reference is height above terrain (offset ~+0.36 m vs truth, terrain-following over uneven ground): documented in the README, not a bug.
- Concepts: **ROS time vs wall time** (a node on sim time has clock 0 until /clock arrives); **data leakage** (any path from truth into a component that must not know it, including simulator-internal ones); **idle/ready gating** (a flight controller reports ready only when its estimator has an aiding source).
- Not done: watching a profile fly (needs you), `check_truth_use.sh` re-run with the full stack, velocity-only setpoints.

## Bridge path test (2026-11-10): VELOCITY-only setpoints and re-arm on a persistent bridge
- New: `scripts/test_bridge_paths.py` (a mission client that talks only to `/cmd/setpoint_safe`, reads `/state/odom` and `/bridge/state`, uses no truth). Flight 1: takeoff (POSITION) -> hold -> 6 s of pure VELOCITY 1 m/s East -> VELOCITY zero. Silent gap: the bridge must go LANDING -> IDLE -> WAIT_CMD. Flight 2 on the SAME bridge: must re-arm, takeoff, POSITION+VELOCITY feed-forward move 3 m East, hold, land. 11 checks, exit code 0 = all pass.
- `run_camera_demo.sh` got two env switches for it: `CLIENT_EXE=<path>` (run another client instead of `square_client`) and `EXIT_AFTER_LAND=false` (bridge stays alive after landing; the script stops it after the client ends). Run:
  `CLIENT_EXE=$HOME/ares/scripts/test_bridge_paths.py EXIT_AFTER_LAND=false CAMERA=0 VIEWERS=0 GUI=0 ./run_camera_demo.sh -p scenario:=paths`
- Result: **11/11 PASS** (Mars baseline, noisy virtual sensors). Pure VELOCITY: mean velocity (1.00, 0.01, -0.03) m/s, distance 5.37 m, stopped (0.03 m/s). Re-arm: LANDING -> IDLE -> WAIT_CMD -> PREFLIGHT -> ARMING -> ACTIVE, second takeoff max height 1.98 m, POSITION+VELOCITY final error (E,N) = (-0.01, -0.01) m, height 1.96 vs 2.0 m. Landing took about 9 s each time.
- **Observation, not a failure:** in pure VELOCITY mode the height settled at 2.59..2.74 m while 3.0 m had been commanded by position before (0.26..0.41 m low; the check allows 0.5 m). Velocity-only setpoints give PX4 no height target (z velocity 0 = "hold the current climb rate"), so any sag is not corrected. Do not use VELOCITY-only for tasks that need an exact height; send POSITION too (feed-forward mode).
- **Bug found and fixed (launcher): EKF2 never restarted.** `sim/px4_params_*.txt` end with `ekf2 stop` / `ekf2 start`, typed into PX4's shell back to back. PX4 answered `ERROR [px4_work_queue] wq:INS0 not available / init failed`, EKF2 stayed dead and PX4 reported `Preflight Fail: ekf2 missing data` forever, so `run_camera_demo.sh` timed out after 150 s with "PX4 'Ready for takeoff'". It looked like a VIO or QGC problem: a probe showed the VIO reaching PX4 at 30 Hz with the TF fine, and QGC connected. Fix: `sim/px4_param_feed.sh` types the file line by line with a 3 s pause after `ekf2 stop`. It failed 2 of 2 runs before the fix, so the old dataset runs probably got lucky on timing. Check: after launch, `grep wq:INS0 logs/camera_demo_sim.log` must find nothing.
- Pitfall repeated: `pkill -f 'QGroundControl'` in my own shell command killed my shell (exit 144). Use anchored patterns or `pkill -x`.

## Real VIO: OpenVINS (2026-11-10)
Goal: replace the emulated `/virtual/vio/odom` with visual-inertial odometry computed from the RENDERED camera images + IMU, portable to a Jetson-class computer (user: "something we can use on our Jetson Nano"; board not decided, so CPU-only OpenVINS, mono + IMU, half-resolution images, 150 tracked points, 9 clones).
- **Pieces**: OpenVINS cloned to `src_deps/open_vins`, built in its OWN workspace `~/ares/ov_ws` (`colcon build --packages-select ov_init ov_msckf` etc., `MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 --parallel-workers 1`; the default parallelism got `cc1plus` OOM-killed on 8 GB). Needs `libceres-dev`. Local patches in `sim/openvins/ares_openvins.patch` (apply with `git apply` in `src_deps/open_vins`): (1) Jazzy renamed headers (`image_transport.hpp`, `cv_bridge.hpp`, `tf2_geometry_msgs.hpp`); (2) one line in `VioManager.cpp`: a ZUPT update now also sets `timelastupdate` (see below).
- **Config**: `sim/tools/make_openvins_config.py` GENERATES `sim/openvins/kalibr_imucam_chain.yaml` (camera intrinsics from the FOV, T_cam_imu from `camera_spec.yaml`: colour optical frame, pitched 45 deg down, 0.34 m ahead) and `kalibr_imu_chain.yaml` (noise densities from the SDF sigmas at 250 Hz, white noise x2, random walks from `imu_relay`). `sim/openvins/estimator_config.yaml` is hand-written.
- **Package `ares_vio`** (`ros2_ws/src/ares_vio`): `launch/openvins.launch.py` runs `run_subscribe_msckf` (topics REMAPPED: `/imu0 -> /sim/sensors/imu`, `/cam0/image_raw -> /camera/camera/color/image_raw`) plus `ov_adapter`, which republishes `/ov_msckf/odomimu` as `/vio/odom` (frame `vio_odom`, child `base_link`, so the bridge's TF lookup is the identity), floors the variances, DROPS non-finite or over-uncertain poses, and rate-limits to 30 Hz. No ground truth anywhere.
- **Launcher**: `VIO=openvins ./run_camera_demo.sh ...` (default `VIO=virtual`). It forces the camera bridge on with `publish_cloud:=false` (colour image only), starts OpenVINS, waits for the first `/vio/odom` (`VIO_WAIT` seconds, default 120) and starts the bridge with `vio_topic:=/vio/odom`.
- **Evaluation**: `scripts/eval_vio.py` (node `ares_eval_vio`, on the truth allowlist) scores rate, latency and error against truth (start-aligned and best-fit).
- **Bugs found (read these)**:
  1. `ParameterAlreadyDeclaredException: 'topic_imu'`: the OpenVINS node auto-declares launch parameters and then declares the topic names itself. Use remappings, not parameters.
  2. **Startup deadlock #1**: by default OpenVINS waits for a "jerk" (motion) to initialise, but PX4 is not ready for takeoff until it has a VIO. Fix: `try_zupt: true` makes it initialise at rest (`wait_for_jerk = (updaterZUPT == nullptr)`), `zupt_only_at_beginning: true`.
  3. **Startup deadlock #2** (inside OpenVINS): `initialized()` needs `timelastupdate != -1`, which is only set by a normal visual update, never by a ZUPT; so it initialised ("successful initialization" in its log) but published NOTHING until the vehicle moved. Fixed by the one-line patch above.
  4. The adapter initially forwarded the IMU-propagated state at 250 Hz. Those poses are almost perfectly correlated; EKF2 would treat them as independent. Now 30 Hz.
  5. My first evaluation aligned the frames with a yaw fitted from the first 3 s of POSITIONS; the vehicle only climbs in that time, so the fit was garbage (12 m "RMS"). Now the yaw offset is truth heading minus estimated heading at the start.
- **Frame note**: OpenVINS' global frame has its own heading (yaw offset ~ +-90 deg to the sim's ENU here); PX4 then works in that frame (EV yaw fusion), so `/state/odom` is in the VIO frame, not the truth frame. Evaluation tools must align; flight code does not care.
- **Results**: see the table at the end of this section.
### Results (Mars world, VIO=openvins, BASELINE=mars, 2026-11-10; all flights landed clean, exit 0)
Horizontal error vs truth after start-alignment (yaw from the heading at the start, translation from the start position). `scripts/eval_vio.py`.
| profile | VIO horiz RMS / max / final | PX4 EKF2 horiz RMS / max | VIO rate, latency |
|---|---|---|---|
| est_hover (35 s) | 0.023 / 0.040 / 0.026 m (little motion: weak test) | 0.037 / 0.120 m | 30 Hz after rate limit (250 Hz before), 2 ms |
| est_square (40 s) | best-fit 0.029 / 0.050 m (start-aligned number invalid: first tool version) | not re-scored | 27.8 Hz, 2 ms |
| est_figure8 (59 s) | **0.082 / 0.173 / 0.116 m** (best fit 0.058 m) | **0.126 / 0.262 m** | 27.8 Hz, 2 ms |
- Yaw offset between the OpenVINS frame and the sim ENU frame: 90.0-90.1 deg in every run (its init heading), vertical VIO error 1-2 cm.
- Comparison: the EMULATED noisy VIO gave PX4 a horizontal RMS of 0.140 m on the same figure-8 (`datasets/README.md`); real OpenVINS gives 0.126 m, so the emulator's drift/noise settings are about right for CLEAN sim images (its drift model, 2 cm/sqrt(s), is, if anything, pessimistic over 60 s).
- OpenVINS' estimated gyro bias at initialisation (0.0045, -0.0006, -0.0055 rad/s) matches the turn-on bias injected by `imu_relay` (about 0.005, 0, -0.006).
- **Caveats (do not over-read these numbers)**: the rendered images are clean (no motion blur, no exposure or lighting changes, no rolling shutter, perfect calibration and time sync), so real hardware will drift more. Only 35-60 s flights. **Compute was NOT measured**: the sim, PX4 and OpenVINS shared this 20-core PC (load ~5.6); OpenVINS' own per-frame time was 3-7 ms (its `[TIME]` log lines) at half resolution, but a Jetson CPU is several times slower, so the Jetson budget still has to be measured on the board. The "latency 2 ms" is receive-time minus stamp of a pose propagated to IMU time; it does NOT include the age of the visual information, so `EKF2_EV_DELAY` was first left at the emulator's 50 ms; changed afterwards, see the follow-up below.
- Not done yet: VIO dropout / featureless-ground tests, est_steps and est_out_and_back, recording OpenVINS runs into `datasets/`, `check_truth_use.sh` re-run for the whole stack, the unit test for `ov_adapter`.

### Follow-up: EKF2_EV_DELAY and compute (2026-11-10)
- **`EKF2_EV_DELAY` 50 -> 5 ms for the real VIO** (`sim/px4_params_mars_openvins.txt`, picked automatically by `VIO=openvins` unless `PX4_PARAMS_FILE` is set). Reason: OpenVINS publishes its state propagated to IMU time, so the pose is almost current (receive minus stamp = 2 ms); 50 ms was the emulator's latency. Confirmed in the PX4 console that 5 was applied.
- **Figure-8, three runs, horizontal RMS vs truth (start-aligned)**:
  | run | EV_DELAY | VIO | PX4 EKF2 | PX4 minus VIO |
  |---|---|---|---|---|
  | 1 | 50 ms | 0.082 m | 0.126 m | +0.044 m |
  | 2 | 5 ms | 0.079 m | 0.082 m | +0.003 m |
  | 3 | 5 ms | 0.053 m | 0.056 m | +0.003 m |
  **How to read it**: the VIO's own error varies by a factor of 1.5 between identical runs (0.053 to 0.082 m; threading and timing are not deterministic), and PX4's error follows it. So the absolute PX4 numbers cannot rank the two delays. The last column can: with 50 ms PX4 was worse than the VIO it was fed by 4.4 cm, with 5 ms it matches it (0.3 cm), twice. That is consistent with 5 ms being right, but it is 3 runs, not a sweep; a delay sweep (0, 5, 20, 50 ms) with several flights each would settle it.
- **OpenVINS compute on this PC (figure-8, 640x360, 150 points)**: per frame (its own `[TIME]` lines, 1744 frames) mean 10.3 ms, median 11.1, p95 15.7, p99 18.4, max 38.6; 0.3 % of frames took longer than the 33 ms camera period. Process: 0.41 cores mean, 0.50 max (1 Hz samples), RSS 243 MiB, 39 threads. Sampler lesson: `pgrep -x` cannot match names longer than 15 characters (Linux truncates `comm`).
- **Jetson, ESTIMATE only (not measured)**: this PC core is several times faster than an original Jetson Nano's Cortex-A57, so ~3-5x would put the frame time at 30-50 ms, i.e. NOT real time at 30 Hz with these settings (needs lower frame rate, fewer points or a smaller image); an Orin Nano (Cortex-A78AE) should have margin. Measure on the board before relying on either statement.

## Promo clip: orbit Parth and record the POV (2026-11-18)
- **Run**: `~/ares/run_orbit_video.sh` (extra `-p name:=value` go to the mission client; `OUT=`, `FPS=`, `TAIL=`, `GUI=1`, `VIEWERS=1`). Writes `~/ares/videos/orbit_<time>.mp4` (`videos/` is git-ignored).
- **Pieces**: new `orbit` profile in `ares_offboard/profiles.py` (takeoff facing Parth, hover, approach, `loops` laps at radius `radius`, return, settle; nose always on the centre; velocity feed-forward on like the est_* profiles) with params `center_e center_n radius direction loops height cruise_speed accel`; `scripts/record_pov.py` (ROS 2 node, colour image -> H.264 mp4 on sim time; starts when the bridge is ACTIVE, stops at LANDING + `--tail`); `run_orbit_video.sh` starts the recorder, then `run_camera_demo.sh -p mission:=orbit` with GUI/viewers off.
- **Defaults**: Parth at (4.8, 1.4) m from the takeoff point, radius 5 m (the pad is on the circle, so it lands where it started), height 5.5 m (the camera is 45 deg nose-down: head at ~39 deg and feet at ~50 deg below horizontal, i.e. a 1.8 m person mid-frame), 1.5 m/s (centripetal 0.45 m/s^2), about 37 s total.
- **Tests**: `ares_offboard/tests/test_profiles.py` (radius, height and nose-on-centre at every orbit sample, one lap = 2*pi of yaw, direction, validation).
- **Gotcha**: system OpenCV needs `PYTHONNOUSERSITE=1` (pip numpy 2 in `~/.local` breaks it); the wrapper sets it.

## Delivery video: medpack from the base to Parth, Parth in a medical emergency (2026-11-18)
- **Run**: `~/ares/run_delivery_video.sh` (extra `-p name:=value` go to the mission client; `OUT=<prefix>`, `FPS`, `TAIL`, `GUI=1`, `VIEWERS=1`; GPU on by default). Writes `<prefix>_pov.mp4` (drone camera) and `<prefix>_chase.mp4` (third-person camera) in `~/ares/videos/`. Frame rate is low on this PC (~10 fps of sim time); both clips are paced on sim time so they play at real speed and can be sped up.
- **Story / flight** (`delivery` profile in `ares_offboard/profiles.py`, about 70 s): `alert` (on the pad, Parth starts convulsing) -> `takeoff` -> `to_depot` (WSW, 12 m) -> `align` (turn to face Parth) -> `descend` -> `grab` -> `lift` -> `to_parth` -> `lower` -> `release` -> `climb` / `return` -> `settle` (bridge lands on the pad). The mission client now publishes the segment name on `/mission/segment` (5 Hz).
- **World** (`sim/worlds/ares_mars.sdf`): base pad (visual only) + hut + antenna at the takeoff point; depot at (-11, -5) with a 0.45 m pedestal, orange marker and a cargo container; `sim/models/medpack` (0.16x0.24x0.10 m, 0.3 kg, red cross) on the pedestal as `medpack_depot`. Parth is now a KINEMATIC model (was static) so he can be moved.
- **Payload** (`sim/tools/payload_actor.py`, started by `sim/tools/delivery_support.sh` through the new `EXTRA_CMD` hook of `run_camera_demo.sh`): KINEMATIC carry, not a physical weld (see the bug list). At `grab` the actor removes `medpack_depot` and spawns a kinematic copy `medpack_carried` at the same world pose, freezes the pack's pose in the drone frame, and from then on moves it with `set_pose` at 30 Hz (sim time) from the drone's pose (`/sim/ground_truth/odom` as a GAZEBO topic: the actor is part of the simulated world and feeds nothing to the vehicle). At `release` the carried copy is replaced by a normal dynamic `medpack_dropped` at its last pose, so it really falls 0.25 m and lands. The pack never loads the drone. It hangs 0.25 m BEHIND `base_link` (clear of the skids, rotors and the downward lidar beam), so the drone hovers 0.25 m ahead of the pack at the pickup; the depot pedestal is a 0.15 m-radius cylinder so the beam, 0.25 m from its axis, lands on the ground. Honest limitation: the pack's weight is not simulated while carried.
- **Emergency**: from `alert` Parth twitches (jerky 12 Hz sample-and-hold target, roll/pitch/yaw jitter, hops, slow stagger) ramping up over 2 s; 1 s after the release it fades out over 3 s and he stands still again.
- **Chase camera**: `chase` section of `sim/camera_spec.yaml` -> a second camera link fixed to `base_link` in the generated `ares_x500` model (3.2 m behind, 1.4 m above, 0.45 rad down). It is bridged to ROS (`/chase/image_raw`) only by `sim/delivery_bridge.yaml`, so ordinary runs do not render it. `scripts/record_pov.py --topic /chase/image_raw` records it.
- **Bugs found (read these)**: (1) gz-transport Python `request()` holds the GIL while it waits, so with Python subscriber callbacks running every service call hit its timeout although the server executed it: service calls now live in a worker process without subscriptions. (2) Calling a service from inside a subscriber callback blocks the transport thread: callbacks only queue events now. (3) PHYSICAL WELD ABANDONED after three failed full flights with Gazebo's `DetachableJoint` (this version has no attach topic: it welds as soon as the child model exists, so the pack is spawned at pickup). (3a) Plugin on the payload: the physics made the pack the root of the assembly and the drone could not climb (PX4 ulog: position stuck at 0.3 m for 16 s while the setpoint was 3.6 m). (3b) Plugin in the drone model (drone = parent): the drone flipped and flew off after the lift; first suspect was the 1.6 N*m pitch torque of a 0.5 kg pack 0.32 m behind the centre (rear rotors would need ~8.7 N; the x500 motors max out at 8.55 N), so the pack was shrunk to 0.3 kg and moved to 0.14 m. (3c) Same again: the chase footage shows the pack ending up metres from the drone at the moment the weld formed, i.e. the weld did not keep the relative pose, and the drone was thrown. Not debugged further; the kinematic carry above replaced it. (3d) FOURTH FLIGHT (kinematic carry) FAILED BEFORE THE GRAB, and it was the geometry, not the carry: with the pack 0.14 m behind the drone the downward lidar beam landed on the 0.4 m-wide pedestal top (0.45 m above the ground): ulog `distance_sensor` read 0.3 m at a true height of 0.7 m, PX4 thought it was lower, the drone sank onto the pedestal, knocked the pack off and lost control. (The earlier flights hovered fine because the pack was 0.32 m behind, so the beam missed the pedestal.) Fix: pedestal = 0.15 m-radius cylinder, pack 0.25 m behind the drone. Lesson: when a flight misbehaves, read the PX4 ulog (pyulog) and the chase footage frame by frame before changing parameters. (4) `pkill -f` patterns match the command line of the shell that runs them (this killed my own tool shell once): anchor patterns with `^`. (5) `pkill` did not stop a hung `gz sim` server; a second server on the same world gave nonsense results (use `kill -9` and check `pgrep`).
- **Tests**: `ares_offboard/tests/test_profiles.py` (segment order, grab and drop geometry, nose on Parth, return over the pad, validation). Physics test of the actor on a bare Gazebo server with a dummy drone: the pack follows a teleported drone at a fixed relative pose, and at the release the carried copy is replaced by a dynamic one that falls and rests on the ground (the quaternion carry math is also checked offline).
- **Result (fifth full flight, 2026-11-19, exit 0, VIO=virtual, GPU on)**: all 15 segments ran in order, ~74 s of sim time per video (recorded at ~10 camera frames per sim second, repeated to 30 fps). PX4 tracked the setpoints within 1 m everywhere (mostly < 0.2 m, peaks 0.5-0.9 m during the 1.6 m/s legs), the lidar agreed with the estimated height (0.57 m vs 0.72 m at the pickup, because the beam is 0.1 m clear of the pedestal), the pack was dropped at 2.3 m from Parth and 0.26 m above the ground, and the drone landed on the pad. Chase video: alert on the pad, takeoff, hover over the pedestal, pickup, carry, lowering, release, return. POV video: the camera is bolted 45 deg nose-down, so it mostly shows ground and only briefly Parth; the chase video is the one that tells the story.
- **Not simulated**: the pack's weight while carried (kinematic carry); rotor wash on the pack or on Parth; Parth's motion is a scripted tremor, not an animated character.

## Sales-pitch montage (2026-11-20)
- **Run**: `PYTHONNOUSERSITE=1 python3 ~/ares/scripts/make_montage.py [-o file.mp4]` -> `~/ares/videos/ares_montage_30s.mp4` (1280x720, exactly 900 frames = 30.00 s at 30 fps, H.264, about 40 s of work). Sources: `videos/orbit_test.mp4`, `delivery_test_chase.mp4`, `delivery_test_pov.mp4` (keep them; edit `SHOTS` at the top of the script to re-cut).
- **Cut** (9 shots, 12-frame dissolves, 12-frame fades in/out): takeoff from the base (chase) -> orbit around the astronaut (POV, x5.4) -> flight out to the depot (chase) -> descent to the depot (POV) -> pickup and lift-off (chase) -> carrying the medpack (chase) -> approaching the patient (POV) -> lowering and releasing (chase) -> return to the base (chase). Slow push-in on every shot.
- **Why it is smooth**: the sim cameras deliver only ~7-10 real frames per sim second and the recorder repeats them to 30 fps, so a plain speed-up stutters. The script drops the repeated frames, then makes every output frame from the two nearest real frames by motion-compensated interpolation (DIS optical flow, warp both frames along the flow, blend). Result: 1 repeated frame in 899 (the raw clips repeat 2 of every 3).
- **Problems found and fixed while making it** (read these): (1) a plain cross-blend of neighbouring real frames ghosted (two astronauts): the chase camera is rigidly fixed to the drone, so a few degrees of tilt shift the image by dozens of pixels; blending needs motion compensation. (2) Dissolving between two shots that both show the same subject large also looks like a double exposure: start the next shot on a different view. (3) The rigid chase camera shows the horizon tilting hard when the drone brakes or lifts off; shots were cut to end before the worst of it (the takeoff lurch at ~2.4-3 s is left in as it reads as energy).
- **Limits**: sources are 720p renders of a simulator with ~10 real fps, so close inspection of fast motion shows interpolation softness; the POV camera is 45 deg nose-down (mostly ground); no text, music or logo (add those in your editor).

