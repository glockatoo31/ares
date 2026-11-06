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

## How to relaunch
Close any old sim first (`shutdown` at pxh>, then close Gazebo). If PX4 says "server already running for instance 0", an old `px4` process is still alive: find it with `pgrep -a px4` and `kill` it. Then:
```
~/ares/run_sim.sh
```
Starts QGC (if not running) and PX4 + Gazebo x500; you get the `pxh>` console. Defaults to GPU rendering. Options: `USE_GPU=0` (CPU), `HEADLESS=1`, `BUSCH=1` (see script header).
Console flight: `commander takeoff`, `commander land`. In QGC: Takeoff -> Hold -> Land.
Stop: type `shutdown` at `pxh>`.
