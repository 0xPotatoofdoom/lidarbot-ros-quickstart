# 11. Modes, the control page and the display

Once the rover runs its own stack on the Orange Pi ([10](10-onboard-computer.md)), everything
below runs on the Pi as systemd services, installed by `onboard/install.sh`. They're all
`PartOf=rover-stack`, so restarting the stack restarts them too.

| Service | What it does |
|---|---|
| `rover-stack` | micro-ROS agent (USB serial to the base board), EKF, the rover's launch file |
| `battery-watch` | halts the Pi on a critical pack, the main switch off, or a silent board ([10](10-onboard-computer.md#power-the-pi-runs-from-the-pack)) |
| `rover-display` | the round GC9A01 display: compass, battery, current mode, the mode menu |
| `rover-watchdog` | restarts the stack or a deaf service when its links stop; warns about gyro drift |
| `rover-modes` | the mode manager: the gamepad menu and `/rover_cmd` |
| `rover-web` | the control page for a phone or tablet |

## Modes

Pick one from the gamepad menu or the control page. The mode manager
(`onboard/mode_manager.py`) runs each one as a child process from `~/lidarbot/tools`. Only one
runs at a time.

| Mode | What it does |
|---|---|
| EXPLORE | starts slam_toolbox if needed, runs `tools/frontier_explore.py` (two revisit passes), saves the map as `maps/auto_<date>_<time>` |
| PATROL | drives the map's waypoints over and over and records a sensor log (`/scan`, `/odom`, `/imu`, `/tf`, battery, `/joy`; mcap with zstd in 2-minute files) plus stills |
| MANUAL | the left stick drives without holding L1 (R1 for fast), the right stick aims the camera; a lidar guard stops it driving into what it can see |
| GO HOME | follows the taught route home (`tools/home_route.py go`) |
| TEACH HOME | records a new route while you drive to the home spot (`tools/home_route.py teach`) |
| STOP | stops whatever is running |

**Gamepad:** START opens or closes the menu, the D-pad moves through it, CROSS runs the selected
mode, CIRCLE closes the menu or stops the running mode. **L1 always wins:** holding the drive
deadman stops any autonomous mode. The firmware stops the wheels 0.5 s after drive commands
stop arriving, from anywhere.

**Localisation:** GO HOME, PATROL and the Swiffer tools need slam_toolbox (or AMCL) already
localised on the map the route was taught on. After a reboot, start slam_toolbox and load the
saved map at the home pose:

```bash
ros2 service call /slam_toolbox/deserialize_map slam_toolbox/srv/DeserializePoseGraph \
  "{filename: $HOME/lidarbot/maps/home, match_type: 2, initial_pose: {x: 0.0, y: 0.0, theta: 0.0}}"
```

Use the home pose from your own map for `initial_pose`. `config/home_marker.yaml` describes the
ArUco sheet on the wall at the home spot, used to check the rover is parked where it thinks it is.

**Offloading data:** when a run ends, the mode manager moves its map, bags and photos off the
Pi's small SD card with rsync to an ssh host named `courage-offload` (set it up in
`~/.ssh/config`, ideally with an rrsync-restricted key). Without that host, the files stay on
the Pi.

## Control page

`onboard/web/rover_web.py` (aiohttp) serves `onboard/web/page.html` **on the Pi's Tailscale
address only**, and checks the Origin header, so only your own devices can reach it. Open
`http://<pi-tailscale-ip>:8080/` on a phone or tablet.

- live status (battery, mode, speed), the rover's camera or the live map with the route home
- touch or gamepad driving; one device drives at a time, anyone can press STOP
- mode buttons, which go through the mode manager, so the page, gamepad menu and display agree
- late drive commands (held up in the network, then delivered in a burst) are dropped

The camera URL defaults to the one in the source. Set `ROVER_CAM` in the unit (or
`/etc/default`) to your camera's stream.

## Tools the modes use

| Tool | |
|---|---|
| `tools/frontier_explore.py` | plans on the live map to the edges between known floor and unknown, drives it in short lidar-guarded legs, comes back to close the loop |
| `tools/home_route.py` | teach and follow a route home; waits for, then steps round, a person or pet standing on it |
| `tools/move.py` | slow, lidar-guarded rotate and forward moves, shared by the tools above |
| `tools/rover_mode.py` | a tool announces what it's doing on `/rover_mode` for the display |
| `tools/sweep.py` | towed-Swiffer lanes over a clear rectangle ahead (forward only, skip-row U-turns) |
| `tools/clean_house.py` | towed-Swiffer coverage of the whole saved map: wall loops, then lanes, Dubins joins, replans round new obstacles |

## Firmware builds

`firmware/lidarbot_base/build_on_linus.sh` builds on another Linux machine with ESP-IDF 5.5.1
(`BUILD_HOST`, default `linus`) and flashes from the Pi, so the Pi's SD card and CPU stay free.
`build_and_flash.sh` in the same folder still builds in Docker instead. See the
[firmware README](../firmware/lidarbot_base/README.md).
