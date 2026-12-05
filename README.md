# Wiz

Wiz is an autonomous-flight upgrade for an existing FPV quadcopter (SpeedyBee
F405 stack). It's being built sprint by sprint: this repo starts as a plain
software foundation, with computer vision, ROS 2, SLAM, and autonomous
navigation layered in over future sprints.

## Stack

| Layer            | Choice                                   | Status        |
|-------------------|-------------------------------------------|---------------|
| OS                | Windows 11 host + WSL2 (Ubuntu 22.04 LTS) | active        |
| ROS 2             | Humble Hawksbill (Desktop)                | active        |
| Language          | Python 3.10+                              | active        |
| Computer vision   | OpenCV (ORB features + MobileNet-SSD)     | active        |
| Terrain mapping   | OpenCV (HSV + Sobel + contours)           | active        |
| Simulation        | Gazebo (paired with Humble)               | not installed yet |
| Flight control    | TBD (Betaflight vs. ArduPilot/PX4)        | open decision |

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the reasoning behind
each choice, [docs/ROS2_CONVENTIONS.md](docs/ROS2_CONVENTIONS.md) for the ROS 2
package/topic/message conventions, and [docs/ROADMAP.md](docs/ROADMAP.md) for
what's planned next.

## Development process

Built in sprints: one focused goal at a time, planned before coding, tested
before merging, documented after. See [DEVLOG.md](DEVLOG.md) for the history.

## Getting started

Everything runs inside WSL2 (Ubuntu 22.04).

```bash
cd ~/Wiz
python3 -m venv .venv
source .venv/bin/activate
pip install -e ".[dev]"

wiz              # run the entry point
pytest           # run the test suite
```

### ROS 2

```bash
source /opt/ros/humble/setup.bash
cd ~/Wiz/ros2_ws
colcon build --symlink-install
source install/setup.bash

ros2 launch wiz_bringup wiz_bringup.launch.py   # run both nodes together
colcon test --packages-select wiz_status --event-handlers console_direct+
```

See [docs/ROS2_CONVENTIONS.md](docs/ROS2_CONVENTIONS.md) for topics, message
shapes, and conventions.

### Computer vision

One-time setup (downloads the ~23MB MobileNet-SSD model, not committed to git):
```bash
bash scripts/download_vision_models.sh
```

Run it:
```bash
ros2 launch wiz_bringup vision.launch.py          # camera + vision only
ros2 launch wiz_bringup all.launch.py             # status + vision together
ros2 run rqt_image_view rqt_image_view /wiz/camera/annotated   # view it (WSLg)
```

Defaults to a synthetic test pattern; pass `source_type:=file
source_path:=/path/to/video.mp4` to run it against a real video. See
[docs/ROS2_CONVENTIONS.md](docs/ROS2_CONVENTIONS.md) for details.

### Terrain mapping

Turns camera frames into a **single-frame, camera-relative traversability
grid** (`/wiz/terrain/grid`): how hard each patch of ground in view would be
to cross. Using the drone pose from `/wiz/telemetry`, every frame is also
merged into a **persistent map** in the `map` frame (`/wiz/terrain/map`),
with a per-cell confidence grid (`/wiz/terrain/map_confidence`, 0..100 by
observation count).

```bash
ros2 launch wiz_bringup terrain.launch.py        # camera + terrain + simulated telemetry
ros2 launch wiz_bringup terrain.launch.py source_type:=file source_path:=/path/to/video.mp4
ros2 launch wiz_bringup terrain.launch.py map_save_path:=/tmp/map.npz map_load_path:=/tmp/map.npz
ros2 service call /wiz/terrain/save_map std_srvs/srv/Trigger   # save now
ros2 launch wiz_bringup terrain.launch.py rviz:=true             # with the rviz2 view
```

With no flight controller attached, the launch file starts `status_publisher`
for **simulated** telemetry (a slow 1 m circle) so the map fills; pass
`simulated_telemetry:=false` once real telemetry is published. With
`map_save_path` set the map is saved at shutdown and on each `save_map` call;
`map_load_path` restores it at startup.

`rviz:=true` opens rviz2 with a saved view (`wiz_bringup/rviz/terrain.rviz`,
fixed frame `map`, top-down): the map as a costmap, the confidence grid
(switched off by default because it covers the map) and the overlay image.
The launch file also starts `telemetry_tf`, which republishes each telemetry
pose as the TF transform `map` -> `base_link`, so the view also shows the drone
pose and the current frame's `/wiz/terrain/grid` (in `base_link`) in the map.
With simulated telemetry that pose is simulated too. The overlay on its own:

```bash
ros2 run rqt_image_view rqt_image_view /wiz/terrain/overlay
```

To inspect the pipeline without ROS running at all:

```bash
python3 scripts/render_terrain_demo.py                    # synthetic scene
python3 scripts/render_terrain_demo.py --input photo.jpg  # your own image
```

Grid cells carry a **traversability cost**, not an occupancy probability:
`0` clear, `100` impassable, `-1` unknown.

**Scope and limits.** The map uses a 2-D pose (x, y, heading) only.
Metric scale comes from `camera_hfov_deg` and the telemetry height
(`position.z`, taken as height above flat ground), assuming a nadir camera;
`assumed_altitude_m` is used only when `use_telemetry_altitude:=false`.
Frames below `min_altitude_m` (0.5 m) are not mapped. The simulated
telemetry flies at 1.5 m, so its scale is simulated too.
With the simulated telemetry, the map shows where frames *would* land; it is
not a map of a real place. All testing to date is on synthetic or file-based imagery:
there has been **no real-terrain, field or in-flight validation**.
