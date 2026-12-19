# Simple Moving Robot

A C++20 simulation of robots navigating a static grid with procedurally generated polygon obstacles. Drive a robot with the arrow keys, view the map in RViz2, and use the robot's simulated 2D LiDAR to measure distances to obstacles. The `moving_robot` package uses ROS 2 for communication and ncurses for keyboard input.

## Nodes

| Executable | Role |
| --- | --- |
| `playground_node` | Generates the terrain at startup, registers robots, and processes queued moves every 20 ms. It publishes snapshots at startup, on registration or deletion, and on ticks with queued moves or expired trails. |
| `robot_node` | Registers with the playground, starts a LiDAR for the assigned robot ID, and publishes movement commands from arrow-key input. |
| `renderer_node` | **Deprecated.** Draws the legacy grid snapshot in a terminal. Use RViz2 for visualization. |
| `lidar_node` | Runs a standalone LiDAR for an already registered robot. |

Registration uses `/playground/register_robot`. Movement commands use `/robot/move` and removal requests use `/robot/delete`. The playground publishes the RViz2 map on `/playground/occupancy_grid` and the legacy snapshot on `/playground/grid`. The node still advertises `/playground/round_ended` for compatibility.

## Build

### Requirements

- **ROS 2**. Use Lyrical Luth on Ubuntu 26.04 LTS or Humble Hawksbill on Ubuntu 22.04 LTS.
- **C++20**. Use a compiler with C++20 and OpenMP support. The project's CMake configuration selects the standard automatically.
- CMake 3.20 or newer, `colcon`, ROS 2 C++ and interface-generation tools, `nav_msgs`, `sensor_msgs`, `tf2_ros`, `visualization_msgs`, and the ncurses development headers (`libncurses-dev` on Ubuntu).

### Linux (Ubuntu 26.04 LTS)

Install [ROS 2 Lyrical and its development tools](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html). Then run these commands from the repository root:

```bash
sudo apt install libncurses-dev ros-lyrical-nav-msgs ros-lyrical-sensor-msgs \
  ros-lyrical-tf2-ros ros-lyrical-visualization-msgs
source /opt/ros/lyrical/setup.bash
colcon build --paths . --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

Use the corresponding `setup.zsh` script instead if you use Zsh. The explicit Python path keeps ROS interface generation on the system interpreter when a different Python is active.

### Linux (Ubuntu 22.04 LTS)

Use ROS 2 Humble on Ubuntu 22.04 (Jammy). If your host runs a newer Ubuntu release, build in an Ubuntu 22.04 container or VM.

#### Install ROS 2 and build dependencies

On a fresh Ubuntu 22.04 installation, update the system, enable Universe, and install the ROS 2 apt source package. These commands assume Bash. [ROS 2 Humble installation guide](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
export LANG=C.UTF-8
sudo apt update
sudo apt upgrade
sudo apt install ca-certificates curl git software-properties-common
sudo add-apt-repository -y universe

ros_apt_release_url="$(curl -fsSL -o /dev/null -w '%{url_effective}' \
  https://github.com/ros-infrastructure/ros-apt-source/releases/latest)"
ros_apt_version="${ros_apt_release_url##*/}"
ros_apt_deb="$(mktemp --suffix=.deb)"
curl -fsSL -o "$ros_apt_deb" \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_version}/ros2-apt-source_${ros_apt_version}.jammy_all.deb"
sudo dpkg -i "$ros_apt_deb"

sudo apt update
sudo apt install build-essential cmake python3-colcon-common-extensions \
  ros-humble-ros-base ros-humble-rosidl-default-generators ros-humble-sensor-msgs \
  ros-humble-nav-msgs ros-humble-tf2-ros ros-humble-visualization-msgs \
  libncurses-dev
```

#### Clone and build

```bash
git clone https://github.com/Prokhorkot/simple_moving_robot.git
cd simple_moving_robot
source /opt/ros/humble/setup.bash
colcon --log-base log-humble build --paths . \
  --build-base build-humble --install-base install-humble \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

The separate build directories keep the Humble build apart from other ROS builds. Before running a node, run these commands from the repository root in each terminal.

```bash
source /opt/ros/humble/setup.bash
source install-humble/local_setup.bash
```

Then follow the [Run](#run) section. Use the corresponding `.zsh` setup scripts if you use Zsh.

### Windows (WSL 2)

Use [WSL 2](https://learn.microsoft.com/en-us/windows/wsl/install) with Ubuntu 26.04 LTS. The project uses ncurses, and a native Windows build is not configured. In PowerShell, use `wsl --list --online` to find the Ubuntu 26.04 distribution name, then install it with `wsl --install -d <distribution-name>`.

Open the Ubuntu terminal in WSL, install [ROS 2 Lyrical and its development tools](https://docs.ros.org/en/lyrical/Get-Started/Installation/Ubuntu-Install-Debs.html) there, and clone the repository inside the Ubuntu filesystem. From the repository root in the WSL terminal:

```bash
sudo apt install libncurses-dev ros-lyrical-nav-msgs ros-lyrical-sensor-msgs \
  ros-lyrical-tf2-ros ros-lyrical-visualization-msgs
source /opt/ros/lyrical/setup.bash
colcon build --paths . --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

Run the nodes from Ubuntu terminals inside WSL as well.

## Run

From the repository root, source `install/setup.bash` in each terminal, or use the setup scripts above for a Humble build. Run one command per terminal:

```bash
ros2 run moving_robot playground_node
ros2 run moving_robot robot_node
```

Focus the `robot_node` terminal to drive with the arrow keys. Its prompt shows the assigned robot ID. Press `Q` or Escape to quit `robot_node`, and `Ctrl+C` to stop the other nodes.

### View the playground in RViz2

Install `ros-lyrical-rviz2` on Lyrical or `ros-humble-rviz2` on Humble if RViz2 is missing. From the repository root in another sourced terminal, open the saved configuration:

```bash
ros2 run rviz2 rviz2 -d config/default.rviz
```

The saved **LaserScan** display subscribes to `/robot_1/scan`. The **LiDAR Cluster Boxes** display reads `/robot_1/cluster_markers` and draws a cyan bounding box around each Euclidean cluster. Clustering uses the scan's angular increment to increase the distance tolerance for farther returns. Toggle **LaserScan** off to view the outlines by themselves. If the robot terminal shows a different ID, remap both topics when starting RViz2. This example uses robot `7`.

```bash
ros2 run rviz2 rviz2 -d config/default.rviz \
  --ros-args -r /robot_1/scan:=/robot_7/scan \
  -r /robot_1/cluster_markers:=/robot_7/cluster_markers
```

The fixed frame is `world`. The **Map** display reads `/playground/occupancy_grid` and shows robots and barriers as occupied cells. It uses **Transient Local** durability to receive the latest map when RViz2 opens. The **Robot Positions** MarkerArray display reads `/playground/robot_markers` and shows a sphere and ID label for each robot. Toggle individual robots under **Namespaces** using `robot_<id>`. The markers use **Reliable** reliability and **Transient Local** durability and expire one second after their last refresh.

### Deprecated terminal renderer

Run `ros2 run moving_robot renderer_node` in a sourced terminal if you still need the legacy view. It draws robots as `H`, barriers as `#`, and trails as `.`.

### Run the simulated LiDAR

`robot_node` starts one LiDAR automatically after successful registration. The LiDAR stops when you quit the robot. Use the ID shown in the robot terminal to inspect its scans from another sourced terminal. This example uses robot `7`.

```bash
ros2 topic echo /robot_7/scan --qos-reliability best_effort
```

The scan is a `sensor_msgs/msg/LaserScan` with distances in meters and frame ID `robot_7/laser` for robot `7`. To view it in RViz2, add a **LaserScan** display, set its topic to `/robot_7/scan`, and use **Best Effort** reliability. The node uses the resolution and timestamp of the latest map on `/playground/occupancy_grid`. It waits up to 10 ms per tick for the robot transform at the map timestamp and skips the tick if the lookup fails.

Set `lidar.*` parameters when starting a robot to configure its sensor. Each robot can use different settings.

```bash
ros2 run moving_robot robot_node --ros-args -p lidar.ray_count:=36 -p lidar.scan_hz:=10.0
```

| Startup parameter | Default | Meaning |
| --- | --- | --- |
| `lidar.ray_count` | `180` | Number of evenly spaced rays in one full turn. |
| `lidar.range_cells` | `20` | Maximum ray distance in grid cells. |
| `lidar.scan_hz` | `20.0` | Requested scans per second. |
| `lidar.worker_count` | `6` | OpenMP workers requested for the ray loop. |

For a robot registered by a separate client, you can run `lidar_node` directly. Pass the positive `robot_id` assigned by the playground and use the setting names without the `lidar.` prefix.

```bash
ros2 run moving_robot lidar_node --ros-args -p robot_id:=7 -p ray_count:=36
```

### Configure the playground

The default grid is 100 × 100. Set `MOVING_ROBOT_PLAYGROUND_WIDTH` and `MOVING_ROBOT_PLAYGROUND_HEIGHT` to positive integers in `--cmake-args` when building. For a grid 32 cells wide and 48 cells high, run:

```bash
colcon build --paths . --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 \
  -DMOVING_ROBOT_PLAYGROUND_WIDTH=32 -DMOVING_ROBOT_PLAYGROUND_HEIGHT=48
```

The playground node sets a one-second trail lifetime. It uses seed `1337` to generate polygon obstacles with a target occupancy of 15% and publishes the initial map on `/playground/occupancy_grid` at startup. The generated terrain stays fixed while robots move.

The playground's `meters_per_cell` startup parameter sets the resolution for both visualization and LiDAR. It defaults to `1.0` meter per cell.

See [the design notes](docs/design.md) for coordinate conventions, terrain generation, and scan behavior.

## License

[Apache License 2.0](LICENSE).
