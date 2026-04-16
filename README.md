# dome_path

`dome_path` is a ROS 2 Python package that generates and publishes a hemisphere-style trajectory for the ROScopter trajectory follower.

It:
- subscribes to `estimated_state` (`roscopter_msgs/State`)
- publishes `trajectory_command` (`roscopter_msgs/TrajectoryCommand`)
- exposes services to generate/start/pause/resume/restart/stop the trajectory

## Installation

From your ROS 2 workspace:

```bash
colcon build --packages-select dome_path
source install/setup.bash
```

Required runtime dependencies include `rclpy`, `numpy`, and `roscopter_msgs` (from ROScopter).

## Launching

Run the node:

```bash
ros2 run dome_path dome_path
```

## Usage

1. Generate a trajectory:

```bash
ros2 service call /generate_trajectory std_srvs/srv/Trigger
```

2. Start sending setpoints:

```bash
ros2 service call /start_trajectory std_srvs/srv/Empty
```

3. Optional controls:

```bash
ros2 service call /pause_trajectory std_srvs/srv/Empty
ros2 service call /resume_trajectory std_srvs/srv/Empty
ros2 service call /restart_trajectory std_srvs/srv/Empty
ros2 service call /stop_trajectory std_srvs/srv/Empty
```

## Parameters

- `radius` (default `10.0`)
- `num_arcs` (default `6`)
- `v_max` (default `2.0`)
- `a_max` (default `5.0`)
- `freq` (default `100.0`)
- `wp_tol` (default `2.0`)
- `max_traj_delta` (default `3.0`)

Set parameters at runtime, for example:

```bash
ros2 run dome_path dome_path --ros-args -p radius:=12.0 -p num_arcs:=8 -p v_max:=1.5
```
