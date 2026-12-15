# Robotic wheelchair simulation platform

ROS 2 simulation and navigation environment for an Invacare TDX SP2-N powered wheelchair. This repository supports Gazebo simulation, mapping/localisation, Nav2 planning and repeatable navigation experiments.

This is a simulation research prototype. It is **not** a validated safety system for controlling a physical wheelchair.

## Software environment

Developed on Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic. Key ROS packages include `wheelchair_description` (this workspace), `ros_gz_sim`, `ros_gz_bridge`, `gz_ros2_control`, `ros2_control`, `diff_drive_controller`, `nav2_bringup`, `slam_toolbox` and `laser_filters`. Python trial scripts use `rclpy` and PyYAML; analysis requires Matplotlib for figures.

Check that the ROS packages are installed and accessible before building. This archive is not a complete operating-system installation or rosdep lockfile.

## Workspace layout

- `src/wheelchair_description/` — wheelchair URDF, Gazebo worlds, ROS 2 launch files and configuration.
- `scripts/` — startup helpers, reset, navigation testing, adaptive velocity and safety logging.
- `experiments/configs/` — the six formal navigation configurations and scenario definitions.
- `experiments/experiment_matrix.csv` — 42-trial formal experiment record.
- `experiments/analysis/` — scripts for CSV auditing and figures.
- `maps/` — saved occupancy maps, including `domestic_benchmark.yaml`.
- `results/` — experimental data (store complete raw logs separately; this source snapshot does not include them).

See `experiments/README.md` for configuration IDs, the formal trial record and data analysis commands.

## Build

```bash
cd /path/to/workspace
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The startup scripts resolve workspace paths relative to their location where supported. All commands below should be executed from the workspace root unless otherwise specified.

## Start the domestic simulation

Use separate sourced terminals for the following commands, in order:

```bash
ros2 launch wheelchair_description simulation.launch.py
ros2 launch wheelchair_description lidar_filter.launch.py
ros2 launch wheelchair_description scan_merger.launch.py
```

### Map loading and localisation

For navigation using the saved domestic map, launch localisation rather than live SLAM. Run the following command from the workspace root:

```bash
ros2 launch nav2_bringup localization_launch.py \
  map:=$PWD/maps/domestic_benchmark.yaml \
  use_sim_time:=true \
  params_file:=$PWD/experiments/configs/localization_params.yaml
```

Once the map server and AMCL are active, load the domestic benchmark map if it has not already loaded:

```bash
ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap \
  "{map_url: '$PWD/maps/domestic_benchmark.yaml'}"
```

Initialise the wheelchair's estimated position on the map:

```bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}}'
```

The initial pose assumes the wheelchair is positioned at the map origin with a heading of 0°. Adjust these values if the wheelchair starts elsewhere.

Once localisation is initialised, launch the required Nav2 configuration in a separate terminal:

```bash
bash scripts/startNavigation.sh AMP
```

Ensure each terminal has sourced the ROS 2 installation and workspace environment. Commands using `$PWD` must be executed from the workspace root.

Check the transform tree, scan topics, localisation estimate and controller state before commanding navigation. Only run one Nav2 instance at a time.


## Experiments

Verify offline configuration files:

```bash
python3 experiments/checkConfigs.py
```

Run a non-moving trial command check:

```bash
python3 -u scripts/runWheelchairTrial.py \
  --workspace "$PWD" \
  --trial-id VERIFY_AMP_S1_001 --scenario S1_open_room \
  --config-label AMP --dry-run
```

Remove `--dry-run` only when the system is ready and no other goal is active. New trials must use unique IDs. The runner checks live Nav2 settings before reset and navigation. See `experiments/README.md` for other configurations and post-processing steps.

## Results and limitations

The final study recorded 42 formal runs: 36 primary trials and six DWB prediction-horizon tests. One run was aborted; the other 41 succeeded. Formal IDs and recorded execution IDs are both retained in the experiment matrix.

Raw trial folders are not bundled in the source-only archive. To reproduce Chapter 6 outputs, copy the preserved `results/trial_runs/` and `results/navigation_trials.csv` into this workspace and run the analysis scripts. The generated comparison tables and plots do not substitute for the raw records.

The simulation model, sensor placement and dynamics require physical validation. Clearance measurements are LiDAR-derived and the safety score is a heuristic proxy, not proven collision avoidance. Future work includes testing on physical wheelchair hardware, improving environmental diversity and validating adaptive velocity behaviour outside simulation.

## Handover Status

The cleaned repository was validated on Ubuntu 24.04 using ROS 2 Jazzy and Gazebo Harmonic.

The following functionality was tested successfully:

- ROS 2 workspace compilation.
- Gazebo simulation startup.
- LiDAR filtering and scan merging.
- Nav2 localisation and navigation.
- Execution of a navigation goal.
- Automated experimental trial execution.
- Experimental CSV output path verification.

The trial runner was checked against the predefined scenario configurations. The complete 42-trial experimental matrix was not repeated following repository cleanup.