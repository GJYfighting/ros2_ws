# Day3-v5 visual grasp

This directory contains only the runtime, frozen experiment configuration, robot
model, and retained experiment results. ROS and Gazebo caches are written to
`/tmp/day3-v5-runtime-$USER` by `session_env.sh`.

## Four-terminal startup

Source `session_env.sh` in every terminal, then run:

1. Gazebo: `ros2 launch day3-v5/day3_v5_world.launch.py`
2. MoveIt: `ros2 launch day3-v5/day3_v5_moveit.launch.py`
3. Vision: `/usr/bin/python3 day3-v5/perception_v5.py --ros-args --params-file day3-v5/perception_v5.yaml`
4. Grasp: `/usr/bin/python3 day3-v5/visual_grasp_v5.py --mode batch --config day3-v5/frozen_config.yaml --trials 50 --resume`

## Important files

- `visual_grasp_v5.py`: grasp planning, full-pose IK, trajectory and contact validation.
- `grasp_geometry_v5.py`: contour symmetry, URDF/FK, TCP and finger geometry.
- `perception_v5.py`: OpenCV target center and contour orientation detection.
- `day3_v5_world.launch.py`: full Gazebo GUI world and ROS bridges.
- `day3_v5_moveit.launch.py`: MoveIt move_group configuration.
- `frozen_config.yaml`: validated formal experiment configuration.
- `test_cases.json`: the frozen 50-trial input set.
- `results/`: retained representative and formal experiment results.
