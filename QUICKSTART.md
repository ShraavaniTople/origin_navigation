# Quick Start Guide

Get up and running with Origin Navigation in 5 minutes.

## Prerequisites

- Docker Desktop for Mac installed and running
- VS Code with Remote - Containers extension (optional but recommended)

## Method 1: VS Code Dev Container (Easiest)

```bash
# 1. Open in VS Code
code origin_navigation/

# 2. Click "Reopen in Container" when prompted
# (Or Command Palette → "Remote-Containers: Reopen in Container")

# 3. Wait for container to build (~5 min first time)

# 4. Open terminal in VS Code, then build
cd /ros2_ws
colcon build --packages-select origin_navigation
source install/setup.bash

# 5. Run the demo
ros2 run origin_navigation trajectory_node
```

## Method 2: Docker Command Line

```bash
# 1. Build image
cd origin_navigation/
docker build -t origin_nav .

# 2. Run container
docker run -it --rm \
    -v $(pwd):/ros2_ws/src/origin_navigation \
    origin_nav

# 3. Inside container, build and run
cd /ros2_ws
colcon build --packages-select origin_navigation
source install/setup.bash
ros2 run origin_navigation trajectory_node
```

## Method 3: Docker Compose

```bash
# 1. Build and run
docker-compose up --build

# This automatically builds the package and runs the node
```

## What You Should See

```
============================================================
Origin Navigation Node Initialized
============================================================
Lookahead Distance: 0.300 m
Max Linear Velocity: 0.220 m/s
Max Angular Velocity: 2.840 rad/s
Control Rate: 10.0 Hz
============================================================
[INFO] Starting demo navigation...
[INFO] Generating trajectory from 5 waypoints...
============================================================
Trajectory Generation Complete!
  Total Points: 87
  Total Distance: 4.000 m
  Estimated Duration: 25.123 s
============================================================
[INFO] Tracking... | v: 0.150 m/s | ω: 0.123 rad/s | Time: 1.2s
...
============================================================
GOAL REACHED!
Total time: 24.5 seconds
============================================================
```

## Running Tests

```bash
# Inside container or dev environment
cd /ros2_ws/src/origin_navigation

# Run all tests
pytest

# Run with verbose output
pytest -v

# Run specific test
pytest test/test_trajectory_engine.py::TestTrajectoryEngine::test_sample_waypoints_0_1_2_2_0 -v

# Run with coverage
pytest --cov=origin_navigation.libs --cov-report=html
```

## Customizing Parameters

```bash
# Run with custom parameters
ros2 run origin_navigation trajectory_node \
    --ros-args \
    -p lookahead_distance:=0.5 \
    -p max_linear_velocity:=0.15

# Or use the launch file
ros2 launch origin_navigation trajectory_navigation.launch.py \
    lookahead_distance:=0.5 \
    max_linear_velocity:=0.15
```

## Testing with TurtleBot3 Simulation

```bash
# Terminal 1: Start Gazebo simulation
export TURTLEBOT3_MODEL=burger
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py

# Terminal 2: Run navigation
ros2 run origin_navigation trajectory_node
```

## Troubleshooting

### Container won't build
- Ensure Docker Desktop is running
- Check internet connection (downloads ROS packages)
- Try: `docker system prune` then rebuild

### "No module named scipy"
```bash
# Inside container
pip3 install scipy numpy
```

### Tests fail
```bash
# Ensure you're in the right directory
cd /ros2_ws/src/origin_navigation
pytest -v
```

### Node doesn't receive odometry
- Check if TurtleBot3 simulation is running
- Verify topic: `ros2 topic list | grep odom`
- Echo topic: `ros2 topic echo /odom`

## Next Steps

1. Read the [full README](README.md) for architecture details
2. Explore the code in `origin_navigation/libs/`
3. Run tests to understand the algorithms
4. Modify waypoints in `trajectory_node.py` line 312
5. Experiment with parameters

## Support

For issues, refer to:
- [README.md](README.md) - Full documentation
- Test files in `test/` - Usage examples
- Code comments - Extensive inline documentation

---

**Ready to build? Start with Method 1 above!**
