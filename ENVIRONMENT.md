# Reproducible environment

Validated baseline: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, Python 3.12,
Nav2, `ros_gz`, and `gz_ros2_control`. The ROS package manifests are the source
of truth for runtime dependencies.

From a clean Ubuntu 24.04 ROS Jazzy installation:

```bash
sudo apt update
sudo apt install python3-rosdep python3-colcon-common-extensions \
  ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-ros-gz ros-jazzy-gz-ros2-control xvfb python3-matplotlib python3-scipy
sudo rosdep init  # omit if already initialized
rosdep update
cd /home/rufus-dargon/xunsheng
rosdep install --from-paths ros2_ws/src --ignore-src -r -y
cd ros2_ws
colcon build --symlink-install
```

The test entry points set `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` because the local
tools virtual environment may contain pytest 9 while Jazzy's `launch_testing`
plugin targets the distribution pytest. This does not disable ROS launch tests;
unit-test scripts explicitly select the tests they run.

Before a formal batch, require a clean Git worktree, archive the frozen matrix,
run `bash scripts/verify_stage7.sh`, and ensure at least 8 GiB free disk space.
