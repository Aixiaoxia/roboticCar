# Repository Guidelines

## Project Structure & Module Organization

This ROS 2 Humble workspace supports the AgileX Bunker, Astra camera, AprilTag following, and SLAM. The follower's Python nodes and control logic live in `src/bunker_tag_follower/bunker_tag_follower/`, with package configuration and tests under `config/` and `test/` inside that package. `src/bunker_named_places/` contains named-place tools. The Bunker driver, UGV SDK, Astra driver, and AprilTag detector are Git submodules under `src/`.

Workspace-level `launch/`, `config/`, and `scripts/` hold launch descriptions, YAML and RViz settings, and operational scripts. See `docs/` for calibration and SLAM procedures and `simulation/` for the Simulink model and MATLAB parameters.

## Build, Test, and Development Commands

- `git submodule update --init --recursive` initializes dependency sources after cloning.
- `bash scripts/build_humble.sh` builds with colcon, symlink installs, and Ubuntu's system Python. Add `--packages-select bunker_tag_follower` for a targeted rebuild once its dependencies are built. The script disables CMake test registration.
- `source ./setup_humble.bash` loads Humble and the built overlay. With the documented hardware setup, run `ros2 launch bunker_tag_follower bringup.launch.py panel:=false` to start following without the control panel.

## Coding Style & Naming Conventions

Use four-space indentation for Python, `snake_case` for functions and modules, and `PascalCase` for classes. Follow nearby conventions in C++ and each submodule's `.clang-format` where present. Keep control policy independent of ROS so it can be exercised directly with pytest.

## Testing Guidelines

Name follower unit tests `test_*.py` and place them in `src/bunker_tag_follower/test/`. Run them from the workspace root with `PYTHONPATH=src/bunker_tag_follower /usr/bin/python3 -m pytest src/bunker_tag_follower/test -q`. After sourcing the overlay, run `/usr/bin/python3 src/bunker_tag_follower/test/check_ros_pipeline.py` for a synthetic integration check in an isolated ROS domain. Add regression coverage for changed control or watchdog behavior.

## Commit & Pull Request Guidelines

Use short, imperative subjects, following examples such as “Port Simulink PI control to AprilTag following.” In pull requests, describe what changed, link related issues when available, and report the commands and hardware or simulation setup used for validation. Keep generated `build/`, `install/`, and `log/` output out of commits.
