---
id: exercises
title: "Exercises: ROS 2 Workspace & Build System"
sidebar_label: "Exercises"
sidebar_position: 5
---

# Exercises: ROS 2 Workspace & Build System

## Beginner Exercises

### Exercise 1: Create a Multi-Package Workspace

**Objective**: Practice creating a workspace with multiple packages.

**Task**:
1. Create a new workspace `~/multi_ws`
2. Create three packages: `pkg_a`, `pkg_b`, `pkg_c`
3. Build all packages
4. Verify all packages are available

**Solution Approach**:
```bash
mkdir -p ~/multi_ws/src && cd ~/multi_ws/src
ros2 pkg create --build-type ament_python pkg_a
ros2 pkg create --build-type ament_python pkg_b
ros2 pkg create --build-type ament_cmake pkg_c
cd ~/multi_ws
colcon build
source install/setup.bash
ros2 pkg list | grep pkg_
```

### Exercise 2: Selective Package Building

**Objective**: Learn to build specific packages.

**Task**:
1. Use your multi_ws workspace
2. Build only `pkg_a`
3. Build `pkg_b` and `pkg_c` together
4. Verify build artifacts

**Solution Approach**:
```bash
cd ~/multi_ws
colcon build --packages-select pkg_a
colcon build --packages-select pkg_b pkg_c
ls build/
```

### Exercise 3: Package Dependency Declaration

**Objective**: Practice writing package.xml dependencies.

**Task**:
1. Create a package that depends on `rclpy`, `std_msgs`, and `geometry_msgs`
2. Add test dependencies for `pytest`
3. Verify dependencies are correct

**Solution**: Edit package.xml to include:
```xml
<depend>rclpy</depend>
<depend>std_msgs</depend>
<depend>geometry_msgs</depend>
<test_depend>pytest</test_depend>
```

## Intermediate Exercises

### Exercise 4: Workspace Overlay

**Objective**: Create and use workspace overlays.

**Task**:
1. Create a base workspace with a package `base_pkg`
2. Create an overlay workspace with a package `overlay_pkg`
3. Verify overlay_pkg can use base_pkg
4. Demonstrate package shadowing

**Solution Approach**:
```bash
# Base workspace
mkdir -p ~/base_ws/src && cd ~/base_ws/src
ros2 pkg create --build-type ament_python base_pkg
cd ~/base_ws && colcon build

# Overlay workspace
source ~/base_ws/install/setup.bash
mkdir -p ~/overlay_ws/src && cd ~/overlay_ws/src
ros2 pkg create --build-type ament_python overlay_pkg
cd ~/overlay_ws && colcon build

# Source overlay
source ~/overlay_ws/install/setup.bash
ros2 pkg list | grep -E "base_pkg|overlay_pkg"
```

### Exercise 5: Mixed C++ and Python Workspace

**Objective**: Work with both C++ and Python packages.

**Task**:
1. Create a C++ package `cpp_talker` with a publisher
2. Create a Python package `py_listener` with a subscriber
3. Build both packages
4. Run talker and listener together

**Hints**:
- Use `--build-type ament_cmake` for C++
- Use `--build-type ament_python` for Python
- Both should use the same topic name

### Exercise 6: Custom Build Configuration

**Objective**: Use advanced colcon build options.

**Task**:
1. Build with 8 parallel workers
2. Build with debug symbols
3. Build with verbose output
4. Compare build times

**Solution Approach**:
```bash
# Parallel build
time colcon build --parallel-workers 8

# Debug build
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug

# Verbose build
colcon build --event-handlers console_direct+
```

## Advanced Exercises

### Exercise 7: Package Dependency Chain

**Objective**: Create packages with dependencies on each other.

**Task**:
1. Create package `msg_pkg` with custom message definitions
2. Create package `pub_pkg` that depends on `msg_pkg` and publishes custom messages
3. Create package `sub_pkg` that depends on `msg_pkg` and subscribes to custom messages
4. Build in correct order

**Dependency Chain**:
```
msg_pkg (no dependencies)
  ↓
pub_pkg (depends on msg_pkg)
  ↓
sub_pkg (depends on msg_pkg)
```

**Solution Approach**:
```bash
# Build dependencies first
colcon build --packages-up-to msg_pkg
colcon build --packages-up-to pub_pkg
colcon build --packages-up-to sub_pkg
```

### Exercise 8: Workspace Troubleshooting

**Objective**: Diagnose and fix common workspace issues.

**Scenarios**:

**Scenario A**: Package not found after build
- Symptom: `ros2 run my_pkg my_node` fails with "Package not found"
- Task: Identify and fix the issue

**Scenario B**: Build fails with missing dependency
- Symptom: CMake error "Could not find package geometry_msgs"
- Task: Install missing dependency and rebuild

**Scenario C**: Python changes not reflected
- Symptom: Code changes don't take effect after rebuild
- Task: Use correct build option for Python development

**Solutions**:
- A: Source workspace: `source install/setup.bash`
- B: Install dependency: `sudo apt install ros-humble-geometry-msgs`
- C: Use symlink install: `colcon build --symlink-install`

### Exercise 9: Workspace Migration

**Objective**: Migrate a ROS 1 workspace to ROS 2.

**Task**:
1. Given a ROS 1 catkin workspace structure
2. Convert to ROS 2 colcon workspace
3. Update package.xml format
4. Update CMakeLists.txt for ament
5. Build and verify

**Key Changes**:
- `catkin_make` → `colcon build`
- `package.xml` format 2 → format 3
- `catkin` → `ament_cmake`
- `catkin_package()` → `ament_package()`

### Exercise 10: Performance Optimization

**Objective**: Optimize workspace build performance.

**Task**:
1. Measure baseline build time for a 10-package workspace
2. Apply optimization techniques:
   - Parallel builds
   - Selective builds
   - Symlink installs
   - Build caching
3. Measure and compare build times

**Optimization Techniques**:
```bash
# Baseline
time colcon build

# Parallel (use all cores)
time colcon build --parallel-workers $(nproc)

# Selective (only changed packages)
time colcon build --packages-select changed_pkg

# Symlink (for Python)
time colcon build --symlink-install
```

## Challenge Exercises

### Challenge 1: Multi-Workspace Development

**Objective**: Manage multiple overlapping workspaces.

**Task**:
1. Create 3 workspaces: `base_ws`, `dev_ws`, `test_ws`
2. Set up proper sourcing order
3. Demonstrate package shadowing across workspaces
4. Create a script to switch between workspace configurations

### Challenge 2: Continuous Integration Setup

**Objective**: Set up automated workspace builds.

**Task**:
1. Create a workspace with 5 packages
2. Write a CI script that:
   - Builds all packages
   - Runs tests
   - Checks for warnings
   - Generates build report
3. Handle build failures gracefully

### Challenge 3: Workspace Template Generator

**Objective**: Create a tool to generate workspace templates.

**Task**:
1. Write a script that generates a workspace with:
   - Configurable number of packages
   - Package dependencies
   - Sample nodes
   - Launch files
   - Tests
2. Make it reusable for different project types

## Exercise Solutions

Detailed solutions are available in the course repository:
- `solutions/chapter-04/beginner/`
- `solutions/chapter-04/intermediate/`
- `solutions/chapter-04/advanced/`
- `solutions/chapter-04/challenge/`

## Self-Assessment

After completing these exercises, you should be able to:
- ✅ Create and manage ROS 2 workspaces
- ✅ Build packages with colcon
- ✅ Configure package dependencies
- ✅ Use workspace overlays
- ✅ Troubleshoot build issues
- ✅ Optimize build performance
- ✅ Work with mixed C++/Python projects
