---
id: concepts
title: "Core Concepts: ROS 2 Workspace & Build System"
sidebar_label: "Core Concepts"
sidebar_position: 3
description: "Understanding workspace structure, colcon build system, and package management"
---

# Core Concepts: ROS 2 Workspace & Build System

## 1. Workspace Anatomy

A ROS 2 workspace is a directory structure that organizes your packages and build artifacts. Understanding this structure is essential for effective development.

### Directory Structure

```
ros2_ws/
├── src/              # Source code (version controlled)
│   ├── package_1/
│   ├── package_2/
│   └── package_3/
├── build/            # Build artifacts (generated, not committed)
├── install/          # Installed packages (generated, not committed)
└── log/              # Build logs (generated, not committed)
```

### Directory Purposes

**src/ (Source Space)**
- Contains all your package source code
- This is the ONLY directory you commit to version control
- Each subdirectory is a ROS 2 package
- Packages can be C++, Python, or mixed

**build/ (Build Space)**
- Contains intermediate build files
- CMake cache, object files, etc.
- Generated during `colcon build`
- Can be safely deleted and regenerated

**install/ (Install Space)**
- Contains installed packages ready to use
- Executables, libraries, launch files
- Source this directory to use your packages
- Generated during `colcon build`

**log/ (Log Space)**
- Contains build and test logs
- Useful for debugging build failures
- Timestamped log files for each build

### Workspace Types

**Underlay Workspace**
- Base ROS 2 installation (e.g., /opt/ros/humble)
- System-wide packages
- Sourced first

**Overlay Workspace**
- Your development workspace
- Extends the underlay
- Packages here shadow underlay packages
- Sourced after underlay

## 2. colcon Build System

colcon (collective construction) is the ROS 2 build tool that replaces catkin from ROS 1.

### Basic Build Commands

```bash
# Build all packages
colcon build

# Build specific packages
colcon build --packages-select my_package

# Build with symlink install (for Python development)
colcon build --symlink-install

# Build with parallel jobs
colcon build --parallel-workers 4

# Build with verbose output
colcon build --event-handlers console_direct+
```

### Build Process Flow

```mermaid
graph LR
    A[Source Code] --> B[colcon build]
    B --> C[CMake Configure]
    C --> D[Compile]
    D --> E[Install]
    E --> F[Setup Files]
    F --> G[Ready to Use]
```

### colcon vs catkin

| Feature | catkin (ROS 1) | colcon (ROS 2) |
|---------|----------------|----------------|
| Build tool | catkin_make | colcon build |
| Workspace | Single workspace | Multiple overlays |
| Python | setup.py | setup.py + setup.cfg |
| Isolation | Shared build space | Isolated per package |
| Parallel builds | Limited | Full parallel support |

## 3. Package Structure

Every ROS 2 package must have a package.xml file and either CMakeLists.txt (C++) or setup.py (Python).

### C++ Package Structure

```
my_cpp_package/
├── package.xml           # Package metadata
├── CMakeLists.txt        # Build configuration
├── include/              # Header files
│   └── my_cpp_package/
│       └── my_header.hpp
├── src/                  # Source files
│   └── my_node.cpp
└── launch/               # Launch files
    └── my_launch.py
```

### Python Package Structure

```
my_python_package/
├── package.xml           # Package metadata
├── setup.py              # Python package setup
├── setup.cfg             # Python configuration
├── my_python_package/    # Python module
│   ├── __init__.py
│   └── my_node.py
├── launch/               # Launch files
│   └── my_launch.py
└── test/                 # Tests
    └── test_my_node.py
```

## 4. package.xml Configuration

The package.xml file declares package metadata and dependencies.

### Basic Structure

```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>my_package</name>
  <version>0.1.0</version>
  <description>My ROS 2 package</description>
  <maintainer email="you@example.com">Your Name</maintainer>
  <license>Apache-2.0</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

  <depend>rclcpp</depend>
  <depend>std_msgs</depend>

  <test_depend>ament_lint_auto</test_depend>
  <test_depend>ament_lint_common</test_depend>

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
```

### Dependency Types

**buildtool_depend**
- Build system tools (ament_cmake, ament_python)
- Required to build the package

**depend**
- Runtime and build dependency
- Shorthand for both build_depend and exec_depend

**build_depend**
- Only needed during build
- Headers, libraries for compilation

**exec_depend**
- Only needed at runtime
- Libraries, executables

**test_depend**
- Only needed for testing
- Test frameworks, linters

## 5. CMakeLists.txt for C++ Packages

CMakeLists.txt configures the build process for C++ packages.

### Minimal CMakeLists.txt

```cmake
cmake_minimum_required(VERSION 3.8)
project(my_cpp_package)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# Add executable
add_executable(my_node src/my_node.cpp)
ament_target_dependencies(my_node rclcpp std_msgs)

# Install targets
install(TARGETS
  my_node
  DESTINATION lib/${PROJECT_NAME})

# Install launch files
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
```

### Key CMake Functions

- `find_package()`: Find dependencies
- `add_executable()`: Create executable
- `ament_target_dependencies()`: Link dependencies
- `install()`: Install files to install space
- `ament_package()`: Finalize package

## 6. setup.py for Python Packages

setup.py configures Python package installation.

### Minimal setup.py

```python
from setuptools import setup

package_name = 'my_python_package'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/my_launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='My Python package',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'my_node = my_python_package.my_node:main',
        ],
    },
)
```

## 7. Workspace Sourcing

After building, you must source the workspace to use your packages.

### Sourcing Commands

```bash
# Source ROS 2 installation (underlay)
source /opt/ros/humble/setup.bash

# Source your workspace (overlay)
source ~/ros2_ws/install/setup.bash

# Verify sourcing
echo $ROS_PACKAGE_PATH
```

### Source Order Matters

```bash
# Correct order
source /opt/ros/humble/setup.bash      # Underlay first
source ~/ros2_ws/install/setup.bash    # Overlay second

# Wrong order (overlay won't work)
source ~/ros2_ws/install/setup.bash    # Missing underlay
```

## 8. Workspace Overlays

Overlays allow you to extend or modify packages without changing the base installation.

### Overlay Concept

```
/opt/ros/humble/          # Underlay (base)
  └── std_msgs
  └── geometry_msgs

~/ros2_ws/                # Overlay (your workspace)
  └── my_package
  └── std_msgs            # Shadows underlay std_msgs
```

### Creating an Overlay

```bash
# 1. Source underlay
source /opt/ros/humble/setup.bash

# 2. Create workspace
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

# 3. Add packages to src/
# (clone, create, or copy packages)

# 4. Build
colcon build

# 5. Source overlay
source ~/ros2_ws/install/setup.bash
```

## 9. Build System Best Practices

### Development Workflow

```bash
# 1. Create workspace
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws

# 2. Clone/create packages in src/

# 3. Build with symlink install (for Python)
colcon build --symlink-install

# 4. Source workspace
source install/setup.bash

# 5. Test your nodes
ros2 run my_package my_node

# 6. Rebuild after changes
colcon build --packages-select my_package
```

### .gitignore for Workspaces

```gitignore
# Ignore build artifacts
build/
install/
log/

# Keep source code
!src/
```

### Common Build Options

```bash
# Clean build (delete build/install/log)
rm -rf build install log
colcon build

# Build with tests
colcon build --cmake-args -DBUILD_TESTING=ON

# Build with debug symbols
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Debug

# Build specific packages and dependencies
colcon build --packages-up-to my_package
```

## 10. Troubleshooting

### Common Issues

**Issue: "Package not found"**
```bash
# Solution: Source workspace
source install/setup.bash
```

**Issue: "CMake Error: Could not find package"**
```bash
# Solution: Install missing dependency
sudo apt install ros-humble-<package-name>
```

**Issue: "Python module not found"**
```bash
# Solution: Use symlink install
colcon build --symlink-install
```

**Issue: "Build fails with errors"**
```bash
# Solution: Check logs
cat log/latest_build/my_package/stdout_stderr.log
```

### Debugging Commands

```bash
# List all packages in workspace
colcon list

# Show package dependencies
colcon graph

# Clean specific package
rm -rf build/my_package install/my_package

# Verbose build output
colcon build --event-handlers console_direct+
```

## Summary

- ROS 2 workspaces organize packages in src/, build/, install/, log/
- colcon is the build tool for ROS 2 (replaces catkin)
- package.xml declares metadata and dependencies
- CMakeLists.txt configures C++ builds
- setup.py configures Python packages
- Source workspace after building to use packages
- Overlays extend base installations
- Use --symlink-install for Python development

## Next Steps

- Complete the hands-on lab to create your first workspace
- Practice building packages with different options
- Experiment with workspace overlays
- Learn to troubleshoot build issues
