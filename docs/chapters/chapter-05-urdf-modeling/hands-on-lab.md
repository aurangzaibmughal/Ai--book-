---
id: hands-on-lab
title: "Hands-On Lab: URDF Robot Modeling"
sidebar_label: "Hands-On Lab"
sidebar_position: 4
description: "Build and visualize your own robot model using URDF"
---

# Hands-On Lab: URDF Robot Modeling

## Overview

In this hands-on lab, you'll create a complete robot model from scratch using URDF, visualize it in RViz, and prepare it for simulation.

## Prerequisites

- Completed Chapter 3: ROS 2 Communication Patterns
- ROS 2 Humble installed
- Basic understanding of XML
- Familiarity with coordinate systems

## Lab Objectives

By the end of this lab, you will:
- Create a complete URDF robot model
- Define links with visual, collision, and inertial properties
- Connect links using different joint types
- Visualize your robot in RViz
- Validate URDF syntax and structure

## Lab Setup

### Create Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
ros2 pkg create --build-type ament_python my_robot_description
cd my_robot_description
mkdir urdf launch
```

## Part 1: Simple Mobile Robot Base

### Step 1: Create Base Link

Create `urdf/mobile_robot.urdf`:

```xml
<?xml version="1.0"?>
<robot name="mobile_robot">

  <!-- Base Link -->
  <link name="base_link">
    <visual>
      <geometry>
        <box size="0.6 0.4 0.2"/>
      </geometry>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <material name="blue">
        <color rgba="0.2 0.2 0.8 1.0"/>
      </material>
    </visual>

    <collision>
      <geometry>
        <box size="0.6 0.4 0.2"/>
      </geometry>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
    </collision>

    <inertial>
      <mass value="15.0"/>
      <origin xyz="0 0 0.1" rpy="0 0 0"/>
      <inertia ixx="0.13" ixy="0.0" ixz="0.0"
               iyy="0.21" iyz="0.0" izz="0.26"/>
    </inertial>
  </link>

</robot>
```

### Step 2: Add Wheels

Add left and right wheels:

```xml
  <!-- Left Wheel -->
  <link name="left_wheel">
    <visual>
      <geometry>
        <cylinder radius="0.1" length="0.05"/>
      </geometry>
      <origin xyz="0 0 0" rpy="1.5707 0 0"/>
      <material name="black">
        <color rgba="0.1 0.1 0.1 1.0"/>
      </material>
    </visual>

    <collision>
      <geometry>
        <cylinder radius="0.1" length="0.05"/>
      </geometry>
      <origin xyz="0 0 0" rpy="1.5707 0 0"/>
    </collision>

    <inertial>
      <mass value="1.0"/>
      <origin xyz="0 0 0" rpy="1.5707 0 0"/>
      <inertia ixx="0.0013" ixy="0.0" ixz="0.0"
               iyy="0.0013" iyz="0.0" izz="0.0025"/>
    </inertial>
  </link>

  <!-- Left Wheel Joint -->
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="left_wheel"/>
    <origin xyz="0.15 0.225 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>

  <!-- Right Wheel -->
  <link name="right_wheel">
    <visual>
      <geometry>
        <cylinder radius="0.1" length="0.05"/>
      </geometry>
      <origin xyz="0 0 0" rpy="1.5707 0 0"/>
      <material name="black">
        <color rgba="0.1 0.1 0.1 1.0"/>
      </material>
    </visual>

    <collision>
      <geometry>
        <cylinder radius="0.1" length="0.05"/>
      </geometry>
      <origin xyz="0 0 0" rpy="1.5707 0 0"/>
    </collision>

    <inertial>
      <mass value="1.0"/>
      <origin xyz="0 0 0" rpy="1.5707 0 0"/>
      <inertia ixx="0.0013" ixy="0.0" ixz="0.0"
               iyy="0.0013" iyz="0.0" izz="0.0025"/>
    </inertial>
  </link>

  <!-- Right Wheel Joint -->
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="right_wheel"/>
    <origin xyz="0.15 -0.225 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
```

### Step 3: Add Caster Wheel

```xml
  <!-- Caster Wheel -->
  <link name="caster_wheel">
    <visual>
      <geometry>
        <sphere radius="0.05"/>
      </geometry>
      <material name="grey">
        <color rgba="0.5 0.5 0.5 1.0"/>
      </material>
    </visual>

    <collision>
      <geometry>
        <sphere radius="0.05"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="0.5"/>
      <inertia ixx="0.0005" ixy="0.0" ixz="0.0"
               iyy="0.0005" iyz="0.0" izz="0.0005"/>
    </inertial>
  </link>

  <!-- Caster Joint -->
  <joint name="caster_joint" type="fixed">
    <parent link="base_link"/>
    <child link="caster_wheel"/>
    <origin xyz="-0.2 0 0.05" rpy="0 0 0"/>
  </joint>
```

### Step 4: Validate URDF

```bash
# Check URDF syntax
check_urdf urdf/mobile_robot.urdf

# Expected output:
# robot name is: mobile_robot
# ---------- Successfully Parsed XML ---------------
# root Link: base_link has 3 child(ren)
#     child(1):  left_wheel
#     child(2):  right_wheel
#     child(3):  caster_wheel
```

## Part 2: Add Sensors

### Step 1: Add LIDAR

```xml
  <!-- LIDAR Link -->
  <link name="lidar_link">
    <visual>
      <geometry>
        <cylinder radius="0.05" length="0.07"/>
      </geometry>
      <material name="red">
        <color rgba="0.8 0.2 0.2 1.0"/>
      </material>
    </visual>

    <collision>
      <geometry>
        <cylinder radius="0.05" length="0.07"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="0.3"/>
      <inertia ixx="0.0001" ixy="0.0" ixz="0.0"
               iyy="0.0001" iyz="0.0" izz="0.0001"/>
    </inertial>
  </link>

  <!-- LIDAR Joint -->
  <joint name="lidar_joint" type="fixed">
    <parent link="base_link"/>
    <child link="lidar_link"/>
    <origin xyz="0 0 0.235" rpy="0 0 0"/>
  </joint>
```

### Step 2: Add Camera

```xml
  <!-- Camera Link -->
  <link name="camera_link">
    <visual>
      <geometry>
        <box size="0.05 0.1 0.05"/>
      </geometry>
      <material name="green">
        <color rgba="0.2 0.8 0.2 1.0"/>
      </material>
    </visual>

    <collision>
      <geometry>
        <box size="0.05 0.1 0.05"/>
      </geometry>
    </collision>

    <inertial>
      <mass value="0.2"/>
      <inertia ixx="0.0001" ixy="0.0" ixz="0.0"
               iyy="0.0001" iyz="0.0" izz="0.0001"/>
    </inertial>
  </link>

  <!-- Camera Joint -->
  <joint name="camera_joint" type="fixed">
    <parent link="base_link"/>
    <child link="camera_link"/>
    <origin xyz="0.3 0 0.15" rpy="0 0 0"/>
  </joint>
```

## Part 3: Visualization in RViz

### Step 1: Create Launch File

Create `launch/display.launch.py`:

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Declare arguments
    urdf_file = PathJoinSubstitution([
        FindPackageShare('my_robot_description'),
        'urdf',
        'mobile_robot.urdf'
    ])

    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': urdf_file}]
    )

    # Joint State Publisher GUI
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui'
    )

    # RViz
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', PathJoinSubstitution([
            FindPackageShare('my_robot_description'),
            'rviz',
            'robot.rviz'
        ])]
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,
        rviz
    ])
```

### Step 2: Launch Visualization

```bash
# Build package
cd ~/ros2_ws
colcon build --packages-select my_robot_description

# Source workspace
source install/setup.bash

# Launch visualization
ros2 launch my_robot_description display.launch.py
```

## Part 4: Calculate Inertia Properties

### Inertia Calculator Script

Create `scripts/calculate_inertia.py`:

```python
#!/usr/bin/env python3
"""
Calculate inertia tensors for common shapes
"""

import math

def box_inertia(mass, x, y, z):
    """Calculate inertia for a box"""
    ixx = (1/12) * mass * (y**2 + z**2)
    iyy = (1/12) * mass * (x**2 + z**2)
    izz = (1/12) * mass * (x**2 + y**2)
    return ixx, iyy, izz

def cylinder_inertia(mass, radius, length):
    """Calculate inertia for a cylinder (axis along z)"""
    ixx = (1/12) * mass * (3*radius**2 + length**2)
    iyy = ixx
    izz = (1/2) * mass * radius**2
    return ixx, iyy, izz

def sphere_inertia(mass, radius):
    """Calculate inertia for a sphere"""
    i = (2/5) * mass * radius**2
    return i, i, i

# Example usage
if __name__ == '__main__':
    # Base link (box: 0.6 x 0.4 x 0.2, mass: 15kg)
    ixx, iyy, izz = box_inertia(15.0, 0.6, 0.4, 0.2)
    print(f"Base link inertia: ixx={ixx:.4f}, iyy={iyy:.4f}, izz={izz:.4f}")

    # Wheel (cylinder: r=0.1, l=0.05, mass: 1kg)
    ixx, iyy, izz = cylinder_inertia(1.0, 0.1, 0.05)
    print(f"Wheel inertia: ixx={ixx:.4f}, iyy={iyy:.4f}, izz={izz:.4f}")

    # Caster (sphere: r=0.05, mass: 0.5kg)
    ixx, iyy, izz = sphere_inertia(0.5, 0.05)
    print(f"Caster inertia: ixx={ixx:.4f}, iyy={iyy:.4f}, izz={izz:.4f}")
```

## Part 5: Advanced Features

### Add Mesh Files

Replace simple geometries with mesh files:

```xml
<visual>
  <geometry>
    <mesh filename="package://my_robot_description/meshes/base_link.stl" scale="1 1 1"/>
  </geometry>
</visual>
```

### Add Gazebo Tags

Prepare for simulation:

```xml
<gazebo reference="base_link">
  <material>Gazebo/Blue</material>
  <mu1>0.2</mu1>
  <mu2>0.2</mu2>
</gazebo>
```

## Verification Checklist

- [ ] URDF passes `check_urdf` validation
- [ ] Robot displays correctly in RViz
- [ ] All joints move as expected
- [ ] Inertia properties are realistic
- [ ] Collision geometries are appropriate
- [ ] Sensor frames are correctly positioned

## Troubleshooting

### Robot doesn't appear in RViz
- Check that robot_state_publisher is running
- Verify Fixed Frame is set to "base_link"
- Add RobotModel display if missing

### Joints don't move
- Ensure joint_state_publisher_gui is running
- Check joint types (continuous, revolute, etc.)
- Verify joint limits are set correctly

### Inertia warnings
- Use inertia calculator script
- Ensure all inertia values are positive
- Check that inertia tensors are realistic

## Next Steps

- Complete [Exercises](./exercises) to practice URDF modeling
- Review [Concepts](./concepts) for deeper understanding
- Move on to Chapter 5: ROS 2 Control

## Summary

You've successfully created a complete robot model with:
- Multiple links and joints
- Visual, collision, and inertial properties
- Sensor integration
- RViz visualization

This foundation is essential for simulation and real robot control!
