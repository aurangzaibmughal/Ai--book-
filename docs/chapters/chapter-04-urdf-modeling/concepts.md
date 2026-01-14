---
id: concepts
title: "Core Concepts: URDF Robot Modeling"
sidebar_label: "Core Concepts"
sidebar_position: 3
description: "Deep dive into URDF, robot kinematics, and robot description for ROS 2"
---

# Core Concepts: URDF Robot Modeling

## 1. What is URDF?

**URDF (Unified Robot Description Format)** is an XML-based format for describing robot structure in ROS. It defines:
- **Links**: Rigid bodies (robot parts)
- **Joints**: Connections between links (how they move)
- **Sensors**: Cameras, LIDAR, IMU, etc.
- **Visual geometry**: What the robot looks like
- **Collision geometry**: For physics simulation
- **Inertial properties**: Mass, center of mass, inertia tensor

### URDF is NOT:
- ❌ A CAD format (use SolidWorks, Fusion 360 for design)
- ❌ A programming language (it's declarative XML)
- ❌ A simulation engine (Gazebo/Isaac Sim use URDF)
- ❌ A control system (it describes structure, not behavior)

### URDF IS:
- ✅ A **standard format** for robot description
- ✅ A **kinematic tree** representation
- ✅ A **bridge** between CAD and simulation/control
- ✅ The **source of truth** for robot geometry

## 2. URDF Structure: The Kinematic Tree

Robots are modeled as **kinematic trees**:
- **Root link**: Base of the robot (usually `base_link`)
- **Child links**: Connected via joints
- **No loops**: Tree structure (no closed kinematic chains)

### Example: Simple Robot Arm

```
        base_link (root)
            |
        [joint1] (revolute)
            |
        link1
            |
        [joint2] (revolute)
            |
        link2
            |
        [joint3] (revolute)
            |
        end_effector
```

### Humanoid Robot Tree

```
                    base_link
                        |
            ┌───────────┴───────────┐
            |                       |
        [left_hip]              [right_hip]
            |                       |
        left_thigh              right_thigh
            |                       |
        [left_knee]             [right_knee]
            |                       |
        left_shin               right_shin
            |                       |
        [left_ankle]            [right_ankle]
            |                       |
        left_foot               right_foot
```

## 3. Links: Robot Parts

A **link** represents a rigid body. Each link has:
- **Visual**: How it looks (for rendering)
- **Collision**: Simplified geometry (for physics)
- **Inertial**: Mass properties (for dynamics)

### Link Anatomy

```xml
<link name="forearm">
  <!-- Visual: What you see -->
  <visual>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <geometry>
      <cylinder radius="0.03" length="0.3"/>
    </geometry>
    <material name="blue">
      <color rgba="0 0 1 1"/>
    </material>
  </visual>

  <!-- Collision: Simplified for physics -->
  <collision>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <geometry>
      <cylinder radius="0.035" length="0.3"/>
    </geometry>
  </collision>

  <!-- Inertial: Mass properties -->
  <inertial>
    <origin xyz="0 0 0.15" rpy="0 0 0"/>
    <mass value="0.5"/>
    <inertia ixx="0.00375" ixy="0" ixz="0"
             iyy="0.00375" iyz="0" izz="0.000225"/>
  </inertial>
</link>
```

### Visual vs. Collision Geometry

| Property | Visual | Collision |
|----------|--------|-----------|
| **Purpose** | Rendering | Physics simulation |
| **Complexity** | High-poly meshes OK | Keep simple (primitives) |
| **Performance** | Affects rendering | Affects physics speed |
| **Example** | Detailed robot mesh | Bounding cylinders/boxes |

**Best Practice**: Use detailed meshes for visual, simple primitives for collision.

## 4. Joints: How Links Connect

A **joint** defines how two links move relative to each other.

### Joint Types

| Type | Description | DOF | Example |
|------|-------------|-----|---------|
| **fixed** | No movement | 0 | Camera mount |
| **revolute** | Rotation (limited) | 1 | Elbow, knee |
| **continuous** | Rotation (unlimited) | 1 | Wheel |
| **prismatic** | Linear motion | 1 | Elevator, gripper |
| **planar** | 2D motion | 2 | Rarely used |
| **floating** | 6D motion | 6 | Base of mobile robot |

### Joint Anatomy

```xml
<joint name="elbow_joint" type="revolute">
  <!-- Parent link (fixed) -->
  <parent link="upper_arm"/>

  <!-- Child link (moves) -->
  <child link="forearm"/>

  <!-- Joint origin (where joint is located on parent) -->
  <origin xyz="0 0 0.3" rpy="0 0 0"/>

  <!-- Axis of rotation (in joint frame) -->
  <axis xyz="0 1 0"/>

  <!-- Joint limits -->
  <limit lower="-2.0" upper="2.0" effort="10.0" velocity="2.0"/>

  <!-- Dynamics (optional) -->
  <dynamics damping="0.1" friction="0.05"/>
</joint>
```

### Understanding Joint Frames

```
Parent Link Frame
    |
    | (origin xyz="0 0 0.3")
    ↓
Joint Frame ──→ Axis (0 1 0)
    |
    | (rotation about axis)
    ↓
Child Link Frame
```

**Key Concept**: The joint's `origin` is relative to the **parent link**, and the child link is attached at the joint.

## 5. Coordinate Frames and Transforms

### ROS Coordinate Convention

ROS uses **right-handed coordinate systems**:
- **X**: Forward (red)
- **Y**: Left (green)
- **Z**: Up (blue)

```
        Z (up)
        |
        |
        |______ Y (left)
       /
      /
     X (forward)
```

### RPY (Roll-Pitch-Yaw) Rotations

Rotations are specified as **Roll-Pitch-Yaw** (intrinsic rotations):
1. **Roll**: Rotation about X-axis
2. **Pitch**: Rotation about Y-axis
3. **Yaw**: Rotation about Z-axis

```xml
<!-- Rotate 90° about Z (yaw), then 45° about Y (pitch) -->
<origin xyz="0 0 0" rpy="0 0.785 1.57"/>
```

:::warning Rotation Order
RPY rotations are applied in order: Roll → Pitch → Yaw. Changing the order gives different results!
:::

## 6. Geometry Primitives

URDF supports basic shapes and meshes:

### Primitives

```xml
<!-- Box -->
<geometry>
  <box size="0.1 0.2 0.3"/>  <!-- width, depth, height -->
</geometry>

<!-- Cylinder -->
<geometry>
  <cylinder radius="0.05" length="0.3"/>
</geometry>

<!-- Sphere -->
<geometry>
  <sphere radius="0.1"/>
</geometry>
```

### Meshes

```xml
<!-- STL or DAE mesh file -->
<geometry>
  <mesh filename="package://my_robot/meshes/arm.stl" scale="1 1 1"/>
</geometry>
```

**Mesh Formats**:
- **STL**: Simple, widely supported, no color
- **DAE (Collada)**: Supports materials, textures
- **OBJ**: Common, but limited ROS support

## 7. Inertial Properties

Accurate inertial properties are **critical** for simulation and control.

### Mass and Inertia

```xml
<inertial>
  <!-- Center of mass (relative to link frame) -->
  <origin xyz="0 0 0.15" rpy="0 0 0"/>

  <!-- Mass in kg -->
  <mass value="0.5"/>

  <!-- Inertia tensor (kg⋅m²) -->
  <inertia ixx="0.00375" ixy="0" ixz="0"
           iyy="0.00375" iyz="0" izz="0.000225"/>
</inertial>
```

### Calculating Inertia

For simple shapes:

**Solid Cylinder** (radius r, length l, mass m):
```
Ixx = Iyy = (1/12) * m * (3r² + l²)
Izz = (1/2) * m * r²
```

**Solid Box** (width w, depth d, height h, mass m):
```
Ixx = (1/12) * m * (d² + h²)
Iyy = (1/12) * m * (w² + h²)
Izz = (1/12) * m * (w² + d²)
```

**Solid Sphere** (radius r, mass m):
```
Ixx = Iyy = Izz = (2/5) * m * r²
```

:::tip CAD Export
Most CAD tools (SolidWorks, Fusion 360) can export inertial properties automatically. Use these instead of manual calculation for complex shapes.
:::

## 8. Sensors in URDF

Sensors are attached to links via **Gazebo plugins**.

### Camera Sensor

```xml
<link name="camera_link">
  <visual>
    <geometry>
      <box size="0.05 0.05 0.05"/>
    </geometry>
  </visual>
</link>

<joint name="camera_joint" type="fixed">
  <parent link="head"/>
  <child link="camera_link"/>
  <origin xyz="0.1 0 0" rpy="0 0 0"/>
</joint>

<!-- Gazebo plugin for camera -->
<gazebo reference="camera_link">
  <sensor type="camera" name="camera1">
    <update_rate>30.0</update_rate>
    <camera name="head">
      <horizontal_fov>1.3962634</horizontal_fov>
      <image>
        <width>640</width>
        <height>480</height>
        <format>R8G8B8</format>
      </image>
      <clip>
        <near>0.02</near>
        <far>300</far>
      </clip>
    </camera>
    <plugin name="camera_controller" filename="libgazebo_ros_camera.so">
      <ros>
        <namespace>/robot</namespace>
        <remapping>image_raw:=camera/image_raw</remapping>
        <remapping>camera_info:=camera/camera_info</remapping>
      </ros>
    </plugin>
  </sensor>
</gazebo>
```

### LIDAR Sensor

```xml
<link name="lidar_link">
  <visual>
    <geometry>
      <cylinder radius="0.05" length="0.07"/>
    </geometry>
  </visual>
</link>

<joint name="lidar_joint" type="fixed">
  <parent link="base_link"/>
  <child link="lidar_link"/>
  <origin xyz="0 0 0.2" rpy="0 0 0"/>
</joint>

<gazebo reference="lidar_link">
  <sensor type="ray" name="lidar">
    <pose>0 0 0 0 0 0</pose>
    <visualize>true</visualize>
    <update_rate>10</update_rate>
    <ray>
      <scan>
        <horizontal>
          <samples>360</samples>
          <resolution>1</resolution>
          <min_angle>-3.14159</min_angle>
          <max_angle>3.14159</max_angle>
        </horizontal>
      </scan>
      <range>
        <min>0.1</min>
        <max>10.0</max>
        <resolution>0.01</resolution>
      </range>
    </ray>
    <plugin name="gazebo_ros_lidar" filename="libgazebo_ros_ray_sensor.so">
      <ros>
        <namespace>/robot</namespace>
        <remapping>~/out:=scan</remapping>
      </ros>
      <output_type>sensor_msgs/LaserScan</output_type>
    </plugin>
  </sensor>
</gazebo>
```

## 9. XACRO: Modular URDF

**XACRO** (XML Macros) extends URDF with:
- **Variables**: Define once, use everywhere
- **Macros**: Reusable components
- **Math**: Calculate values
- **Includes**: Split into multiple files

### XACRO Example

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="my_robot">

  <!-- Properties (variables) -->
  <xacro:property name="wheel_radius" value="0.1"/>
  <xacro:property name="wheel_width" value="0.05"/>
  <xacro:property name="wheel_mass" value="0.5"/>

  <!-- Macro for wheel -->
  <xacro:macro name="wheel" params="prefix reflect">
    <link name="${prefix}_wheel">
      <visual>
        <geometry>
          <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
        </geometry>
        <material name="black"/>
      </visual>
      <collision>
        <geometry>
          <cylinder radius="${wheel_radius}" length="${wheel_width}"/>
        </geometry>
      </collision>
      <inertial>
        <mass value="${wheel_mass}"/>
        <inertia ixx="${wheel_mass * wheel_radius * wheel_radius / 2}"
                 iyy="${wheel_mass * wheel_radius * wheel_radius / 2}"
                 izz="${wheel_mass * wheel_radius * wheel_radius / 2}"
                 ixy="0" ixz="0" iyz="0"/>
      </inertial>
    </link>

    <joint name="${prefix}_wheel_joint" type="continuous">
      <parent link="base_link"/>
      <child link="${prefix}_wheel"/>
      <origin xyz="0 ${reflect * 0.3} 0" rpy="${pi/2} 0 0"/>
      <axis xyz="0 0 1"/>
    </joint>
  </xacro:macro>

  <!-- Use macro to create left and right wheels -->
  <xacro:wheel prefix="left" reflect="1"/>
  <xacro:wheel prefix="right" reflect="-1"/>

</robot>
```

### XACRO Benefits

1. **DRY Principle**: Don't repeat yourself
2. **Maintainability**: Change once, update everywhere
3. **Modularity**: Split robot into logical components
4. **Readability**: Variables make intent clear

### Converting XACRO to URDF

```bash
# Convert xacro to urdf
xacro my_robot.urdf.xacro > my_robot.urdf

# Or use in launch file (automatic conversion)
ros2 launch my_robot display.launch.py
```

## 10. URDF Best Practices

### Naming Conventions

```
base_link           # Root link (always)
left_wheel          # Descriptive, lowercase, underscores
camera_link         # Sensor links end with _link
elbow_joint         # Joints end with _joint
```

### Link Frame Placement

- **Origin at joint**: Place link origin where it connects to parent
- **Z-axis up**: Follow ROS convention
- **Consistent orientation**: All links use same convention

### Collision Geometry

- **Keep simple**: Use primitives (boxes, cylinders) when possible
- **Slightly larger**: Make collision geometry 5-10% larger than visual
- **Convex hulls**: For complex shapes, use convex decomposition

### Inertial Properties

- **Never zero**: Always provide mass and inertia
- **Realistic values**: Use CAD export or physics calculations
- **Center of mass**: Place accurately for stable simulation

### File Organization

```
my_robot_description/
├── urdf/
│   ├── my_robot.urdf.xacro      # Main file
│   ├── base.urdf.xacro          # Base component
│   ├── arm.urdf.xacro           # Arm component
│   └── sensors.urdf.xacro       # Sensors
├── meshes/
│   ├── visual/                  # High-poly meshes
│   └── collision/               # Simplified meshes
├── config/
│   └── joint_limits.yaml        # Joint configurations
└── launch/
    └── display.launch.py        # Visualization launch
```

## 11. Validating URDF

### Check URDF Syntax

```bash
# Check for errors
check_urdf my_robot.urdf

# View kinematic tree
urdf_to_graphiz my_robot.urdf
```

### Visualize in RViz

```bash
# Launch RViz with robot model
ros2 launch urdf_tutorial display.launch.py model:=my_robot.urdf
```

### Common Errors

| Error | Cause | Solution |
|-------|-------|----------|
| "No root link" | Multiple roots or cycles | Ensure tree structure |
| "Joint limit violation" | Invalid limit values | Check lower < upper |
| "Inertia not positive definite" | Invalid inertia tensor | Recalculate inertia |
| "Mesh not found" | Wrong file path | Use `package://` URI |

## 12. URDF for Humanoid Robots

### Humanoid-Specific Considerations

1. **Many DOF**: 30+ joints typical
2. **Symmetry**: Left/right arms and legs
3. **Balance**: Accurate mass distribution critical
4. **Foot contact**: Proper collision geometry for walking

### Simplified Humanoid Structure

```
base_link (torso)
├── head
│   └── camera_link
├── left_arm
│   ├── shoulder (3 DOF)
│   ├── elbow (1 DOF)
│   └── wrist (2 DOF)
├── right_arm (mirror of left)
├── left_leg
│   ├── hip (3 DOF)
│   ├── knee (1 DOF)
│   └── ankle (2 DOF)
└── right_leg (mirror of left)
```

## Summary

**Key Takeaways**:

1. **URDF** describes robot structure as a kinematic tree
2. **Links** are rigid bodies with visual, collision, and inertial properties
3. **Joints** connect links and define motion constraints
4. **XACRO** adds modularity and reusability to URDF
5. **Accurate inertia** is critical for realistic simulation
6. **Sensors** are added via Gazebo plugins

**Design Principles**:
- Keep collision geometry simple
- Use XACRO for complex robots
- Validate early and often
- Follow naming conventions
- Export inertia from CAD

**Next Steps**:
- Study [Code Examples](./code-examples) for complete URDF files
- Complete [Hands-On Lab](./hands-on-lab) to build your own robot
- Practice with [Exercises](./exercises) to master URDF

:::tip Mental Model
Think of URDF as a **blueprint** for your robot. Just as architects use blueprints to describe buildings, roboticists use URDF to describe robots. The simulator and controller read this blueprint to understand the robot's structure.
:::
