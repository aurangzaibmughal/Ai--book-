---
id: exercises
title: "Exercises: URDF Robot Modeling"
sidebar_label: "Exercises"
sidebar_position: 5
description: "Practice exercises for mastering URDF robot modeling"
---

# Exercises: URDF Robot Modeling

## Overview

These exercises will help you master URDF robot modeling through hands-on practice. Complete them in order, as they build upon each other.

---

## Exercise 1: Simple Box Robot (Easy)

**Objective**: Create a basic robot with a single box-shaped link.

**Requirements**:
- Robot name: `box_robot`
- Single link: `base_link`
- Box dimensions: 0.5m x 0.5m x 0.3m
- Mass: 10kg
- Blue color

**Validation**:
```bash
check_urdf box_robot.urdf
ros2 launch urdf_tutorial display.launch.py model:=box_robot.urdf
```

**Expected Output**: A blue box displayed in RViz.

---

## Exercise 2: Two-Wheeled Robot (Medium)

**Objective**: Create a differential drive robot with two wheels.

**Requirements**:
- Base link (box): 0.4m x 0.3m x 0.15m
- Two wheels (cylinders): radius 0.08m, length 0.04m
- Continuous joints for wheels
- Proper wheel placement (left and right sides)
- Calculate realistic inertia values

**Hints**:
- Wheels should rotate around Y-axis
- Use `rpy="1.5707 0 0"` to orient cylinders horizontally
- Wheel spacing should match base width

---

## Exercise 3: Four-Wheeled Robot (Medium)

**Objective**: Extend Exercise 2 to create a four-wheeled robot.

**Requirements**:
- Add front and rear wheel pairs
- All wheels should be continuous joints
- Maintain proper spacing and alignment
- Add caster wheels or fixed wheels for stability

**Challenge**: Make the front wheels steerable (revolute joints with limits).

---

## Exercise 4: Robot Arm (Hard)

**Objective**: Create a 3-DOF robot arm.

**Requirements**:
- Base link (cylinder)
- 3 arm links (cylinders or boxes)
- 3 revolute joints with appropriate limits
- Joint 1: Rotates around Z-axis (±180°)
- Joint 2: Rotates around Y-axis (±90°)
- Joint 3: Rotates around Y-axis (±90°)
- End effector link

**Joint Limits**:
```xml
<limit lower="-3.14" upper="3.14" effort="10.0" velocity="1.0"/>
```

**Validation**: Use joint_state_publisher_gui to move joints.

---

## Exercise 5: Sensor Integration (Medium)

**Objective**: Add multiple sensors to a mobile robot.

**Requirements**:
- Base mobile robot (from Exercise 2 or 3)
- LIDAR sensor on top (cylinder)
- Front-facing camera (small box)
- IMU sensor (tiny box, can be inside base)
- All sensors attached with fixed joints

**Sensor Specifications**:
- LIDAR: radius 0.05m, height 0.07m, positioned at top center
- Camera: 0.05m x 0.1m x 0.05m, positioned at front
- IMU: 0.02m x 0.02m x 0.01m, positioned at center of base

---

## Exercise 6: Inertia Calculation (Hard)

**Objective**: Calculate and verify inertia tensors for all links.

**Requirements**:
- Use the inertia formulas for box, cylinder, and sphere
- Calculate inertia for each link in your robot
- Verify values are physically realistic
- Document calculations

**Formulas**:

**Box** (dimensions: x, y, z):
```
Ixx = (1/12) * m * (y² + z²)
Iyy = (1/12) * m * (x² + z²)
Izz = (1/12) * m * (x² + y²)
```

**Cylinder** (radius: r, length: l, axis along z):
```
Ixx = Iyy = (1/12) * m * (3r² + l²)
Izz = (1/2) * m * r²
```

**Sphere** (radius: r):
```
Ixx = Iyy = Izz = (2/5) * m * r²
```

---

## Exercise 7: Humanoid Robot Torso (Hard)

**Objective**: Create a simplified humanoid torso with arms.

**Requirements**:
- Torso (main body)
- Head with pan-tilt joints
- Two arms, each with:
  - Shoulder joint (revolute, 3-DOF if possible)
  - Elbow joint (revolute, 1-DOF)
  - Wrist joint (revolute, 1-DOF)

**Joint Hierarchy**:
```
base_link (torso)
├── head_pan_joint → head_pan_link
│   └── head_tilt_joint → head_link
├── left_shoulder_joint → left_upper_arm
│   └── left_elbow_joint → left_forearm
│       └── left_wrist_joint → left_hand
└── right_shoulder_joint → right_upper_arm
    └── right_elbow_joint → right_forearm
        └── right_wrist_joint → right_hand
```

---

## Exercise 8: Gripper Design (Hard)

**Objective**: Design a simple parallel gripper.

**Requirements**:
- Palm link (base of gripper)
- Two finger links
- Prismatic joints for fingers (linear motion)
- Joint limits: 0 to 0.08m
- Synchronized motion (both fingers move together)

**Gripper Specifications**:
- Palm: 0.1m x 0.08m x 0.02m
- Fingers: 0.08m x 0.02m x 0.01m
- Finger travel: 0-80mm

---

## Exercise 9: Mobile Manipulator (Expert)

**Objective**: Combine a mobile base with a robot arm.

**Requirements**:
- Mobile base from Exercise 3
- Robot arm from Exercise 4 mounted on base
- Gripper from Exercise 8 at end of arm
- All sensors from Exercise 5
- Proper mass distribution and inertia

**System Specifications**:
- Total DOF: 4 (wheels) + 3 (arm) + 2 (gripper) = 9
- Total mass: &lt;50kg
- Arm reach: &gt;0.5m
- Gripper capacity: 1kg

---

## Exercise 10: URDF Macros with Xacro (Expert)

**Objective**: Convert your URDF to Xacro format with reusable macros.

**Requirements**:
- Create macro for wheel (reuse for all wheels)
- Create macro for arm link (reuse for all arm segments)
- Use properties for common dimensions
- Parameterize colors and materials

**Example Macro**:
```xml
<xacro:macro name="wheel" params="prefix reflect">
  <link name="${prefix}_wheel">
    <visual>
      <geometry>
        <cylinder radius="${wheel_radius}" length="${wheel_length}"/>
      </geometry>
      <material name="black"/>
    </visual>
    <collision>
      <geometry>
        <cylinder radius="${wheel_radius}" length="${wheel_length}"/>
      </geometry>
    </collision>
    <inertial>
      <mass value="${wheel_mass}"/>
      <inertia ixx="${wheel_ixx}" ixy="0.0" ixz="0.0"
               iyy="${wheel_iyy}" iyz="0.0" izz="${wheel_izz}"/>
    </inertial>
  </link>

  <joint name="${prefix}_wheel_joint" type="continuous">
    <parent link="base_link"/>
    <child link="${prefix}_wheel"/>
    <origin xyz="0 ${reflect*wheel_offset} 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
  </joint>
</xacro:macro>

<!-- Use macro -->
<xacro:wheel prefix="left" reflect="1"/>
<xacro:wheel prefix="right" reflect="-1"/>
```

---

## Exercise 11: Mesh Integration (Medium)

**Objective**: Replace primitive shapes with mesh files.

**Requirements**:
- Find or create STL/DAE mesh files
- Replace at least 3 links with meshes
- Adjust scale if needed
- Maintain collision geometries as primitives

**Mesh Sources**:
- [GrabCAD](https://grabcad.com/)
- [Thingiverse](https://www.thingiverse.com/)
- Create your own in Blender/FreeCAD

**Example**:
```xml
<visual>
  <geometry>
    <mesh filename="package://my_robot_description/meshes/base.stl" scale="0.001 0.001 0.001"/>
  </geometry>
</visual>
```

---

## Exercise 12: Gazebo Preparation (Hard)

**Objective**: Add Gazebo-specific tags to your URDF.

**Requirements**:
- Add `<gazebo>` tags for all links
- Specify materials and colors
- Add friction coefficients (mu1, mu2)
- Prepare for physics simulation

**Example**:
```xml
<gazebo reference="base_link">
  <material>Gazebo/Blue</material>
  <mu1>0.2</mu1>
  <mu2>0.2</mu2>
  <kp>1000000.0</kp>
  <kd>100.0</kd>
</gazebo>

<gazebo reference="left_wheel">
  <material>Gazebo/Black</material>
  <mu1>1.0</mu1>
  <mu2>1.0</mu2>
</gazebo>
```

---

## Challenge Projects

### Project 1: Quadruped Robot

Design a four-legged robot:
- 4 legs, each with 3 joints (hip, knee, ankle)
- Body with IMU sensor
- Total 12 DOF
- Realistic mass distribution

### Project 2: Drone Model

Create a quadcopter URDF:
- Central body
- 4 propeller arms
- 4 propellers (continuous joints)
- Camera gimbal (2-DOF)

### Project 3: Humanoid Robot

Full humanoid with:
- Torso and head
- 2 arms (7-DOF each)
- 2 legs (6-DOF each)
- Hands with fingers
- Total &gt;30 DOF

---

## Verification Checklist

For each exercise, verify:
- [ ] URDF passes `check_urdf` validation
- [ ] Robot displays correctly in RViz
- [ ] All joints have proper limits
- [ ] Inertia values are realistic
- [ ] Collision geometries are appropriate
- [ ] Materials and colors are defined
- [ ] Joint axes are correct
- [ ] Origins and transforms are accurate

---

## Submission Guidelines

For each exercise, submit:
1. URDF file with comments
2. Launch file for visualization
3. Screenshots from RViz
4. Inertia calculations (if applicable)
5. README with instructions

---

## Testing Commands

```bash
# Validate URDF
check_urdf my_robot.urdf

# Generate PDF visualization
urdf_to_graphiz my_robot.urdf

# Launch in RViz
ros2 launch urdf_tutorial display.launch.py model:=my_robot.urdf

# Check joint limits
ros2 run joint_state_publisher_gui joint_state_publisher_gui
```

---

## Common Mistakes to Avoid

1. **Incorrect joint axes**: Always verify rotation direction
2. **Missing inertia**: All links need inertial properties
3. **Wrong origin**: Check xyz and rpy values carefully
4. **Unrealistic masses**: Use realistic values for simulation
5. **Collision geometry mismatch**: Should approximate visual geometry
6. **Closed kinematic chains**: URDF only supports tree structures

---

## Additional Resources

- [URDF Tutorials](https://docs.ros.org/en/humble/Tutorials/Intermediate/URDF/URDF-Main.html)
- [Xacro Documentation](http://wiki.ros.org/xacro)
- [SolidWorks to URDF Exporter](http://wiki.ros.org/sw_urdf_exporter)
- [Inertia Calculator](https://github.com/ros/robot_model/tree/humble/urdf_tutorial)

---

## Next Steps

After completing these exercises:
- Review [Concepts](./concepts) for deeper understanding
- Move on to Chapter 5: ROS 2 Control
- Prepare your robot for Gazebo simulation

**Good luck with your URDF modeling!**
