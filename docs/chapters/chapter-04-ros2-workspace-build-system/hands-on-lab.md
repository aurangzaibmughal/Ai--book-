---
id: hands-on-lab
title: "Hands-On Lab: Creating Your First ROS 2 Workspace"
sidebar_label: "Hands-On Lab"
sidebar_position: 4
---

# Hands-On Lab: Creating Your First ROS 2 Workspace

## Lab Overview

**Objective**: Create a ROS 2 workspace from scratch, build a simple package, and understand the workspace structure.

**Time**: 30-45 minutes

**Prerequisites**: ROS 2 Humble installed, terminal access

## Step 1: Create Workspace Structure

Create the workspace directory and source space:

```bash
# Create workspace directory
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

# Verify structure
ls -la
```

**Expected Output**:
```
drwxr-xr-x  3 user user 4096 Jan 14 10:00 .
drwxr-xr-x 25 user user 4096 Jan 14 10:00 ..
drwxr-xr-x  2 user user 4096 Jan 14 10:00 src
```

✅ **Checkpoint**: You should see an empty `src/` directory.

## Step 2: Create a Python Package

Create a simple Python package:

```bash
cd ~/ros2_ws/src

# Create package
ros2 pkg create --build-type ament_python my_first_package \
  --dependencies rclpy std_msgs

# Verify package created
ls my_first_package/
```

**Expected Output**:
```
my_first_package  package.xml  resource  setup.cfg  setup.py  test
```

✅ **Checkpoint**: Package directory created with all required files.

## Step 3: Write a Simple Publisher Node

Create a publisher node:

```bash
cd ~/ros2_ws/src/my_first_package/my_first_package

# Create node file
cat > simple_publisher.py << 'EOF'
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class SimplePublisher(Node):
    def __init__(self):
        super().__init__('simple_publisher')
        self.publisher_ = self.create_publisher(String, 'hello_topic', 10)
        self.timer = self.create_timer(1.0, self.timer_callback)
        self.counter = 0
        self.get_logger().info('Simple Publisher started!')

    def timer_callback(self):
        msg = String()
        msg.data = f'Hello ROS 2! Count: {self.counter}'
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: "{msg.data}"')
        self.counter += 1

def main(args=None):
    rclpy.init(args=args)
    node = SimplePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
EOF

# Make executable
chmod +x simple_publisher.py
```

✅ **Checkpoint**: Node file created and executable.

## Step 4: Update setup.py

Add the node to setup.py entry points:

```bash
cd ~/ros2_ws/src/my_first_package

# Edit setup.py to add entry point
# Add this line in entry_points console_scripts:
# 'simple_publisher = my_first_package.simple_publisher:main',
```

**Updated setup.py entry_points section**:
```python
entry_points={
    'console_scripts': [
        'simple_publisher = my_first_package.simple_publisher:main',
    ],
},
```

✅ **Checkpoint**: setup.py configured with node entry point.

## Step 5: Build the Workspace

Build the workspace with colcon:

```bash
cd ~/ros2_ws

# Source ROS 2
source /opt/ros/humble/setup.bash

# Build with symlink install
colcon build --symlink-install

# Check build output
ls
```

**Expected Output**:
```
build  install  log  src
```

✅ **Checkpoint**: Workspace built successfully with build/, install/, log/ directories created.

## Step 6: Source the Workspace

Source the workspace to use your package:

```bash
# Source workspace
source ~/ros2_ws/install/setup.bash

# Verify package is available
ros2 pkg list | grep my_first_package
```

**Expected Output**:
```
my_first_package
```

✅ **Checkpoint**: Package is available in ROS 2 environment.

## Step 7: Run Your Node

Run the publisher node:

```bash
# Run the node
ros2 run my_first_package simple_publisher
```

**Expected Output**:
```
[INFO] [simple_publisher]: Simple Publisher started!
[INFO] [simple_publisher]: Publishing: "Hello ROS 2! Count: 0"
[INFO] [simple_publisher]: Publishing: "Hello ROS 2! Count: 1"
[INFO] [simple_publisher]: Publishing: "Hello ROS 2! Count: 2"
...
```

✅ **Checkpoint**: Node running and publishing messages.

## Step 8: Verify Topic Communication

In a new terminal, verify the topic:

```bash
# Source workspace
source ~/ros2_ws/install/setup.bash

# List topics
ros2 topic list

# Echo topic messages
ros2 topic echo /hello_topic
```

**Expected Output**:
```
data: 'Hello ROS 2! Count: 3'
---
data: 'Hello ROS 2! Count: 4'
---
```

✅ **Checkpoint**: Topic messages visible in second terminal.

## Step 9: Inspect Workspace Structure

Examine the workspace structure:

```bash
cd ~/ros2_ws

# View directory tree
tree -L 2 -d
```

**Expected Structure**:
```
.
├── build
│   └── my_first_package
├── install
│   ├── local_setup.bash
│   ├── my_first_package
│   └── setup.bash
├── log
│   └── latest_build
└── src
    └── my_first_package
```

✅ **Checkpoint**: Understand workspace directory organization.

## Step 10: Clean and Rebuild

Practice cleaning and rebuilding:

```bash
# Remove build artifacts
rm -rf build install log

# Rebuild
colcon build --symlink-install

# Source and test again
source install/setup.bash
ros2 run my_first_package simple_publisher
```

✅ **Checkpoint**: Successfully cleaned and rebuilt workspace.

## Lab Summary

You have successfully:
- ✅ Created a ROS 2 workspace structure
- ✅ Created a Python package with ros2 pkg create
- ✅ Written a simple publisher node
- ✅ Built the workspace with colcon
- ✅ Sourced the workspace
- ✅ Run and tested your node
- ✅ Verified topic communication
- ✅ Understood workspace directory structure

## Next Steps

- Create a subscriber node to receive messages
- Add a C++ package to the workspace
- Experiment with colcon build options
- Create a launch file for your node
