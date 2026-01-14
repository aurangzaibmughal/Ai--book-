---
id: hands-on-lab
title: "Hands-On Lab: Building Your First ROS 2 System"
sidebar_label: "Hands-On Lab"
sidebar_position: 7
description: "Build a complete ROS 2 system with multiple nodes, topics, and QoS policies"
---

# Hands-On Lab: Building Your First ROS 2 System

## Lab Overview

In this hands-on lab, you'll build a complete ROS 2 system that simulates a robot's sensor monitoring and control pipeline. You'll create multiple nodes that communicate via topics, configure QoS policies, and use ROS 2 tools to debug and visualize your system.

**What You'll Build:**
A robot health monitoring system with:
- Temperature sensor node (publisher)
- Battery monitor node (publisher)
- Health monitor node (subscriber)
- Emergency shutdown node (subscriber with QoS)

**Learning Outcomes:**
- Set up a ROS 2 workspace from scratch
- Create Python packages with proper structure
- Implement publishers and subscribers
- Configure QoS policies for different scenarios
- Use ROS 2 CLI tools for debugging
- Visualize node graphs with rqt_graph

**Estimated Time:** 90-120 minutes

## Prerequisites

- Ubuntu 22.04 LTS installed (native or VM)
- ROS 2 Humble installed (see [Part 1: Environment Setup](#part-1-environment-setup-15-minutes))
- Python 3.10+ installed
- Basic terminal/bash knowledge
- Completed reading of [Core Concepts](./concepts) and [Code Examples](./code-examples)

---

## Part 1: Environment Setup (15 minutes)

### Step 1.1: Install ROS 2 Humble

If you haven't installed ROS 2 yet, follow these steps:

```bash
# Set locale
sudo apt update && sudo apt install locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# Add ROS 2 apt repository
sudo apt install software-properties-common
sudo add-apt-repository universe
sudo apt update && sudo apt install curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# Install ROS 2 Humble Desktop
sudo apt update
sudo apt upgrade
sudo apt install ros-humble-desktop

# Install development tools
sudo apt install python3-colcon-common-extensions python3-rosdep
```

### Step 1.2: Source ROS 2 Environment

```bash
# Source ROS 2 setup (do this in every new terminal)
source /opt/ros/humble/setup.bash

# Add to .bashrc for automatic sourcing
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc

# Verify installation
ros2 --version
# Should output: ros2 cli version: 0.18.x
```

### Step 1.3: Create Workspace

```bash
# Create workspace directory structure
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws

# Build empty workspace (creates build/, install/, log/)
colcon build

# Source the workspace
source install/setup.bash

# Add to .bashrc (after ROS 2 source)
echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
```

:::tip Workspace Sourcing Order
Always source in this order:
1. `/opt/ros/humble/setup.bash` (ROS 2 installation)
2. `~/ros2_ws/install/setup.bash` (your workspace)

The workspace overlay takes precedence over the ROS 2 installation.
:::

---

## Part 2: Create the Package (10 minutes)

### Step 2.1: Create Python Package

```bash
cd ~/ros2_ws/src

# Create package with dependencies
ros2 pkg create --build-type ament_python robot_health_monitor \
    --dependencies rclpy std_msgs sensor_msgs

# Package structure created:
# robot_health_monitor/
# ├── package.xml          # Package metadata
# ├── setup.py             # Python package setup
# ├── setup.cfg            # Configuration
# ├── resource/            # Package marker
# └── robot_health_monitor/  # Python module
#     └── __init__.py
```

### Step 2.2: Understand Package Structure

**`package.xml`** - Package metadata and dependencies:
```xml
<?xml version="1.0"?>
<?xml-model href="http://download.ros.org/schema/package_format3.xsd" schematypens="http://www.w3.org/2001/XMLSchema"?>
<package format="3">
  <name>robot_health_monitor</name>
  <version>0.0.1</version>
  <description>Robot health monitoring system</description>
  <maintainer email="you@example.com">Your Name</maintainer>
  <license>Apache-2.0</license>

  <depend>rclpy</depend>
  <depend>std_msgs</depend>
  <depend>sensor_msgs</depend>

  <test_depend>ament_copyright</test_depend>
  <test_depend>ament_flake8</test_depend>
  <test_depend>ament_pep257</test_depend>
  <test_depend>python3-pytest</test_depend>

  <export>
    <build_type>ament_python</build_type>
  </export>
</package>
```

**`setup.py`** - Python package configuration (we'll modify this later)

---

## Part 3: Implement Temperature Sensor Node (15 minutes)

### Step 3.1: Create Temperature Sensor

Create file: `~/ros2_ws/src/robot_health_monitor/robot_health_monitor/temperature_sensor.py`

```python
#!/usr/bin/env python3
"""
Temperature Sensor Node
Simulates a robot's internal temperature sensor
Publishes at 10Hz with realistic variations
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Temperature
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
import random
import math


class TemperatureSensorNode(Node):
    """Simulates temperature sensor with realistic behavior"""

    def __init__(self):
        super().__init__('temperature_sensor')

        # Declare parameters
        self.declare_parameter('base_temperature', 25.0)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('frame_id', 'base_link')

        # Get parameters
        self.base_temp = self.get_parameter('base_temperature').value
        rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value

        # Configure QoS for sensor data
        # BEST_EFFORT: High-frequency sensor data, occasional loss acceptable
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        # Create publisher
        self.publisher_ = self.create_publisher(
            Temperature,
            'robot/temperature',
            sensor_qos
        )

        # Create timer
        self.timer = self.create_timer(1.0 / rate, self.publish_temperature)

        # Simulation state
        self.time_elapsed = 0.0
        self.heating_cycle = 0.0

        self.get_logger().info(
            f'Temperature sensor started: '
            f'base={self.base_temp}°C, rate={rate}Hz'
        )

    def publish_temperature(self):
        """Publish temperature with realistic variations"""
        # Simulate heating/cooling cycle (sine wave)
        self.heating_cycle += 0.1
        cycle_variation = 2.0 * math.sin(self.heating_cycle)

        # Add random noise
        noise = random.uniform(-0.3, 0.3)

        # Calculate temperature
        temperature = self.base_temp + cycle_variation + noise

        # Create message
        msg = Temperature()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.temperature = temperature
        msg.variance = 0.1  # Sensor accuracy ±0.1°C

        # Publish
        self.publisher_.publish(msg)

        # Log occasionally
        self.time_elapsed += 1.0 / 10.0
        if self.time_elapsed >= 1.0:
            self.get_logger().debug(f'Temperature: {temperature:.2f}°C')
            self.time_elapsed = 0.0


def main(args=None):
    rclpy.init(args=args)
    node = TemperatureSensorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Step 3.2: Make Executable

```bash
chmod +x ~/ros2_ws/src/robot_health_monitor/robot_health_monitor/temperature_sensor.py
```

---

## Part 4: Implement Battery Monitor Node (15 minutes)

### Step 4.1: Create Battery Monitor

Create file: `~/ros2_ws/src/robot_health_monitor/robot_health_monitor/battery_monitor.py`

```python
#!/usr/bin/env python3
"""
Battery Monitor Node
Simulates battery discharge and publishes battery state
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
import random


class BatteryMonitorNode(Node):
    """Monitors and publishes battery state"""

    def __init__(self):
        super().__init__('battery_monitor')

        # Declare parameters
        self.declare_parameter('initial_charge', 100.0)
        self.declare_parameter('discharge_rate', 0.1)  # % per second
        self.declare_parameter('publish_rate', 1.0)    # 1Hz

        # Get parameters
        self.charge_percentage = self.get_parameter('initial_charge').value
        self.discharge_rate = self.get_parameter('discharge_rate').value
        rate = self.get_parameter('publish_rate').value

        # Configure QoS
        # RELIABLE + TRANSIENT_LOCAL: Critical state, late-joiners need it
        battery_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1
        )

        # Create publisher
        self.publisher_ = self.create_publisher(
            BatteryState,
            'robot/battery_state',
            battery_qos
        )

        # Create timer
        self.timer = self.create_timer(1.0 / rate, self.publish_battery_state)

        self.get_logger().info(
            f'Battery monitor started: charge={self.charge_percentage}%'
        )

    def publish_battery_state(self):
        """Publish battery state and simulate discharge"""
        # Simulate discharge
        self.charge_percentage -= self.discharge_rate
        self.charge_percentage = max(0.0, self.charge_percentage)

        # Add small random variation
        actual_charge = self.charge_percentage + random.uniform(-0.5, 0.5)
        actual_charge = max(0.0, min(100.0, actual_charge))

        # Create message
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'

        # Battery state
        msg.voltage = 12.0 * (actual_charge / 100.0)  # 0-12V
        msg.current = -2.5  # Discharging at 2.5A
        msg.charge = actual_charge
        msg.capacity = 100.0
        msg.design_capacity = 100.0
        msg.percentage = actual_charge / 100.0

        # Power supply status
        if actual_charge > 20.0:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        elif actual_charge > 5.0:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_NOT_CHARGING
        else:
            msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_UNKNOWN

        # Publish
        self.publisher_.publish(msg)

        # Log
        self.get_logger().info(
            f'Battery: {actual_charge:.1f}% ({msg.voltage:.2f}V)'
        )

        # Warn if low
        if actual_charge < 20.0:
            self.get_logger().warn(f'Low battery: {actual_charge:.1f}%')


def main(args=None):
    rclpy.init(args=args)
    node = BatteryMonitorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Part 5: Implement Health Monitor Node (20 minutes)

### Step 5.1: Create Health Monitor

Create file: `~/ros2_ws/src/robot_health_monitor/robot_health_monitor/health_monitor.py`

```python
#!/usr/bin/env python3
"""
Health Monitor Node
Subscribes to temperature and battery, monitors robot health
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Temperature, BatteryState
from std_msgs.msg import String
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy


class HealthMonitorNode(Node):
    """Monitors robot health from multiple sensors"""

    def __init__(self):
        super().__init__('health_monitor')

        # Declare parameters
        self.declare_parameter('temp_warning', 28.0)
        self.declare_parameter('temp_critical', 32.0)
        self.declare_parameter('battery_warning', 20.0)
        self.declare_parameter('battery_critical', 10.0)

        # Get parameters
        self.temp_warning = self.get_parameter('temp_warning').value
        self.temp_critical = self.get_parameter('temp_critical').value
        self.battery_warning = self.get_parameter('battery_warning').value
        self.battery_critical = self.get_parameter('battery_critical').value

        # State tracking
        self.last_temperature = None
        self.last_battery = None
        self.health_status = "HEALTHY"

        # Subscribe to temperature (BEST_EFFORT to match publisher)
        temp_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=5
        )
        self.temp_sub = self.create_subscription(
            Temperature,
            'robot/temperature',
            self.temperature_callback,
            temp_qos
        )

        # Subscribe to battery (RELIABLE + TRANSIENT_LOCAL to match publisher)
        battery_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=1
        )
        self.battery_sub = self.create_subscription(
            BatteryState,
            'robot/battery_state',
            self.battery_callback,
            battery_qos
        )

        # Publish health status
        self.health_pub = self.create_publisher(
            String,
            'robot/health_status',
            10
        )

        # Timer to publish health status
        self.timer = self.create_timer(1.0, self.publish_health_status)

        self.get_logger().info('Health monitor started')

    def temperature_callback(self, msg):
        """Handle temperature updates"""
        self.last_temperature = msg.temperature

        if msg.temperature >= self.temp_critical:
            self.get_logger().error(
                f'CRITICAL TEMPERATURE: {msg.temperature:.2f}°C'
            )
            self.health_status = "CRITICAL"
        elif msg.temperature >= self.temp_warning:
            self.get_logger().warn(
                f'High temperature: {msg.temperature:.2f}°C'
            )
            if self.health_status == "HEALTHY":
                self.health_status = "WARNING"

    def battery_callback(self, msg):
        """Handle battery updates"""
        self.last_battery = msg.percentage * 100.0

        if self.last_battery <= self.battery_critical:
            self.get_logger().error(
                f'CRITICAL BATTERY: {self.last_battery:.1f}%'
            )
            self.health_status = "CRITICAL"
        elif self.last_battery <= self.battery_warning:
            self.get_logger().warn(
                f'Low battery: {self.last_battery:.1f}%'
            )
            if self.health_status == "HEALTHY":
                self.health_status = "WARNING"

    def publish_health_status(self):
        """Publish overall health status"""
        if self.last_temperature is None or self.last_battery is None:
            self.get_logger().warn('Waiting for sensor data...')
            return

        # Determine overall health
        temp_ok = self.last_temperature < self.temp_warning
        battery_ok = self.last_battery > self.battery_warning

        if temp_ok and battery_ok:
            self.health_status = "HEALTHY"

        # Publish status
        msg = String()
        msg.data = f"Status: {self.health_status} | " \
                   f"Temp: {self.last_temperature:.1f}°C | " \
                   f"Battery: {self.last_battery:.1f}%"

        self.health_pub.publish(msg)

        # Log based on status
        if self.health_status == "CRITICAL":
            self.get_logger().error(msg.data)
        elif self.health_status == "WARNING":
            self.get_logger().warn(msg.data)
        else:
            self.get_logger().info(msg.data)


def main(args=None):
    rclpy.init(args=args)
    node = HealthMonitorNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Part 6: Configure Package and Build (10 minutes)

### Step 6.1: Update setup.py

Edit `~/ros2_ws/src/robot_health_monitor/setup.py`:

```python
from setuptools import setup

package_name = 'robot_health_monitor'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='you@example.com',
    description='Robot health monitoring system',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'temperature_sensor = robot_health_monitor.temperature_sensor:main',
            'battery_monitor = robot_health_monitor.battery_monitor:main',
            'health_monitor = robot_health_monitor.health_monitor:main',
        ],
    },
)
```

### Step 6.2: Build the Package

```bash
cd ~/ros2_ws

# Build only our package
colcon build --packages-select robot_health_monitor

# Source the workspace
source install/setup.bash

# Verify installation
ros2 pkg list | grep robot_health_monitor
```

:::warning Common Build Errors
- **"Package not found"**: Make sure you're in `~/ros2_ws` directory
- **"Setup.py error"**: Check indentation in setup.py
- **"Module not found"**: Ensure `__init__.py` exists in package directory
:::

---

## Part 7: Run and Test the System (20 minutes)

### Step 7.1: Run Individual Nodes

```bash
# Terminal 1: Temperature sensor
ros2 run robot_health_monitor temperature_sensor

# Terminal 2: Battery monitor
ros2 run robot_health_monitor battery_monitor

# Terminal 3: Health monitor
ros2 run robot_health_monitor health_monitor

# Terminal 4: Monitor health status
ros2 topic echo /robot/health_status
```

### Step 7.2: Use ROS 2 CLI Tools

```bash
# List all running nodes
ros2 node list

# Get info about health_monitor node
ros2 node info /health_monitor

# List all topics
ros2 topic list

# Check topic details with QoS
ros2 topic info /robot/temperature -v
ros2 topic info /robot/battery_state -v

# Check publishing rates
ros2 topic hz /robot/temperature
ros2 topic hz /robot/battery_state

# Check bandwidth usage
ros2 topic bw /robot/temperature
```

### Step 7.3: Visualize Node Graph

```bash
# Install rqt_graph if not already installed
sudo apt install ros-humble-rqt-graph

# Launch graph visualization
ros2 run rqt_graph rqt_graph
```

You should see:
- 3 nodes (ovals)
- 3 topics (rectangles)
- Arrows showing data flow

### Step 7.4: Test with Custom Parameters

```bash
# Run with custom temperature thresholds
ros2 run robot_health_monitor health_monitor \
    --ros-args \
    -p temp_warning:=26.0 \
    -p temp_critical:=30.0

# Run battery with faster discharge
ros2 run robot_health_monitor battery_monitor \
    --ros-args \
    -p discharge_rate:=0.5

# Run temperature sensor at higher rate
ros2 run robot_health_monitor temperature_sensor \
    --ros-args \
    -p publish_rate:=20.0 \
    -p base_temperature:=27.0
```

---

## Part 8: Debugging and Troubleshooting (10 minutes)

### Common Issues and Solutions

#### Issue 1: Nodes Not Communicating

**Symptom**: Health monitor shows "Waiting for sensor data..."

**Debug**:
```bash
# Check if topics exist
ros2 topic list

# Check QoS compatibility
ros2 topic info /robot/temperature -v

# Echo topic to verify data
ros2 topic echo /robot/temperature --once
```

**Solution**: Ensure QoS policies match between publisher and subscriber

#### Issue 2: High CPU Usage

**Symptom**: System becomes slow

**Debug**:
```bash
# Check publishing rates
ros2 topic hz /robot/temperature

# Monitor system resources
top
```

**Solution**: Reduce publish rate or use BEST_EFFORT QoS

#### Issue 3: Late-Joiner Missing Data

**Symptom**: Health monitor started late doesn't receive battery state

**Debug**:
```bash
# Check durability policy
ros2 topic info /robot/battery_state -v
```

**Solution**: Battery monitor uses TRANSIENT_LOCAL, so late-joiners should receive last message. If not, restart battery_monitor.

---

## Part 9: Experiments and Extensions (15 minutes)

### Experiment 1: QoS Mismatch

Try creating incompatible QoS:

```bash
# Terminal 1: Publish with BEST_EFFORT
ros2 topic pub /test std_msgs/String "data: 'hello'" \
    --qos-reliability best_effort

# Terminal 2: Subscribe with RELIABLE (won't work!)
ros2 topic echo /test --qos-reliability reliable
```

**Observation**: No data received due to QoS incompatibility

### Experiment 2: Network Simulation

Simulate network issues:

```bash
# Add artificial latency (requires tc tool)
sudo tc qdisc add dev lo root netem delay 100ms

# Observe impact on RELIABLE vs BEST_EFFORT

# Remove latency
sudo tc qdisc del dev lo root
```

### Experiment 3: Add Emergency Shutdown

Create `emergency_shutdown.py`:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class EmergencyShutdownNode(Node):
    def __init__(self):
        super().__init__('emergency_shutdown')

        self.subscription = self.create_subscription(
            String,
            'robot/health_status',
            self.health_callback,
            10
        )

    def health_callback(self, msg):
        if "CRITICAL" in msg.data:
            self.get_logger().fatal('EMERGENCY SHUTDOWN TRIGGERED!')
            # In real robot: stop motors, save state, etc.


def main(args=None):
    rclpy.init(args=args)
    node = EmergencyShutdownNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

---

## Lab Deliverables

### Checklist

- [ ] ROS 2 Humble installed and sourced
- [ ] Workspace created at `~/ros2_ws`
- [ ] Package `robot_health_monitor` created
- [ ] All three nodes implemented and executable
- [ ] Package builds without errors
- [ ] All nodes run successfully
- [ ] Node graph visualized with rqt_graph
- [ ] QoS policies tested and understood
- [ ] At least one experiment completed

### Screenshots to Capture

1. Terminal showing all three nodes running
2. `rqt_graph` showing node connections
3. `ros2 topic info -v` output showing QoS settings
4. Health monitor output showing status changes

### Questions to Answer

1. What happens if you start the health_monitor before the sensor nodes?
2. Why does the battery monitor use TRANSIENT_LOCAL durability?
3. What would happen if temperature sensor used RELIABLE instead of BEST_EFFORT?
4. How would you modify the system to support multiple robots?

---

## Summary

**What You Built:**
- ✅ Complete ROS 2 workspace
- ✅ Multi-node distributed system
- ✅ Publishers with different QoS policies
- ✅ Subscribers with QoS matching
- ✅ Parameter-based configuration
- ✅ Real-time health monitoring system

**Skills Acquired:**
- ✅ ROS 2 package creation
- ✅ Node implementation in Python
- ✅ QoS policy configuration
- ✅ ROS 2 CLI tool usage
- ✅ System debugging and visualization

**Next Steps:**
- Complete the [Exercises](./exercises) to reinforce learning
- Take the [Quiz](./quiz) to test understanding
- Explore [Additional Resources](./resources) for deeper knowledge
- Move to Chapter 3 to learn about ROS 2 communication patterns in detail

:::tip Congratulations!
You've built your first complete ROS 2 system! This foundation will serve you throughout the course as we add simulation, perception, and AI capabilities.
:::
