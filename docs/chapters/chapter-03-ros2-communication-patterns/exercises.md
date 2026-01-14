---
id: exercises
title: "Exercises: ROS 2 Communication Patterns"
sidebar_label: "Exercises"
sidebar_position: 5
description: "Practice exercises for mastering ROS 2 topics, services, actions, and parameters"
---

# Exercises: ROS 2 Communication Patterns

## Overview

These exercises will help you master ROS 2 communication patterns through hands-on practice. Complete them in order, as they build upon each other.

## Exercise 1: Temperature Sensor Publisher (Easy)

**Objective**: Create a publisher that simulates a temperature sensor.

**Requirements**:
- Publish to topic `/sensors/temperature`
- Use `sensor_msgs/Temperature` message type
- Publish at 2Hz
- Simulate temperature readings between 20-30°C with random variation

**Starter Code**:

```python
#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Temperature
import random

class TemperatureSensor(Node):
    def __init__(self):
        super().__init__('temperature_sensor')
        # TODO: Create publisher
        # TODO: Create timer

    def publish_temperature(self):
        # TODO: Create and publish temperature message
        pass

def main(args=None):
    rclpy.init(args=args)
    node = TemperatureSensor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

**Expected Output**:
```
[INFO] [temperature_sensor]: Temperature: 23.5°C
[INFO] [temperature_sensor]: Temperature: 24.2°C
[INFO] [temperature_sensor]: Temperature: 22.8°C
```

**Verification**:
```bash
ros2 topic echo /sensors/temperature
ros2 topic hz /sensors/temperature
```

---

## Exercise 2: Multi-Subscriber System (Medium)

**Objective**: Create a node that subscribes to multiple sensor topics and logs their data.

**Requirements**:
- Subscribe to `/sensors/temperature`
- Subscribe to `/robot/battery`
- Log combined sensor data every second
- Calculate and display average values

**Expected Output**:
```
[INFO] [sensor_monitor]: Temp: 23.5°C | Battery: 85.2%
[INFO] [sensor_monitor]: Temp: 24.1°C | Battery: 84.8%
```

**Hints**:
- Use multiple subscription callbacks
- Store latest values in class variables
- Use a timer for periodic logging

---

## Exercise 3: Calculator Service (Medium)

**Objective**: Create a service that performs basic arithmetic operations.

**Requirements**:
- Service name: `/calculator`
- Operations: add, subtract, multiply, divide
- Handle division by zero gracefully
- Return result and success status

**Custom Service Definition** (`Calculator.srv`):
```
float64 a
float64 b
string operation
---
float64 result
bool success
string message
```

**Test Commands**:
```bash
ros2 service call /calculator example_interfaces/srv/AddTwoInts "{a: 10, b: 5}"
```

---

## Exercise 4: Timed Action Server (Hard)

**Objective**: Create an action server that counts down from a specified time.

**Requirements**:
- Action name: `/countdown`
- Goal: target time in seconds
- Feedback: remaining time every second
- Result: completion status
- Support cancellation

**Expected Behavior**:
```
Goal: 10 seconds
Feedback: 9 seconds remaining
Feedback: 8 seconds remaining
...
Result: Countdown complete!
```

---

## Exercise 5: Configurable Robot Controller (Hard)

**Objective**: Create a robot controller with runtime-configurable parameters.

**Requirements**:
- Parameters:
  - `max_speed` (float, default: 1.0 m/s)
  - `acceleration` (float, default: 0.5 m/s²)
  - `safety_enabled` (bool, default: true)
- Validate parameter changes
- Reject invalid values
- Log parameter changes

**Test Commands**:
```bash
ros2 param set /robot_controller max_speed 2.0
ros2 param get /robot_controller max_speed
ros2 param dump /robot_controller
```

---

## Exercise 6: Emergency Stop System (Hard)

**Objective**: Build a safety system that monitors sensors and can trigger emergency stops.

**Requirements**:
- Subscribe to battery, temperature, and obstacle sensors
- Publish emergency stop commands when thresholds exceeded
- Provide service to reset emergency state
- Use parameters for threshold configuration
- Log all safety events

**System Architecture**:
```
Sensors → Safety Monitor → Emergency Stop Publisher
              ↓
         Reset Service
```

**Thresholds**:
- Battery &lt; 10%: Emergency stop
- Temperature &gt; 80°C: Emergency stop
- Obstacle &lt; 0.5m: Emergency stop

---

## Exercise 7: Multi-Pattern Integration (Expert)

**Objective**: Create a complete robot navigation system using all communication patterns.

**Requirements**:

1. **Topics**:
   - Subscribe: `/sensors/lidar`, `/sensors/imu`, `/sensors/gps`
   - Publish: `/cmd_vel`, `/robot_state`

2. **Services**:
   - `/get_current_position`: Query robot position
   - `/set_navigation_mode`: Change navigation mode

3. **Actions**:
   - `/navigate_to_waypoint`: Navigate to target
   - Provide feedback: distance remaining, ETA
   - Support cancellation and preemption

4. **Parameters**:
   - `max_velocity`, `obstacle_threshold`, `goal_tolerance`

**Bonus Challenges**:
- Add path planning visualization
- Implement obstacle avoidance
- Create launch file for entire system
- Add unit tests

---

## Exercise 8: Quality of Service (QoS) Exploration (Medium)

**Objective**: Experiment with different QoS settings and observe their effects.

**Tasks**:

1. Create publisher/subscriber with default QoS
2. Modify to use `BEST_EFFORT` reliability
3. Test with `TRANSIENT_LOCAL` durability
4. Compare behavior under packet loss

**QoS Profiles to Test**:
```python
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

# Profile 1: Sensor data
sensor_qos = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    depth=10
)

# Profile 2: Critical commands
command_qos = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    depth=10
)

# Profile 3: Configuration
config_qos = QoSProfile(
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    depth=1
)
```

**Questions to Answer**:
- What happens when publisher/subscriber QoS don't match?
- When should you use BEST_EFFORT vs RELIABLE?
- What's the purpose of TRANSIENT_LOCAL durability?

---

## Exercise 9: Service Timeout Handling (Medium)

**Objective**: Implement robust service client with timeout and retry logic.

**Requirements**:
- Call service with 5-second timeout
- Retry up to 3 times on failure
- Log each attempt
- Handle service unavailable gracefully

**Pseudocode**:
```python
max_retries = 3
timeout = 5.0

for attempt in range(max_retries):
    try:
        result = call_service_with_timeout(timeout)
        if result.success:
            return result
    except TimeoutException:
        log_warning(f"Attempt {attempt+1} failed")

log_error("Service call failed after all retries")
```

---

## Exercise 10: Action Preemption (Hard)

**Objective**: Implement an action server that handles goal preemption correctly.

**Requirements**:
- Accept new goals while executing current goal
- Cancel current goal when new goal arrives
- Clean up resources properly
- Return appropriate status codes

**Test Scenario**:
1. Send goal A (10 second task)
2. After 3 seconds, send goal B
3. Goal A should be canceled
4. Goal B should start immediately

---

## Challenge Projects

### Project 1: Autonomous Delivery Robot

Build a complete delivery robot system:
- Sensor fusion (LIDAR, camera, IMU)
- Path planning service
- Navigation action
- Battery monitoring
- Emergency stop system

### Project 2: Multi-Robot Coordination

Create a system where multiple robots coordinate:
- Each robot publishes its position
- Central coordinator assigns tasks
- Robots avoid collisions
- Use namespaces for multi-robot support

### Project 3: Teleoperation System

Build a remote control system:
- Keyboard/joystick input publisher
- Robot command subscriber
- Video stream publisher
- Latency monitoring
- Connection health checks

---

## Verification Checklist

For each exercise, verify:
- [ ] Code compiles without errors
- [ ] Node starts successfully
- [ ] Topics/services/actions appear in `ros2` CLI
- [ ] Expected behavior matches requirements
- [ ] Error handling works correctly
- [ ] Code follows ROS 2 best practices

## Submission Guidelines

For each exercise, submit:
1. Source code with comments
2. Launch file (if applicable)
3. README with instructions
4. Test results/screenshots
5. Lessons learned

## Additional Resources

- [ROS 2 Examples Repository](https://github.com/ros2/examples)
- [ROS 2 Tutorials](https://docs.ros.org/en/humble/Tutorials.html)
- [ROS 2 Design Patterns](https://design.ros2.org/)

## Next Steps

After completing these exercises:
- Take the [Quiz](./quiz) to test your knowledge
- Review [Resources](./resources) for advanced topics
- Move on to Chapter 4: URDF Modeling

---

**Good luck with your exercises!** Remember: practice makes perfect. Don't hesitate to experiment and break things—that's how you learn!
