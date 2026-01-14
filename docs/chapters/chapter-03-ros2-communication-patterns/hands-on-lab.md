---
id: hands-on-lab
title: "Hands-On Lab: ROS 2 Communication Patterns"
sidebar_label: "Hands-On Lab"
sidebar_position: 4
description: "Practical exercises for implementing ROS 2 topics, services, actions, and parameters"
---

# Hands-On Lab: ROS 2 Communication Patterns

## Overview

In this hands-on lab, you'll implement a complete ROS 2 system using all four communication patterns: topics, services, actions, and parameters.

## Prerequisites

- Completed Chapter 2: ROS 2 Architecture
- ROS 2 Humble installed
- Basic Python programming knowledge
- Understanding of ROS 2 concepts from previous sections

## Lab Objectives

By the end of this lab, you will:
- Create publishers and subscribers for continuous data streams
- Implement service servers and clients for request-response operations
- Build action servers and clients for long-running tasks
- Configure nodes using parameters
- Integrate all patterns into a cohesive system

## Lab Structure

This lab is divided into four parts:

1. **Part 1: Topics** - Implement a sensor data publisher/subscriber system
2. **Part 2: Services** - Create a computation service
3. **Part 3: Actions** - Build a goal-based task system
4. **Part 4: Integration** - Combine all patterns into a complete application

## Part 1: Topics - Sensor Data System

### Step 1: Create a Battery Monitor Publisher

Create a node that publishes battery state information at 1Hz.

```python
#!/usr/bin/env python3
"""
Battery Monitor Publisher
Publishes battery state information
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
import random

class BatteryPublisher(Node):
    def __init__(self):
        super().__init__('battery_publisher')

        self.publisher_ = self.create_publisher(
            BatteryState,
            'robot/battery',
            10
        )

        self.timer = self.create_timer(1.0, self.publish_battery_state)
        self.voltage = 12.0

        self.get_logger().info('Battery publisher started')

    def publish_battery_state(self):
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = self.voltage
        msg.percentage = (self.voltage - 10.0) / 2.6 * 100.0
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

        # Simulate battery drain
        self.voltage -= 0.01
        if self.voltage < 10.0:
            self.voltage = 12.6

        self.publisher_.publish(msg)
        self.get_logger().info(f'Battery: {msg.percentage:.1f}%')

def main(args=None):
    rclpy.init(args=args)
    node = BatteryPublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Step 2: Create a Battery Monitor Subscriber

Create a node that subscribes to battery state and logs warnings.

```python
#!/usr/bin/env python3
"""
Battery Monitor Subscriber
Monitors battery state and logs warnings
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState

class BatterySubscriber(Node):
    def __init__(self):
        super().__init__('battery_subscriber')

        self.subscription = self.create_subscription(
            BatteryState,
            'robot/battery',
            self.battery_callback,
            10
        )

        self.get_logger().info('Battery subscriber started')

    def battery_callback(self, msg):
        percentage = msg.percentage

        if percentage < 20.0:
            self.get_logger().warn(f'Low battery: {percentage:.1f}%')
        elif percentage < 50.0:
            self.get_logger().info(f'Battery: {percentage:.1f}%')

def main(args=None):
    rclpy.init(args=args)
    node = BatterySubscriber()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Step 3: Test the Topic System

Run both nodes in separate terminals:

```bash
# Terminal 1
python3 battery_publisher.py

# Terminal 2
python3 battery_subscriber.py
```

## Part 2: Services - Computation Service

### Step 1: Create a Service Server

Create a service that computes inverse kinematics.

```python
#!/usr/bin/env python3
"""
IK Service Server
Computes inverse kinematics for a 2-DOF arm
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts
import math

class IKServiceServer(Node):
    def __init__(self):
        super().__init__('ik_service_server')

        self.srv = self.create_service(
            AddTwoInts,
            'compute_ik',
            self.compute_ik_callback
        )

        self.get_logger().info('IK service server ready')

    def compute_ik_callback(self, request, response):
        # Simplified 2-DOF IK
        x = request.a
        y = request.b

        # Compute joint angles
        joint1 = math.atan2(y, x)
        r = math.sqrt(x**2 + y**2)

        response.sum = int(joint1 * 100)  # Convert to int for demo

        self.get_logger().info(f'IK computed: ({x}, {y}) -> {joint1:.2f} rad')

        return response

def main(args=None):
    rclpy.init(args=args)
    node = IKServiceServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

### Step 2: Create a Service Client

```python
#!/usr/bin/env python3
"""
IK Service Client
Calls the IK service
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts

class IKServiceClient(Node):
    def __init__(self):
        super().__init__('ik_service_client')

        self.client = self.create_client(AddTwoInts, 'compute_ik')

        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for service...')

        self.get_logger().info('Service available')

    def call_ik(self, x, y):
        request = AddTwoInts.Request()
        request.a = x
        request.b = y

        future = self.client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        response = future.result()
        self.get_logger().info(f'Result: {response.sum}')

        return response

def main(args=None):
    rclpy.init(args=args)
    node = IKServiceClient()

    # Test calls
    node.call_ik(1, 1)
    node.call_ik(2, 3)

    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

## Part 3: Actions - Goal-Based Tasks

### Step 1: Create an Action Server

Create an action server for a navigation task.

```python
#!/usr/bin/env python3
"""
Navigation Action Server
Simulates robot navigation to a goal
"""

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from example_interfaces.action import Fibonacci
import time

class NavigationActionServer(Node):
    def __init__(self):
        super().__init__('navigation_action_server')

        self._action_server = ActionServer(
            self,
            Fibonacci,
            'navigate_to_goal',
            self.execute_callback
        )

        self.get_logger().info('Navigation action server ready')

    def execute_callback(self, goal_handle):
        self.get_logger().info('Executing navigation...')

        feedback_msg = Fibonacci.Feedback()

        for i in range(10):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Navigation canceled')
                return Fibonacci.Result()

            # Publish feedback
            feedback_msg.sequence = [i]
            goal_handle.publish_feedback(feedback_msg)

            self.get_logger().info(f'Progress: {i*10}%')
            time.sleep(0.5)

        goal_handle.succeed()

        result = Fibonacci.Result()
        result.sequence = [10]

        self.get_logger().info('Navigation complete!')

        return result

def main(args=None):
    rclpy.init(args=args)
    node = NavigationActionServer()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

## Part 4: Integration Exercise

### Challenge: Build a Complete Robot System

Combine all patterns to create a robot control system:

1. **Topics**: Sensor data (battery, position, velocity)
2. **Services**: Configuration queries (get mode, set speed)
3. **Actions**: High-level tasks (navigate, grasp)
4. **Parameters**: Runtime configuration (max speed, safety limits)

### Requirements

- At least 2 publishers and 2 subscribers
- At least 1 service server and client
- At least 1 action server and client
- At least 3 configurable parameters

## Verification Checklist

- [ ] Battery publisher/subscriber working
- [ ] IK service server/client working
- [ ] Navigation action server working
- [ ] All nodes can be launched together
- [ ] System handles errors gracefully
- [ ] Parameters can be changed at runtime

## Next Steps

- Complete the [Exercises](./exercises) for additional practice
- Take the [Quiz](./quiz) to test your knowledge
- Explore [Resources](./resources) for advanced topics

## Troubleshooting

### Common Issues

**Issue**: Service not found
- **Solution**: Ensure service server is running before starting client

**Issue**: Action feedback not received
- **Solution**: Check that feedback callback is registered

**Issue**: Topics not communicating
- **Solution**: Verify topic names match exactly (case-sensitive)

## Summary

You've successfully implemented all four ROS 2 communication patterns and integrated them into a complete system. This foundation will be essential for building complex robotic applications.
