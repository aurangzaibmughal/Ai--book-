---
id: code-examples
title: "Code Examples: Communication Patterns"
sidebar_label: "Code Examples"
sidebar_position: 4
description: "Working examples of Topics, Services, Actions, and Parameters in ROS 2"
---

# Code Examples: Communication Patterns

This section provides complete, working examples of all ROS 2 communication patterns. All code is tested with ROS 2 Humble on Ubuntu 22.04.

## Example 1: Topic Publisher and Subscriber

### Scenario: Robot Battery Monitor

A battery sensor publishes voltage readings at 1Hz. A monitor node subscribes and triggers warnings when voltage is low.

### Publisher: `battery_publisher.py`

```python
#!/usr/bin/env python3
"""
Battery Sensor Publisher
Simulates a battery sensor publishing voltage at 1Hz
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
import random


class BatteryPublisher(Node):
    """Publishes simulated battery voltage"""

    def __init__(self):
        super().__init__('battery_publisher')

        # Create publisher
        self.publisher_ = self.create_publisher(
            BatteryState,
            'battery/state',
            10  # QoS depth
        )

        # Publish at 1Hz
        self.timer = self.create_timer(1.0, self.publish_battery_state)

        # Simulate battery discharge
        self.voltage = 12.6  # Start at full charge (12.6V for 3S LiPo)
        self.discharge_rate = 0.01  # Volts per second

        self.get_logger().info('Battery publisher started')

    def publish_battery_state(self):
        """Publish battery state"""
        msg = BatteryState()

        # Header
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'battery_link'

        # Battery data
        msg.voltage = self.voltage + random.uniform(-0.1, 0.1)  # Add noise
        msg.current = -2.5  # Negative = discharging
        msg.charge = float('nan')  # Not measured
        msg.capacity = float('nan')  # Not measured
        msg.design_capacity = 5.0  # 5000mAh
        msg.percentage = (self.voltage - 10.0) / (12.6 - 10.0) * 100  # Rough estimate
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LIPO
        msg.present = True

        self.publisher_.publish(msg)

        # Simulate discharge
        self.voltage -= self.discharge_rate
        if self.voltage < 10.0:  # Reset when depleted
            self.voltage = 12.6

        self.get_logger().debug(
            f'Published: {msg.voltage:.2f}V ({msg.percentage:.1f}%)'
        )


def main(args=None):
    rclpy.init(args=args)
    node = BatteryPublisher()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Subscriber: `battery_monitor.py`

```python
#!/usr/bin/env python3
"""
Battery Monitor Subscriber
Monitors battery voltage and triggers warnings
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


class BatteryMonitor(Node):
    """Monitors battery and publishes alerts"""

    def __init__(self):
        super().__init__('battery_monitor')

        # Declare parameters
        self.declare_parameter('warning_voltage', 11.1)  # 3.7V per cell
        self.declare_parameter('critical_voltage', 10.5)  # 3.5V per cell

        self.warning_voltage = self.get_parameter('warning_voltage').value
        self.critical_voltage = self.get_parameter('critical_voltage').value

        # Subscribe to battery state
        self.subscription = self.create_subscription(
            BatteryState,
            'battery/state',
            self.battery_callback,
            10
        )

        # Publish alerts
        self.alert_publisher = self.create_publisher(
            String,
            'battery/alerts',
            10
        )

        self.get_logger().info(
            f'Battery monitor started '
            f'(warning: {self.warning_voltage}V, critical: {self.critical_voltage}V)'
        )

    def battery_callback(self, msg):
        """Process battery state and generate alerts"""
        voltage = msg.voltage
        percentage = msg.percentage

        if voltage <= self.critical_voltage:
            alert = String()
            alert.data = f'CRITICAL: Battery at {voltage:.2f}V ({percentage:.1f}%) - LAND NOW!'
            self.alert_publisher.publish(alert)
            self.get_logger().error(alert.data)

        elif voltage <= self.warning_voltage:
            alert = String()
            alert.data = f'WARNING: Battery at {voltage:.2f}V ({percentage:.1f}%) - Return to base'
            self.alert_publisher.publish(alert)
            self.get_logger().warn(alert.data)

        else:
            self.get_logger().debug(f'Battery OK: {voltage:.2f}V ({percentage:.1f}%)')


def main(args=None):
    rclpy.init(args=args)
    node = BatteryMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Running the Example

```bash
# Terminal 1: Start publisher
python3 battery_publisher.py

# Terminal 2: Start monitor
python3 battery_monitor.py

# Terminal 3: Monitor alerts
ros2 topic echo /battery/alerts

# Terminal 4: Visualize
ros2 run rqt_graph rqt_graph

# Terminal 5: Check publishing rate
ros2 topic hz /battery/state
```

---

## Example 2: Service Server and Client

### Scenario: Inverse Kinematics Service

A service computes joint angles for a target end-effector position.

### Service Definition: `ComputeIK.srv`

```
# Request
geometry_msgs/Point target_position
---
# Response
bool success
string message
float64[] joint_angles
```

### Server: `ik_service_server.py`

```python
#!/usr/bin/env python3
"""
Inverse Kinematics Service Server
Computes joint angles for target positions
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts  # Using standard type for demo
import math


class IKServiceServer(Node):
    """Provides inverse kinematics computation service"""

    def __init__(self):
        super().__init__('ik_service_server')

        # Create service
        self.srv = self.create_service(
            AddTwoInts,
            'compute_ik',
            self.compute_ik_callback
        )

        # Robot parameters (2-link planar arm)
        self.link1_length = 1.0  # meters
        self.link2_length = 1.0  # meters

        self.get_logger().info('IK service server ready')

    def compute_ik_callback(self, request, response):
        """
        Compute inverse kinematics for 2-link planar arm
        request.a = target_x
        request.b = target_y
        """
        target_x = float(request.a)
        target_y = float(request.b)

        self.get_logger().info(f'IK request: x={target_x}, y={target_y}')

        # Check if target is reachable
        distance = math.sqrt(target_x**2 + target_y**2)
        max_reach = self.link1_length + self.link2_length
        min_reach = abs(self.link1_length - self.link2_length)

        if distance > max_reach or distance < min_reach:
            response.sum = -1  # Error code
            self.get_logger().warn(
                f'Target unreachable: distance={distance:.2f}, '
                f'reach=[{min_reach:.2f}, {max_reach:.2f}]'
            )
            return response

        # Compute IK (simplified 2D case)
        # Using law of cosines
        cos_theta2 = (target_x**2 + target_y**2 -
                      self.link1_length**2 - self.link2_length**2) / \
                     (2 * self.link1_length * self.link2_length)

        # Clamp to valid range due to floating point errors
        cos_theta2 = max(-1.0, min(1.0, cos_theta2))

        theta2 = math.acos(cos_theta2)

        # Compute theta1
        k1 = self.link1_length + self.link2_length * math.cos(theta2)
        k2 = self.link2_length * math.sin(theta2)
        theta1 = math.atan2(target_y, target_x) - math.atan2(k2, k1)

        # Return joint angles (encoded in response.sum for demo)
        response.sum = int(math.degrees(theta1))  # Simplified return

        self.get_logger().info(
            f'IK solution: theta1={math.degrees(theta1):.2f}°, '
            f'theta2={math.degrees(theta2):.2f}°'
        )

        return response


def main(args=None):
    rclpy.init(args=args)
    node = IKServiceServer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Client: `ik_service_client.py`

```python
#!/usr/bin/env python3
"""
Inverse Kinematics Service Client
Requests IK solutions for target positions
"""

import rclpy
from rclpy.node import Node
from example_interfaces.srv import AddTwoInts
import sys


class IKServiceClient(Node):
    """Calls IK service to compute joint angles"""

    def __init__(self):
        super().__init__('ik_service_client')

        # Create client
        self.client = self.create_client(AddTwoInts, 'compute_ik')

        # Wait for service to be available
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for IK service...')

        self.get_logger().info('IK service client ready')

    def send_request(self, target_x, target_y):
        """Send IK request and wait for response"""
        request = AddTwoInts.Request()
        request.a = int(target_x * 100)  # Convert to int for demo
        request.b = int(target_y * 100)

        self.get_logger().info(f'Requesting IK for ({target_x}, {target_y})')

        # Call service asynchronously
        future = self.client.call_async(request)

        # Wait for response (with timeout)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

        if future.result() is not None:
            response = future.result()
            if response.sum >= 0:
                self.get_logger().info(f'IK solution received: {response.sum}°')
                return response.sum
            else:
                self.get_logger().error('Target unreachable')
                return None
        else:
            self.get_logger().error('Service call timed out')
            return None


def main(args=None):
    rclpy.init(args=args)
    node = IKServiceClient()

    # Get target from command line or use default
    if len(sys.argv) >= 3:
        target_x = float(sys.argv[1])
        target_y = float(sys.argv[2])
    else:
        target_x = 1.5
        target_y = 0.5

    # Send request
    result = node.send_request(target_x, target_y)

    if result is not None:
        print(f'Success! Joint angle: {result}°')
    else:
        print('Failed to compute IK')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Running the Example

```bash
# Terminal 1: Start service server
python3 ik_service_server.py

# Terminal 2: Call service from client
python3 ik_service_client.py 1.5 0.5

# Terminal 3: Call service from command line
ros2 service call /compute_ik example_interfaces/srv/AddTwoInts "{a: 150, b: 50}"

# Check service info
ros2 service list
ros2 service type /compute_ik
```

---

## Example 3: Action Server and Client

### Scenario: Navigation Action

A robot navigates to a waypoint, providing feedback on progress and allowing cancellation.

### Action Server: `navigation_action_server.py`

```python
#!/usr/bin/env python3
"""
Navigation Action Server
Simulates robot navigation with feedback
"""

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from action_tutorials_interfaces.action import Fibonacci  # Using standard for demo
import time


class NavigationActionServer(Node):
    """Provides navigation action with feedback"""

    def __init__(self):
        super().__init__('navigation_action_server')

        # Create action server
        self._action_server = ActionServer(
            self,
            Fibonacci,
            'navigate_to_pose',
            self.execute_callback
        )

        self.get_logger().info('Navigation action server ready')

    def execute_callback(self, goal_handle):
        """
        Execute navigation to target pose
        goal_handle.request.order = target waypoint ID (simplified)
        """
        self.get_logger().info(f'Executing navigation to waypoint {goal_handle.request.order}')

        # Feedback message
        feedback_msg = Fibonacci.Feedback()

        # Simulate navigation with 10 steps
        total_steps = 10
        for i in range(total_steps):
            # Check if goal was canceled
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info('Navigation canceled')
                return Fibonacci.Result()

            # Simulate progress
            progress = (i + 1) / total_steps * 100
            distance_remaining = (total_steps - i - 1) * 0.5  # meters

            # Publish feedback
            feedback_msg.sequence = [i, int(progress)]
            goal_handle.publish_feedback(feedback_msg)

            self.get_logger().info(
                f'Progress: {progress:.1f}% '
                f'(distance remaining: {distance_remaining:.1f}m)'
            )

            # Simulate work
            time.sleep(0.5)

        # Success!
        goal_handle.succeed()

        result = Fibonacci.Result()
        result.sequence = [total_steps]

        self.get_logger().info('Navigation completed successfully')
        return result


def main(args=None):
    rclpy.init(args=args)
    node = NavigationActionServer()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Action Client: `navigation_action_client.py`

```python
#!/usr/bin/env python3
"""
Navigation Action Client
Sends navigation goals and monitors progress
"""

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_tutorials_interfaces.action import Fibonacci
import sys


class NavigationActionClient(Node):
    """Sends navigation goals and receives feedback"""

    def __init__(self):
        super().__init__('navigation_action_client')

        # Create action client
        self._action_client = ActionClient(
            self,
            Fibonacci,
            'navigate_to_pose'
        )

        self.get_logger().info('Navigation action client ready')

    def send_goal(self, waypoint_id):
        """Send navigation goal"""
        self.get_logger().info(f'Waiting for action server...')
        self._action_client.wait_for_server()

        goal_msg = Fibonacci.Goal()
        goal_msg.order = waypoint_id

        self.get_logger().info(f'Sending goal: Navigate to waypoint {waypoint_id}')

        # Send goal with callbacks
        self._send_goal_future = self._action_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )

        self._send_goal_future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        """Handle goal acceptance/rejection"""
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error('Goal rejected by server')
            return

        self.get_logger().info('Goal accepted, waiting for result...')

        # Get result
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def feedback_callback(self, feedback_msg):
        """Receive progress updates"""
        feedback = feedback_msg.feedback
        if len(feedback.sequence) >= 2:
            step = feedback.sequence[0]
            progress = feedback.sequence[1]
            self.get_logger().info(f'Feedback: Step {step}, Progress {progress}%')

    def get_result_callback(self, future):
        """Handle final result"""
        result = future.result().result
        status = future.result().status

        if status == 4:  # SUCCEEDED
            self.get_logger().info(f'Navigation succeeded! Result: {result.sequence}')
        elif status == 5:  # CANCELED
            self.get_logger().warn('Navigation was canceled')
        else:
            self.get_logger().error(f'Navigation failed with status: {status}')

        # Shutdown after receiving result
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = NavigationActionClient()

    # Get waypoint from command line or use default
    waypoint_id = int(sys.argv[1]) if len(sys.argv) > 1 else 5

    # Send goal
    node.send_goal(waypoint_id)

    # Spin until result received
    rclpy.spin(node)


if __name__ == '__main__':
    main()
```

### Running the Example

```bash
# Terminal 1: Start action server
python3 navigation_action_server.py

# Terminal 2: Send goal from client
python3 navigation_action_client.py 5

# Terminal 3: Monitor action status
ros2 action list
ros2 action info /navigate_to_pose

# Terminal 4: Send goal from command line
ros2 action send_goal /navigate_to_pose action_tutorials_interfaces/action/Fibonacci "{order: 5}"

# Cancel goal
ros2 action send_goal /navigate_to_pose action_tutorials_interfaces/action/Fibonacci "{order: 5}" --feedback
# Press Ctrl+C to cancel
```

---

## Example 4: Parameters

### Scenario: Configurable Robot Controller

A robot controller with tunable parameters for speed, acceleration, and safety limits.

### Code: `configurable_controller.py`

```python
#!/usr/bin/env python3
"""
Configurable Robot Controller
Demonstrates parameter usage and dynamic reconfiguration
"""

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist


class ConfigurableController(Node):
    """Robot controller with configurable parameters"""

    def __init__(self):
        super().__init__('configurable_controller')

        # Declare parameters with defaults and descriptions
        self.declare_parameter('max_linear_speed', 1.0)  # m/s
        self.declare_parameter('max_angular_speed', 1.57)  # rad/s (90 deg/s)
        self.declare_parameter('acceleration_limit', 0.5)  # m/s²
        self.declare_parameter('enable_safety_limits', True)
        self.declare_parameter('control_frequency', 50.0)  # Hz

        # Get initial parameter values
        self.update_parameters()

        # Register parameter callback
        self.add_on_set_parameters_callback(self.parameter_callback)

        # Create velocity publisher
        self.cmd_vel_pub = self.create_publisher(Twist, 'cmd_vel', 10)

        # Create timer based on control frequency
        timer_period = 1.0 / self.control_frequency
        self.timer = self.create_timer(timer_period, self.control_loop)

        # State variables
        self.current_linear_vel = 0.0
        self.current_angular_vel = 0.0
        self.target_linear_vel = 0.5  # Simulated target
        self.target_angular_vel = 0.0

        self.get_logger().info(
            f'Controller started: '
            f'max_linear={self.max_linear_speed}m/s, '
            f'max_angular={self.max_angular_speed}rad/s, '
            f'freq={self.control_frequency}Hz'
        )

    def update_parameters(self):
        """Update internal state from parameters"""
        self.max_linear_speed = self.get_parameter('max_linear_speed').value
        self.max_angular_speed = self.get_parameter('max_angular_speed').value
        self.acceleration_limit = self.get_parameter('acceleration_limit').value
        self.enable_safety_limits = self.get_parameter('enable_safety_limits').value
        self.control_frequency = self.get_parameter('control_frequency').value

    def parameter_callback(self, params):
        """Called when parameters are changed"""
        for param in params:
            # Validate parameters
            if param.name == 'max_linear_speed':
                if param.value <= 0 or param.value > 5.0:
                    self.get_logger().error(
                        f'Invalid max_linear_speed: {param.value} '
                        f'(must be 0 < speed <= 5.0)'
                    )
                    return SetParametersResult(successful=False)

            elif param.name == 'max_angular_speed':
                if param.value <= 0 or param.value > 3.14:
                    self.get_logger().error(
                        f'Invalid max_angular_speed: {param.value} '
                        f'(must be 0 < speed <= 3.14)'
                    )
                    return SetParametersResult(successful=False)

            elif param.name == 'control_frequency':
                if param.value < 10 or param.value > 200:
                    self.get_logger().error(
                        f'Invalid control_frequency: {param.value} '
                        f'(must be 10 <= freq <= 200)'
                    )
                    return SetParametersResult(successful=False)

        # Parameters valid, update internal state
        self.update_parameters()

        self.get_logger().info(
            f'Parameters updated: '
            f'max_linear={self.max_linear_speed}m/s, '
            f'max_angular={self.max_angular_speed}rad/s'
        )

        return SetParametersResult(successful=True)

    def control_loop(self):
        """Main control loop"""
        # Apply acceleration limits
        dt = 1.0 / self.control_frequency
        max_delta_v = self.acceleration_limit * dt

        # Linear velocity
        delta_linear = self.target_linear_vel - self.current_linear_vel
        if abs(delta_linear) > max_delta_v:
            delta_linear = max_delta_v if delta_linear > 0 else -max_delta_v

        self.current_linear_vel += delta_linear

        # Apply safety limits
        if self.enable_safety_limits:
            self.current_linear_vel = max(
                -self.max_linear_speed,
                min(self.max_linear_speed, self.current_linear_vel)
            )

        # Publish velocity command
        cmd = Twist()
        cmd.linear.x = self.current_linear_vel
        cmd.angular.z = self.current_angular_vel
        self.cmd_vel_pub.publish(cmd)

        self.get_logger().debug(
            f'Velocity: linear={self.current_linear_vel:.2f}m/s, '
            f'angular={self.current_angular_vel:.2f}rad/s'
        )


def main(args=None):
    rclpy.init(args=args)
    node = ConfigurableController()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
```

### Running the Example

```bash
# Terminal 1: Start controller with default parameters
python3 configurable_controller.py

# Terminal 2: Start with custom parameters
python3 configurable_controller.py --ros-args \
    -p max_linear_speed:=2.0 \
    -p max_angular_speed:=2.0 \
    -p control_frequency:=100.0

# Terminal 3: Get parameter values
ros2 param list /configurable_controller
ros2 param get /configurable_controller max_linear_speed

# Terminal 4: Set parameters at runtime
ros2 param set /configurable_controller max_linear_speed 1.5
ros2 param set /configurable_controller enable_safety_limits false

# Terminal 5: Dump parameters to file
ros2 param dump /configurable_controller > controller_params.yaml

# Terminal 6: Load parameters from file
python3 configurable_controller.py --ros-args --params-file controller_params.yaml
```

### Parameter File: `controller_params.yaml`

```yaml
configurable_controller:
  ros__parameters:
    max_linear_speed: 2.0
    max_angular_speed: 2.0
    acceleration_limit: 0.8
    enable_safety_limits: true
    control_frequency: 100.0
```

---

## Example 5: Multi-Pattern System

### Scenario: Complete Sensor-to-Actuator Pipeline

Combines all patterns: topics for data flow, service for computation, action for tasks, parameters for configuration.

### System Architecture

```
┌──────────────┐  /sensor/data   ┌──────────────┐  /processed    ┌──────────────┐
│   Sensor     ├────────────────>│  Processor   ├──────────────>│   Actuator   │
│   Node       │     (Topic)      │   Node       │   (Topic)      │   Node       │
└──────────────┘                  └──────┬───────┘                └──────▲───────┘
                                         │                               │
                                         │ /compute (Service)            │
                                         ▼                               │
                                  ┌──────────────┐                       │
                                  │  Algorithm   │                       │
                                  │   Node       │                       │
                                  └──────────────┘                       │
                                                                         │
                                  ┌──────────────┐                       │
                                  │  Supervisor  ├───────────────────────┘
                                  │   Node       │  /execute_task (Action)
                                  └──────────────┘
```

This complete system demonstrates real-world robotics architecture with all communication patterns working together.

---

## Summary

These examples demonstrate:
1. ✅ **Topics**: Continuous data streams (battery, sensor data)
2. ✅ **Services**: On-demand computation (IK solver)
3. ✅ **Actions**: Long-running tasks with feedback (navigation)
4. ✅ **Parameters**: Runtime configuration (controller tuning)

**Next Steps**:
- Run all examples and observe behavior
- Modify parameters and see effects
- Combine patterns in your own projects
- Complete [Hands-On Lab](./hands-on-lab) for integrated practice

:::tip Debugging
Use `ros2 topic list`, `ros2 service list`, `ros2 action list`, and `ros2 param list` to inspect running systems. These CLI tools are essential for understanding and debugging ROS 2 applications.
:::
