---
id: concepts
title: "Core Concepts: ROS 2 Communication Patterns"
sidebar_label: "Core Concepts"
sidebar_position: 3
description: "Deep dive into Topics, Services, Actions, and Parameters in ROS 2"
---

# Core Concepts: ROS 2 Communication Patterns

ROS 2 provides three primary communication patterns, each designed for specific use cases. Understanding when to use each pattern is critical for building efficient robot systems.

## 1. Communication Patterns Overview

| Pattern | Use Case | Example | Blocking? | Feedback? |
|---------|----------|---------|-----------|-----------|
| **Topics** | Continuous data streams | Camera images, sensor readings | No | No |
| **Services** | On-demand computation | Inverse kinematics, path planning | Yes | No |
| **Actions** | Long-running tasks | Navigation, grasping | No | Yes |
| **Parameters** | Configuration | Speed limits, PID gains | N/A | N/A |

### Mental Model

Think of a restaurant:
- **Topics**: The kitchen continuously broadcasts "Order ready!" (pub/sub)
- **Services**: You ask the waiter "What's the soup of the day?" and wait for an answer (request/response)
- **Actions**: You order a meal and get updates: "Preparing... Cooking... Ready!" (goal with feedback)
- **Parameters**: The menu prices and restaurant hours (configuration)

---

## 2. Topics: Publish-Subscribe Pattern

### What Are Topics?

**Topics** are named buses for continuous data streams. Publishers send messages; subscribers receive them. No direct connection between publisher and subscriber—DDS handles the routing.

### Key Characteristics

- **Asynchronous**: Publishers don't wait for subscribers
- **Many-to-many**: Multiple publishers and subscribers per topic
- **Continuous**: Data flows continuously (e.g., 30Hz camera stream)
- **Fire-and-forget**: No acknowledgment or response

### When to Use Topics

✅ **Use topics for**:
- Sensor data streams (camera, LIDAR, IMU)
- Robot state (joint positions, velocity, battery level)
- Continuous commands (velocity commands to motors)
- High-frequency data (>1Hz)

❌ **Don't use topics for**:
- One-time requests ("calculate this")
- Operations requiring confirmation
- Long-running tasks needing feedback

### Topic Naming Conventions

ROS 2 follows these conventions:

```
/namespace/robot_name/sensor_type/data_type
```

**Examples**:
- `/robot1/camera/image_raw` - Raw camera images
- `/robot1/camera/camera_info` - Camera calibration
- `/robot1/lidar/scan` - LIDAR scan data
- `/cmd_vel` - Velocity commands (global topic)
- `/odom` - Odometry data (global topic)

**Rules**:
- Use lowercase with underscores
- Start with `/` for global topics
- Group related topics under namespaces
- Use descriptive names

### Topic Message Flow

```text
┌─────────────┐                    ┌─────────────┐
│  Publisher  │                    │ Subscriber  │
│   Node A    │                    │   Node B    │
└──────┬──────┘                    └──────▲──────┘
       │                                  │
       │  publish()                       │
       │                                  │
       ▼                                  │
┌─────────────────────────────────────────┴──────┐
│              DDS Middleware                     │
│  • Discovery: Matches publishers/subscribers    │
│  • QoS: Enforces reliability, durability        │
│  • Transport: UDP/Shared Memory/TCP             │
└─────────────────────────────────────────────────┘
```

### Example: Camera Image Topic

```python
# Publisher: Camera driver
from sensor_msgs.msg import Image

self.publisher_ = self.create_publisher(Image, '/camera/image_raw', 10)

def capture_and_publish(self):
    msg = Image()
    msg.header.stamp = self.get_clock().now().to_msg()
    msg.height = 480
    msg.width = 640
    msg.encoding = 'rgb8'
    msg.data = self.camera.read()  # Get image from hardware
    self.publisher_.publish(msg)

# Subscriber: Object detector
def image_callback(self, msg):
    # Process image
    objects = self.detect_objects(msg.data)
    self.publish_detections(objects)
```

---

## 3. Services: Request-Response Pattern

### What Are Services?

**Services** are synchronous request-response interactions. A client sends a request and waits for the server to respond. Like a function call across processes.

### Key Characteristics

- **Synchronous**: Client blocks until response received
- **One-to-one**: One client, one server per request
- **On-demand**: Only executed when requested
- **Bidirectional**: Request goes in, response comes out

### When to Use Services

✅ **Use services for**:
- Computations on demand (inverse kinematics, path planning)
- State queries ("What's your current mode?")
- Configuration changes ("Set speed to 1.5 m/s")
- Operations that must complete before continuing

❌ **Don't use services for**:
- Continuous data streams (use topics)
- Long-running tasks (use actions)
- High-frequency calls (>10Hz, use topics instead)

### Service Types

Services are defined by `.srv` files with two parts:

```
# Request
float64 x
float64 y
float64 z
---
# Response
bool success
string message
```

**Standard service types**:
- `std_srvs/SetBool` - Enable/disable something
- `std_srvs/Trigger` - Trigger an action, get success/message
- Custom services for domain-specific operations

### Service Flow

```text
┌─────────────┐                    ┌─────────────┐
│   Client    │                    │   Server    │
│   Node A    │                    │   Node B    │
└──────┬──────┘                    └──────▲──────┘
       │                                  │
       │  1. Send Request                 │
       ├─────────────────────────────────>│
       │                                  │
       │  2. Server processes request     │
       │     (Client waits...)            │
       │                                  │
       │  3. Send Response                │
       │<─────────────────────────────────┤
       │                                  │
       ▼                                  │
   Continue                               │
```

### Example: Inverse Kinematics Service

```python
# Server: IK solver
from example_interfaces.srv import AddTwoInts  # Using standard type for demo

def ik_callback(self, request, response):
    """Calculate joint angles for target pose"""
    # request.a = target_x
    # request.b = target_y

    # Compute inverse kinematics
    joint_angles = self.compute_ik(request.a, request.b)

    if joint_angles is not None:
        response.sum = joint_angles[0]  # Simplified
        return response
    else:
        response.sum = -1  # Error code
        return response

# Client: Motion planner
from example_interfaces.srv import AddTwoInts

def call_ik_service(self, target_x, target_y):
    """Request IK solution"""
    request = AddTwoInts.Request()
    request.a = target_x
    request.b = target_y

    # Call service (blocks until response)
    future = self.ik_client.call_async(request)
    rclpy.spin_until_future_complete(self, future)

    response = future.result()
    if response.sum >= 0:
        self.get_logger().info(f'IK solution: {response.sum}')
    else:
        self.get_logger().error('IK failed')
```

### Service Best Practices

1. **Keep services fast** (&lt;100ms ideal, &lt;1s maximum)
2. **Use async calls** when possible to avoid blocking
3. **Handle timeouts** gracefully
4. **Return meaningful error messages**
5. **Don't use services in control loops** (use topics instead)

---

## 4. Actions: Goal-Feedback-Result Pattern

### What Are Actions?

**Actions** are for long-running tasks that need feedback and can be canceled. Think "navigate to waypoint" or "grasp object"—tasks that take seconds or minutes.

### Key Characteristics

- **Asynchronous**: Client doesn't block
- **Feedback**: Server sends progress updates
- **Cancelable**: Client can cancel mid-execution
- **Result**: Final outcome when complete
- **Preemptable**: New goals can replace old ones

### When to Use Actions

✅ **Use actions for**:
- Navigation ("Go to waypoint X")
- Manipulation ("Pick up object")
- Long computations ("Generate path through environment")
- Tasks that can fail and need retry logic

❌ **Don't use actions for**:
- Quick operations (&lt;1 second, use services)
- Continuous data (use topics)
- Simple on/off commands (use services)

### Action Structure

Actions have three message types:

```
# Goal
geometry_msgs/PoseStamped target_pose
---
# Result
bool success
string message
float64 final_distance
---
# Feedback
geometry_msgs/PoseStamped current_pose
float64 distance_remaining
float64 estimated_time_remaining
```

### Action State Machine

```text
                    ┌──────────┐
                    │  IDLE    │
                    └────┬─────┘
                         │ send_goal()
                         ▼
                    ┌──────────┐
              ┌────>│ ACTIVE   │────┐
              │     └────┬─────┘    │
              │          │          │
   feedback() │          │          │ cancel()
              │          │          │
              │          ▼          ▼
              │     ┌──────────┐  ┌──────────┐
              └─────│EXECUTING │  │CANCELING │
                    └────┬─────┘  └────┬─────┘
                         │             │
                         ▼             ▼
                    ┌──────────┐  ┌──────────┐
                    │SUCCEEDED │  │ CANCELED │
                    └──────────┘  └──────────┘
                         │             │
                         └──────┬──────┘
                                ▼
                           ┌──────────┐
                           │  DONE    │
                           └──────────┘
```

### Example: Navigation Action

```python
# Action Server: Navigation controller
from action_msgs.msg import GoalStatus
from example_interfaces.action import Fibonacci  # Using standard for demo

def execute_callback(self, goal_handle):
    """Execute navigation to target"""
    self.get_logger().info('Executing navigation...')

    feedback_msg = Fibonacci.Feedback()

    # Simulate navigation with feedback
    for i in range(10):
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return Fibonacci.Result()

        # Send feedback
        feedback_msg.sequence = [i]
        goal_handle.publish_feedback(feedback_msg)

        time.sleep(0.5)  # Simulate work

    # Success!
    goal_handle.succeed()
    result = Fibonacci.Result()
    result.sequence = [10]
    return result

# Action Client: High-level planner
def send_navigation_goal(self, target_x, target_y):
    """Send navigation goal"""
    goal_msg = Fibonacci.Goal()
    goal_msg.order = 10

    # Send goal asynchronously
    send_goal_future = self.action_client.send_goal_async(
        goal_msg,
        feedback_callback=self.feedback_callback
    )

    send_goal_future.add_done_callback(self.goal_response_callback)

def feedback_callback(self, feedback_msg):
    """Receive progress updates"""
    feedback = feedback_msg.feedback
    self.get_logger().info(f'Progress: {feedback.sequence}')

def goal_response_callback(self, future):
    """Handle goal acceptance/rejection"""
    goal_handle = future.result()
    if not goal_handle.accepted:
        self.get_logger().error('Goal rejected')
        return

    self.get_logger().info('Goal accepted')

    # Get result
    result_future = goal_handle.get_result_async()
    result_future.add_done_callback(self.result_callback)

def result_callback(self, future):
    """Handle final result"""
    result = future.result().result
    status = future.result().status

    if status == GoalStatus.STATUS_SUCCEEDED:
        self.get_logger().info(f'Navigation succeeded: {result.sequence}')
    else:
        self.get_logger().error(f'Navigation failed with status: {status}')
```

### Action Best Practices

1. **Provide meaningful feedback** (progress percentage, ETA)
2. **Handle cancellation gracefully** (stop motors, return to safe state)
3. **Set reasonable timeouts** (don't wait forever)
4. **Return detailed results** (success/failure, error messages, metrics)
5. **Make actions preemptable** (new goal cancels old one)

---

## 5. Parameters: Runtime Configuration

### What Are Parameters?

**Parameters** are key-value pairs for runtime configuration. They allow changing node behavior without recompiling code.

### Key Characteristics

- **Dynamic**: Can be changed while node is running
- **Typed**: int, float, string, bool, arrays
- **Validated**: Can enforce constraints
- **Persistent**: Can be saved to YAML files

### When to Use Parameters

✅ **Use parameters for**:
- Tunable values (PID gains, speed limits)
- Hardware configuration (camera resolution, sensor IDs)
- Algorithm settings (detection thresholds, filter sizes)
- Behavior modes (autonomous vs. manual)

❌ **Don't use parameters for**:
- Continuous data (use topics)
- Commands (use services or topics)
- Large data structures (use files)

### Parameter Types

```python
# Declare parameters with defaults
self.declare_parameter('max_speed', 1.5)  # float
self.declare_parameter('robot_name', 'robot1')  # string
self.declare_parameter('enable_safety', True)  # bool
self.declare_parameter('waypoints', [0.0, 1.0, 2.0])  # array

# Get parameter values
max_speed = self.get_parameter('max_speed').value
robot_name = self.get_parameter('robot_name').value

# Set parameters at runtime
self.set_parameters([
    rclpy.parameter.Parameter('max_speed', rclpy.Parameter.Type.DOUBLE, 2.0)
])
```

### Parameter Callbacks

Monitor parameter changes:

```python
def __init__(self):
    super().__init__('my_node')

    self.declare_parameter('max_speed', 1.5)

    # Register callback for parameter changes
    self.add_on_set_parameters_callback(self.parameter_callback)

def parameter_callback(self, params):
    """Called when parameters change"""
    for param in params:
        if param.name == 'max_speed':
            if param.value < 0 or param.value > 5.0:
                # Reject invalid value
                return SetParametersResult(successful=False)

            self.max_speed = param.value
            self.get_logger().info(f'Max speed updated to {param.value}')

    return SetParametersResult(successful=True)
```

### Using Parameters from Command Line

```bash
# Set parameters when launching
ros2 run my_package my_node --ros-args -p max_speed:=2.0 -p robot_name:=robot1

# Get parameter value
ros2 param get /my_node max_speed

# Set parameter value
ros2 param set /my_node max_speed 2.5

# List all parameters
ros2 param list /my_node

# Dump parameters to YAML
ros2 param dump /my_node > my_params.yaml

# Load parameters from YAML
ros2 run my_package my_node --ros-args --params-file my_params.yaml
```

---

## 6. Choosing the Right Pattern

### Decision Tree

```text
Need to send data?
├─ Continuous stream? → TOPIC
├─ One-time request?
│  ├─ Quick (<1s)? → SERVICE
│  └─ Long-running?
│     ├─ Need feedback? → ACTION
│     └─ Fire-and-forget? → TOPIC
└─ Configuration? → PARAMETER
```

### Real-World Examples

#### Autonomous Delivery Robot

| Component | Pattern | Rationale |
|-----------|---------|-----------|
| Camera images | Topic | Continuous 30Hz stream |
| LIDAR scans | Topic | Continuous 10Hz stream |
| Velocity commands | Topic | Continuous control at 50Hz |
| "Plan path to X" | Action | Long task, needs feedback, cancelable |
| "What's battery level?" | Service | Quick query |
| Max speed setting | Parameter | Configuration value |

#### Humanoid Robot Arm

| Component | Pattern | Rationale |
|-----------|---------|-----------|
| Joint states | Topic | Continuous position feedback |
| Joint commands | Topic | Continuous control |
| "Grasp object" | Action | Long task, needs feedback |
| "Compute IK for pose" | Service | Quick computation |
| PID gains | Parameter | Tunable control parameters |

---

## 7. Advanced Topics

### Topic Remapping

Change topic names without modifying code:

```bash
# Remap /camera/image to /front_camera/image
ros2 run my_package camera_node --ros-args -r camera/image:=front_camera/image
```

### Service Timeouts

```python
# Set timeout for service call
future = self.client.call_async(request)
rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)

if future.result() is not None:
    # Success
    response = future.result()
else:
    # Timeout
    self.get_logger().error('Service call timed out')
```

### Action Preemption

```python
# Cancel current goal when new goal arrives
if self.current_goal_handle is not None:
    self.current_goal_handle.cancel_goal()

self.current_goal_handle = new_goal_handle
```

---

## Summary

**Key Takeaways**:

1. **Topics**: Continuous data streams, asynchronous, many-to-many
2. **Services**: On-demand requests, synchronous, one-to-one
3. **Actions**: Long tasks with feedback, asynchronous, cancelable
4. **Parameters**: Runtime configuration, dynamic, validated

**Design Principles**:
- Use the simplest pattern that meets your needs
- Topics for data, services for queries, actions for tasks
- Parameters for configuration, not communication
- Consider frequency, latency, and reliability requirements

**Next Steps**:
- Study [Code Examples](./code-examples) for working implementations
- Complete [Hands-On Lab](./hands-on-lab) to build a multi-pattern system
- Practice with [Exercises](./exercises) to reinforce learning

:::tip Pattern Selection
When in doubt, start with topics. They're the most flexible and can be refactored to services or actions later if needed.
:::
