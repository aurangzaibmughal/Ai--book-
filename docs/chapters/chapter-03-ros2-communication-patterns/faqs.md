---
id: faqs
title: "FAQs: ROS 2 Communication Patterns"
sidebar_label: "FAQs"
sidebar_position: 8
---

# Frequently Asked Questions: ROS 2 Communication Patterns

## Topics

### Q: What's the difference between a topic and a service?

**A**: Topics are for continuous data streams (asynchronous, fire-and-forget), while services are for on-demand request-response interactions (synchronous, blocking). Use topics for sensor data; use services for computation requests.

### Q: Can I have multiple publishers on the same topic?

**A**: Yes! Topics support many-to-many communication. Multiple publishers can send to the same topic, and multiple subscribers can receive from it. DDS handles message routing automatically.

### Q: How do I know what topics are available?

**A**: Use `ros2 topic list` to see all active topics. Use `ros2 topic info <topic_name>` to see publishers, subscribers, and message type. Use `ros2 topic echo <topic_name>` to see messages in real-time.

### Q: What happens if a subscriber is slower than the publisher?

**A**: ROS 2 uses Quality of Service (QoS) policies to handle this. With default settings, messages may be dropped. You can configure QoS depth to buffer messages, but this uses memory. Design your system to handle the expected data rate.

## Services

### Q: What happens if a service server crashes while processing a request?

**A**: The client will timeout after the specified duration (default varies by implementation). Always set appropriate timeouts and handle failures gracefully in production code.

### Q: Can multiple clients call the same service simultaneously?

**A**: Yes, but the service server processes requests sequentially (one at a time). If you need parallel processing, implement multiple service servers or use actions instead.

### Q: Should I use services or actions for long-running tasks?

**A**: Use actions for tasks that take more than a few seconds. Actions provide feedback, progress updates, and cancellation support. Services block until completion with no feedback.

## Actions

### Q: What's the difference between an action and a service?

**A**: Actions are for long-running tasks (navigation, grasping) and provide feedback, progress updates, and cancellation. Services are for quick request-response interactions (inverse kinematics, path planning) with no feedback.

### Q: Can I cancel an action after it starts?

**A**: Yes! Actions support cancellation. The client can send a cancel request, and the server should handle it gracefully by stopping the task and returning a canceled status.

### Q: How do I monitor action progress?

**A**: Actions provide feedback messages that the server sends periodically. Subscribe to the feedback topic to monitor progress (e.g., "50% complete", "approaching target").

## Parameters

### Q: What's the difference between parameters and topics?

**A**: Parameters are for configuration (speed limits, PID gains) that change infrequently. Topics are for continuous data streams (sensor readings, commands) that change frequently. Parameters persist across node restarts; topic data is transient.

### Q: Can I change parameters while a node is running?

**A**: Yes! Use `ros2 param set <node_name> <param_name> <value>` to change parameters at runtime. The node must handle parameter updates appropriately (some may require restart).

### Q: How do I save parameters to a file?

**A**: Use `ros2 param dump <node_name>` to save parameters to a YAML file. Load them on startup with `ros2 run <package> <node> --ros-args --params-file <file.yaml>`.

## General

### Q: Which communication pattern should I use for my robot?

**A**: Follow this decision tree:
- Continuous data stream? → **Topic**
- Quick request-response (less than 1 second)? → **Service**
- Long-running task with feedback? → **Action**
- Configuration value? → **Parameter**

### Q: How do I debug communication issues?

**A**: Use these tools:
- `ros2 topic list/echo/info` - Inspect topics
- `ros2 service list/call` - Test services
- `ros2 action list/send_goal` - Test actions
- `ros2 param list/get/set` - Inspect parameters
- `ros2 node info <node_name>` - See all node interfaces
- `rqt_graph` - Visualize communication graph

### Q: What are Quality of Service (QoS) policies?

**A**: QoS policies control message delivery behavior: reliability (reliable vs best-effort), durability (transient vs volatile), history (keep last N messages), and deadline (expected update rate). Choose based on your application needs.

### Q: Can I use ROS 2 communication across different machines?

**A**: Yes! ROS 2 uses DDS for network communication. Nodes on different machines can communicate if they're on the same network and have matching DDS configurations. Set `ROS_DOMAIN_ID` to isolate different robot systems.

## Performance

### Q: How fast can topics publish messages?

**A**: Topics can handle thousands of messages per second, but actual performance depends on message size, network bandwidth, and QoS settings. Profile your system to find bottlenecks.

### Q: Do services have overhead compared to topics?

**A**: Yes, services have higher latency due to request-response synchronization. Use services only when you need the response. For high-frequency data, use topics instead.

## Best Practices

### Q: Should I create many small topics or few large topics?

**A**: Prefer many small, focused topics. This allows subscribers to receive only the data they need, reduces bandwidth, and makes the system more modular. Avoid "god topics" with everything.

### Q: How do I handle errors in communication?

**A**: Always implement error handling:
- Topics: Check message validity, handle missing data
- Services: Set timeouts, handle failures gracefully
- Actions: Handle cancellation, check result status
- Parameters: Validate values, provide defaults

### Q: What naming conventions should I use?

**A**: Follow ROS 2 conventions:
- Topics: `/robot_name/sensor_type/data` (e.g., `/robot1/camera/image`)
- Services: `/robot_name/action_verb` (e.g., `/robot1/compute_ik`)
- Actions: `/robot_name/task_name` (e.g., `/robot1/navigate_to_pose`)
- Use lowercase with underscores, avoid special characters
