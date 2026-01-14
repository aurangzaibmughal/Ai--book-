---
id: quiz
title: "Quiz: ROS 2 Architecture"
sidebar_label: "Quiz"
sidebar_position: 9
description: "Test your understanding of ROS 2 architecture concepts"
---

# Quiz: ROS 2 Architecture

Test your understanding of ROS 2 architecture, DDS middleware, QoS policies, and node communication patterns.

## Section 1: Fundamentals (Questions 1-5)

### Question 1
**What is ROS 2?**

A) An operating system for robots
B) A middleware framework for robot communication
C) A programming language for robotics
D) A simulation environment

<details>
<summary>Show Answer</summary>

**Answer: B) A middleware framework for robot communication**

**Explanation**: ROS 2 is not an operating system—it runs on top of Linux, Windows, or macOS. It's a middleware layer that provides communication infrastructure, standard interfaces, and development tools for building robot software.
</details>

---

### Question 2
**Which of the following is a key advantage of ROS 2 over ROS 1?**

A) Easier to learn
B) No master node required (fully distributed)
C) Only works on Linux
D) Uses TCP instead of UDP

<details>
<summary>Show Answer</summary>

**Answer: B) No master node required (fully distributed)**

**Explanation**: ROS 1 required a `roscore` master node, which was a single point of failure. ROS 2 uses DDS for automatic discovery, making it fully distributed with no master node. This makes systems more robust and suitable for production use.
</details>

---

### Question 3
**What does DDS stand for in ROS 2?**

A) Distributed Data System
B) Data Distribution Service
C) Dynamic Discovery Service
D) Direct Data Streaming

<details>
<summary>Show Answer</summary>

**Answer: B) Data Distribution Service**

**Explanation**: DDS (Data Distribution Service) is an OMG standard for real-time, distributed publish-subscribe communication. It's the middleware layer that ROS 2 is built on top of.
</details>

---

### Question 4
**What is a ROS 2 node?**

A) A computer in a robot network
B) A single-purpose process that performs one task
C) A data structure for messages
D) A configuration file

<details>
<summary>Show Answer</summary>

**Answer: B) A single-purpose process that performs one task**

**Explanation**: A node is a single-purpose process (like a microservice). Good design practice is one node = one responsibility. For example, a camera_driver node publishes images, while an object_detector node processes them.
</details>

---

### Question 5
**Which command lists all running ROS 2 nodes?**

A) `ros2 list nodes`
B) `ros2 node list`
C) `ros2 show nodes`
D) `ros2 nodes`

<details>
<summary>Show Answer</summary>

**Answer: B) `ros2 node list`**

**Explanation**: The correct command is `ros2 node list`. ROS 2 CLI follows the pattern: `ros2 <entity> <verb>`, such as `ros2 node list`, `ros2 topic list`, `ros2 param list`, etc.
</details>

---

## Section 2: QoS Policies (Questions 6-10)

### Question 6
**What does RELIABLE reliability policy guarantee?**

A) Messages arrive in order
B) Messages are delivered (like TCP)
C) Messages arrive within 1ms
D) Messages are never duplicated

<details>
<summary>Show Answer</summary>

**Answer: B) Messages are delivered (like TCP)**

**Explanation**: RELIABLE QoS guarantees message delivery, similar to TCP. The middleware will retransmit lost messages. This is suitable for critical commands but has higher latency than BEST_EFFORT.
</details>

---

### Question 7
**When should you use BEST_EFFORT reliability?**

A) For critical robot commands
B) For configuration data
C) For high-frequency sensor streams (camera, LIDAR)
D) For service requests

<details>
<summary>Show Answer</summary>

**Answer: C) For high-frequency sensor streams (camera, LIDAR)**

**Explanation**: BEST_EFFORT is ideal for high-frequency sensor data where occasional loss is acceptable and low latency is critical. Missing one camera frame out of 30 per second is usually fine, but you want the latest data quickly.
</details>

---

### Question 8
**What happens if a publisher uses BEST_EFFORT and a subscriber demands RELIABLE?**

A) Subscriber receives data reliably
B) Publisher upgrades to reliable
C) They are incompatible—no connection established
D) System crashes

<details>
<summary>Show Answer</summary>

**Answer: C) They are incompatible—no connection established**

**Explanation**: QoS policies must be compatible. A subscriber demanding RELIABLE cannot connect to a BEST_EFFORT publisher because the publisher cannot provide the reliability guarantee the subscriber requires.
</details>

---

### Question 9
**What does TRANSIENT_LOCAL durability do?**

A) Deletes old messages automatically
B) Stores messages in a database
C) Late-joining subscribers receive the last N messages
D) Increases message priority

<details>
<summary>Show Answer</summary>

**Answer: C) Late-joining subscribers receive the last N messages**

**Explanation**: TRANSIENT_LOCAL durability caches recent messages so that subscribers who join late can still receive them. This is useful for configuration data or robot state that new nodes need immediately.
</details>

---

### Question 10
**Which QoS profile should you use for a robot's configuration topic?**

A) BEST_EFFORT + VOLATILE
B) RELIABLE + VOLATILE
C) BEST_EFFORT + TRANSIENT_LOCAL
D) RELIABLE + TRANSIENT_LOCAL

<details>
<summary>Show Answer</summary>

**Answer: D) RELIABLE + TRANSIENT_LOCAL**

**Explanation**: Configuration data should be RELIABLE (guaranteed delivery) and TRANSIENT_LOCAL (late-joiners get it). This ensures all nodes receive critical configuration even if they start after the config is published.
</details>

---

## Section 3: Communication Patterns (Questions 11-15)

### Question 11
**What communication pattern do ROS 2 topics use?**

A) Request/Response
B) Publish/Subscribe
C) Point-to-point
D) Broadcast only

<details>
<summary>Show Answer</summary>

**Answer: B) Publish/Subscribe**

**Explanation**: Topics use the publish/subscribe pattern. Publishers send data to a topic without knowing who (if anyone) is listening. Subscribers receive data from topics they're interested in. This decouples producers from consumers.
</details>

---

### Question 12
**When should you use a ROS 2 service instead of a topic?**

A) For continuous data streams
B) For on-demand computation with a response
C) For broadcasting to multiple nodes
D) For high-frequency sensor data

<details>
<summary>Show Answer</summary>

**Answer: B) For on-demand computation with a response**

**Explanation**: Services use request/response pattern (like HTTP). Use them when you need to ask for something and wait for a reply, such as "calculate inverse kinematics for this pose" or "get current robot state."
</details>

---

### Question 13
**What is the key difference between services and actions in ROS 2?**

A) Services are faster
B) Actions provide feedback and can be cancelled
C) Services use UDP, actions use TCP
D) Actions are deprecated

<details>
<summary>Show Answer</summary>

**Answer: B) Actions provide feedback and can be cancelled**

**Explanation**: Actions are for long-running tasks that need progress feedback and cancellation. For example, "navigate to waypoint" might take 30 seconds—you want progress updates and the ability to cancel if needed.
</details>

---

### Question 14
**How many publishers can publish to a single topic?**

A) Exactly one
B) At most two
C) Any number (many-to-many)
D) Depends on QoS settings

<details>
<summary>Show Answer</summary>

**Answer: C) Any number (many-to-many)**

**Explanation**: Topics support many-to-many communication. Multiple publishers can publish to the same topic, and multiple subscribers can subscribe to it. This is a key feature of the pub/sub pattern.
</details>

---

### Question 15
**What tool visualizes the ROS 2 node graph?**

A) `ros2 graph`
B) `rqt_graph`
C) `ros2 visualize`
D) `rviz2`

<details>
<summary>Show Answer</summary>

**Answer: B) `rqt_graph`**

**Explanation**: `rqt_graph` is the tool for visualizing node connections. It shows nodes (ovals), topics (rectangles), and the data flow between them. Run it with: `ros2 run rqt_graph rqt_graph`
</details>

---

## Section 4: Advanced Concepts (Questions 16-20)

### Question 16
**What is the purpose of ROS_DOMAIN_ID?**

A) To set the ROS version
B) To isolate ROS 2 systems on the same network
C) To configure QoS policies
D) To set node priority

<details>
<summary>Show Answer</summary>

**Answer: B) To isolate ROS 2 systems on the same network**

**Explanation**: ROS_DOMAIN_ID (0-101) isolates different ROS 2 systems. Nodes in domain 0 won't see nodes in domain 1, even on the same network. This is useful for multi-robot systems or separating test environments.
</details>

---

### Question 17
**Which directory in a ROS 2 workspace should you NEVER manually edit?**

A) `src/`
B) `build/`
C) Both A and B
D) Neither—edit freely

<details>
<summary>Show Answer</summary>

**Answer: B) `build/`**

**Explanation**: Only edit files in `src/`. The `build/`, `install/`, and `log/` directories are auto-generated by `colcon build`. Manually editing them will cause build issues and your changes will be overwritten.
</details>

---

### Question 18
**What does `colcon build --symlink-install` do?**

A) Creates symbolic links instead of copying files
B) Builds faster by skipping tests
C) Installs system dependencies
D) Enables debug mode

<details>
<summary>Show Answer</summary>

**Answer: A) Creates symbolic links instead of copying files**

**Explanation**: `--symlink-install` creates symlinks from `install/` to `src/` for Python files. This means you can edit Python code without rebuilding—changes take effect immediately after sourcing. Very useful during development!
</details>

---

### Question 19
**Which QoS policy controls how many messages are buffered?**

A) Reliability
B) Durability
C) History (with depth parameter)
D) Deadline

<details>
<summary>Show Answer</summary>

**Answer: C) History (with depth parameter)**

**Explanation**: History policy with depth parameter controls buffering. `KEEP_LAST` with `depth=10` keeps the last 10 messages. `KEEP_ALL` keeps everything (risky—can cause memory issues if consumer is slow).
</details>

---

### Question 20
**What happens if a message's lifespan expires?**

A) It's retransmitted
B) It's discarded and not delivered
C) It triggers an error
D) Nothing—lifespan is ignored

<details>
<summary>Show Answer</summary>

**Answer: B) It's discarded and not delivered**

**Explanation**: Lifespan QoS policy sets a maximum age for messages. If a message sits in a queue longer than its lifespan, it's discarded. This prevents acting on stale data (e.g., old obstacle detections).
</details>

---

## Section 5: Practical Application (Questions 21-25)

### Question 21
**You're building a camera driver. Which QoS should you use?**

A) RELIABLE + TRANSIENT_LOCAL
B) BEST_EFFORT + VOLATILE
C) RELIABLE + VOLATILE
D) BEST_EFFORT + TRANSIENT_LOCAL

<details>
<summary>Show Answer</summary>

**Answer: B) BEST_EFFORT + VOLATILE**

**Explanation**: Camera images are high-frequency sensor data (typically 30Hz). Use BEST_EFFORT for low latency and VOLATILE because only current frames matter—old frames are useless. This matches `qos_profile_sensor_data`.
</details>

---

### Question 22
**Your subscriber isn't receiving data. What's the FIRST thing to check?**

A) Network firewall
B) QoS compatibility with `ros2 topic info -v`
C) Restart the computer
D) Reinstall ROS 2

<details>
<summary>Show Answer</summary>

**Answer: B) QoS compatibility with `ros2 topic info -v`**

**Explanation**: QoS mismatch is the most common reason for connection failures. Use `ros2 topic info /topic_name -v` to see publisher and subscriber QoS settings and check compatibility.
</details>

---

### Question 23
**How do you check the publishing rate of a topic?**

A) `ros2 topic rate /topic`
B) `ros2 topic hz /topic`
C) `ros2 topic speed /topic`
D) `ros2 topic info /topic`

<details>
<summary>Show Answer</summary>

**Answer: B) `ros2 topic hz /topic`**

**Explanation**: `ros2 topic hz /topic_name` measures the publishing frequency in Hertz (messages per second). This is essential for verifying that sensors are publishing at expected rates.
</details>

---

### Question 24
**You need to run 3 robots in the same building without interference. What should you do?**

A) Use different WiFi networks
B) Use different ROS_DOMAIN_IDs
C) Use different ROS 2 versions
D) Use different computers

<details>
<summary>Show Answer</summary>

**Answer: B) Use different ROS_DOMAIN_IDs**

**Explanation**: Assign each robot a different ROS_DOMAIN_ID (e.g., 1, 2, 3). They can share the same network but won't see each other's topics. Set with: `export ROS_DOMAIN_ID=1`
</details>

---

### Question 25
**What's the correct order for sourcing ROS 2 environments?**

A) Workspace first, then ROS 2 installation
B) ROS 2 installation first, then workspace
C) Order doesn't matter
D) Only source one or the other

<details>
<summary>Show Answer</summary>

**Answer: B) ROS 2 installation first, then workspace**

**Explanation**: Always source in this order:
1. `source /opt/ros/humble/setup.bash` (ROS 2 installation)
2. `source ~/ros2_ws/install/setup.bash` (your workspace)

The workspace overlay takes precedence over the base installation.
</details>

---

## Scoring Guide

- **21-25 correct**: Excellent! You have a strong understanding of ROS 2 architecture
- **16-20 correct**: Good! Review the topics you missed
- **11-15 correct**: Fair. Revisit the [Core Concepts](./concepts) and [Code Examples](./code-examples)
- **6-10 correct**: Needs improvement. Complete the [Hands-On Lab](./hands-on-lab) again
- **0-5 correct**: Start over with the [Core Concepts](./concepts) and take notes

---

## Reflection Questions

After completing the quiz, reflect on these questions:

1. **Why is QoS compatibility so important in ROS 2?**
   - Think about what happens when requirements don't match
   - Consider real-world scenarios (WiFi dropouts, high-frequency data)

2. **When would you choose RELIABLE over BEST_EFFORT?**
   - List 3 scenarios for each
   - Consider the trade-offs (latency vs. reliability)

3. **How does ROS 2's distributed architecture improve robustness?**
   - Compare to ROS 1's master node
   - Think about failure scenarios

4. **What are the implications of using TRANSIENT_LOCAL durability?**
   - Memory usage considerations
   - When is it essential vs. wasteful?

5. **How would you debug a system where nodes aren't communicating?**
   - List the tools you'd use
   - Describe your systematic approach

---

## Next Steps

Based on your score:

- **Excellent (21-25)**: Move to [Chapter 3: ROS 2 Workspace](../chapter-03-ros2-communication-patterns/)
- **Good (16-20)**: Complete the [Exercises](./exercises) for more practice
- **Fair (11-15)**: Redo the [Hands-On Lab](./hands-on-lab) with focus on QoS
- **Needs Work (0-10)**: Review [Core Concepts](./concepts) and [Code Examples](./code-examples)

:::tip Study Strategy
Don't just memorize answers. Understand the "why" behind each concept. Try modifying the code examples to see what breaks and why. This hands-on experimentation builds deep understanding.
:::

---

## Additional Practice

Want more practice? Try these challenges:

1. **QoS Experiment**: Create publishers and subscribers with all possible QoS combinations. Document which work and which don't.

2. **Performance Test**: Measure latency differences between RELIABLE and BEST_EFFORT at different publishing rates.

3. **Multi-Domain Setup**: Set up 3 different ROS_DOMAIN_IDs and verify isolation with `ros2 topic list`.

4. **Debugging Challenge**: Intentionally break a working system in 5 different ways, then practice diagnosing each issue.

5. **Build from Scratch**: Without looking at examples, create a complete 3-node system from memory.
