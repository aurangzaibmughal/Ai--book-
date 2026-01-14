---
id: quiz
title: "Quiz: ROS 2 Communication Patterns"
sidebar_label: "Quiz"
sidebar_position: 6
description: "Test your knowledge of ROS 2 topics, services, actions, and parameters"
---

# Quiz: ROS 2 Communication Patterns

## Instructions

- This quiz contains 25 questions covering all aspects of ROS 2 communication patterns
- Each question has one correct answer unless otherwise specified
- Take your time and refer back to the concepts if needed
- Answers are provided at the end

---

## Section 1: Topics (Questions 1-7)

### Question 1
What is the primary characteristic of ROS 2 topics?

A) Synchronous request-response
B) Asynchronous publish-subscribe
C) Blocking communication
D) One-to-one messaging

### Question 2
Which QoS reliability policy is best for sensor data that can tolerate occasional packet loss?

A) RELIABLE
B) BEST_EFFORT
C) TRANSIENT_LOCAL
D) VOLATILE

### Question 3
What happens if a publisher publishes to a topic with no subscribers?

A) An error is thrown
B) The node crashes
C) The message is discarded (no error)
D) The message is queued indefinitely

### Question 4
What is the recommended frequency for publishing velocity commands to a mobile robot?

A) 1 Hz
B) 10 Hz
C) 50 Hz
D) 1000 Hz

### Question 5
Which command shows the publishing rate of a topic?

A) `ros2 topic list`
B) `ros2 topic info`
C) `ros2 topic hz`
D) `ros2 topic rate`

### Question 6
Can multiple publishers publish to the same topic?

A) No, only one publisher per topic
B) Yes, but they must be in the same node
C) Yes, multiple publishers are allowed
D) Only if using RELIABLE QoS

### Question 7
What does the QoS depth parameter control?

A) Message size limit
B) Number of messages in the queue
C) Publishing frequency
D) Network bandwidth

---

## Section 2: Services (Questions 8-14)

### Question 8
What is the main difference between topics and services?

A) Services are faster
B) Services are synchronous, topics are asynchronous
C) Services can't return data
D) Topics require more memory

### Question 9
What happens when a service client calls a service that doesn't exist?

A) The call blocks indefinitely
B) An immediate error is returned
C) The call times out after waiting
D) The node crashes

### Question 10
What is the recommended maximum execution time for a service?

A) &lt;100ms
B) &lt;1 second
C) &lt;10 seconds
D) No limit

### Question 11
Can a service have multiple servers?

A) Yes, all servers will process each request
B) Yes, but only one server processes each request
C) No, only one server per service
D) Only in multi-robot systems

### Question 12
Which service type is used for simple enable/disable operations?

A) `std_srvs/Empty`
B) `std_srvs/SetBool`
C) `std_srvs/Trigger`
D) `example_interfaces/srv/AddTwoInts`

### Question 13
Should you use services in high-frequency control loops?

A) Yes, services are designed for this
B) No, use topics instead
C) Only with BEST_EFFORT QoS
D) Only for critical operations

### Question 14
What does `call_async()` do?

A) Calls service and blocks until response
B) Calls service and returns immediately with a future
C) Calls service in a separate thread
D) Calls service without waiting for response

---

## Section 3: Actions (Questions 15-20)

### Question 15
What are the three message types in an action?

A) Request, Response, Status
B) Goal, Feedback, Result
C) Start, Progress, End
D) Input, Output, Error

### Question 16
When should you use actions instead of services?

A) For quick operations (&lt;1 second)
B) For long-running tasks with feedback
C) For continuous data streams
D) For configuration changes

### Question 17
Can an action goal be canceled?

A) No, actions must complete
B) Yes, by the client
C) Yes, but only by the server
D) Only if the action supports it

### Question 18
What happens when a new goal is sent while an action is executing?

A) The new goal is rejected
B) Both goals execute simultaneously
C) The old goal is canceled (preemption)
D) The new goal waits in a queue

### Question 19
Which action state indicates successful completion?

A) COMPLETED
B) SUCCEEDED
C) FINISHED
D) DONE

### Question 20
What should an action server do when receiving a cancel request?

A) Ignore it and continue
B) Stop immediately without cleanup
C) Stop gracefully and return to safe state
D) Throw an exception

---

## Section 4: Parameters (Questions 21-25)

### Question 21
What are ROS 2 parameters used for?

A) Sending commands between nodes
B) Runtime configuration
C) Storing large datasets
D) Inter-process communication

### Question 22
Can parameters be changed while a node is running?

A) No, only at startup
B) Yes, dynamically at runtime
C) Only with a node restart
D) Only through launch files

### Question 23
Which parameter type does NOT exist in ROS 2?

A) int
B) float
C) string
D) object

### Question 24
What should a parameter callback return when rejecting a parameter change?

A) `False`
B) `None`
C) `SetParametersResult(successful=False)`
D) Throw an exception

### Question 25
How can you save current parameter values to a file?

A) `ros2 param save`
B) `ros2 param dump`
C) `ros2 param export`
D) `ros2 param write`

---

## Bonus Questions

### Bonus 1
What is the purpose of QoS durability TRANSIENT_LOCAL?

A) Improve network performance
B) Late-joining subscribers receive last message
C) Reduce memory usage
D) Enable multi-robot communication

### Bonus 2
Which communication pattern would you use for "navigate to waypoint"?

A) Topic
B) Service
C) Action
D) Parameter

### Bonus 3
What command lists all parameters of a node?

A) `ros2 param show`
B) `ros2 param list`
C) `ros2 param get`
D) `ros2 node info`

---

## Answers

### Section 1: Topics
1. **B** - Asynchronous publish-subscribe
2. **B** - BEST_EFFORT (tolerates packet loss)
3. **C** - Message is discarded (no error)
4. **C** - 50 Hz (typical for robot control)
5. **C** - `ros2 topic hz`
6. **C** - Yes, multiple publishers are allowed
7. **B** - Number of messages in the queue

### Section 2: Services
8. **B** - Services are synchronous, topics are asynchronous
9. **C** - The call times out after waiting
10. **B** - &lt;1 second (ideally &lt;100ms)
11. **C** - No, only one server per service
12. **B** - `std_srvs/SetBool`
13. **B** - No, use topics instead
14. **B** - Calls service and returns immediately with a future

### Section 3: Actions
15. **B** - Goal, Feedback, Result
16. **B** - For long-running tasks with feedback
17. **B** - Yes, by the client
18. **C** - The old goal is canceled (preemption)
19. **B** - SUCCEEDED
20. **C** - Stop gracefully and return to safe state

### Section 4: Parameters
21. **B** - Runtime configuration
22. **B** - Yes, dynamically at runtime
23. **D** - object (not a valid parameter type)
24. **C** - `SetParametersResult(successful=False)`
25. **B** - `ros2 param dump`

### Bonus Questions
1. **B** - Late-joining subscribers receive last message
2. **C** - Action (long-running task with feedback)
3. **B** - `ros2 param list`

---

## Scoring

- **23-25 correct**: Excellent! You have mastered ROS 2 communication patterns.
- **20-22 correct**: Very good! Review the topics you missed.
- **17-19 correct**: Good understanding. Practice with the exercises.
- **14-16 correct**: Fair. Review the concepts and try again.
- **Below 14**: Review the chapter material and complete the hands-on lab.

---

## Review Recommendations

Based on your score, review these sections:

- **Topics**: If you missed questions 1-7, review [Core Concepts: Topics](./concepts#2-topics-publish-subscribe-pattern)
- **Services**: If you missed questions 8-14, review [Core Concepts: Services](./concepts#3-services-request-response-pattern)
- **Actions**: If you missed questions 15-20, review [Core Concepts: Actions](./concepts#4-actions-goal-feedback-result-pattern)
- **Parameters**: If you missed questions 21-25, review [Core Concepts: Parameters](./concepts#5-parameters-runtime-configuration)

---

## Next Steps

After completing this quiz:
- Review any concepts you found challenging
- Complete additional [Exercises](./exercises)
- Explore [Resources](./resources) for deeper learning
- Move on to Chapter 4: URDF Modeling

**Great job completing the quiz!**
