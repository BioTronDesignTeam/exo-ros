# Exo Messages — Custom Message Definitions

### Overview
`exo_msgs` defines **custom ROS 2 message types** used throughout the exoskeleton software stack.  
These messages provide a standardized way for different nodes to exchange information specific to the exoskeleton system.

They act as the **communication interface** between the operator console, the controller and the policy.

---

### Message Types

- **`Intent.msg`**: what the operator asks for, sent on `/intent` by `exo_operator`: enable, mode (IDLE, TELEOP or POLICY), policy blend ratio and e-stop.
- **`ControllerStatus.msg`**: what `exo_controller` is doing, published on `/exo_controller/status`: why torque is or isn't applied (`gate`), any latched fault, the requested mode and the commanded effort per joint.
- **`State.msg`**: hip and knee positions, velocities and torques. No node uses it yet; joint states go out as `sensor_msgs/JointState` on `/joint_states`.

---

By using standardized message definitions, different nodes in the system can communicate reliably and consistently.

---

### Why Custom Messages Are Needed

While ROS provides many standard message types (e.g., `sensor_msgs`, `geometry_msgs`), they are often too generic for exoskeleton control.

Custom messages carry **application-specific data**, such as:

- the operator's enable, mode and e-stop
- how much of the policy torque to apply
- the controller's safety state and faults

This ensures that the communication interface is **tailored to the needs of the exoskeleton control architecture**.