# Single-joint motion and position feedback

[Technical report](../README.md) · [Sample JointState](../examples/joint-state.yaml) · [Test results](testing.md)

We checked the gamepad mapping by moving one joint and watching the corresponding angle on the Pi. For J1, the value to watch is `position[0]` in `/fr3/joint_states`. The controller displays degrees and ROS reports radians.

## Demonstration procedure

Use the lab's configured motion controls with an authorized operator. The gamepad preview in this repository can't move the arm. Keep the camera outside the work area and frame the gamepad, the selected joint and the angle display together. If the display is hard to read, use a synchronized screen recording.

A 30–60 second clip is enough for one joint.

1. Show the selected joint and its initial angle with the arm at rest.
2. Show one short movement and the corresponding change in the measured angle. Keep the same joint selected throughout.
3. After the arm stops, show the final angle and units. If the Jetson is connected, match one observation sequence number to the reply on the Pi.

## Angular displacement

For a short move that doesn't cross the angle wraparound point, subtract the starting position from the final position and convert the difference to degrees.

```text
Change in angle (deg) = (final position in rad − initial position in rad) × 180 / π
```

Use both readings from the same run. The [recorded pose](../examples/reading.json) shows the joint order and units for one instant. It doesn't include a second reading for calculating displacement.

## Lab photos

A wide shot should show the arm, control box, gamepad and both boards. A close-up of the Ethernet connections makes it easier to follow the [network diagram](../README.md#hardware-and-network-layout). Crop out credentials, addresses, serial numbers and personal information before sharing.
