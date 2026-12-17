# Single-joint motion and position feedback

[Technical report](../README.md) · [Sample JointState](../examples/joint-state.yaml) · [Test results](testing.md)

**[Watch the FR3 demo on YouTube](https://youtu.be/8JsDLFkOSFU)**

We used the F310 to move one joint at a time and checked the angle on the Raspberry Pi against the motion of the arm. The [gamepad preview](installation.md#logitech-f310-input-preview) lets you check the controls without moving the robot.

## Reading the joint angles

FR3 Station displays degrees. The Pi publishes the same angles in radians on [`/fr3/joint_states`](interfaces.md#topics). To find a joint in the [sample message](../examples/joint-state.yaml), match its entry in `name` with the entry at the same index in `position`.

For example, we selected the upper arm, J2, in the [FR3 Station screenshot](images/fr3-workcell-j2.png). In the message, `name[1]` is `j2`, so you would watch `position[1]` for that movement. The sample captures one pose, so use it to check the joint order and units.

## Angular displacement

For a short move that doesn't cross the angle wraparound point, subtract the starting position from the final position and convert the difference to degrees.

```text
Change in angle (deg) = (final position in rad − initial position in rad) × 180 / π
```

Use both readings from the same run. The [recorded pose](../examples/reading.json) shows the joint order and units for one instant. It doesn't include a second reading for calculating displacement.
