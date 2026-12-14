# FR3 joint feedback and ROS 2 messages

[Technical report](../README.md) · [Installation](installation.md) · [Test results](testing.md)

The Pi reads the joint angles whether the arm is moving or sitting still. We kept that part independent of the gamepad so we could check a stationary pose, watch a joint move and still see the final angle after we released the trigger.

## Controller polling and publication

The [controller poll](../station/station.py) and [ROS 2 publisher](../station/ros_bridge.py) run independently, each about twice a second. If the controller takes longer to respond, the Pi can publish the same reading twice. Check `received_at` in the observations to spot a repeated reading.

The three exchanges below run independently. The Pi keeps polling the controller and publishing observations while we jog a joint and after we release the trigger.

<p align="center">
  <img src="diagrams/message-sequence.png" width="520" alt="The Pi sends jog and stop requests to the FR3, polls for six angles at about 2 Hz and publishes ROS 2 observations at 2 Hz. The Jetson replies to each observation.">
</p>

We didn't match individual jog commands to specific samples, so these messages can't tell us the delay between pressing a trigger and the arm starting to move.

## Topics

| Live topic | Publisher → subscriber | Data |
| --- | --- | --- |
| `/fr3/joint_states` | `fr3_station` → ROS tools | `sensor_msgs/msg/JointState` with frame `fr3_base`, names `j1` through `j6` and six positions in radians. |
| `/fr3/station/observations` | `fr3_station` → `fr3_edge` | JSON in `std_msgs/msg/String`. Joint positions, age, freshness, error codes, session, sequence and optional classifier selection. |
| `/fr3/edge/receipt` | `fr3_edge` → `fr3_station` | JSON in `std_msgs/msg/String`. Original session and sequence plus a signed report with the classifier status and result. |

Replay adds `/replay` to the front of each topic. The Jetson also checks that the mode in the message matches its own.

We used best-effort delivery with `KEEP_LAST` and a queue depth of one. For the position display, we'd rather skip an update than work through a backlog of old positions.

## Timestamps and sample age

| Field | Meaning |
| --- | --- |
| `received_at` | Time the Pi received the angles from the control box. Replay keeps the original recording time. |
| `header.stamp` | ROS time when the Pi prepared the `JointState`. The [sample YAML](../examples/joint-state.yaml) uses zero because we didn't record this timestamp. |
| `age_s` | Time since the angle read, including the time spent reading error codes. The Jetson adds elapsed time since receipt. This estimate excludes network transit time. |
| `round_trip_ms` | Time from the Pi logging an outgoing sequence to accepting the matching reply. Both timestamps come from the Pi. |

During replay, each timer cycle feeds the same recorded pose back into the bridge. The ROS timestamp advances, but the original `received_at` value stays fixed.

## Feedback loss and receipt checks

If the controller read fails or the last sample is more than 3 seconds old, we keep the last angles for troubleshooting and stop publishing `JointState`. We still send the Jetson an observation marked stale. That way we can tell whether we've lost the controller connection or the connection between boards.

<p align="center">
  <img src="diagrams/feedback-checks.png" width="520" alt="Fresh samples produce a JointState. Stale samples clear the classifier result. In both cases the Jetson replies, and the Pi checks the session, pending sequence and three-second deadline before verifying the signed report.">
</p>

The Pi tracks up to 16 outstanding sequence numbers. It accepts a reply once, within 3 seconds, if the session and sequence match. A matching reply updates the link status even if the classifier report fails verification.

For the classifier, the Pi uses a short-lived ticket from the Jetson to select a model. It checks the report's HMAC-SHA256 signature, session and sequence before accepting a new result. The pairing key covers model selection and reporting. The rest of the DDS traffic remains unencrypted.

## Classifier inputs

We used the same [linear classifier](../station/policy.py) for two different checks. The score is the sum of the six weighted joint angles plus the bias.

| Check | Weights | Bias | Expected result |
| --- | --- | ---: | --- |
| Lab communication test | `[0, 0, 0, 0, 0, 0]` | 1 | `Positive` with a score of 1.0 for every fresh pose |
| [J1 replay test](../examples/classifier.json) | `[1, 0, 0, 0, 0, 0]` | 0 | `Negative` below zero and `Nonnegative` otherwise |

The [offline replay](../station/replay.py) uses the same [observation and receipt checks](../station/exchange.py) as the ROS nodes. It passes the messages between two objects in one Python process, so it doesn't test DDS or Ethernet.
