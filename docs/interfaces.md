# FR3 joint feedback and ROS 2 messages

[Technical report](../README.md) · [Installation](installation.md) · [Test results](testing.md)

The Pi reads the joint angles whether the arm is moving or sitting still. We kept that part independent of the gamepad so we could check a stationary pose, watch a joint move and still see the final angle after we released the trigger.

## Controller polling and publication

The [controller poll](../station/station.py) and [ROS 2 publisher](../station/ros_bridge.py) run independently, each about twice a second. If the controller takes longer to respond, the Pi can publish the same reading twice. Check `received_at` in the observations to spot a repeated reading.

```mermaid
sequenceDiagram
    participant G as Gamepad app
    participant C as FR3 control box
    participant P as Pi station
    participant V as ROS observer
    participant J as Jetson
    par Gamepad control in the lab
        G->>C: Request a jog on one joint
        G->>C: Request a stop on release
    and Controller polling
        loop About every 0.5 s
            P->>C: GetActualJointPosDegree(1)
            C-->>P: Status and six angles in degrees
            P->>P: Check status and convert angles to radians
        end
    and ROS publication
        loop Every 0.5 s
            P->>J: Observation with session, sequence and age
            opt Fresh sample
                P-->>V: JointState with names and positions
            end
            J-->>P: Matching receipt and signed status
            P->>P: Check sequence and verify report
        end
    end
```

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

```mermaid
flowchart TD
    S["Pi publication tick"] --> F{"Read succeeded and age at most 3 s?"}
    F -->|Yes| A["Publish JointState and a fresh observation"]
    F -->|No| B["Withhold JointState and mark observation stale"]
    A --> C["Jetson evaluates the selected example"]
    B --> D["Jetson clears the current result"]
    C --> E["Return receipt with status"]
    D --> E
    E --> H{"Matching session and pending sequence within 3 s?"}
    H -->|No| I["Discard receipt"]
    H -->|Yes| L["Update link age and check signed report"]
```

The Pi tracks up to 16 outstanding sequence numbers. It accepts a reply once, within 3 seconds, if the session and sequence match. A matching reply updates the link status even if the classifier report fails verification.

For the classifier, the Pi uses a short-lived ticket from the Jetson to select a model. It checks the report's HMAC-SHA256 signature, session and sequence before accepting a new result. The pairing key covers model selection and reporting. The rest of the DDS traffic remains unencrypted.

## Classifier inputs

We used the same [linear classifier](../station/policy.py) for two different checks. The score is the sum of the six weighted joint angles plus the bias.

| Check | Weights | Bias | Expected result |
| --- | --- | ---: | --- |
| Lab communication test | `[0, 0, 0, 0, 0, 0]` | 1 | `Positive` with a score of 1.0 for every fresh pose |
| [J1 replay test](../examples/classifier.json) | `[1, 0, 0, 0, 0, 0]` | 0 | `Negative` below zero and `Nonnegative` otherwise |

The [offline replay](../station/replay.py) uses the same [observation and receipt checks](../station/exchange.py) as the ROS nodes. It passes the messages between two objects in one Python process, so it doesn't test DDS or Ethernet.
