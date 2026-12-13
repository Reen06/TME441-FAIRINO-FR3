# From one sample to a verified receipt

[Technical report](../README.md) · [Installation](installation.md) · [Test results](testing.md)

We divided the problem at the controller. The gamepad path requests motion. The station path only observes it. This let us check the units, message order and network independently of the mechanical response.

## Where each signal goes

```mermaid
sequenceDiagram
    participant G as Gamepad app
    participant C as FR3 control box
    participant P as Pi station
    participant V as ROS observer
    participant J as Jetson
    opt Commissioned lab setup only
        G->>C: Request a jog on one joint
        G->>C: Request a stop on release
    end
    loop Independent polling and publication
        P->>C: GetActualJointPosDegree(1)
        C-->>P: Status and six angles in degrees
        P->>P: Validate order and convert to radians
        opt Fresh sample
            P-->>V: JointState with names and positions
        end
        P->>J: Observation with session, sequence and age
        J-->>P: Matching receipt and signed status
        P->>P: Check outstanding sequence and verify report
    end
```

*Figure 2. One exchange in the lab.* We drew the gamepad interaction separately to make the independent poll visible. Polling continues during a jog and after release. A jog can span multiple samples. We didn't assign a command ID to the physical motion or match an individual command to a single poll.

## ROS 2 interfaces

We use *best effort*, *keep last* and a depth of one. We want the latest observation. We don't require a delayed pile of earlier poses to arrive after a connection recovers. In replay we prefix each topic with `/replay` and check the message mode on the Jetson.

| Live topic | Writer → reader | Message and purpose |
| --- | --- | --- |
| `/fr3/joint_states` | `fr3_station` → ROS tools | `sensor_msgs/msg/JointState` with `fr3_base`, `j1` through `j6` and six positions in radians. |
| `/fr3/station/observations` | `fr3_station` → `fr3_edge` | `std_msgs/msg/String` with JSON. We include the six positions, source session, sequence, age, freshness, status and optional classifier selection. |
| `/fr3/edge/receipt` | `fr3_edge` → `fr3_station` | `std_msgs/msg/String` with JSON. We echo the source session and sequence, and attach a signed report with classifier status and result. |

The [node callbacks](../station/ros_bridge.py) schedule publication every 0.5 seconds. The separate [controller poll](../station/station.py) also targets 0.5 seconds per cycle, with no catch-up burst after a slow read. We query software version periodically and read the two robot error codes alongside the angles. A new publication can contain a previously read pose. This is a monitoring rate, well below what we'd need for a servo loop.

## Which clock are we reading?

| Field | What we measured |
| --- | --- |
| `received_at` | Wall-clock time on the Pi when the angle query returned. The replay preserves the date of the recorded sample. |
| `header.stamp` | ROS time on the Pi when we prepared the JointState. We didn't have a controller acquisition timestamp. |
| `age_s` | Elapsed time on the Pi since the angle read, including the subsequent error query. On the Jetson we add time elapsed locally after receipt. This estimate excludes transit time. |
| `round_trip_ms` | Elapsed Pi time from tracking the outgoing sequence to accepting its receipt. No clock synchronization between boards is necessary for the subtraction. |

## Separating a stale pose from a lost link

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

*Figure 3. How we handle a missing measurement.* We retain the previous angles for diagnosis. A failed read immediately marks the source disconnected. An old sample also expires if polling stalls. A receipt can still arrive in either case. Conversely, the Pi can publish fresh measurements even if the Jetson drops off the network.

The Pi tracks up to 16 outstanding sequences. We accept each receipt once. To count a classifier result as verified we also check the HMAC-SHA256 report, its session and its increasing sequence. We use a short-lived ticket from the Jetson to select the example. These checks apply to classifier selection and reporting. We don't authenticate or encrypt the entire DDS stream.

## What the classifier computes

In [the example model](../examples/classifier.json), the weights are `[1, 0, 0, 0, 0, 0]` and the bias is zero. We multiply corresponding weights and positions, add them, then add the bias. A negative total selects `Negative`. Zero or a positive total selects `Nonnegative`. For the archived sample we get `0.278193` after rounding. We interpret this score as a weighted sum.

We used the same [model evaluator](../station/policy.py) for fixed test weights and the example in this repository. The [offline exchange](../station/exchange.py) goes through the same observation and receipt checks as our ROS adapter. The replay substitutes a recorded pose for the controller and a local exchange for DDS.
