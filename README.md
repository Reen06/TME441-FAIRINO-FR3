# Control and feedback for a six-axis robotic arm

**TME 441 · Extra labor technical report**

Braeden Cavelti and Dante Gallardo

We could see the FAIRINO FR3 move when we pressed the gamepad. What would a program on a second computer see? To answer that, we followed one joint from the arm's controller to a Raspberry Pi 5, across an Ethernet cable to a Jetson Orin Nano, and back to the Pi as a computed result.

The most useful test came when we interrupted the Pi's access to the controller. The Jetson kept answering. When the last joint reading was six seconds old, both boards flagged it as stale. That gave us two separate things to check whenever the arm appeared to stand still. **Are the computers talking, and when did we last hear from the arm?**

[Installation and first run](docs/installation.md) · [Interfaces and timing](docs/interfaces.md) · [Tests and results](docs/testing.md) · [Demonstration guide](docs/demonstration.md) · [Our contributions](#how-we-divided-the-work)

## Try one reading

If you have access to this private repository, you can follow the measurement on a Linux computer with Python 3.10 or newer. You can skip the clone step if you already have a copy.

```sh
gh repo clone Reen06/TME441-FAIRINO-FR3
cd TME441-FAIRINO-FR3
python3 station/replay.py
```

Look for `J1: 15.93931 deg -> 0.278193 rad`. We start with [one recorded pose](examples/reading.json), reverse the sign of J1 in a separate synthetic example, then simulate a missing reading. Both ends of this exchange run in memory. You can repeat it without Docker, ROS or a robot.

## What we connected

We flashed and configured the Pi, learned the Jetson flashing process and put both boards and the FR3 control box on the same local Ethernet network. We ran our ROS 2 Jazzy nodes in Docker so we could use the same ROS interfaces across two different host operating systems. We kept the USB gamepad application on the Pi desktop.

```mermaid
flowchart LR
    pad["USB gamepad"] -->|Linux input| ui
    subgraph pi["Raspberry Pi 5"]
        ui["Gamepad application"]
        read["Read-only ROS 2 bridge"]
        result["Receipt check"]
    end
    ui -->|Jog and stop requests| box["FR3 control box"]
    box <-->|Drive and joint feedback| arm["Six-axis arm"]
    box -->|Six measured angles in degrees| read
    read -->|JointState in radians| display["ROS 2 observer"]
    subgraph edge["Jetson Orin Nano"]
        model["Observation subscriber and classifier"]
    end
    read -->|Observation over Ethernet| model
    model -->|Sequence and result| result
```

*Figure 1. Our lab setup.* The command path ends at the FAIRINO controller. The return arrow from the Jetson ends at a receipt check on the Pi. We kept the classifier out of the motion path.

### From the gamepad to a request

We wanted to move one joint at a time so we could tell which number on screen should change. With the Logitech F310 selected-joint layout, we picked a joint in the Pi application. The right and left triggers represented opposite directions. We also mapped the vertical stick to that joint. The mapping mattered because Linux reports a button or an axis index, while the controller needs a joint number and a direction.

Our [reader](gamepad/reader.py) resolves those input codes. [Session](gamepad/core.py) tracks which joint we selected, checks the input against neutral and turns a held input into a jog request. The [manual jog adapter](gamepad/gamepad_sweep.py) and [driver](gamepad/driver.py) handle the controller interaction, including the stop request on release. We used the [FAIRINO motion reference](https://fairino-doc-en.readthedocs.io/3.9.7/SDKManual/PythonRobotMovement.html) to interpret the jog calls.

In the lab we moved a joint with the gamepad and watched its measured value change. For this course copy we kept the input preview and the driver code with its simulated controller tests. We left the commissioned identity, machine settings and motion launcher on the lab system. **The included gamepad application runs in preview only.** You can inspect the input while the arm is offline.

### How J1 became `position[0]`

The gamepad tells us what we asked for. To find out where the arm actually was, we queried the control box separately. We used the [FAIRINO SDK status documentation](https://fairino-doc-en.readthedocs.io/3.9.7/SDKManual/PythonRobotStatusInquiry.html) to identify the measured angle call. Our Python bridge calls that controller interface directly over XML-RPC.

1. In [`poll_robot`](station/station.py) we call `GetActualJointPosDegree(1)`. We check the controller's return code and remove it before indexing the six angles. Keeping that leading zero would put a success code in J1's slot.
2. We check for six finite numbers in J1–J6 order. For each angle we multiply degrees by π/180. For J1 in our example, `15.9393129 × π / 180 ≈ 0.27819349` radians.
3. In [`joint_message`](station/exchange.py) we pair `name[0] = "j1"` with `position[0] = 0.27819349…`. We keep negative angles and leave velocity and effort empty because we didn't measure them in this message. You can compare all six entries with our [sample JointState](examples/joint-state.yaml) and the [ROS 2 message definition](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/JointState.msg).

We saved the original radians and Pi receive time. We calculated the example degrees back from those radians so you can exercise the conversion. The zero header stamp in the YAML stands in for a publication time we didn't record.

### What came back from the Jetson

We published the same positions two ways. A standard `JointState` lets you use ROS tools directly. A second message carries the sample age, sequence number and controller status along with the positions. We subscribed to that second message on the Jetson so we could link each response to a particular observation.

During commissioning we loaded a small linear classifier with six zero weights and a bias of one. We received `Positive` with a score of `1.0` back on the Pi and confirmed that we could unload it. That constant answer checked loading, evaluation and communication. It couldn't tell us if we'd swapped joints. We therefore included a [second example](examples/classifier.json) in this repository. It uses J1 alone, so reversing J1 changes the label. Neither experiment establishes that a learned motion policy can control the arm.

## Where we got stuck

We had Ethernet connectivity but ran into trouble configuring ROS discovery. Fast DDS rejected an empty multicast locator list in our XML. We removed that element, specified the local wired address and loopback, and listed the other board as an initial peer. You can see the resulting [transport profile](config/fastdds.xml.in). We then blocked both Wi-Fi uplinks during a short test to see whether the two boards still exchanged data over the wired network.

| What we checked on November 19, 2026 | What we observed |
| --- | --- |
| [Wi-Fi uplinks blocked](examples/isolation.csv) | All 22 checks on each board showed recent joint data and an active link. |
| Pi observation to Jetson receipt | Median 1.95 ms, maximum 2.25 ms over the 22 Pi samples. This measures the return trip of a message. We did not measure motor response time. |
| [Controller access interrupted and restored](examples/feedback-loss.csv) | The Pi sample age went from 0.483 s to 6.030 s to 0.460 s. Both boards marked the middle reading stale and kept reporting the link online. |

Those results describe our lab runs. In a later preflight with the arm offline, the Pi's active Ethernet address differed from the saved station configuration and we couldn't reach the Jetson through the Pi. We haven't repeated the hardware run since then. [Our troubleshooting checklist](docs/installation.md#when-the-boards-do-not-connect) starts with the address actually assigned to the cable.

## Demonstrating the result

We want you to see the gamepad, the arm and the measured angle in one take. Our [demonstration guide](docs/demonstration.md) explains what to watch for. The video and lab photographs are still pending. Until then, you can use the [recorded pose](examples/reading.json) to follow the numbers.

## How we divided the work

We learned to bring up the boards together, worked through the Jetson Orin Nano flashing process, and practiced running containers and tracing messages across a local network. We split the implementation into complementary parts.

| Team member | Main contributions |
| --- | --- |
| [Dante Gallardo](https://github.com/danteg55) | FAIRINO SDK research and the original documentation for Pi-to-controller communication. MuJoCo model selection, initial simulation runs and exploration of the arm in simulation. |
| [Braeden Cavelti](https://github.com/Reen06) | Pi setup, the FAIRINO bridge and gamepad integration, ROS 2 and Docker configuration, Jetson return path, hardware checks and initial MuJoCo environment setup. |

The SDK research gave us the starting point for the bridge. The simulation gave us a separate place to study the arm while the physical setup was unavailable. We haven't included the external model assets in this repository.

## Where we'd take it next

Our first comparison would be to put the six measured angles into MuJoCo and check the joint order, signs and zero offsets against the physical arm. Before trying to reach a target, we'd also need to calibrate the depth camera's pose relative to the robot base and check the transformed coordinates against known points. That would give us a way to evaluate inverse kinematics and, later, trained policies in simulation. The work we can demonstrate today is manual control in the lab, measured feedback and a result returned from the second board.
