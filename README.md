# FAIRINO FR3 Gamepad Control and ROS 2 Joint Feedback

![FAIRINO FR3](docs/badges/fairino.png) ![Raspberry Pi 5](docs/badges/pi.png) ![Jetson Orin Nano](docs/badges/jetson.png) ![Logitech F310](docs/badges/f310.png)\
![Python 3.10+](docs/badges/python.png) ![ROS 2 Jazzy](docs/badges/ros.png) ![Docker](docs/badges/docker.png) ![Fast DDS](docs/badges/fastdds.png) ![MuJoCo Simulation](docs/badges/mujoco.png)

**TME 441 extra labor technical report** · Braeden Cavelti and Dante Gallardo

We used a Logitech F310 gamepad and a Raspberry Pi 5 to move one joint at a time on a six-axis FAIRINO FR3. As we moved the arm, we could see the measured angle change on the Pi. We sent all six angles over Ethernet to a Jetson Orin Nano, which ran a simple classifier and sent the result back to the Pi.

## Gamepad demonstration

**[Watch the FR3 demo on YouTube](https://youtu.be/8JsDLFkOSFU)** · [Sample ROS 2 joint state](examples/joint-state.yaml)

When we pressed a trigger, we checked that the joint moving on the arm matched the angle changing on the Pi. The trigger set the direction of motion. We read the angle directly from the FR3 control box.

![FR3 Station on the Raspberry Pi showing the measured arm pose, six joint angles and the upper arm highlighted in green.](docs/images/fr3-workcell-j2.png)

*During testing, we selected J2 in FR3 Station. The green link shows the upper arm, and the highlighted reading on the right shows its measured angle of −143.68°.*

[Installation](docs/installation.md) · [ROS 2 topics and timing](docs/interfaces.md) · [Test results](docs/testing.md) · [Reading the joint angles](docs/demonstration.md) · [Contributions](#project-contributions)

## Offline replay

You can run the feedback code on Linux with Python 3.10 or newer. The replay uses [one pose we recorded on the FR3](examples/reading.json) and runs both sides of the exchange on your computer. It doesn't require ROS, Docker or the arm.

```sh
git clone https://github.com/Reen06/TME441-FAIRINO-FR3.git
cd TME441-FAIRINO-FR3
python3 station/replay.py
```

The first joint should read `J1: 15.93931 deg -> 0.278193 rad`. The script then reverses the sign of J1 in a copy of the data and simulates a loss of feedback.

The included gamepad application is **preview only**. You can check the inputs without moving the arm. The ROS bridge can also [read live joint angles](docs/installation.md#live-joint-feedback) from a configured FR3.

## Hardware and network layout

We connected the Pi, Jetson and FR3 control box to the same Ethernet router. The Pi ran Debian and the Jetson ran Ubuntu. Docker let us run ROS 2 Jazzy on both boards while the gamepad application ran directly on the Pi desktop.

<p align="center">
  <img src="docs/diagrams/fr3-system.png" width="768" alt="The Pi sends gamepad commands to the FR3 controller, reads six joint angles and publishes them to ROS 2. The Jetson returns a classification for each fresh observation. Dashed arrows show how future programs could read joint positions and request motion through the Pi.">
</p>

The solid arrows show the connections we used in the lab. The dashed arrows show where we could connect other programs. A monitor can already read all six joint positions by subscribing to [`/fr3/joint_states`](docs/interfaces.md#topics). To let a motion planner send requests to the Pi, we'd need to add a command interface and decide how to handle competing requests from the planner and gamepad.

### Gamepad control

We selected a joint on the Pi and used the right and left triggers to jog it in opposite directions. We also mapped the vertical stick to the selected joint. Moving one joint at a time made it easy to check that the right value changed on screen.

The [input reader](gamepad/reader.py) maps the F310 buttons and axes. [`Session`](gamepad/core.py) checks for neutral and rejects conflicting inputs, like pressing both triggers at once. In the lab, the [jog adapter](gamepad/gamepad_sweep.py) and [driver](gamepad/driver.py) sent the [FAIRINO jog and stop commands](https://fairino-doc-en.readthedocs.io/3.9.7/SDKManual/PythonRobotMovement.html) as we pressed and released a trigger.

### ROS 2 joint feedback

We used the [FAIRINO SDK documentation](https://fairino-doc-en.readthedocs.io/3.9.7/SDKManual/PythonRobotStatusInquiry.html) to find `GetActualJointPosDegree(1)`. Our [Python bridge](station/station.py) calls it over XML-RPC. The first value in the response is a status code. A successful read starts with zero, so if we copied the first six values directly, J1 would always read zero and we'd leave out J6.

We remove the status code, check for six finite values and convert each angle to radians in J1 through J6 order. Here's the conversion for J1 in our [sample message](examples/joint-state.yaml).

```text
15.9393129° × π / 180° ≈ 0.27819349 rad
```

We recorded the angles in radians and calculated the degree values from that recording for the replay. In [`joint_message`](station/exchange.py), `name[0]` is `j1` and `position[0]` is the angle in radians. We left velocity and effort empty in the [ROS 2 JointState](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/JointState.msg) because we only measured position.

### Jetson classifier

We published a standard `JointState` for ROS tools and a second message with the same angles, sample age, controller status and sequence number. The Jetson subscribed to the second message and returned the sequence number with its result. That let us match each reply to the reading we sent.

In the lab we set all six weights to zero and the bias to one. We expected `Positive` with a score of `1.0` every time, which is what we received on the Pi. That checked the return path, but we could have mixed up the joint order and still gotten the same answer. The [replay classifier](examples/classifier.json) uses only J1, so changing its sign should change the result.

## Ethernet and feedback tests

Fast DDS initially rejected an empty multicast locator list in our configuration. We removed that entry, specified the wired and loopback addresses and added the other board as a peer in the [Fast DDS profile](config/fastdds.xml.in).

To check whether the boards were still relying on Wi-Fi, we blocked outbound Wi-Fi traffic on both. [All 22 checks on each board](examples/isolation.csv) showed current joint data and an active connection. The median round trip from the Pi to the Jetson and back was **1.95 ms**. We measured that time between sending an observation and receiving its reply. We didn't measure how quickly the arm responded to the gamepad.

When we [interrupted communication with the FR3](examples/feedback-loss.csv), the Jetson kept replying. Both boards flagged the last reading as stale. That's why we check the age of the joint data separately from the network connection.

## Project contributions

We worked through the Jetson Orin Nano flashing process together, set up Docker containers and traced ROS messages between the two boards.

| Team member | Main contributions |
| --- | --- |
| [Dante Gallardo](https://github.com/danteg55) | Researched communication between the Pi and FR3, located the SDK and controller documentation we used to build the bridge, found the arm model and ran the initial MuJoCo simulations. |
| [Braeden Cavelti](https://github.com/Reen06) | Configured the Pi, wrote the FAIRINO bridge, integrated the gamepad, set up ROS 2 communication and the Jetson classifier, tested the hardware and installed MuJoCo. |

## Ball transfer in MuJoCo

We used the FR3 model in MuJoCo to simulate picking up a ball and placing it on a target. We replayed a policy our team trained with proximal policy optimization (PPO). The simulation combined the policy with inverse kinematics and a scripted routine for the final placement and release.

| Grasp and transfer | Placement and release |
| --- | --- |
| ![The simulated FR3 gripper holds the orange ball above the floor.](docs/images/fr3-policy-grasp.png) | ![The orange ball rests at the target with the gripper open and clear of the ball.](docs/images/fr3-policy-place.png) |

Both frames come from the same simulation run. We used the gamepad for our physical arm tests. The MuJoCo model and trained policy are separate from this repository.

## Next steps for the physical arm

Our next step is to load the six recorded joint angles into MuJoCo and compare the simulated pose with the physical arm. That would help us catch a reversed joint or an offset in the model before testing the policy on hardware.

To have the arm reach an object, we'd need to calibrate the depth camera relative to the robot base. We could then convert the object's location into the robot's coordinate system and use inverse kinematics to calculate the joint angles.
