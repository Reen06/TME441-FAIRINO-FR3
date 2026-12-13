# Installation and first run

[Technical report](../README.md) · [Interfaces](interfaces.md) · [Test checklist](testing.md)

Start with one computer. Once you can reproduce the recorded joint reading, you can add a gamepad or put the two ROS nodes on separate boards. You only need access to a physical FR3 for the last, read-only check.

## 1. Run the example on Linux

We tested with Python 3.13.12. Use Python 3.10 or later for the tests. The replay and tests use the standard library, including Linux-specific modules for the gamepad tests. Use an account with access to the private GitHub repository.

```sh
gh repo clone Reen06/TME441-FAIRINO-FR3
cd TME441-FAIRINO-FR3
python3 --version
python3 station/replay.py
python3 tests/run.py
```

Run the rest of the commands from that repository root. You should see `Nonnegative` for the archived J1, `Negative` for the synthetic example and `OK` at the end of the tests. Compare your output with [our results](testing.md). Nothing in this step needs a pairing key, a Docker image or a network connection after cloning.

## 2. Check the USB gamepad separately

On a Linux desktop with Tk support, plug in the F310 in DirectInput mode. Check that your user can read the joystick device. If your distribution packages Tk separately, use its matching Python Tk package.

```sh
python3 -c "import tkinter"
ls -l /dev/input/js*
python3 gamepad/app.py
```

1. On **Controller**, choose **Refresh**, select your joystick, then **Connect**. Watch the raw values while you move one stick and release it.
2. On **Bindings**, choose **F310 selected joint**. Back on **Controller**, let the sticks rest, release the triggers and choose **Capture neutral**.
3. On **Jog**, select J1. Try the triggers separately and compare them with the vertical stick. Return to the input monitor if you need to identify a button. You should see **Preview only** with the motion control disabled.

We store any profiles you save under `~/.config/tme441-fr3/gamepad/profiles`. An input value represents a request. For the arm's measured position use the ROS topic in step 5. We omitted the lab's motion commissioning files from this copy.

## 3. Prepare the two boards

We used the following setup. You can keep an existing working installation.

| Device | Our environment | What you need for the exercise |
| --- | --- | --- |
| Raspberry Pi 5 | 64-bit Debian 13, Docker 29.7.2 | Linux, wired Ethernet, Python 3, `iproute2` and Docker Engine |
| Jetson Orin Nano | Ubuntu 22.04, L4T 36.5.2 | The same host tools and an ARM64 ROS image. The small classifier runs on the CPU. |
| Both ROS containers | ROS 2 Jazzy, Fast DDS | `rclpy`, `rmw_fastrtps_cpp`, `sensor_msgs`, `std_msgs` and the ROS topic CLI |
| FAIRINO FR3 V6 | Web v3.9.7, controller V3.9.33-QX | Optional for read-only observation. Replay works with the control box disconnected. |

If you're starting with blank boards, follow the [Raspberry Pi imaging guide](https://www.raspberrypi.com/documentation/computers/getting-started.html) and the [Jetson Orin Nano quick start](https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit) for your hardware. Follow the [Docker Engine installation instructions](https://docs.docker.com/engine/install/) for each host. Use a regular account already authorized to run Docker. Clone the repository on each board.

Connect both Ethernet ports to the LAN side of one isolated router or switch. Keep the exercise separate from an operating ROS cell. Use the wired connection's existing subnet or set the addresses on a new bench network through the host network settings. We use the following **example** addresses with a `/24` prefix.

| Device | Example IPv4 | Interface in our launcher |
| --- | --- | --- |
| Pi | `192.168.10.100` | `eth0` |
| Jetson | `192.168.10.101` | `enP8p1s0` |
| Controller | `192.168.10.2` | Reserve the address during replay |

On both boards, run the following checks.

```sh
ip -br -4 address
docker version
docker image ls --no-trunc
cp -n config/board.example.json config/board.local.json
```

Edit `config/board.local.json` on each board. Set `role` to `pi` on one and `jetson` on the other. Keep `source` set to `replay` on both. Set all three addresses consistently and give the pair the same unused ROS domain (the example uses 73). If the physical port name differs, set the corresponding entry in `INTERFACES` in [the launcher](../containers/run.py). The launcher checks all three distinct addresses against the active subnet.

### Use a local Jazzy image

We pinned the full Docker image ID from our lab installation in [the example configuration](../config/board.example.json). This is a local image ID. You can't use it as a registry manifest digest. The launcher never downloads images.

If you have access to the lab image, you can export it on the source board and copy the archive over an approved channel to the other ARM64 board. Keep this archive outside the repository.

```sh
# On the source board with the lab image
image=$(python3 -c 'import json; print(json.load(open("config/board.local.json"))["image"])')
docker image inspect "$image" --format '{{.Architecture}} {{.Id}}'
docker image save -o "$HOME/fr3-jazzy.tar" "$image"
```

```sh
# On the receiving board after transferring the archive
docker image load -i "$HOME/fr3-jazzy.tar"
```

For a separate installation, use a reviewed ARM64 build of `ros:jazzy-ros-base` with the usual ROS entrypoint and the packages above. Put the full `sha256:…` ID from `docker image ls --no-trunc` in `image` on each board. We haven't validated alternative images. You can check the local one before continuing.

```sh
image=$(python3 -c 'import json; print(json.load(open("config/board.local.json"))["image"])')
docker run --rm --pull=never --network=none "$image" bash -c \
  'ros2 pkg prefix rmw_fastrtps_cpp && ros2 topic --help >/dev/null && python3 -c "import rclpy, sensor_msgs.msg, std_msgs.msg"'
```

### Pair the boards once

We use the same 32 random bytes on the two boards for the classifier selection and result. Create a fresh key **once on the Pi**. The exclusive create prevents overwriting an existing key.

```sh
(umask 077 && python3 -c 'import secrets; open("config/pair.key","xb").write(secrets.token_bytes(32))')
```

Transfer that file privately to `config/pair.key` in the Jetson checkout with your normal authenticated file transfer tool. Keep it owned by the user who runs the launcher. On both boards run the following.

```sh
chmod 600 config/pair.key
python3 containers/run.py --check
```

Look for `Preflight passed` with the correct role and source. This checks local configuration, address, key file and image availability. Peer discovery and matching keys require a running pair. Both local files are ignored by Git. Keep the network isolated since the pairing key doesn't encrypt ROS traffic.

## 4. Run the two nodes in replay

Start the Jetson first, then the Pi. Run this in a foreground terminal on each board.

```sh
python3 containers/run.py
```

The launcher generates the Fast DDS profile, uses host networking and mounts the example data, station code, profile and key read-only. The Pi should print `replay published` and the Jetson should print `replay accepted`. After the first exchange, look for `replay verified receipt` with a `Nonnegative` result on the Pi. The first receipt can have an empty result while the example loads.

In a second Pi terminal, inspect one publication.

```sh
docker exec tme441-fr3 bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /replay/fr3/joint_states sensor_msgs/msg/JointState --qos-reliability best_effort --once'
```

Compare the names and positions with [our YAML](../examples/joint-state.yaml). The pose stays fixed while the header time and observation sequence advance. End each foreground process with **Ctrl+C**. If a container remains, use `docker stop tme441-fr3` on that board.

## 5. Observe an existing lab setup

Only use this step on a compatible, authorized setup with the lab operator present. Leave the gamepad preview separate. The observer has no command topic or controller write operation.

Stop both replay containers. Check the controller address against the lab configuration. Give the pair its own unused domain and make sure no other station is publishing on it. Set `source` to `live` in both local files, repeat the preflight and start both nodes as in step 4. Only the Pi receives the controller address. It queries the controller over TCP port 20003. The XML-RPC calls use Python's standard library.

```sh
docker exec tme441-fr3 bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /fr3/joint_states sensor_msgs/msg/JointState --qos-reliability best_effort --once'
```

Check the six positions against the controller display using radians = degrees × π / 180. Expect values for the current pose. If you see `no fresh joints`, stop here and check the controller connection. Return both files to `replay` when you're done.

## When the boards do not connect

| Symptom | What to check |
| --- | --- |
| Waiting for the configured Ethernet address | Use `ip -br -4 address`. We found two saved Pi Ethernet profiles and the active address differed from the one the station expected. Check `ip route get 192.168.10.101` on the Pi with your Jetson address substituted. Verify the wired device and source IP before looking at DDS. |
| Pi publishes, Jetson stays quiet | Confirm the same source, domain and peer addresses. Check the XML for the active local interface and explicit peers. We removed an empty multicast list after a parser error. See the [Fast DDS discovery example](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/use_cases/wifi/disable_multicast.html). |
| `Transport receipt only` | Check that you transferred the same key. Generating a key on each board produces two different keys. |
| Receipt arrives but there is no new JointState | Check the source, controller availability and sample age. A working Ethernet link can coexist with a stale pose. |
| The ROS CLI waits indefinitely | Check the `/replay` prefix, best-effort subscription and the Pi's publication log. Use Ctrl+C to exit the CLI. |
