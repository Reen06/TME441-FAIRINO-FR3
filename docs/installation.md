# FR3 software installation and network setup

[Technical report](../README.md) · [ROS 2 topics and timing](interfaces.md) · [Test results](testing.md)

You can run the replay and tests on one Linux computer. To check ROS 2 communication over Ethernet, use the [two-board setup](#raspberry-pi-and-jetson-setup). Only the [live feedback check](#live-joint-feedback) requires an FR3.

## Offline replay and tests

Use Python 3.10 or newer. We ran the tests with Python 3.13.12. Both commands use the Python standard library.

```sh
git clone https://github.com/Reen06/TME441-FAIRINO-FR3.git
cd TME441-FAIRINO-FR3
python3 station/replay.py
python3 tests/run.py
```

Expect `Nonnegative` for the recorded J1 angle, `Negative` when the script reverses its sign and `OK` at the end of the [tests](testing.md#offline-tests). Run the remaining commands from the repository root.

## Logitech F310 input preview

Connect the F310 in DirectInput mode. You'll need a Linux desktop with Python Tk support and read access to the joystick device.

```sh
python3 -c "import tkinter"
ls -l /dev/input/js*
python3 gamepad/app.py
```

1. Under **Controller**, click **Refresh**, select the joystick and click **Connect**. Move a stick and check the raw input values.
2. Under **Bindings**, select **F310 selected joint**. Return to **Controller**, release both triggers, let the sticks center and click **Capture neutral**.
3. Under **Jog**, select J1. Try each trigger separately, then move the vertical stick. The window should display **Preview only**.

The application saves profiles under `~/.config/tme441-fr3/gamepad/profiles`. The preview shows gamepad inputs. It can't send motion commands to the FR3.

## Raspberry Pi and Jetson setup

| Hardware | Software we used |
| --- | --- |
| Raspberry Pi 5 | 64-bit Debian 13, Docker 29.7.2 |
| Jetson Orin Nano | Ubuntu 22.04, L4T 36.5.2 |
| Both boards | ROS 2 Jazzy and Fast DDS in ARM64 Docker containers |
| FR3 V6 control box | Web v3.9.7, controller V3.9.33-QX |

For new boards, start with the [Raspberry Pi imaging guide](https://www.raspberrypi.com/documentation/computers/getting-started.html) and [Jetson Orin Nano setup guide](https://developer.nvidia.com/embedded/learn/get-started-jetson-orin-nano-devkit). Install Git, Python 3, `iproute2` and [Docker Engine](https://docs.docker.com/engine/install/) on both. Use a regular account with Docker access and clone the repository on each board.

### Ethernet addresses

Connect the boards to the same isolated Ethernet switch or router. Keep this network separate from other operating robots. We use a `/24` subnet in the [example configuration](../config/board.example.json).

| Device | Example IPv4 address | Ethernet interface |
| --- | --- | --- |
| Pi | `192.168.10.100` | `eth0` |
| Jetson | `192.168.10.101` | `enP8p1s0` |
| FR3 control box | `192.168.10.2` | Reserve this address during replay. |

Check the active addresses and make a local configuration file on each board.

```sh
ip -br -4 address
docker version
docker image ls --no-trunc
cp -n config/board.example.json config/board.local.json
```

Edit `config/board.local.json` on both boards.

- Set `role` to `pi` on the Pi and `jetson` on the Jetson.
- Set `source` to `replay` on both.
- Enter the same three distinct addresses in both files. All three must be on the wired subnet. Editing the file won't change the address assigned to the Ethernet port.
- Use the same unused ROS domain on both boards. The example uses `73`.

If your interface names differ from the table, update `INTERFACES` in [`containers/run.py`](../containers/run.py).

### ROS 2 Docker image

The launcher uses a locally installed image and never pulls one. We used an ARM64 build of `ros:jazzy-ros-base` with the standard ROS entrypoint. The `sha256:…` value in the example is the local image ID from our setup. You can't use that ID to pull an image from a registry.

On each board, set `image` in `config/board.local.json` to the full ID shown by `docker image ls --no-trunc`. Check that the image includes Fast DDS, the ROS topic CLI and the Python message packages.

```sh
image=$(python3 -c 'import json; print(json.load(open("config/board.local.json"))["image"])')
docker run --rm --pull=never --network=none "$image" bash -c \
  'ros2 pkg prefix rmw_fastrtps_cpp && ros2 topic --help >/dev/null && python3 -c "import rclpy, sensor_msgs.msg, std_msgs.msg"'
```

If only one board has the image, export it there, transfer the archive to the other ARM64 board and load it. Keep the archive outside the repository.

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

Check the image ID and repeat the package check on the receiving board. We haven't tested other images.

### Pairing key

The Pi and Jetson use the same key to verify classifier selections and results. Generate it **once on the Pi**. The command will stop if the key file already exists.

```sh
(umask 077 && python3 -c 'import secrets; open("config/pair.key","xb").write(secrets.token_bytes(32))')
```

Use an authenticated file transfer to copy `config/pair.key` to the same path on the Jetson. On each board, the account running the launcher must own the file. Run these checks on both boards.

```sh
chmod 600 config/pair.key
python3 containers/run.py --check
```

`Preflight passed` confirms the local address, configuration, key file and Docker image. The boards still need to exchange messages to verify that the keys match. Git ignores both local files. The key doesn't encrypt ROS traffic.

## ROS 2 replay over Ethernet

Start the Jetson first, then the Pi. Leave this command running in a terminal on each board.

```sh
python3 containers/run.py
```

The launcher uses host networking and mounts the station code, data, Fast DDS profile and key read-only. Look for `replay published` on the Pi and `replay accepted` on the Jetson. The first reply can be empty while the classifier loads. Subsequent replies should show `replay verified receipt` and `Nonnegative` on the Pi.

In a second Pi terminal, read one message.

```sh
docker exec tme441-fr3 bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /replay/fr3/joint_states sensor_msgs/msg/JointState --qos-reliability best_effort --once'
```

Compare the joint names and positions with the [sample JointState](../examples/joint-state.yaml). Replay sends the same pose repeatedly, so the angles stay fixed while the timestamp and sequence number advance.

Press **Ctrl+C** in each launcher terminal to stop the containers. If one stays running, use `docker stop tme441-fr3` on that board.

## Live joint feedback

Use a configured FR3 with the lab operator present. The bridge only reads controller data. It has no motion command topic.

1. Stop both replay containers. Confirm the control box address and check that no other station is publishing on your ROS domain.
2. Set `source` to `live` on both boards. Run `python3 containers/run.py --check`, then `python3 containers/run.py` on the Jetson and Pi. Only the Pi queries the control box, using XML-RPC on TCP port 20003.
3. In a second Pi terminal, read the live topic.

```sh
docker exec tme441-fr3 bash -lc \
  'source /opt/ros/jazzy/setup.bash && ros2 topic echo /fr3/joint_states sensor_msgs/msg/JointState --qos-reliability best_effort --once'
```

Compare each position with the angle on the controller display multiplied by π/180. If the Pi prints `no fresh joints`, check the controller connection before proceeding. Stop both containers and set `source` back to `replay` when you're done.

## Connection troubleshooting

| Symptom | Check |
| --- | --- |
| Ethernet address mismatch | Run `ip -br -4 address`. On the Pi, run `ip route get 192.168.10.101` with your Jetson address. Check the selected port and source address against the configuration. |
| Pi publishes but the Jetson receives nothing | Compare the source, domain, wired addresses and peer entries. Check the [Fast DDS profile](../config/fastdds.xml.in) against the [discovery example](https://fast-dds.docs.eprosima.com/en/2.14.x/fastdds/use_cases/wifi/disable_multicast.html). |
| `Transport receipt only` | Confirm that both boards use the same key. Generating a key on each board produces two different keys. |
| Replies arrive but joint positions stop updating | Check the controller connection and sample age. The Jetson can reply while the FR3 is offline. |
| `ros2 topic echo` keeps waiting | Check the Pi's publication log, the best-effort subscription and whether the topic needs the `/replay` prefix. |
