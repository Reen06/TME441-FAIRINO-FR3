# FR3 hardware tests and offline verification

[Technical report](../README.md) · [Installation](installation.md) · [Joint motion demonstration](demonstration.md)

## Joint motion and position feedback

We selected one joint on the Pi, moved it with the F310 and watched the corresponding angle change on screen. We verified the movement visually. We didn't record the trigger input and joint position on a common time base, so we can't calculate the arm's response time from this test.

In a [saved reading](../examples/reading.json), J1 measured 0.27819349 rad, or about 15.93931°. The controller reported `[0, 0]` for its two error codes. The file contains a single pose, so it doesn't show how far the arm moved.

## Ethernet tests

On November 19, 2026, we blocked outbound Wi-Fi traffic on both boards for about 44 seconds. We sampled each board roughly every 2 seconds. [All 22 samples per board](../examples/isolation.csv) showed recent joint data and an active link.

At each check, we recorded the most recent round-trip time from the Pi to the Jetson and back. The median was **1.95 ms** and the maximum was **2.25 ms**. We only sampled 22 replies, so we could have missed a delay or a dropped message between checks.

### Controller disconnection

We interrupted the Pi's connection to the FR3 while leaving the Ethernet connection between boards intact. The [recorded sample ages](../examples/feedback-loss.csv) show how old the last angle measurement was at each check.

| Stage | Pi age (s) | Jetson age (s) | Current on both boards | Pi and Jetson connected |
| --- | ---: | ---: | --- | --- |
| Before interruption | 0.483 | 0.485 | Yes | Yes |
| Controller unavailable | 6.030 | 6.031 | No | Yes |
| After recovery | 0.460 | 0.461 | Yes | Yes |

At the middle check, the Pi's last reading was 6.030 seconds old. The bridge flags a failed query immediately and expires a reading after 3 seconds. We didn't measure the exact time it took to detect the interruption.

### Jetson results

We loaded the joint drift calculation and got a change of 0.0° on J1 relative to its reference position. We then loaded a classifier with zero weights and a bias of one. The Pi received `Positive` with a score of `1.0`. We confirmed that both could be unloaded. The fixed score let us check communication before testing a result that depended on the joint angles.

### Hardware status

During a later check with the arm offline, the Pi had two saved Ethernet profiles. Its active address differed from the station configuration, and we couldn't reach the Jetson through the Pi. We haven't repeated the hardware tests with the [launcher in this repository](../containers/run.py). If you're setting up the boards, [check the active Ethernet address](installation.md#connection-troubleshooting) first.

## Offline tests

```sh
python3 station/replay.py
python3 tests/run.py
```

All 94 tests passed on Linux with Python 3.13.12. They use simulated devices, local connections and ROS callbacks with a simulated message bus. They don't test the physical gamepad, Docker networking, DDS discovery or the arm.

The replay should print these lines.

```text
J1: 15.93931 deg -> 0.278193 rad
fr3_base j1=0.278193 j2=-2.781088 j3=-0.777557 j4=-2.691290 j5=1.039580 j6=-0.980726
Archived pose | sign of J1: {'label': 'Nonnegative', 'score': 0.278193}
Synthetic reversed J1: {'label': 'Negative', 'score': -0.278193}
Simulated loss | link online, joint publication suppressed, no result
```

We reversed only J1 in the second case. If the code read J2 by mistake, we'd get the same score both times. In the last case, we simulated a failed controller read and checked that the Jetson could still reply without returning a classification.

| Test files | Coverage |
| --- | --- |
| [Gamepad](../tests/test_core.py) | Input mapping, neutral position and conflicting inputs |
| [Driver](../tests/test_driver.py) and [held jog](../tests/test_gamepad_sweep.py) | Jog requests, release and simulated controller responses |
| [Station](../tests/test_station.py) | Angle conversion, invalid readings, sample age and duplicate replies |
| [Classifier](../tests/test_policy.py) | Model selection, weights and expiration |
| [Integration](../tests/test_course.py) | Recorded angles, ROS callbacks, replay topics and container settings |

## Installation checks

Record the date, revision (`git rev-parse --short HEAD`), image ID, board roles and source mode for each run.

1. **Gamepad.** Check both triggers separately and confirm the preview returns to neutral when you release them.
2. **Pi.** In replay, compare the frame, six names and six positions with the [sample JointState](../examples/joint-state.yaml). Compare positions to six decimal places. The timestamps will differ.
3. **Jetson.** Match an accepted sequence number to a verified Pi reply. Expect `Nonnegative` for the recorded pose.
4. **Link loss.** During replay, stop the Jetson container. The Pi should keep publishing while replies stop. Restart the Jetson container and check that verified replies resume.
5. **FR3.** With the lab operator present, compare a live joint angle with the controller display. Check the joint index and units before recording the [demonstration](demonstration.md).
