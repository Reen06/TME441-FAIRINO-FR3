# How we tested the system

[Technical report](../README.md) · [Installation](installation.md) · [Demonstration guide](demonstration.md)

We started at the arm and worked outward. First we looked for a changing joint value. Then we checked the data format, the network link and the result on the way back. Here we separate the measurements we made in the lab from the tests you can repeat with this checkout.

## What we observed in the lab

| Test | How we checked it | Result and limit |
| --- | --- | --- |
| Manual motion and feedback | We selected one joint on the Pi, moved it with the gamepad and watched the measured angle on screen. | The joint and its displayed value changed. We made a qualitative check. We didn't record synchronized command and encoder timestamps. |
| Joint conversion | We saved a [six-angle reading](../examples/reading.json) from the Pi and checked the name order, units and status. | J1 was 0.27819349 rad, equivalent to approximately 15.93931°. The recorded error pair was `[0, 0]`. |
| Local network | On November 19, 2026 we blocked outbound Wi-Fi on both boards and sampled status roughly every two seconds for about 44 seconds. | [22 of 22 checks on each board](../examples/isolation.csv) showed fresh data and an active link. Intermittent loss between checks could go undetected. |
| Round trip | We took the most recent receipt time visible at each Pi check in the same run. | The median of the 22 values was 1.95 ms and the maximum was 2.25 ms. These are application-level round trips from one short run. |
| Controller interruption | We interrupted the controller connection while leaving the board-to-board link available, then restored it. | Both boards distinguished old data from a lost network link. See the table below. |
| Jetson computation | We selected the joint-drift observer and then a fixed classifier, checked the returning result on the Pi and unloaded both. | The drift check returned joint 1 at 0.0° relative to its reference. The classifier returned `Positive` at 1.0. We used zero weights and a bias of one for this transport check. |

### Controller interruption

We kept [the six status samples](../examples/feedback-loss.csv) so you can compare both boards. Ages are seconds since the most recent angle read, rounded to milliseconds.

| Stage | Pi age | Jetson age | Fresh on both | Link online on both |
| --- | ---: | ---: | --- | --- |
| Before interruption | 0.483 | 0.485 | Yes | Yes |
| Controller unavailable | 6.030 | 6.031 | No | Yes |
| After recovery | 0.460 | 0.461 | Yes | Yes |

The 6.030 s entry is the age at one check. Our freshness threshold is 3 s and a failed query also invalidates the reading. You can't infer the exact detection delay from these three snapshots.

## What you can repeat offline

```sh
python3 station/replay.py
python3 tests/run.py
```

We ran **94 tests** on Linux with Python 3.13.12. The test runner uses simulated devices, local test connections and an in-memory substitute for ROS callbacks. The expected replay output includes the following lines.

```text
J1: 15.93931 deg -> 0.278193 rad
fr3_base j1=0.278193 j2=-2.781088 j3=-0.777557 j4=-2.691290 j5=1.039580 j6=-0.980726
Archived pose | sign of J1: {'label': 'Nonnegative', 'score': 0.278193}
Synthetic reversed J1: {'label': 'Negative', 'score': -0.278193}
Simulated loss | link online, joint publication suppressed, no result
```

We intentionally change only J1 for the second case. If we accidentally read J2, flipping J1 would leave the result unchanged. We then mark the controller unavailable. The edge should still answer, but it should return no current classification.

| If you want to check… | Start here |
| --- | --- |
| Input mapping, neutral handling and conflicting inputs | [Gamepad session tests](../tests/test_core.py) |
| Jog requests, release and simulated driver behavior | [Driver tests](../tests/test_driver.py) and [held-jog tests](../tests/test_gamepad_sweep.py) |
| Wrong units, invalid lengths, nonfinite numbers, old readings and duplicate receipts | [Station tests](../tests/test_station.py) |
| Classifier selection, weight validation and expiry | [Policy tests](../tests/test_policy.py) |
| Recorded angles, topic separation, ROS callbacks and container configuration | [Course tests](../tests/test_course.py) |

## How to check a new installation

Follow the [installation guide](installation.md) in order. Record the software revision with `git rev-parse --short HEAD`, the board roles, image ID, source and date. Keep keys and private network details out of your notes.

1. **Input.** In preview, check neutral, each trigger separately and return to neutral. Confirm that the displayed input follows the device.
2. **Pi publisher.** Run replay on the Pi. Compare six names, six positions and the frame with [the example](../examples/joint-state.yaml). Allow rounding to six decimal places. Expect different timestamps.
3. **Jetson subscriber.** Check that accepted sequence numbers advance. Look for the same sequence in a Pi receipt. With best-effort delivery a gap is possible.
4. **Result.** Wait for a verified result with the archived J1. If the link is active but a verified result never appears, check the shared key and the selected example.
5. **Independent paths.** During replay only, stop the Jetson exercise container. Confirm that the Pi keeps publishing while receipts stop. Restart the Jetson and check that verified replies resume.
6. **Live observation, if available.** With the lab operator and existing setup, compare one measured angle with the controller display. Confirm the joint index and units before recording the [demonstration](demonstration.md).

We haven't run this packaged launcher on the two boards or repeated physical motion since preparing this checkout. The original station used a local display and a commissioned gamepad application. We replaced that deployment setup with a foreground launcher, replay mode and a preview-only gamepad entry point. The offline tests don't exercise the physical gamepad, Docker networking, DDS discovery or the FR3 itself.
