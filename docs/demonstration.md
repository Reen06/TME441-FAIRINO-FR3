# Demonstrating one joint

[Technical report](../README.md) · [Sample JointState](../examples/joint-state.yaml) · [Test results](testing.md)

Our goal for the clip is to show the request, physical response and measured angle in the same take. The recording and photographs are still pending. The saved pose in this repository is a reference for reading the display.

## What to put in frame

For a 30–60 second clip, use the existing commissioned lab setup with an authorized operator. Keep the camera outside the work area. Frame the controller in the foreground, the relevant part of the arm and a legible display of the measured position. A synchronized screen recording works if the numbers are too small in the wide shot. The preview application in this repository cannot move the arm.

| Time | What we'll show | Suggested narration |
| --- | --- | --- |
| 0–10 s | The selected joint, the stationary arm and its initial measured value. | “We selected one joint on the Pi. The number on screen comes from the arm's controller.” |
| 10–30 s | One short movement on the commissioned setup. Keep the gamepad, arm and changing value visible together. | “Watch the same joint on the arm and in the list. We read its measured angle in degrees and publish it in radians.” |
| 30–45 s | The settled position and the two measured values with units. | “When we released the control, the arm stopped. We can compare the new angle with the one we started from.” |
| Optional final seconds | A matching observation and receipt sequence if the Jetson is connected. | “We sent the measured pose to the Jetson and checked which observation its reply belongs to.” |

Use the actual joint name and values from the take. For example, J1 is the first entry in the position array. If you're comparing the two readings, subtract the starting value from the ending value and multiply by 180/π to express the change in degrees.

## Photographs and review

- A wide shot can show how the gamepad, Pi, control box, arm and Jetson fit together.
- A close-up can show the two Ethernet connections and board roles. Crop labels with credentials, addresses, serial numbers or personal information.
- Check that the video shows live measurements. If you include a separate replay, label it clearly and keep it distinct from the physical run.

While the arm is unavailable, you can run `python3 station/replay.py` and compare the six fields with the sample. That exercise covers conversion and message handling. We still need the physical clip to demonstrate movement.
