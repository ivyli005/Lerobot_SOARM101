# SO-ARM101 + LeRobot setup

Scripts and notes for configuring and testing SO-101 **leader** and **follower** arms with [LeRobot](https://github.com/huggingface/lerobot) v0.6.0.

## Contents

- `follower_teleop_dashboard.py` — Gradio dashboard to test a calibrated follower (single-joint + smooth multi-joint motion)
- `calibrate_follower.py` — optional file-signal helper for follower calibration (official CLI preferred)

## Power

- **Follower:** 12V
- **Leader:** 5V

## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install "lerobot[feetech]==0.6.0" gradio
```

## Motor IDs

Set unique motor IDs (1–6) on each arm. Use the port for that arm’s controller board.

**Follower:**

```bash
lerobot-setup-motors \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.wchusbserialXXXX
```

**Leader:**

```bash
lerobot-setup-motors \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.wchusbserialYYYY
```

## Calibrate

Give each arm its own `id` so calibrations don’t overwrite each other.

**Follower:**

```bash
lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.wchusbserialXXXX \
  --robot.id=my_follower_arm
```

**Leader:**

```bash
lerobot-calibrate \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.wchusbserialYYYY \
  --teleop.id=my_leader_arm
```

Calibration files are stored under:

```text
~/.cache/huggingface/lerobot/calibration/robots/so_follower/<robot.id>.json
~/.cache/huggingface/lerobot/calibration/teleoperators/so_leader/<teleop.id>.json
```

Use the same `id` later for teleop and the dashboard.

## Follower dashboard

```bash
source .venv/bin/activate
python3 follower_teleop_dashboard.py \
  --port /dev/cu.wchusbserialXXXX \
  --robot-id my_follower_arm
```

Open http://127.0.0.1:7860

## Teleoperate (leader → follower)

```bash
lerobot-teleoperate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.wchusbserialXXXX \
  --robot.id=my_follower_arm \
  --teleop.type=so101_leader \
  --teleop.port=/dev/cu.wchusbserialYYYY \
  --teleop.id=my_leader_arm
```

## Notes

- The same driver board can be used to set up and calibrate multiple arms **one at a time**; give each arm a unique `id`.
- Official docs: https://huggingface.co/docs/lerobot/v0.6.0/en/so101
