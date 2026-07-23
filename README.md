# SO-ARM101 + LeRobot setup

Local scripts and notes for configuring and testing an SO-101 follower arm with [LeRobot](https://github.com/huggingface/lerobot) v0.6.0.

## Contents

- `follower_teleop_dashboard.py` — Gradio dashboard to test calibrated follower joints (single-joint + smooth multi-joint motion)
- `calibrate_follower.py` — file-signal helper for follower calibration (optional; official CLI preferred)

## Setup

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install "lerobot[feetech]==0.6.0" gradio
```

## Motor IDs (follower)

```bash
lerobot-setup-motors \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.wchusbserialXXXX
```

## Calibrate (follower)

```bash
lerobot-calibrate \
  --robot.type=so101_follower \
  --robot.port=/dev/cu.wchusbserialXXXX \
  --robot.id=my_follower_arm
```

## Dashboard

```bash
source .venv/bin/activate
python3 follower_teleop_dashboard.py \
  --port /dev/cu.wchusbserialXXXX \
  --robot-id my_follower_arm
```

Open http://127.0.0.1:7860

## Notes

- Follower 12V STS3215 servos; prefer a **12V 5A** supply for multi-joint motion (2A can brown out under load).
- Calibration is stored under `~/.cache/huggingface/lerobot/calibration/robots/so_follower/<id>.json`.
- Official docs: https://huggingface.co/docs/lerobot/v0.6.0/en/so101
