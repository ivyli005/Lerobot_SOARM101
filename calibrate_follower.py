#!/usr/bin/env python3
"""Interactive calibration for the SO-101 follower arm (file-signal driven)."""

from __future__ import annotations

import sys
import time
from pathlib import Path

from lerobot.motors import MotorCalibration
from lerobot.motors.feetech import OperatingMode
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

PORT = "/dev/cu.wchusbserial5B7B0157651"
ROBOT_ID = "my_follower_arm"
SIGNAL_DIR = Path("/tmp/so101_calib_signals")
READY_FILE = SIGNAL_DIR / "ready"
STATUS_FILE = SIGNAL_DIR / "status"


def set_status(msg: str) -> None:
    STATUS_FILE.write_text(msg + "\n")
    print(msg, flush=True)


def wait_for_ready(prompt: str, timeout_s: float = 600.0) -> None:
    if READY_FILE.exists():
        READY_FILE.unlink()
    set_status(f"WAITING: {prompt}")
    deadline = time.time() + timeout_s
    while time.time() < deadline:
        if READY_FILE.exists():
            READY_FILE.unlink()
            set_status(f"ACK: {prompt}")
            return
        time.sleep(0.2)
    raise TimeoutError(f"Timed out waiting for ready signal: {prompt}")


def calibrate_with_signals(follower: SO101Follower) -> None:
    """Same as SOFollower.calibrate(), but uses file signals instead of input()."""
    if follower.calibration:
        set_status(
            "WAITING: Calibration file exists. "
            "Create signal 'use_existing' to reuse it, or 'ready' to recalibrate."
        )
        # For this script we always recalibrate when started intentionally.
        # Fall through to full calibration.

    set_status("Preparing motors (torque off, position mode)...")
    follower.bus.disable_torque()
    for motor in follower.bus.motors:
        follower.bus.write("Operating_Mode", motor, OperatingMode.POSITION.value)

    wait_for_ready(
        "Move the arm to the MIDDLE of its range of motion "
        "(all joints roughly mid-travel, gripper half-open), then reply READY."
    )
    homing_offsets = follower.bus.set_half_turn_homings()
    set_status(f"Homing offsets recorded: {homing_offsets}")

    full_turn_motor = "wrist_roll"
    unknown_range_motors = [motor for motor in follower.bus.motors if motor != full_turn_motor]
    set_status(
        "WAITING: Slowly move EVERY joint EXCEPT wrist_roll through its FULL range "
        "(shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, gripper). "
        "When you've swept each joint end-to-end, reply READY."
    )
    # record_ranges_of_motion blocks until Enter — replace with our own loop
    range_mins, range_maxes = record_ranges_until_ready(follower, unknown_range_motors)
    range_mins[full_turn_motor] = 0
    range_maxes[full_turn_motor] = 4095

    follower.calibration = {}
    for motor, m in follower.bus.motors.items():
        follower.calibration[motor] = MotorCalibration(
            id=m.id,
            drive_mode=0,
            homing_offset=homing_offsets[motor],
            range_min=range_mins[motor],
            range_max=range_maxes[motor],
        )

    follower.bus.write_calibration(follower.calibration)
    follower._save_calibration()
    set_status(f"CALIBRATION_DONE saved to {follower.calibration_fpath}")
    set_status(f"Ranges: mins={range_mins} maxes={range_maxes}")


def record_ranges_until_ready(follower: SO101Follower, motor_names: list[str]):
    """Track min/max present positions until ready signal."""
    mins = follower.bus.sync_read("Present_Position", motor_names, normalize=False)
    maxes = dict(mins)
    set_status(f"Recording ranges for: {motor_names}")
    if READY_FILE.exists():
        READY_FILE.unlink()

    while not READY_FILE.exists():
        try:
            positions = follower.bus.sync_read("Present_Position", motor_names, normalize=False)
        except Exception as exc:  # noqa: BLE001
            STATUS_FILE.write_text(f"RECORDING (read error: {exc}). Keep moving joints, then reply READY.\n")
            time.sleep(0.2)
            continue
        for motor, pos in positions.items():
            mins[motor] = min(mins[motor], pos)
            maxes[motor] = max(maxes[motor], pos)
        STATUS_FILE.write_text(
            "RECORDING: move joints through full range, then reply READY.\n"
            + "\n".join(f"  {m}: min={mins[m]} max={maxes[m]} span={maxes[m]-mins[m]}" for m in motor_names)
            + "\n"
        )
        time.sleep(0.05)

    READY_FILE.unlink()
    same = [m for m in motor_names if mins[m] == maxes[m]]
    if same:
        raise ValueError(f"No motion recorded for motors: {same}. Move them through their range and retry.")
    return mins, maxes


def main() -> None:
    SIGNAL_DIR.mkdir(parents=True, exist_ok=True)
    for path in (READY_FILE, STATUS_FILE):
        if path.exists():
            path.unlink()

    set_status(f"Connecting to follower on {PORT} ...")
    config = SO101FollowerConfig(port=PORT, id=ROBOT_ID)
    follower = SO101Follower(config)
    # Connect without configure() — calibration runs with torque off.
    follower.bus.connect()
    follower.bus.disable_torque()
    set_status("Connected. Torque off for calibration.")
    calibrate_with_signals(follower)
    follower.bus.disable_torque()
    follower.bus.disconnect()
    set_status("Disconnected. Torque off.")


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:  # noqa: BLE001
        set_status(f"ERROR: {exc}")
        raise
