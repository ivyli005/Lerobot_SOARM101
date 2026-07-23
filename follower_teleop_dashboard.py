#!/usr/bin/env python3
"""Calibrated web dashboard for SO-101 follower arm teleop."""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
from dataclasses import dataclass, field

import gradio as gr
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from lerobot.utils.constants import HF_LEROBOT_CALIBRATION, ROBOTS

MOTORS: list[tuple[str, int, str]] = [
    ("shoulder_pan", 1, "deg"),
    ("shoulder_lift", 2, "deg"),
    ("elbow_flex", 3, "deg"),
    ("wrist_flex", 4, "deg"),
    ("wrist_roll", 5, "deg"),
    ("gripper", 6, "%"),
]
MOTOR_NAMES = [name for name, _, _ in MOTORS]
ENCODER_RES = 4095


def load_calibration(robot_id: str) -> dict:
    path = HF_LEROBOT_CALIBRATION / ROBOTS / "so_follower" / f"{robot_id}.json"
    if not path.is_file():
        raise FileNotFoundError(f"Calibration not found: {path}")
    return json.loads(path.read_text())


def joint_limits(calibration: dict) -> dict[str, tuple[float, float, float]]:
    """Return min, max, and neutral value for each joint slider."""
    limits: dict[str, tuple[float, float, float]] = {}
    for name, _, unit in MOTORS:
        cal = calibration[name]
        if unit == "%":
            limits[name] = (0.0, 100.0, 50.0)
            continue
        mid = (cal["range_min"] + cal["range_max"]) / 2
        min_deg = (cal["range_min"] - mid) * 360 / ENCODER_RES
        max_deg = (cal["range_max"] - mid) * 360 / ENCODER_RES
        limits[name] = (min_deg, max_deg, 0.0)
    return limits


@dataclass
class ArmSession:
    port: str
    robot_id: str = "my_follower_arm"
    follower: SO101Follower | None = None
    lock: threading.Lock = field(default_factory=threading.Lock)
    motion_lock: threading.Lock = field(default_factory=threading.Lock)
    stop_event: threading.Event = field(default_factory=threading.Event)
    limits: dict[str, tuple[float, float, float]] = field(default_factory=dict)

    def __post_init__(self) -> None:
        self.limits = joint_limits(load_calibration(self.robot_id))

    @property
    def connected(self) -> bool:
        return self.follower is not None and self.follower.bus.is_connected

    def connect(self) -> str:
        with self.lock:
            if self.connected:
                return f"Already connected on {self.port}"

            # No max_relative_target — allow full calibrated range of motion.
            config = SO101FollowerConfig(port=self.port, id=self.robot_id)
            follower = SO101Follower(config)
            follower.connect(calibrate=False)
            self.follower = follower
            if not follower.is_calibrated:
                return "Connected, but calibration mismatch — rerun lerobot-calibrate."
            return f"Connected to {self.port} using calibration '{self.robot_id}'."

    def disconnect(self) -> str:
        with self.lock:
            if not self.connected or self.follower is None:
                self.follower = None
                return "Not connected."
            self.follower.disconnect()
            self.follower = None
            return "Disconnected. Torque disabled."

    def read_positions(self) -> dict[str, float]:
        defaults = {name: self.limits[name][2] for name in MOTOR_NAMES}
        if not self.connected or self.follower is None:
            return defaults

        with self.lock:
            obs = self.follower.get_observation()
        return {name: float(obs[f"{name}.pos"]) for name in MOTOR_NAMES}

    def send_one(self, motor: str, goal: float) -> str:
        """Command only one motor — avoids accidentally moving others."""
        if not self.connected or self.follower is None:
            return "Connect to the arm first."

        lo, hi, _ = self.limits[motor]
        goal = float(max(lo, min(hi, goal)))
        try:
            with self.lock:
                # Write Goal_Position for a single motor (normalized units).
                self.follower.bus.write("Goal_Position", motor, goal, normalize=True)
            return f"Sent {motor} -> {goal:.1f}"
        except Exception as exc:  # noqa: BLE001
            return f"Send failed ({motor}): {exc}"

    def send_all(self, goals: dict[str, float]) -> str:
        if not self.connected or self.follower is None:
            return "Connect to the arm first."

        clipped = {
            name: float(max(self.limits[name][0], min(self.limits[name][1], goals.get(name, self.limits[name][2]))))
            for name in MOTOR_NAMES
        }
        try:
            with self.lock:
                self.follower.bus.sync_write("Goal_Position", clipped, normalize=True)
            return "Sent all goal positions."
        except Exception as exc:  # noqa: BLE001
            return f"Send failed: {exc}"

    def stop_motion(self) -> str:
        self.stop_event.set()
        return "Stop requested. Holding the latest commanded position."

    def _write_all(self, goals: dict[str, float]) -> None:
        if self.follower is None:
            raise RuntimeError("Follower is not connected.")
        clipped = {
            name: float(max(self.limits[name][0], min(self.limits[name][1], goals[name])))
            for name in MOTOR_NAMES
        }
        with self.lock:
            self.follower.bus.sync_write("Goal_Position", clipped, normalize=True)

    def smooth_move(self, goals: dict[str, float], duration_s: float, rate_hz: int = 30) -> str:
        """Move every joint together using minimum-jerk interpolation."""
        if not self.connected:
            return "Connect to the arm first."
        if not self.motion_lock.acquire(blocking=False):
            return "Another coordinated motion is already running."

        self.stop_event.clear()
        try:
            start = self.read_positions()
            target = {
                name: float(max(self.limits[name][0], min(self.limits[name][1], goals[name])))
                for name in MOTOR_NAMES
            }
            duration_s = max(0.5, min(15.0, float(duration_s)))
            steps = max(2, int(duration_s * rate_hz))
            started = time.perf_counter()

            for step in range(1, steps + 1):
                if self.stop_event.is_set():
                    return "Coordinated move stopped."
                t = step / steps
                # Minimum-jerk easing: zero velocity and acceleration at both ends.
                blend = 10 * t**3 - 15 * t**4 + 6 * t**5
                frame = {
                    name: start[name] + (target[name] - start[name]) * blend
                    for name in MOTOR_NAMES
                }
                self._write_all(frame)
                deadline = started + step / rate_hz
                time.sleep(max(0.0, deadline - time.perf_counter()))
            return f"Smooth coordinated move completed in {duration_s:.1f}s."
        except Exception as exc:  # noqa: BLE001
            return f"Coordinated move failed: {exc}"
        finally:
            self.motion_lock.release()

    def oscillation_test(
        self,
        selected: list[str],
        amplitude: float,
        cycles: int,
        period_s: float,
        rate_hz: int = 30,
    ) -> str:
        """Oscillate selected joints together around their current positions."""
        if not self.connected:
            return "Connect to the arm first."
        selected = [name for name in selected if name in MOTOR_NAMES]
        if not selected:
            return "Select at least one motor."
        if not self.motion_lock.acquire(blocking=False):
            return "Another coordinated motion is already running."

        self.stop_event.clear()
        try:
            center = self.read_positions()
            amplitude = max(1.0, min(30.0, float(amplitude)))
            cycles = max(1, min(10, int(cycles)))
            period_s = max(1.0, min(8.0, float(period_s)))
            duration_s = cycles * period_s
            steps = max(2, int(duration_s * rate_hz))
            started = time.perf_counter()

            for step in range(steps + 1):
                if self.stop_event.is_set():
                    return "Oscillation test stopped."
                elapsed = step / rate_hz
                wave = math.sin(2 * math.pi * elapsed / period_s)
                frame = dict(center)
                for name in selected:
                    lo, hi, _ = self.limits[name]
                    frame[name] = max(lo, min(hi, center[name] + amplitude * wave))
                self._write_all(frame)
                deadline = started + (step + 1) / rate_hz
                time.sleep(max(0.0, deadline - time.perf_counter()))

            self._write_all(center)
            return (
                f"Oscillation completed: {cycles} cycle(s), "
                f"{period_s:.1f}s period, {len(selected)} motors."
            )
        except Exception as exc:  # noqa: BLE001
            return f"Oscillation failed: {exc}"
        finally:
            self.motion_lock.release()

    def nudge(self, motor: str, delta: float) -> tuple[float, str]:
        current = self.read_positions()
        lo, hi, _ = self.limits[motor]
        new_goal = float(max(lo, min(hi, current.get(motor, 0.0) + delta)))
        msg = self.send_one(motor, new_goal)
        return new_goal, msg

    def center_all(self) -> dict[str, float]:
        goals = {name: self.limits[name][2] for name in MOTOR_NAMES}
        self.send_all(goals)
        return goals

    def ping(self) -> str:
        if not self.connected:
            return "Not connected."

        lines = ["Motor status (calibrated units):"]
        try:
            positions = self.read_positions()
            for name, motor_id, unit in MOTORS:
                pos = positions.get(name, float("nan"))
                suffix = "°" if unit == "deg" else "%"
                lo, hi, _ = self.limits[name]
                lines.append(
                    f"  id {motor_id} {name:14s} -> {pos:7.1f}{suffix}  (slider {lo:6.1f} to {hi:6.1f})"
                )
            return "\n".join(lines)
        except Exception as exc:  # noqa: BLE001
            return f"Ping failed: {exc}"

    def identity_test(self, motor: str) -> str:
        """Nudge one motor by +10 and report which present positions changed."""
        if not self.connected:
            return "Connect first."

        before = self.read_positions()
        lo, hi, _ = self.limits[motor]
        target = float(max(lo, min(hi, before[motor] + 10.0)))
        self.send_one(motor, target)
        import time

        time.sleep(0.4)
        after = self.read_positions()
        deltas = {n: after[n] - before[n] for n in MOTOR_NAMES}
        lines = [f"Commanded ONLY {motor} to {target:.1f}"]
        lines.append("Measured deltas:")
        for name, motor_id, unit in MOTORS:
            suffix = "°" if unit == "deg" else "%"
            mark = " <--- commanded" if name == motor else ""
            lines.append(f"  id {motor_id} {name:14s} Δ={deltas[name]:+6.1f}{suffix}{mark}")
        return "\n".join(lines)


def make_status(session: ArmSession, message: str = "") -> str:
    base = "CONNECTED" if session.connected else "DISCONNECTED"
    if message:
        return f"{base}\n{message}"
    return base


def build_interface(session: ArmSession) -> gr.Blocks:
    with gr.Blocks(title="SO-101 Follower Teleop") as demo:
        gr.Markdown(
            "# SO-101 Follower Teleop Dashboard\n"
            "Uses calibration `my_follower_arm`. Arm joints in **degrees**, gripper **0–100%**.\n"
            "Each ± / slider only commands **that one motor** (full calibrated range)."
        )

        with gr.Row():
            port_box = gr.Textbox(label="Serial port", value=session.port)
            connect_btn = gr.Button("Connect", variant="primary")
            disconnect_btn = gr.Button("Disconnect")
            refresh_btn = gr.Button("Refresh positions")

        status = gr.Textbox(label="Status", interactive=False, lines=3)
        ping_btn = gr.Button("Ping all motors")
        ping_out = gr.Textbox(label="Motor status", interactive=False, lines=9)

        sliders: dict[str, gr.Slider] = {}
        present_labels: dict[str, gr.Number] = {}
        minus_btns: dict[str, gr.Button] = {}
        plus_btns: dict[str, gr.Button] = {}
        test_btns: dict[str, gr.Button] = {}

        gr.Markdown("## Joint controls")
        for name, motor_id, unit in MOTORS:
            lo, hi, neutral = session.limits[name]
            step = 1.0 if unit == "%" else 0.5
            label_unit = "%" if unit == "%" else "°"

            with gr.Row():
                gr.Markdown(f"**{name}** (id {motor_id})")
                present_labels[name] = gr.Number(
                    label=f"Present ({label_unit})",
                    value=neutral,
                    precision=1,
                )
                sliders[name] = gr.Slider(
                    minimum=lo,
                    maximum=hi,
                    value=neutral,
                    step=step,
                    label=f"{name} goal ({label_unit})",
                )
                minus_btns[name] = gr.Button("-5")
                plus_btns[name] = gr.Button("+5")
                test_btns[name] = gr.Button("Test ID")

        motor_outputs = [present_labels[n] for n in MOTOR_NAMES]
        slider_outputs = [sliders[n] for n in MOTOR_NAMES]

        def make_slider_handler(motor_name: str):
            def _on_release(value: float):
                msg = session.send_one(motor_name, float(value))
                positions = session.read_positions()
                return (make_status(session, msg), *[positions[n] for n in MOTOR_NAMES])

            return _on_release

        def make_nudge_handler(motor_name: str, delta: float):
            def _nudge():
                new_goal, msg = session.nudge(motor_name, delta)
                positions = session.read_positions()
                return (new_goal, make_status(session, msg), *[positions[n] for n in MOTOR_NAMES])

            return _nudge

        def make_test_handler(motor_name: str):
            def _test():
                report = session.identity_test(motor_name)
                positions = session.read_positions()
                return (
                    make_status(session, f"Identity test: {motor_name}"),
                    report,
                    *[positions[n] for n in MOTOR_NAMES],
                    *[positions[n] for n in MOTOR_NAMES],
                )

            return _test

        for name in MOTOR_NAMES:
            sliders[name].release(
                make_slider_handler(name),
                inputs=[sliders[name]],
                outputs=[status, *motor_outputs],
            )
            minus_btns[name].click(
                make_nudge_handler(name, -5.0),
                outputs=[sliders[name], status, *motor_outputs],
            )
            plus_btns[name].click(
                make_nudge_handler(name, 5.0),
                outputs=[sliders[name], status, *motor_outputs],
            )
            test_btns[name].click(
                make_test_handler(name),
                outputs=[status, ping_out, *motor_outputs, *slider_outputs],
            )

        def on_connect(port: str):
            session.port = port.strip()
            msg = session.connect()
            positions = session.read_positions()
            return (
                make_status(session, msg),
                *[positions[n] for n in MOTOR_NAMES],
                *[positions[n] for n in MOTOR_NAMES],
            )

        def on_disconnect():
            return make_status(session, session.disconnect())

        def on_refresh():
            positions = session.read_positions()
            return (
                make_status(session, "Positions refreshed."),
                *[positions[n] for n in MOTOR_NAMES],
            )

        def on_center():
            goals = session.center_all()
            positions = session.read_positions()
            return (
                make_status(session, "Centered all joints (0° / gripper 50%)."),
                *[goals[n] for n in MOTOR_NAMES],
                *[positions[n] for n in MOTOR_NAMES],
            )

        def on_read_to_sliders():
            positions = session.read_positions()
            return (
                make_status(session, "Copied present positions to goal sliders."),
                *[positions[n] for n in MOTOR_NAMES],
            )

        with gr.Row():
            center_btn = gr.Button("Center all (0° / gripper 50%)")
            read_to_sliders_btn = gr.Button("Copy present → goals")

        gr.Markdown(
            "## Smooth coordinated motion\n"
            "These tests send all selected servo targets together at 30 Hz with smooth trajectories. "
            "**Start with small amplitudes and slow periods.** Your 12V 2A supply may brown out "
            "if several loaded joints move quickly."
        )
        with gr.Row():
            move_duration = gr.Slider(
                minimum=1.0,
                maximum=10.0,
                value=4.0,
                step=0.5,
                label="Move duration (seconds)",
            )
            smooth_move_btn = gr.Button("Smooth move all → slider goals", variant="primary")
            stop_motion_btn = gr.Button("STOP coordinated motion", variant="stop")

        with gr.Row():
            oscillation_motors = gr.CheckboxGroup(
                choices=MOTOR_NAMES,
                value=["shoulder_pan", "elbow_flex", "wrist_flex"],
                label="Motors to oscillate together",
            )
            oscillation_amplitude = gr.Slider(
                minimum=1.0,
                maximum=30.0,
                value=5.0,
                step=1.0,
                label="Amplitude (degrees; % for gripper)",
            )
            oscillation_cycles = gr.Slider(
                minimum=1,
                maximum=10,
                value=2,
                step=1,
                label="Cycles",
            )
            oscillation_period = gr.Slider(
                minimum=1.0,
                maximum=8.0,
                value=4.0,
                step=0.5,
                label="Seconds per cycle",
            )
        oscillation_btn = gr.Button("Run simultaneous oscillation test")

        def on_smooth_move(duration: float, *goal_values: float):
            goals = {MOTOR_NAMES[i]: float(goal_values[i]) for i in range(len(MOTOR_NAMES))}
            msg = session.smooth_move(goals, duration)
            positions = session.read_positions()
            return (make_status(session, msg), *[positions[n] for n in MOTOR_NAMES])

        def on_oscillation(selected: list[str], amplitude: float, cycles: float, period: float):
            msg = session.oscillation_test(selected, amplitude, int(cycles), period)
            positions = session.read_positions()
            return (
                make_status(session, msg),
                *[positions[n] for n in MOTOR_NAMES],
                *[positions[n] for n in MOTOR_NAMES],
            )

        def on_stop_motion():
            return make_status(session, session.stop_motion())

        connect_btn.click(
            on_connect,
            inputs=[port_box],
            outputs=[status, *motor_outputs, *slider_outputs],
        )
        disconnect_btn.click(on_disconnect, outputs=[status])
        refresh_btn.click(on_refresh, outputs=[status, *motor_outputs])
        center_btn.click(on_center, outputs=[status, *slider_outputs, *motor_outputs])
        read_to_sliders_btn.click(on_read_to_sliders, outputs=[status, *slider_outputs])
        ping_btn.click(session.ping, outputs=[ping_out])
        smooth_move_btn.click(
            on_smooth_move,
            inputs=[move_duration, *slider_outputs],
            outputs=[status, *motor_outputs],
        )
        oscillation_btn.click(
            on_oscillation,
            inputs=[
                oscillation_motors,
                oscillation_amplitude,
                oscillation_cycles,
                oscillation_period,
            ],
            outputs=[status, *motor_outputs, *slider_outputs],
        )
        stop_motion_btn.click(on_stop_motion, outputs=[status])

    return demo


def main() -> None:
    parser = argparse.ArgumentParser(description="SO-101 follower calibrated teleop dashboard")
    parser.add_argument("--port", default="/dev/cu.wchusbserial5B7B0157651")
    parser.add_argument("--robot-id", default="my_follower_arm")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--server-port", type=int, default=7860)
    args = parser.parse_args()

    session = ArmSession(port=args.port, robot_id=args.robot_id)
    demo = build_interface(session)
    demo.launch(server_name=args.host, server_port=args.server_port, share=False)


if __name__ == "__main__":
    main()
