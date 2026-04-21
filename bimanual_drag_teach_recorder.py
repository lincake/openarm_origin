#!/usr/bin/env python3
import csv
import os
import threading
import time
import tkinter as tk
from tkinter import ttk, filedialog, messagebox

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory, GripperCommand
from std_msgs.msg import Bool


RIGHT_ARM_JOINTS = [
    "openarm_right_joint1",
    "openarm_right_joint2",
    "openarm_right_joint3",
    "openarm_right_joint4",
    "openarm_right_joint5",
    "openarm_right_joint6",
    "openarm_right_joint7",
]

LEFT_ARM_JOINTS = [
    "openarm_left_joint1",
    "openarm_left_joint2",
    "openarm_left_joint3",
    "openarm_left_joint4",
    "openarm_left_joint5",
    "openarm_left_joint6",
    "openarm_left_joint7",
]

RIGHT_GRIPPER_JOINT = "openarm_right_finger_joint1"
LEFT_GRIPPER_JOINT = "openarm_left_finger_joint1"

RIGHT_GRIPPER_ACTION = "/right_gripper_controller/gripper_cmd"
LEFT_GRIPPER_ACTION = "/left_gripper_controller/gripper_cmd"


class BimanualDragTeachRecorderNode(Node):
    def __init__(self):
        super().__init__("bimanual_drag_teach_recorder_with_gripper")

        self._joint_state_lock = threading.Lock()
        self._latest_joint_state = None

        self._record_lock = threading.Lock()
        self._is_recording = False
        self._recorded_points = []
        self._record_start_time = None

        self._sample_rate_hz = 30.0
        self._record_timer = None

        # 实际采样率统计
        self._rate_stat_lock = threading.Lock()
        self._record_count_total = 0
        self._record_count_window = 0
        self._last_rate_update_time = time.monotonic()
        self._actual_sample_rate_hz = 0.0

        self.create_subscription(JointState, "/joint_states", self.joint_state_cb, 50)

        self.right_arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/right_joint_trajectory_controller/follow_joint_trajectory",
        )
        self.left_arm_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/left_joint_trajectory_controller/follow_joint_trajectory",
        )

        self.right_gripper_client = ActionClient(
            self,
            GripperCommand,
            RIGHT_GRIPPER_ACTION,
        )
        self.left_gripper_client = ActionClient(
            self,
            GripperCommand,
            LEFT_GRIPPER_ACTION,
        )

        self.right_teach_pub = self.create_publisher(Bool, "/openarm/right_teach_mode", 10)
        self.left_teach_pub = self.create_publisher(Bool, "/openarm/left_teach_mode", 10)

        self._create_record_timer(self._sample_rate_hz)

    def _create_record_timer(self, hz: float):
        if self._record_timer is not None:
            self.destroy_timer(self._record_timer)
            self._record_timer = None

        period = 1.0 / hz
        self._record_timer = self.create_timer(period, self._record_timer_cb)
        self._sample_rate_hz = float(hz)
        self.get_logger().info(f"Record timer set to {self._sample_rate_hz:.1f} Hz")

    def set_sample_rate(self, hz: float):
        if hz not in (30, 60, 90):
            raise ValueError("Sample rate must be one of: 30, 60, 90")

        with self._record_lock:
            if self._is_recording:
                raise RuntimeError("Cannot change sample rate while recording")

        self._create_record_timer(float(hz))

    def get_sample_rate(self) -> float:
        return self._sample_rate_hz

    def get_actual_sample_rate(self) -> float:
        with self._rate_stat_lock:
            return self._actual_sample_rate_hz

    def get_record_count(self) -> int:
        with self._record_lock:
            return len(self._recorded_points)

    def _reset_rate_stats(self):
        with self._rate_stat_lock:
            self._record_count_total = 0
            self._record_count_window = 0
            self._last_rate_update_time = time.monotonic()
            self._actual_sample_rate_hz = 0.0

    def _tick_rate_stats(self):
        now = time.monotonic()
        with self._rate_stat_lock:
            self._record_count_total += 1
            self._record_count_window += 1
            dt = now - self._last_rate_update_time
            if dt >= 0.5:
                self._actual_sample_rate_hz = self._record_count_window / dt
                self._record_count_window = 0
                self._last_rate_update_time = now

    def joint_state_cb(self, msg: JointState):
        with self._joint_state_lock:
            self._latest_joint_state = msg

    def _get_joint_position_from_msg(self, msg: JointState, joint_name: str):
        if msg is None:
            return None
        if joint_name not in msg.name:
            return None
        idx = msg.name.index(joint_name)
        return float(msg.position[idx])

    def get_current_positions(self, arm: str):
        joint_names = RIGHT_ARM_JOINTS if arm == "right" else LEFT_ARM_JOINTS

        with self._joint_state_lock:
            msg = self._latest_joint_state

        if msg is None:
            return None

        positions = []
        for joint_name in joint_names:
            if joint_name not in msg.name:
                return None
            idx = msg.name.index(joint_name)
            positions.append(float(msg.position[idx]))
        return positions

    def get_current_gripper(self, arm: str):
        joint_name = RIGHT_GRIPPER_JOINT if arm == "right" else LEFT_GRIPPER_JOINT
        with self._joint_state_lock:
            msg = self._latest_joint_state
        return self._get_joint_position_from_msg(msg, joint_name)

    def get_current_positions_all(self):
        right = self.get_current_positions("right")
        left = self.get_current_positions("left")
        right_gripper = self.get_current_gripper("right")
        left_gripper = self.get_current_gripper("left")

        if right is None or left is None:
            return None
        if right_gripper is None or left_gripper is None:
            return None

        return {
            "right": right,
            "left": left,
            "right_gripper": right_gripper,
            "left_gripper": left_gripper,
        }

    def set_teach_mode(self, arm: str, enabled: bool):
        msg = Bool()
        msg.data = enabled

        if arm == "right":
            self.right_teach_pub.publish(msg)
        elif arm == "left":
            self.left_teach_pub.publish(msg)
        else:
            raise ValueError(f"Unknown arm: {arm}")

        self.get_logger().info(f"Set {arm} teach mode -> {enabled}")

    def set_teach_mode_both(self, enabled: bool):
        self.set_teach_mode("right", enabled)
        self.set_teach_mode("left", enabled)

    def start_recording_both(self):
        with self._record_lock:
            self._recorded_points = []
            self._is_recording = True
            self._record_start_time = time.monotonic()

        self._reset_rate_stats()
        self.get_logger().info(f"Start recording: both arms + both grippers @ {self._sample_rate_hz:.1f} Hz")

    def stop_recording(self):
        with self._record_lock:
            self._is_recording = False
            count = len(self._recorded_points)

        self.get_logger().info(f"Stop recording. points={count}")
        return count

    def get_recorded_points(self):
        with self._record_lock:
            return list(self._recorded_points)

    def set_loaded_points(self, points):
        with self._record_lock:
            self._recorded_points = list(points)

    def _record_timer_cb(self):
        with self._record_lock:
            if not self._is_recording:
                return
            t0 = self._record_start_time

        all_now = self.get_current_positions_all()
        if all_now is None:
            return

        now_t = time.monotonic() - t0

        with self._record_lock:
            self._recorded_points.append(
                {
                    "time_from_start": now_t,
                    "right_positions": all_now["right"],
                    "left_positions": all_now["left"],
                    "right_gripper": all_now["right_gripper"],
                    "left_gripper": all_now["left_gripper"],
                }
            )

        self._tick_rate_stats()

    def save_csv(self, filepath: str):
        points = self.get_recorded_points()
        if not points:
            raise RuntimeError("No recorded points to save")

        with open(filepath, "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([
                "time_from_start",
                "r_q1", "r_q2", "r_q3", "r_q4", "r_q5", "r_q6", "r_q7",
                "l_q1", "l_q2", "l_q3", "l_q4", "l_q5", "l_q6", "l_q7",
                "r_gripper", "l_gripper",
            ])

            for p in points:
                row = [f"{p['time_from_start']:.6f}"]
                row += [f"{x:.9f}" for x in p["right_positions"]]
                row += [f"{x:.9f}" for x in p["left_positions"]]
                row += [f"{p['right_gripper']:.9f}", f"{p['left_gripper']:.9f}"]
                writer.writerow(row)

    def load_csv(self, filepath: str):
        loaded = []
        with open(filepath, "r", newline="") as f:
            reader = csv.reader(f)
            header = next(reader, None)
            if header is None:
                raise RuntimeError("CSV is empty")

            for row in reader:
                if len(row) < 17:
                    continue

                t = float(row[0])
                right_q = [float(x) for x in row[1:8]]
                left_q = [float(x) for x in row[8:15]]
                right_g = float(row[15])
                left_g = float(row[16])

                loaded.append({
                    "time_from_start": t,
                    "right_positions": right_q,
                    "left_positions": left_q,
                    "right_gripper": right_g,
                    "left_gripper": left_g,
                })

        if not loaded:
            raise RuntimeError("No valid trajectory points in CSV")

        t0 = loaded[0]["time_from_start"]
        normalized = []
        last_t = -1.0

        for p in loaded:
            t = p["time_from_start"] - t0
            if t <= last_t:
                t = last_t + 0.001

            normalized.append({
                "time_from_start": t,
                "right_positions": p["right_positions"],
                "left_positions": p["left_positions"],
                "right_gripper": p["right_gripper"],
                "left_gripper": p["left_gripper"],
            })
            last_t = t

        self.set_loaded_points(normalized)
        return len(normalized)

    def _build_arm_goals(self, points, speed_scale: float):
        right_goal = FollowJointTrajectory.Goal()
        right_goal.trajectory.joint_names = RIGHT_ARM_JOINTS

        left_goal = FollowJointTrajectory.Goal()
        left_goal.trajectory.joint_names = LEFT_ARM_JOINTS

        right_points = []
        left_points = []

        for p in points:
            scaled_t = p["time_from_start"] / speed_scale
            sec = int(scaled_t)
            nanosec = int((scaled_t - sec) * 1e9)

            rpt = JointTrajectoryPoint()
            rpt.positions = p["right_positions"]
            rpt.velocities = [0.0] * 7
            rpt.time_from_start.sec = sec
            rpt.time_from_start.nanosec = nanosec
            right_points.append(rpt)

            lpt = JointTrajectoryPoint()
            lpt.positions = p["left_positions"]
            lpt.velocities = [0.0] * 7
            lpt.time_from_start.sec = sec
            lpt.time_from_start.nanosec = nanosec
            left_points.append(lpt)

        right_goal.trajectory.points = right_points
        left_goal.trajectory.points = left_points
        return right_goal, left_goal

    def _send_arm_goal_and_wait(self, client: ActionClient, goal, name: str, timeout: float):
        if not client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(f"{name} action server not ready")

        send_event = threading.Event()
        holder = {"goal_handle": None}

        def on_goal(fut):
            try:
                holder["goal_handle"] = fut.result()
            finally:
                send_event.set()

        fut = client.send_goal_async(goal)
        fut.add_done_callback(on_goal)

        if not send_event.wait(timeout=10.0):
            raise RuntimeError(f"Timed out waiting for {name} goal response")

        goal_handle = holder["goal_handle"]
        if goal_handle is None or not goal_handle.accepted:
            raise RuntimeError(f"{name} goal rejected")

        result_event = threading.Event()
        result_holder = {"result": None}

        def on_result(fut):
            try:
                result_holder["result"] = fut.result()
            finally:
                result_event.set()

        rfut = goal_handle.get_result_async()
        rfut.add_done_callback(on_result)

        if not result_event.wait(timeout=timeout):
            raise RuntimeError(f"Timed out waiting for {name} result")

        result = result_holder["result"]
        if result is None or result.status != 4:
            raise RuntimeError(f"{name} failed: {None if result is None else result.status}")

    def _playback_single_gripper_sequence(
        self,
        client: ActionClient,
        points,
        key: str,
        speed_scale: float,
        name: str,
        max_effort: float = 30.0,
        min_interval: float = 0.08,
        position_epsilon: float = 0.002,
    ):
        if not client.wait_for_server(timeout_sec=3.0):
            raise RuntimeError(f"{name} action server not ready")

        seq = []
        last_pos = None
        last_t = None
        for p in points:
            t = p["time_from_start"] / speed_scale
            pos = float(p[key])

            if last_pos is None:
                seq.append((t, pos))
                last_pos = pos
                last_t = t
                continue

            if abs(pos - last_pos) >= position_epsilon or (t - last_t) >= min_interval:
                seq.append((t, pos))
                last_pos = pos
                last_t = t

        if not seq:
            return

        start_wall = time.monotonic()

        for target_t, target_pos in seq:
            while True:
                dt = target_t - (time.monotonic() - start_wall)
                if dt <= 0:
                    break
                time.sleep(min(0.01, dt))

            goal = GripperCommand.Goal()
            goal.command.position = target_pos
            goal.command.max_effort = max_effort

            send_event = threading.Event()
            holder = {"goal_handle": None}

            def on_goal(fut):
                try:
                    holder["goal_handle"] = fut.result()
                finally:
                    send_event.set()

            fut = client.send_goal_async(goal)
            fut.add_done_callback(on_goal)

            if not send_event.wait(timeout=5.0):
                raise RuntimeError(f"{name}: timeout waiting goal response")

            gh = holder["goal_handle"]
            if gh is None or not gh.accepted:
                raise RuntimeError(f"{name}: goal rejected")

            time.sleep(0.01)

    def playback_recorded_all(self, speed_scale: float = 1.0):
        points = self.get_recorded_points()
        if len(points) < 2:
            raise RuntimeError("Need at least 2 points for playback")

        if speed_scale <= 0.0:
            raise RuntimeError("speed_scale must be > 0")

        right_goal, left_goal = self._build_arm_goals(points, speed_scale=speed_scale)
        total_duration = points[-1]["time_from_start"] / speed_scale
        timeout = max(10.0, total_duration + 8.0)

        arm_exceptions = []
        grip_exceptions = []

        def arm_worker(client, goal, name):
            try:
                self._send_arm_goal_and_wait(client, goal, name, timeout)
            except Exception as e:
                arm_exceptions.append((name, e))

        def grip_worker(client, key, name):
            try:
                self._playback_single_gripper_sequence(
                    client=client,
                    points=points,
                    key=key,
                    speed_scale=speed_scale,
                    name=name,
                )
            except Exception as e:
                grip_exceptions.append((name, e))

        threads = [
            threading.Thread(target=arm_worker, args=(self.right_arm_client, right_goal, "right arm"), daemon=True),
            threading.Thread(target=arm_worker, args=(self.left_arm_client, left_goal, "left arm"), daemon=True),
            threading.Thread(target=grip_worker, args=(self.right_gripper_client, "right_gripper", "right gripper"), daemon=True),
            threading.Thread(target=grip_worker, args=(self.left_gripper_client, "left_gripper", "left gripper"), daemon=True),
        ]

        for th in threads:
            th.start()
        for th in threads:
            th.join()

        if arm_exceptions or grip_exceptions:
            msgs = []
            for name, e in arm_exceptions + grip_exceptions:
                msgs.append(f"{name}: {e}")
            raise RuntimeError(" ; ".join(msgs))

        return True


class BimanualDragTeachRecorderApp:
    def __init__(self, root, node: BimanualDragTeachRecorderNode):
        self.root = root
        self.node = node

        self.root.title("OpenArm Bimanual Drag Teach Recorder With Gripper")
        self.root.geometry("1120x800")

        self.status_var = tk.StringVar(value="Ready")
        self.file_var = tk.StringVar(value="")
        self.speed_var = tk.StringVar(value="1.0")
        self.sample_rate_var = tk.StringVar(value="30")

        self._build_ui()
        self._refresh_current_positions()
        self._refresh_record_stats()

    def _build_ui(self):
        top = ttk.Frame(self.root, padding=12)
        top.pack(fill=tk.X)

        ttk.Label(top, text="Playback Speed:").pack(side=tk.LEFT, padx=(0, 4))
        ttk.Entry(top, textvariable=self.speed_var, width=8).pack(side=tk.LEFT, padx=(0, 16))

        ttk.Label(top, text="Record Rate:").pack(side=tk.LEFT, padx=(0, 4))
        rate_box = ttk.Combobox(
            top,
            textvariable=self.sample_rate_var,
            values=["30", "60", "90"],
            width=6,
            state="readonly",
        )
        rate_box.pack(side=tk.LEFT)
        rate_box.bind("<<ComboboxSelected>>", self.on_sample_rate_changed)

        middle = ttk.Frame(self.root, padding=12)
        middle.pack(fill=tk.X)

        ttk.Button(middle, text="Read Current", command=self.read_current).pack(side=tk.LEFT, padx=4)
        ttk.Button(middle, text="Enable Teach Both", command=self.enable_teach_both).pack(side=tk.LEFT, padx=4)
        ttk.Button(middle, text="Disable Teach Both", command=self.disable_teach_both).pack(side=tk.LEFT, padx=4)
        ttk.Button(middle, text="Start Record Both", command=self.start_record).pack(side=tk.LEFT, padx=4)
        ttk.Button(middle, text="Stop Record", command=self.stop_record).pack(side=tk.LEFT, padx=4)
        ttk.Button(middle, text="Save CSV", command=self.save_csv).pack(side=tk.LEFT, padx=4)
        ttk.Button(middle, text="Load CSV", command=self.load_csv).pack(side=tk.LEFT, padx=4)
        ttk.Button(middle, text="Playback All", command=self.playback).pack(side=tk.LEFT, padx=4)

        file_row = ttk.Frame(self.root, padding=(12, 0, 12, 8))
        file_row.pack(fill=tk.X)
        ttk.Label(file_row, text="File:").pack(side=tk.LEFT)
        ttk.Entry(file_row, textvariable=self.file_var).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=6)
        ttk.Button(file_row, text="Browse", command=self.browse_file).pack(side=tk.LEFT)

        stats_bar = ttk.LabelFrame(self.root, text="Recording Stats", padding=12)
        stats_bar.pack(fill=tk.X, padx=12, pady=(0, 8))

        self.target_rate_label = ttk.Label(stats_bar, text="Target Rate: 30 Hz", width=24)
        self.target_rate_label.pack(side=tk.LEFT, padx=8)

        self.actual_rate_label = ttk.Label(stats_bar, text="Actual Rate: 0.0 Hz", width=24)
        self.actual_rate_label.pack(side=tk.LEFT, padx=8)

        self.point_count_label = ttk.Label(stats_bar, text="Points: 0", width=18)
        self.point_count_label.pack(side=tk.LEFT, padx=8)

        current_frame = ttk.Frame(self.root, padding=12)
        current_frame.pack(fill=tk.BOTH, expand=False)

        right_frame = ttk.LabelFrame(current_frame, text="Current Right Arm Joint Positions", padding=12)
        right_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=6)

        left_frame = ttk.LabelFrame(current_frame, text="Current Left Arm Joint Positions", padding=12)
        left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=6)

        grip_frame = ttk.LabelFrame(current_frame, text="Current Gripper Positions", padding=12)
        grip_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=6)

        self.right_labels = []
        self.left_labels = []

        for i in range(7):
            row = ttk.Frame(right_frame)
            row.pack(fill=tk.X, pady=2)
            ttk.Label(row, text=f"R_J{i+1}", width=6).pack(side=tk.LEFT)
            lbl = ttk.Label(row, text="--", width=16)
            lbl.pack(side=tk.LEFT)
            self.right_labels.append(lbl)

        for i in range(7):
            row = ttk.Frame(left_frame)
            row.pack(fill=tk.X, pady=2)
            ttk.Label(row, text=f"L_J{i+1}", width=6).pack(side=tk.LEFT)
            lbl = ttk.Label(row, text="--", width=16)
            lbl.pack(side=tk.LEFT)
            self.left_labels.append(lbl)

        self.right_grip_label = ttk.Label(grip_frame, text="R_GRIP: --", width=24)
        self.right_grip_label.pack(anchor="w", pady=4)

        self.left_grip_label = ttk.Label(grip_frame, text="L_GRIP: --", width=24)
        self.left_grip_label.pack(anchor="w", pady=4)

        info_frame = ttk.LabelFrame(self.root, text="Trajectory Info", padding=12)
        info_frame.pack(fill=tk.BOTH, expand=True, padx=12, pady=8)

        self.stats_text = tk.Text(info_frame, height=14, wrap="word")
        self.stats_text.pack(fill=tk.BOTH, expand=True)
        self.stats_text.insert(tk.END, "No trajectory loaded/recorded yet.\n")
        self.stats_text.config(state=tk.DISABLED)

        bottom = ttk.Frame(self.root, padding=12)
        bottom.pack(fill=tk.X)
        ttk.Label(bottom, textvariable=self.status_var).pack(side=tk.LEFT)

    def _set_status(self, text: str):
        self.status_var.set(text)

    def _set_stats(self, text: str):
        self.stats_text.config(state=tk.NORMAL)
        self.stats_text.delete("1.0", tk.END)
        self.stats_text.insert(tk.END, text)
        self.stats_text.config(state=tk.DISABLED)

    def on_sample_rate_changed(self, _event=None):
        try:
            hz = int(self.sample_rate_var.get())
            self.node.set_sample_rate(hz)
            self._set_status(f"Record sample rate set to {hz} Hz")
        except Exception as e:
            messagebox.showerror("Sample Rate Error", str(e))
            self.sample_rate_var.set(str(int(self.node.get_sample_rate())))
            self._set_status(f"Failed to change sample rate: {e}")

    def _refresh_record_stats(self):
        target_hz = self.node.get_sample_rate()
        actual_hz = self.node.get_actual_sample_rate()
        count = self.node.get_record_count()

        self.target_rate_label.config(text=f"Target Rate: {target_hz:.0f} Hz")
        self.actual_rate_label.config(text=f"Actual Rate: {actual_hz:.1f} Hz")
        self.point_count_label.config(text=f"Points: {count}")

        self.root.after(200, self._refresh_record_stats)

    def _refresh_current_positions(self):
        all_now = self.node.get_current_positions_all()

        if all_now is None:
            for lbl in self.right_labels:
                lbl.config(text="--")
            for lbl in self.left_labels:
                lbl.config(text="--")
            self.right_grip_label.config(text="R_GRIP: --")
            self.left_grip_label.config(text="L_GRIP: --")
        else:
            for i, q in enumerate(all_now["right"]):
                self.right_labels[i].config(text=f"{q:.6f} rad")
            for i, q in enumerate(all_now["left"]):
                self.left_labels[i].config(text=f"{q:.6f} rad")
            self.right_grip_label.config(text=f"R_GRIP: {all_now['right_gripper']:.6f}")
            self.left_grip_label.config(text=f"L_GRIP: {all_now['left_gripper']:.6f}")

        self.root.after(300, self._refresh_current_positions)

    def read_current(self):
        all_now = self.node.get_current_positions_all()
        if all_now is None:
            self._set_status("No /joint_states received yet")
            messagebox.showwarning("Warning", "No /joint_states received yet")
            return

        text = ["Current positions:", "", "Right arm:"]
        for i, q in enumerate(all_now["right"]):
            text.append(f"R_J{i+1}: {q:.6f} rad")

        text.append("")
        text.append("Left arm:")
        for i, q in enumerate(all_now["left"]):
            text.append(f"L_J{i+1}: {q:.6f} rad")

        text.append("")
        text.append(f"Right gripper: {all_now['right_gripper']:.6f}")
        text.append(f"Left gripper:  {all_now['left_gripper']:.6f}")

        self._set_stats("\n".join(text))
        self._set_status("Read current arm + gripper positions")

    def enable_teach_both(self):
        self.node.set_teach_mode_both(True)
        self._set_status("Teach mode enabled for both arms")

    def disable_teach_both(self):
        self.node.set_teach_mode_both(False)
        self._set_status("Teach mode disabled for both arms")

    def start_record(self):
        all_now = self.node.get_current_positions_all()
        if all_now is None:
            self._set_status("No /joint_states received yet")
            messagebox.showwarning("Warning", "No /joint_states received yet")
            return

        self.node.set_teach_mode_both(True)
        time.sleep(0.1)

        self.node.start_recording_both()
        self._set_status(f"Recording started @ {self.node.get_sample_rate():.0f} Hz")
        self._set_stats(
            f"Recording both arms and both grippers...\n"
            f"Teach mode enabled for right and left arms.\n"
            f"Target sample rate: {self.node.get_sample_rate():.0f} Hz\n"
            f"Use your hands to move both arms and operate grippers.\n"
            f"When done, click Stop Record."
        )

    def stop_record(self):
        count = self.node.stop_recording()
        self.node.set_teach_mode_both(False)
        time.sleep(0.1)

        points = self.node.get_recorded_points()
        if not points:
            self._set_status("Recording stopped, but no points were captured")
            self._set_stats("No points recorded.")
            return

        duration = points[-1]["time_from_start"]
        actual_hz = (count / duration) if duration > 1e-6 else 0.0

        self._set_status(f"Recording stopped. points={count}, duration={duration:.3f}s, actual={actual_hz:.1f}Hz")
        self._set_stats(
            f"Recorded trajectory:\n"
            f"Points: {count}\n"
            f"Duration: {duration:.3f} s\n"
            f"Target sample rate: {self.node.get_sample_rate():.0f} Hz\n"
            f"Actual average sample rate: {actual_hz:.2f} Hz\n"
            f"Contents: right arm + left arm + right gripper + left gripper\n"
        )

    def browse_file(self):
        path = filedialog.asksaveasfilename(
            title="Choose CSV file",
            defaultextension=".csv",
            filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
        )
        if path:
            self.file_var.set(path)

    def save_csv(self):
        path = self.file_var.get().strip()
        if not path:
            path = filedialog.asksaveasfilename(
                title="Save trajectory CSV",
                defaultextension=".csv",
                filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            )
            if not path:
                return
            self.file_var.set(path)

        try:
            self.node.save_csv(path)
            self._set_status(f"Saved CSV: {path}")
            self._set_stats(f"Trajectory saved to:\n{path}")
        except Exception as e:
            messagebox.showerror("Save Error", str(e))
            self._set_status(f"Save failed: {e}")

    def load_csv(self):
        path = self.file_var.get().strip()
        if not path or not os.path.exists(path):
            path = filedialog.askopenfilename(
                title="Load trajectory CSV",
                filetypes=[("CSV files", "*.csv"), ("All files", "*.*")],
            )
            if not path:
                return
            self.file_var.set(path)

        try:
            count = self.node.load_csv(path)
            points = self.node.get_recorded_points()
            duration = points[-1]["time_from_start"] if points else 0.0
            self._set_status(f"Loaded CSV: {path}")
            self._set_stats(
                f"Loaded trajectory:\n"
                f"File: {path}\n"
                f"Points: {count}\n"
                f"Duration: {duration:.3f} s\n"
                f"Includes: arm + gripper\n"
            )
        except Exception as e:
            messagebox.showerror("Load Error", str(e))
            self._set_status(f"Load failed: {e}")

    def playback(self):
        try:
            speed_scale = float(self.speed_var.get())
            if speed_scale <= 0.0:
                raise ValueError
        except ValueError:
            messagebox.showerror("Playback Error", "Playback Speed must be > 0")
            return

        self._set_status("Playing back both arms + grippers...")
        self._set_stats("Playback running for both arms and both grippers...")

        def worker():
            try:
                self.node.set_teach_mode_both(False)
                time.sleep(0.1)
                self.node.playback_recorded_all(speed_scale=speed_scale)
                self.root.after(0, lambda: self._set_status("Playback succeeded"))
                self.root.after(0, lambda: self._set_stats("Playback finished."))
            except Exception as e:
                self.root.after(0, lambda: self._set_status(f"Playback failed: {e}"))
                self.root.after(0, lambda: self._set_stats(f"Playback failed: {e}"))
                self.root.after(0, lambda: messagebox.showerror("Playback Error", str(e)))

        threading.Thread(target=worker, daemon=True).start()


def main():
    rclpy.init()
    node = BimanualDragTeachRecorderNode()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    root = tk.Tk()
    _app = BimanualDragTeachRecorderApp(root, node)

    try:
        root.mainloop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()