import json
import math
import os
from datetime import datetime
from typing import Dict, List, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rcl_interfaces.msg import Log
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray


def _stamp_to_sec(stamp) -> float:
    try:
        return float(stamp.sec) + float(stamp.nanosec) * 1e-9
    except Exception:
        return 0.0


def _finite_or_nan(value: float) -> float:
    return value if math.isfinite(value) else float("nan")


def _safe_mean(values: List[float]) -> float:
    if not values:
        return float("nan")
    return sum(values) / float(len(values))


def _safe_p95(values: List[float]) -> float:
    if not values:
        return float("nan")
    ordered = sorted(values)
    idx = int(round(0.95 * (len(ordered) - 1)))
    return ordered[idx]


def _entropy(values: List[float], bins: int = 10) -> float:
    if len(values) < 2:
        return 0.0
    low = min(values)
    high = max(values)
    if high <= low:
        return 0.0
    step = (high - low) / float(bins)
    if step <= 0.0:
        return 0.0
    counts = [0 for _ in range(bins)]
    for value in values:
        idx = int((value - low) / step)
        if idx >= bins:
            idx = bins - 1
        if idx < 0:
            idx = 0
        counts[idx] += 1
    total = float(sum(counts))
    if total <= 0.0:
        return 0.0
    entropy_value = 0.0
    for count in counts:
        if count <= 0:
            continue
        prob = count / total
        entropy_value -= prob * math.log2(prob)
    return entropy_value


def _as_float(text: str) -> Optional[float]:
    try:
        value = float(text)
        if math.isfinite(value):
            return value
        return None
    except Exception:
        return None


class ScoreVectorNode(Node):
    def __init__(self) -> None:
        super().__init__("score_vector_node")
        self.declare_parameter("output_dir", os.path.join(os.path.expanduser("~"), "g1_scores"))
        self.declare_parameter("scene_id", "SCENE_UNKNOWN")
        self.declare_parameter("run_id", "")

        self.output_dir = str(self.get_parameter("output_dir").value)
        self.scene_id = str(self.get_parameter("scene_id").value)
        self.run_id = str(self.get_parameter("run_id").value).strip()
        if not self.run_id:
            self.run_id = datetime.now().strftime("%Y%m%d_%H%M%S")

        self.first_seen_sec: Optional[float] = None
        self.last_seen_sec: Optional[float] = None
        self.written = False

        self.latest_map: Optional[OccupancyGrid] = None  # 缓存最新地图用于退出时保存
        self.map_samples: List[Tuple[float, float, float]] = []
        self.map_change_times: List[float] = []
        self.frontier_detect_count = 0

        self.goal_states: Dict[str, Dict[str, float]] = {}
        self.goal_terminal_count = 0
        self.goal_success_count = 0
        self.goal_abort_count = 0
        self.goal_cancel_count = 0
        self.goal_cycle_durations: List[float] = []

        self.map_odom_prev: Optional[Tuple[float, float, float]] = None
        self.map_odom_norm_end = float("nan")
        self.map_odom_jumps: List[float] = []
        self.tf_error_events = 0
        self.plan_message_count = 0

        self.cmd_total_count = 0
        self.cmd_stall_count = 0

        self.cpu_samples: List[float] = []
        self.mem_samples: List[float] = []

        self.create_subscription(OccupancyGrid, "/map", self.on_map, 20)
        self.create_subscription(OccupancyGridUpdate, "/map_updates", self.on_map_update, 20)
        self.create_subscription(MarkerArray, "/explore/frontiers", self.on_frontiers, 20)
        self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", self.on_goal_status, 20)
        self.create_subscription(TFMessage, "/tf", self.on_tf, 100)
        self.create_subscription(Odometry, "/odom", self.on_odom, 50)
        self.create_subscription(Path, "/plan", self.on_plan, 20)
        self.create_subscription(Twist, "/cmd_vel", self.on_cmd_vel, 100)
        self.create_subscription(Log, "/rosout", self.on_rosout, 200)
        self.create_subscription(DiagnosticArray, "/g1_tf_diagnostics", self.on_tf_diagnostics, 20)
        self.create_subscription(DiagnosticArray, "/g1_system_metrics", self.on_system_metrics, 20)

    def _now_sec(self) -> float:
        return float(self.get_clock().now().nanoseconds) * 1e-9

    def _touch(self, stamp_sec: float = 0.0) -> None:
        sec = stamp_sec if stamp_sec > 0.0 else self._now_sec()
        if self.first_seen_sec is None or sec < self.first_seen_sec:
            self.first_seen_sec = sec
        if self.last_seen_sec is None or sec > self.last_seen_sec:
            self.last_seen_sec = sec

    def on_map(self, msg: OccupancyGrid) -> None:
        self.latest_map = msg  # 缓存最新地图
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        self._touch(stamp_sec)

        total = int(msg.info.width) * int(msg.info.height)
        if total <= 0:
            return

        unknown = 0
        for value in msg.data:
            if int(value) < 0:
                unknown += 1
        known = total - unknown
        resolution = float(msg.info.resolution)
        known_area = float(known) * resolution * resolution
        unknown_ratio = float(unknown) / float(total)

        self.map_samples.append((stamp_sec if stamp_sec > 0 else self._now_sec(), known_area, unknown_ratio))
        self.map_change_times.append(stamp_sec if stamp_sec > 0 else self._now_sec())

    def on_map_update(self, msg: OccupancyGridUpdate) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        self._touch(stamp_sec)
        self.map_change_times.append(stamp_sec if stamp_sec > 0 else self._now_sec())

    def on_frontiers(self, msg: MarkerArray) -> None:
        count = 0
        stamp_sec = 0.0
        for marker in msg.markers:
            if marker.type == Marker.POINTS and marker.action == Marker.ADD:
                count += 1
            if stamp_sec <= 0.0:
                stamp_sec = _stamp_to_sec(marker.header.stamp)
        self.frontier_detect_count += count
        self._touch(stamp_sec)

    def on_goal_status(self, msg: GoalStatusArray) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        self._touch(stamp_sec)

        for status_msg in msg.status_list:
            goal_id = bytes(status_msg.goal_info.goal_id.uuid).hex()
            start_sec = _stamp_to_sec(status_msg.goal_info.stamp)
            if start_sec <= 0.0:
                start_sec = stamp_sec if stamp_sec > 0.0 else self._now_sec()

            if goal_id not in self.goal_states:
                self.goal_states[goal_id] = {"start": start_sec, "terminal": 0.0, "last_status": -1.0}

            entry = self.goal_states[goal_id]
            if entry["start"] <= 0.0 and start_sec > 0.0:
                entry["start"] = start_sec

            status = int(status_msg.status)
            entry["last_status"] = float(status)

            if entry["terminal"] > 0.0:
                continue

            if status in (
                GoalStatus.STATUS_SUCCEEDED,
                GoalStatus.STATUS_ABORTED,
                GoalStatus.STATUS_CANCELED,
            ):
                terminal_sec = stamp_sec if stamp_sec > 0.0 else self._now_sec()
                entry["terminal"] = terminal_sec
                self.goal_terminal_count += 1
                if status == GoalStatus.STATUS_SUCCEEDED:
                    self.goal_success_count += 1
                elif status == GoalStatus.STATUS_ABORTED:
                    self.goal_abort_count += 1
                elif status == GoalStatus.STATUS_CANCELED:
                    self.goal_cancel_count += 1
                duration = terminal_sec - entry["start"]
                if duration >= 0.0:
                    self.goal_cycle_durations.append(duration)

    def on_tf(self, msg: TFMessage) -> None:
        for transform in msg.transforms:
            stamp_sec = _stamp_to_sec(transform.header.stamp)
            self._touch(stamp_sec)

            parent = transform.header.frame_id.lstrip("/")
            child = transform.child_frame_id.lstrip("/")
            if parent != "map" or child != "odom":
                continue

            tx = float(transform.transform.translation.x)
            ty = float(transform.transform.translation.y)
            tz = float(transform.transform.translation.z)
            current = (tx, ty, tz)
            self.map_odom_norm_end = math.sqrt(tx * tx + ty * ty + tz * tz)

            if self.map_odom_prev is not None:
                dx = current[0] - self.map_odom_prev[0]
                dy = current[1] - self.map_odom_prev[1]
                dz = current[2] - self.map_odom_prev[2]
                self.map_odom_jumps.append(math.sqrt(dx * dx + dy * dy + dz * dz))
            self.map_odom_prev = current

    def on_odom(self, msg: Odometry) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        self._touch(stamp_sec)

    def on_plan(self, msg: Path) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        self._touch(stamp_sec)
        self.plan_message_count += 1

    def on_cmd_vel(self, msg: Twist) -> None:
        self._touch(0.0)
        self.cmd_total_count += 1
        near_zero = (
            abs(float(msg.linear.x)) < 0.01
            and abs(float(msg.linear.y)) < 0.01
            and abs(float(msg.angular.z)) < 0.03
        )
        if near_zero:
            self.cmd_stall_count += 1

    def on_rosout(self, msg: Log) -> None:
        stamp_sec = _stamp_to_sec(msg.stamp)
        self._touch(stamp_sec)
        text = str(msg.msg).lower()
        if ("tf" in text or "transform" in text) and (
            "timeout" in text or "extrapolation" in text or "lookup" in text or "failed" in text
        ):
            self.tf_error_events += 1

    def on_tf_diagnostics(self, msg: DiagnosticArray) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        self._touch(stamp_sec)
        for status in msg.status:
            if int(status.level) > 0:
                self.tf_error_events += 1

    def on_system_metrics(self, msg: DiagnosticArray) -> None:
        stamp_sec = _stamp_to_sec(msg.header.stamp)
        self._touch(stamp_sec)
        for status in msg.status:
            if status.name != "g1_system_metrics":
                continue
            kv = {item.key: item.value for item in status.values}
            cpu = _as_float(kv.get("cpu_percent", "nan"))
            mem = _as_float(kv.get("mem_used_mb", "nan"))
            if cpu is not None:
                self.cpu_samples.append(cpu)
            if mem is not None:
                self.mem_samples.append(mem)

    def _compute_metrics(self) -> Dict[str, float]:
        start = self.first_seen_sec if self.first_seen_sec is not None else self._now_sec()
        end = self.last_seen_sec if self.last_seen_sec is not None else start
        duration_sec = max(0.0, end - start)
        duration_min = duration_sec / 60.0 if duration_sec > 0.0 else 0.0

        map_samples = sorted(self.map_samples, key=lambda x: x[0])
        if len(map_samples) >= 2:
            start_known = map_samples[0][1]
            end_known = map_samples[-1][1]
            start_unknown_ratio = map_samples[0][2]
            end_unknown_ratio = map_samples[-1][2]
            map_window_sec = max(1e-6, map_samples[-1][0] - map_samples[0][0])
            map_window_min = map_window_sec / 60.0
            r_unknown_drop = ((start_unknown_ratio - end_unknown_ratio) * 100.0) / map_window_min
            r_map_growth = (end_known - start_known) / map_window_min
            a_known_end = end_known
            known_deltas = []
            for idx in range(1, len(map_samples)):
                known_deltas.append(abs(map_samples[idx][1] - map_samples[idx - 1][1]))
            h_map_change = _entropy(known_deltas) if known_deltas else 0.0
        elif len(map_samples) == 1:
            a_known_end = map_samples[-1][1]
            r_unknown_drop = 0.0
            r_map_growth = 0.0
            h_map_change = 0.0
        else:
            a_known_end = float("nan")
            r_unknown_drop = float("nan")
            r_map_growth = float("nan")
            h_map_change = float("nan")

        total_goals = self.goal_terminal_count
        if total_goals > 0:
            r_goal_success = float(self.goal_success_count) / float(total_goals)
            r_goal_abort = float(self.goal_abort_count) / float(total_goals)
        else:
            r_goal_success = float("nan")
            r_goal_abort = float("nan")

        t_goal_cycle = _safe_mean(self.goal_cycle_durations)
        j_map_odom_p95 = _safe_p95(self.map_odom_jumps)
        d_odom_drift_proxy = self.map_odom_norm_end

        r_tf_timeout = float(self.tf_error_events) / duration_min if duration_min > 0.0 else float("nan")
        n_replan = float(self.plan_message_count) / duration_min if duration_min > 0.0 else float("nan")

        cpu_mean = _safe_mean(self.cpu_samples)
        cpu_p95 = _safe_p95(self.cpu_samples)
        mem_p95 = _safe_p95(self.mem_samples)
        r_cmd_stall = (
            float(self.cmd_stall_count) / float(self.cmd_total_count)
            if self.cmd_total_count > 0
            else float("nan")
        )

        return {
            "duration_sec": _finite_or_nan(duration_sec),
            "A_known_end": _finite_or_nan(a_known_end),
            "R_unknown_drop": _finite_or_nan(r_unknown_drop),
            "R_map_growth": _finite_or_nan(r_map_growth),
            "H_map_change": _finite_or_nan(h_map_change),
            "N_frontier_detect": float(self.frontier_detect_count),
            "R_goal_success": _finite_or_nan(r_goal_success),
            "R_goal_abort": _finite_or_nan(r_goal_abort),
            "T_goal_cycle": _finite_or_nan(t_goal_cycle),
            "J_map_odom_p95": _finite_or_nan(j_map_odom_p95),
            "R_tf_timeout": _finite_or_nan(r_tf_timeout),
            "D_odom_drift_proxy": _finite_or_nan(d_odom_drift_proxy),
            "N_replan": _finite_or_nan(n_replan),
            "CPU_mean": _finite_or_nan(cpu_mean),
            "CPU_p95": _finite_or_nan(cpu_p95),
            "Mem_p95": _finite_or_nan(mem_p95),
            "R_cmd_stall": _finite_or_nan(r_cmd_stall),
        }

    def finalize_and_write(self) -> None:
        if self.written:
            return
        self.written = True

        metrics = self._compute_metrics()
        vectors = {
            "V_map": [
                metrics["A_known_end"],
                metrics["R_unknown_drop"],
                metrics["R_map_growth"],
                metrics["H_map_change"],
            ],
            "V_explore": [
                metrics["N_frontier_detect"],
                metrics["R_goal_success"],
                metrics["R_goal_abort"],
                metrics["T_goal_cycle"],
            ],
            "V_consistency": [
                metrics["J_map_odom_p95"],
                metrics["R_tf_timeout"],
                metrics["D_odom_drift_proxy"],
                metrics["N_replan"],
            ],
            "V_runtime": [
                metrics["CPU_mean"],
                metrics["CPU_p95"],
                metrics["Mem_p95"],
                metrics["R_cmd_stall"],
            ],
        }

        payload = {
            "scene_id": self.scene_id,
            "run_id": self.run_id,
            "timestamp": datetime.now().isoformat(timespec="seconds"),
            "metrics": metrics,
            "vectors": vectors,
            "counters": {
                "goal_terminal_count": self.goal_terminal_count,
                "goal_success_count": self.goal_success_count,
                "goal_abort_count": self.goal_abort_count,
                "goal_cancel_count": self.goal_cancel_count,
                "plan_message_count": self.plan_message_count,
                "tf_error_events": self.tf_error_events,
                "cmd_total_count": self.cmd_total_count,
                "cmd_stall_count": self.cmd_stall_count,
            },
        }

        os.makedirs(self.output_dir, exist_ok=True)
        json_path = os.path.join(self.output_dir, f"vector_run_{self.run_id}.json")
        md_path = os.path.join(self.output_dir, f"vector_run_{self.run_id}.md")

        with open(json_path, "w", encoding="utf-8") as fp:
            json.dump(payload, fp, ensure_ascii=False, indent=2)

        with open(md_path, "w", encoding="utf-8") as fp:
            fp.write(f"# Vector Score Run Report\n\n")
            fp.write(f"- scene_id: `{self.scene_id}`\n")
            fp.write(f"- run_id: `{self.run_id}`\n")
            fp.write(f"- duration_sec: `{metrics['duration_sec']}`\n\n")
            fp.write("## V_map\n\n")
            fp.write(f"`{vectors['V_map']}`\n\n")
            fp.write("## V_explore\n\n")
            fp.write(f"`{vectors['V_explore']}`\n\n")
            fp.write("## V_consistency\n\n")
            fp.write(f"`{vectors['V_consistency']}`\n\n")
            fp.write("## V_runtime\n\n")
            fp.write(f"`{vectors['V_runtime']}`\n")

        self.get_logger().info(f"score vectors written: {json_path}")
        self.get_logger().info(f"score report written: {md_path}")

        self._save_map()


    def _save_map(self) -> None:
        """将缓存的最新地图保存为 PGM + YAML 文件（与 map_saver_cli 格式兼容）"""
        if self.latest_map is None:
            self.get_logger().warn("No map received, skipping map save")
            return

        msg = self.latest_map
        width = int(msg.info.width)
        height = int(msg.info.height)
        resolution = float(msg.info.resolution)
        origin_x = float(msg.info.origin.position.x)
        origin_y = float(msg.info.origin.position.y)
        origin_z = float(msg.info.origin.position.z)

        map_name = f"map_run_{self.run_id}"
        pgm_path = os.path.join(self.output_dir, f"{map_name}.pgm")
        yaml_path = os.path.join(self.output_dir, f"{map_name}.yaml")

        # OccupancyGrid data -> PGM 灰度图
        # ROS 惯例: -1(unknown)=205, 0(free)=254, 100(occupied)=0
        pixels = bytearray(width * height)
        for i, val in enumerate(msg.data):
            v = int(val)
            if v < 0:
                pixels[i] = 205  # unknown
            else:
                pixels[i] = max(0, 254 - int(v * 254 / 100))

        # PGM 文件按行从上到下存储，ROS 地图原点在左下角，需要翻转行序
        with open(pgm_path, "wb") as f:
            f.write(f"P5\n{width} {height}\n255\n".encode())
            for row in range(height - 1, -1, -1):
                f.write(bytes(pixels[row * width:(row + 1) * width]))

        # YAML 元数据（nav2 map_server 兼容格式）
        with open(yaml_path, "w", encoding="utf-8") as f:
            f.write(f"image: {map_name}.pgm\n")
            f.write(f"mode: trinary\n")
            f.write(f"resolution: {resolution}\n")
            f.write(f"origin: [{origin_x}, {origin_y}, {origin_z}]\n")
            f.write(f"negate: 0\n")
            f.write(f"occupied_thresh: 0.65\n")
            f.write(f"free_thresh: 0.25\n")

        self.get_logger().info(f"map saved: {pgm_path}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScoreVectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.finalize_and_write()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
