import math
import os
from typing import Optional, Tuple

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.node import Node

try:
    import psutil
except Exception:
    psutil = None


def _safe_float(value: Optional[float]) -> float:
    if value is None:
        return float("nan")
    try:
        return float(value)
    except Exception:
        return float("nan")


def _loadavg_cpu_percent() -> float:
    try:
        load1, _, _ = os.getloadavg()
        cpu_count = os.cpu_count() or 1
        return max(0.0, min(100.0, (float(load1) / float(cpu_count)) * 100.0))
    except Exception:
        return float("nan")


def _meminfo_used_available_mb() -> Tuple[float, float]:
    try:
        mem_total_kb = None
        mem_available_kb = None
        with open("/proc/meminfo", "r", encoding="utf-8") as fp:
            for line in fp:
                if line.startswith("MemTotal:"):
                    mem_total_kb = float(line.split()[1])
                elif line.startswith("MemAvailable:"):
                    mem_available_kb = float(line.split()[1])
                if mem_total_kb is not None and mem_available_kb is not None:
                    break
        if mem_total_kb is None or mem_available_kb is None:
            return float("nan"), float("nan")
        used_mb = (mem_total_kb - mem_available_kb) / 1024.0
        available_mb = mem_available_kb / 1024.0
        return used_mb, available_mb
    except Exception:
        return float("nan"), float("nan")


class SystemMetricsNode(Node):
    def __init__(self) -> None:
        super().__init__("system_metrics_node")
        self.declare_parameter("publish_hz", 1.0)
        publish_hz = float(self.get_parameter("publish_hz").value)
        publish_hz = publish_hz if publish_hz > 0.0 else 1.0

        self.publisher = self.create_publisher(DiagnosticArray, "/g1_system_metrics", 10)
        self.timer = self.create_timer(1.0 / publish_hz, self.publish_metrics)

    def publish_metrics(self) -> None:
        if psutil is not None:
            cpu_percent = _safe_float(psutil.cpu_percent(interval=None))
            vm = psutil.virtual_memory()
            mem_used_mb = _safe_float((vm.total - vm.available) / (1024.0 * 1024.0))
            mem_available_mb = _safe_float(vm.available / (1024.0 * 1024.0))
            source = "psutil"
        else:
            cpu_percent = _loadavg_cpu_percent()
            mem_used_mb, mem_available_mb = _meminfo_used_available_mb()
            source = "fallback"

        msg = DiagnosticArray()
        msg.header.stamp = self.get_clock().now().to_msg()

        status = DiagnosticStatus()
        status.name = "g1_system_metrics"
        status.hardware_id = "host_system"

        values = [
            KeyValue(key="cpu_percent", value=f"{cpu_percent:.3f}" if math.isfinite(cpu_percent) else "nan"),
            KeyValue(key="mem_used_mb", value=f"{mem_used_mb:.3f}" if math.isfinite(mem_used_mb) else "nan"),
            KeyValue(
                key="mem_available_mb",
                value=f"{mem_available_mb:.3f}" if math.isfinite(mem_available_mb) else "nan",
            ),
            KeyValue(key="source", value=source),
        ]
        status.values = values

        if all(math.isfinite(x) for x in [cpu_percent, mem_used_mb, mem_available_mb]):
            status.level = DiagnosticStatus.OK
            status.message = "OK"
        else:
            status.level = DiagnosticStatus.WARN
            status.message = "Partial metrics unavailable"

        msg.status.append(status)
        self.publisher.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SystemMetricsNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
