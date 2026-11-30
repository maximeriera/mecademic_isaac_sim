"""Simulator side: receive the latest joint state from the bridge (TCP stream or ROS 2 /joint_states).

Stdlib only (rclpy for ROS 2): runs inside the Isaac Sim container. Both receivers keep only the latest
message; a follower polls latest() once per rendered frame.

  r = open_receiver("tcp://127.0.0.1:7701")       # or "ros2" / "ros2:/my/joint_states"
  js, seq = r.latest()                             # (JointState | None, message counter)
"""

from __future__ import annotations

import socket
import threading
import time

from jointstate import JointState, decode


class _Latest:
    def __init__(self):
        self._lock = threading.Lock()
        self._js: JointState | None = None
        self.seq = 0
        self.info: dict = {}
        self.error: str | None = None

    def _set(self, js: JointState):
        with self._lock:
            self._js = js
            self.seq += 1

    def latest(self) -> tuple[JointState | None, int]:
        with self._lock:
            return self._js, self.seq


class TcpReceiver(_Latest):
    """Connects to the bridge's TCP stream; reconnects every `retry_s` until close()."""

    def __init__(self, host: str, port: int, retry_s: float = 1.0):
        super().__init__()
        self.host, self.port, self.retry_s = host, port, retry_s
        self.connected = False
        self._stop = threading.Event()
        self._sock = None
        self._thread = threading.Thread(target=self._run, daemon=True, name="tcp-receiver")
        self._thread.start()

    def _run(self):
        while not self._stop.is_set():
            try:
                with socket.create_connection((self.host, self.port), timeout=self.retry_s) as s:
                    s.settimeout(None)
                    self._sock, self.connected, self.error = s, True, None
                    for line in s.makefile("r", encoding="utf-8"):
                        kind, obj = decode(line)
                        if kind == "joint_state":
                            self._set(obj)
                        elif kind == "info":
                            self.info = obj
            except (OSError, ValueError) as e:
                self.error = f"{type(e).__name__}: {e}"
            self.connected = False
            self._stop.wait(self.retry_s)

    def close(self):
        self._stop.set()
        if self._sock is not None:
            try:
                self._sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
        self._thread.join(timeout=2)


class Ros2Receiver(_Latest):
    """Subscribes to sensor_msgs/JointState. Inside Isaac Sim, rclpy comes with the ROS 2 bridge extension
    (TODO(verify): Isaac Sim 6.2 environment setup for rclpy from python.sh)."""

    def __init__(self, topic: str = "/joint_states", node_name: str = "isaac_follow_stream"):
        super().__init__()
        import rclpy
        from sensor_msgs.msg import JointState as RosJointState
        if not rclpy.ok():
            rclpy.init()
        self._rclpy = rclpy
        self.node = rclpy.create_node(node_name)
        self.node.create_subscription(RosJointState, topic, self._cb, 10)
        self.connected = True
        self._thread = threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True, name="ros2-spin")
        self._thread.start()

    def _cb(self, m):
        self._set(JointState(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, list(m.name),
                             list(m.position), list(m.velocity), list(m.effort)))

    def close(self):
        self.node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()


def open_receiver(spec: str):
    """'tcp://HOST:PORT' | 'ros2' | 'ros2:/topic'"""
    if spec.startswith("tcp://"):
        host, _, port = spec[len("tcp://"):].rpartition(":")
        return TcpReceiver(host or "127.0.0.1", int(port))
    if spec == "ros2" or spec.startswith("ros2:"):
        return Ros2Receiver(spec.partition(":")[2] or "/joint_states")
    raise ValueError(f"unknown source {spec!r}: use tcp://HOST:PORT or ros2[:/topic]")


def wait_first(rx, timeout_s: float) -> JointState:
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        js, _ = rx.latest()
        if js is not None:
            return js
        time.sleep(0.02)
    raise TimeoutError(f"no joint state within {timeout_s:g} s ({getattr(rx, 'error', None) or 'no data'})")
