"""Joint-state sinks for the bridge: recording file, TCP stream (rosbridge-framed JSON lines), ROS 2 topics.

Every sink has send_info(dict), send(JointState), close().
"""

from __future__ import annotations

import json
import queue
import socket
import threading
import time
from pathlib import Path

from jointstate import INFO, JOINT_STATES, SCHEMA, JointState, encode_info, encode_joint_state


class JsonlSink:
    """Recording: one rosbridge-framed message per line (read back with jointstate.read_recording)."""

    def __init__(self, path: Path):
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = self.path.open("x", encoding="utf-8", newline="\n")   # never overwrite a recording
        self._flushed = time.monotonic()
        self.count = 0

    def _write(self, line):
        self._fh.write(line + "\n")
        if time.monotonic() - self._flushed > 1.0:
            self._fh.flush()
            self._flushed = time.monotonic()

    def send_info(self, info: dict):
        self._write(encode_info(info))
        self._fh.flush()

    def send(self, js: JointState):
        self._write(encode_joint_state(js))
        self.count += 1

    def close(self):
        self._fh.close()


class TcpServerSink:
    """TCP server; every client gets the latest info, then each message as one JSON line.

    Binds 127.0.0.1 by default: to reach Isaac Sim on a remote GPU host, forward the port over SSH
    (`ssh -R 7701:127.0.0.1:7701 <host>`) rather than opening it on the network. A slow client never blocks
    the bridge: past `backlog` queued lines its oldest lines are dropped (only the latest state matters live).
    """

    def __init__(self, host: str = "127.0.0.1", port: int = 7701, backlog: int = 2000):
        self._srv = socket.create_server((host, port), reuse_port=False)
        self.address = self._srv.getsockname()[:2]
        self._backlog = backlog
        self._clients: list[tuple[socket.socket, queue.Queue]] = []
        self._lock = threading.Lock()
        self._info_line = None
        self._closed = False
        self.dropped = 0
        threading.Thread(target=self._accept, daemon=True, name="tcp-accept").start()

    @property
    def n_clients(self) -> int:
        with self._lock:
            return len(self._clients)

    def _accept(self):
        while not self._closed:
            try:
                conn, _ = self._srv.accept()
            except OSError:
                return
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            q = queue.Queue(maxsize=self._backlog)
            with self._lock:
                if self._info_line:
                    q.put_nowait(self._info_line)
                self._clients.append((conn, q))
            threading.Thread(target=self._writer, args=(conn, q), daemon=True, name="tcp-client").start()

    def _writer(self, conn, q):
        try:
            while True:
                line = q.get()
                if line is None:
                    return
                conn.sendall(line.encode() + b"\n")
        except OSError:
            pass
        finally:
            with self._lock:
                self._clients = [c for c in self._clients if c[0] is not conn]
            conn.close()

    def _broadcast(self, line):
        with self._lock:
            clients = list(self._clients)
        for _, q in clients:
            while True:
                try:
                    q.put_nowait(line)
                    break
                except queue.Full:
                    try:
                        q.get_nowait()
                        self.dropped += 1
                    except queue.Empty:
                        pass

    def send_info(self, info: dict):
        self._info_line = encode_info(info)
        self._broadcast(self._info_line)

    def send(self, js: JointState):
        self._broadcast(encode_joint_state(js))

    def close(self):
        self._closed = True
        self._srv.close()
        with self._lock:
            clients = list(self._clients)
        for _, q in clients:
            try:
                q.put_nowait(None)
            except queue.Full:
                pass


class Ros2Sink:
    """ROS 2: sensor_msgs/JointState on /joint_states, std_msgs/String (JSON) on /connector/info (latched).

    Needs rclpy (a sourced ROS 2 install); not part of the CPU toolchain. Isaac Sim's ROS 2 bridge reads
    /joint_states natively (ROS2 Subscribe Joint State node). Untested here: no ROS 2 on the workstation.
    """

    def __init__(self, node_name: str = "mecademic_connector", namespace: str = ""):
        try:
            import rclpy
            from rclpy.qos import DurabilityPolicy, QoSProfile
            from sensor_msgs.msg import JointState as RosJointState
            from std_msgs.msg import String
        except ImportError:
            raise SystemExit("--ros2 needs rclpy, sensor_msgs and std_msgs: source a ROS 2 install first") from None
        self._rclpy, self._JS, self._Str = rclpy, RosJointState, String
        if not rclpy.ok():
            rclpy.init()
        self.node = rclpy.create_node(node_name, namespace=namespace)
        self._pub = self.node.create_publisher(RosJointState, JOINT_STATES.lstrip("/"), 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._info = self.node.create_publisher(String, INFO.lstrip("/"), latched)

    def send_info(self, info: dict):
        self._info.publish(self._Str(data=json.dumps({"schema": SCHEMA} | info, sort_keys=True)))

    def send(self, js: JointState):
        m = self._JS()
        d = js.to_msg()
        m.header.stamp.sec, m.header.stamp.nanosec = d["header"]["stamp"]["sec"], d["header"]["stamp"]["nanosec"]
        m.name, m.position, m.velocity, m.effort = d["name"], d["position"], d["velocity"], d["effort"]
        self._pub.publish(m)

    def close(self):
        self.node.destroy_node()
        if self._rclpy.ok():
            self._rclpy.shutdown()
