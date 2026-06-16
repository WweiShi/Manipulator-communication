"""
arm_sender.py —— 机械臂远程控制库 (发送端, Windows)

自包含模块，集成了 TCP 通信、心跳检测、断线重连、平滑移动、夹爪控制。
无需额外导入 sender.py。

使用示例:
    from arm_sender import ArmSender

    arm = ArmSender()
    arm.connect()
    arm.move("x+", speed=50, duration=2.0)
    arm.gripper("open")
    arm.go_home()
    arm.disconnect()
"""

import socket
import time
import threading
from typing import Optional

from config import (
    SERVER_HOST,
    SERVER_PORT,
    HEARTBEAT_INTERVAL,
    HEARTBEAT_CHECK_INTERVAL,
    RECONNECT_BASE_DELAY,
    RECONNECT_MAX_DELAY,
    RECONNECT_BACKOFF,
)
from network_utils import (
    setup_logger,
    send_message,
    set_keepalive,
    HeartbeatManager,
)

# ============================================================
# Sender —— 底层 TCP 通信 / 心跳 / 重连
# ============================================================

_sender_log = setup_logger("sender")


class Sender:
    """发送端：连接接收端、心跳检测、断线重连、数据发送。"""

    def __init__(self, host: str = SERVER_HOST, port: int = SERVER_PORT):
        self.host = host
        self.port = port
        self.sock: Optional[socket.socket] = None
        self.heartbeat = HeartbeatManager(_sender_log)
        self._running = False
        self._lock = threading.Lock()
        self._socket_generation = 0
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._last_status_time = 0.0

    # ---- 连接管理 ----

    def connect(self) -> bool:
        self.disconnect()
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.settimeout(5)
            sock.connect((self.host, self.port))
            sock.settimeout(None)
            set_keepalive(sock)
            with self._lock:
                self.sock = sock
                self._socket_generation += 1
            self.heartbeat.reset()
            _sender_log.info(f"已连接到接收端 {self.host}:{self.port}")
            return True
        except (socket.timeout, ConnectionRefusedError, OSError) as e:
            _sender_log.warning(f"连接失败 {self.host}:{self.port} —— {e}")
            return False

    def disconnect(self):
        with self._lock:
            if self.sock:
                try:
                    self.sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                self.sock.close()
                self.sock = None
                self._socket_generation += 1

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self.sock is not None

    @property
    def limit_violated(self) -> bool:
        return self.heartbeat.limit_violated

    # ---- 消息发送 ----

    def send_data(self, payload) -> bool:
        msg = {"type": "data", "payload": payload, "timestamp": time.time()}
        return self._send(msg, payload)

    def send_cmd(self, key: str, step: float = None) -> bool:
        key = key.strip().lower()
        msg = {"type": "cmd", "key": key, "timestamp": time.time()}
        if step is not None:
            msg["step"] = step
        return self._send(msg, key)

    def send_msg(self, msg: dict, label: str = "") -> bool:
        if "type" not in msg:
            msg["type"] = "cmd"
        if "timestamp" not in msg:
            msg["timestamp"] = time.time()
        return self._send(msg, label or msg.get("key", msg["type"]))

    def _send(self, msg: dict, label) -> bool:
        with self._lock:
            sock = self.sock
        if sock is None:
            _sender_log.warning(f"未连接，无法发送: {label}")
            return False
        ok = send_message(sock, msg)
        if not ok:
            _sender_log.warning(f"发送失败，连接可能已断开: {label}")
            self.heartbeat.mark_failure()
        else:
            _sender_log.info(f"已发送: {label}")
        return ok

    # ---- 心跳线程 ----

    def _heartbeat_loop(self):
        while self._running:
            time.sleep(HEARTBEAT_INTERVAL)
            with self._lock:
                sock = self.sock
                gen = self._socket_generation
            if sock is None:
                continue
            if not self.heartbeat.send_ping(sock):
                _sender_log.warning("PING 发送失败")
                with self._lock:
                    if self._socket_generation != gen:
                        continue
                continue
            pong_ok = self.heartbeat.wait_pong(sock)
            with self._lock:
                if self._socket_generation != gen:
                    if not pong_ok:
                        self.heartbeat.mark_pong()
                    continue
            if not self.heartbeat.is_alive:
                _sender_log.warning(
                    f"心跳连续失败 {self.heartbeat.fail_count} 次，判定连接断开"
                )

    # ---- 健康检测 ----

    def _print_status(self):
        now = time.time()
        if now - self._last_status_time >= HEARTBEAT_CHECK_INTERVAL:
            self._last_status_time = now
            status = "正常" if (self.is_connected and self.heartbeat.is_alive) else "异常"
            _sender_log.info(f"[健康检测] 连接状态: {status}  |  {self.host}:{self.port}")

    # ---- 主循环 ----

    def run(self):
        self._running = True
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True, name="heartbeat"
        )
        self._heartbeat_thread.start()
        reconnect_delay = RECONNECT_BASE_DELAY
        while self._running:
            if not self.is_connected:
                _sender_log.info(f"尝试连接... (距上次 {reconnect_delay:.0f}s)")
                if self.connect():
                    reconnect_delay = RECONNECT_BASE_DELAY
                else:
                    time.sleep(reconnect_delay)
                    reconnect_delay = min(
                        reconnect_delay * RECONNECT_BACKOFF, RECONNECT_MAX_DELAY
                    )
                    continue
            if not self.heartbeat.is_alive:
                _sender_log.warning("心跳失联，断开连接准备重连")
                self.disconnect()
                continue
            self._print_status()
            time.sleep(1)
        self._running = False
        if self._heartbeat_thread and self._heartbeat_thread.is_alive():
            self._heartbeat_thread.join(timeout=2)
        self.disconnect()
        _sender_log.info("发送端已退出")

    def stop(self):
        self._running = False


# ============================================================
# ArmSender —— 机械臂远程控制 API
# ============================================================

_arm_log = setup_logger("arm_sender")

# 方向名 → (axis, sign)   axis: 0=X, 1=Y, 2=Z, 3=Roll, 4=Pitch, 5=Yaw
_DIRECTION_TO_AXIS = {
    "x+": (0, +1), "x-": (0, -1),
    "y+": (1, +1), "y-": (1, -1),
    "z+": (2, +1), "z-": (2, -1),
    "roll+": (3, +1), "roll-": (3, -1),
    "pitch+": (4, +1), "pitch-": (4, -1),
    "yaw+": (5, +1), "yaw-": (5, -1),
}

class ArmSender:
    """机械臂远程控制客户端。

    封装了 TCP 连接管理、心跳检测、断线重连，
    对外暴露方向化移动、夹爪控制等接口。
    """

    def __init__(self, host: str = SERVER_HOST, port: int = SERVER_PORT):
        self.host = host
        self.port = port
        self._sender = Sender(host=host, port=port)
        self._bg_thread: Optional[threading.Thread] = None
        self._move_thread: Optional[threading.Thread] = None
        self._move_stop = threading.Event()

    # ---- 连接管理 ----

    def connect(self, timeout: float = 30.0) -> bool:
        self._sender._running = True
        self._bg_thread = threading.Thread(
            target=self._sender.run, daemon=True, name="sender-bg"
        )
        self._bg_thread.start()
        deadline = time.time() + timeout
        delay = 0.5
        while time.time() < deadline:
            if self._sender.is_connected and self._sender.heartbeat.is_alive:
                return True
            time.sleep(delay)
            delay = min(delay * 1.5, 3.0)
        return self._sender.is_connected

    def disconnect(self):
        self.stop()
        self._sender.stop()
        self._sender.disconnect()
        if self._bg_thread and self._bg_thread.is_alive():
            self._bg_thread.join(timeout=3)

    @property
    def is_connected(self) -> bool:
        return self._sender.is_connected and self._sender.heartbeat.is_alive

    # ---- 定速移动 ----

    def move(self, direction: str, speed: float = 1.0,
             duration: float = 0.0, buffer: float = 0.3):
        axis_sign = _DIRECTION_TO_AXIS.get(direction)
        if axis_sign is None:
            raise ValueError(
                f"无效方向 '{direction}'。"
                f"有效值: {list(_DIRECTION_TO_AXIS.keys())}"
            )
        self.stop()
        axis, sign = axis_sign
        self._move_stop.clear()
        self._move_thread = threading.Thread(
            target=self._move_loop,
            args=(axis, sign, speed, duration),
            daemon=True, name="arm-move",
        )
        self._move_thread.start()
        if duration > 0:
            self._move_thread.join(timeout=duration + buffer + 1.0)
            self._move_stop.set()
            self._move_thread = None

    def _move_loop(self, axis: int, sign: int, speed: float, duration: float):
        if not self._sender.is_connected:
            return
        self._sender.send_msg({
            "type": "cmd", "key": "move_start",
            "axis": axis, "sign": sign, "speed": speed,
        })
        start = time.time()
        while not self._move_stop.is_set():
            if duration > 0 and (time.time() - start) >= duration:
                break
            if self._sender.limit_violated:
                _arm_log.warning("[安全] 接收端关节超限，提前终止当前 move 指令")
                break
            time.sleep(0.05)
        if not self._sender.limit_violated:
            self._sender.send_msg({"type": "cmd", "key": "move_stop"})

    def stop(self):
        if self._move_thread is not None:
            self._move_stop.set()
            self._move_thread.join(timeout=1.0)
            self._move_thread = None

    # ---- 夹爪控制 ----

    def gripper(self, action: str):
        action = action.strip().lower()
        if action == "open":
            self._sender.send_cmd("v")
        elif action == "close":
            self._sender.send_cmd("c")
        else:
            raise ValueError(f"无效夹爪动作 '{action}'。有效值: 'open', 'close'")

    # ---- 特殊指令 ----

    def go_home(self):
        self.stop()
        self._sender.send_cmd("r")

    def gravity_compensation(self):
        self._sender.send_cmd("g")

    # ---- 低级接口 ----

    def send_raw(self, key: str):
        self._sender.send_cmd(key)

    @property
    def raw_sender(self):
        return self._sender


# ============================================================
# 简单自测
# ============================================================
if __name__ == "__main__":
    print("=== ArmSender 自测 ===\n")
    arm = ArmSender()

    print(f"正在连接 {arm.host}:{arm.port} ...")
    if arm.connect(timeout=10):
        print("连接成功\n")
    else:
        print("连接失败，请确认接收端已启动\n")

    print("测试: X+ 方向移动 1 秒...")
    arm.move("x+", speed=100, duration=1.0)

    print("测试: 夹爪张开...")
    arm.gripper("open")
    time.sleep(0.5)
    print("测试: 夹爪闭合...")
    arm.gripper("close")

    print("测试: 回零...")
    arm.go_home()

    print("\n测试完成，断开连接")
    arm.disconnect()
