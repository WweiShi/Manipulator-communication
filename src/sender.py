"""
发送端 —— 运行在 Windows 设备上。
主动连接接收端 (Ubuntu)，周期性发送心跳并支持断线重连。
"""

import socket
import time
import threading
import sys
from typing import Optional

from config import (
    SERVER_HOST,
    SERVER_PORT,
    HEARTBEAT_INTERVAL,
    HEARTBEAT_TIMEOUT,
    HEARTBEAT_MAX_FAILURES,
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

logger = setup_logger("sender")


class Sender:
    """发送端：连接接收端、心跳检测、断线重连、数据发送。"""

    def __init__(
        self,
        host: str = SERVER_HOST,
        port: int = SERVER_PORT,
    ):
        self.host = host
        self.port = port
        self.sock: Optional[socket.socket] = None
        self.heartbeat = HeartbeatManager(logger)
        self._running = False
        self._lock = threading.Lock()
        self._socket_generation = 0  # 每次 connect 递增，心跳线程据此判断 socket 是否已更新
        self._heartbeat_thread: Optional[threading.Thread] = None
        self._last_status_time = 0.0

    # -------- 连接管理 --------

    def connect(self) -> bool:
        """建立 TCP 连接，成功返回 True。"""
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
            logger.info(f"已连接到接收端 {self.host}:{self.port}")
            return True
        except (socket.timeout, ConnectionRefusedError, OSError) as e:
            logger.warning(f"连接失败 {self.host}:{self.port} —— {e}")
            return False

    def disconnect(self):
        """断开当前连接。"""
        with self._lock:
            if self.sock:
                try:
                    self.sock.shutdown(socket.SHUT_RDWR)
                except OSError:
                    pass
                self.sock.close()
                self.sock = None
                self._socket_generation += 1  # 递增，让心跳线程放弃旧 socket

    @property
    def is_connected(self) -> bool:
        with self._lock:
            return self.sock is not None

    @property
    def limit_violated(self) -> bool:
        """接收端是否报告了关节超限（一次性读取）。"""
        return self.heartbeat.limit_violated

    # -------- 数据发送 --------

    def send_data(self, payload) -> bool:
        """向接收端发送一条自定义数据。payload 可以是任意可序列化的内容。"""
        msg = {"type": "data", "payload": payload, "timestamp": time.time()}
        return self._send(msg, payload)

    def send_cmd(self, key: str, step: float = None) -> bool:
        """向接收端发送一条机械臂控制命令。

        Args:
            key: control key (w/a/s/d/...)。
            step: 可选，覆盖接收端的默认步长。用于变速移动。
        """
        key = key.strip().lower()
        msg = {"type": "cmd", "key": key, "timestamp": time.time()}
        if step is not None:
            msg["step"] = step
        return self._send(msg, key)

    def send_msg(self, msg: dict, label: str = "") -> bool:
        """发送一条自定义消息 dict。调用方自行构造完整的 msg 内容。

        Args:
            msg: 消息 dict，需包含 "type" 字段。
            label: 日志标签。
        """
        if "type" not in msg:
            msg["type"] = "cmd"
        if "timestamp" not in msg:
            msg["timestamp"] = time.time()
        return self._send(msg, label or msg.get("key", msg["type"]))

    def _send(self, msg: dict, label) -> bool:
        with self._lock:
            sock = self.sock
        if sock is None:
            logger.warning(f"未连接，无法发送: {label}")
            return False
        ok = send_message(sock, msg)
        if not ok:
            logger.warning(f"发送失败，连接可能已断开: {label}")
            self.heartbeat.mark_failure()
        else:
            logger.info(f"已发送: {label}")
        return ok

    # -------- 心跳线程 --------

    def _heartbeat_loop(self):
        """后台心跳线程：周期性 PING/PONG。

        使用 socket_generation 防止在已被替换的旧 socket 上误报失败。
        """
        while self._running:
            time.sleep(HEARTBEAT_INTERVAL)

            with self._lock:
                sock = self.sock
                gen = self._socket_generation
            if sock is None:
                continue

            # 发送 PING
            if not self.heartbeat.send_ping(sock):
                logger.warning("PING 发送失败")
                with self._lock:
                    if self._socket_generation != gen:
                        continue
                continue

            # 等待 PONG
            pong_ok = self.heartbeat.wait_pong(sock)

            # 验证操作期间 socket 是否已被主线程更换
            with self._lock:
                if self._socket_generation != gen:
                    if not pong_ok:
                        self.heartbeat.mark_pong()
                    continue

            if not self.heartbeat.is_alive:
                logger.warning(
                    f"心跳连续失败 {self.heartbeat.fail_count} 次，判定连接断开"
                )

    # -------- 健康检测（定时打印） --------

    def _print_status(self):
        now = time.time()
        if now - self._last_status_time >= HEARTBEAT_CHECK_INTERVAL:
            self._last_status_time = now
            status = "正常" if (self.is_connected and self.heartbeat.is_alive) else "异常"
            logger.info(f"[健康检测] 连接状态: {status}  |  {self.host}:{self.port}")

    # -------- 主循环 --------

    def run(self):
        """主循环：连接 → 心跳 + 健康检测 → 断线重连。"""
        self._running = True
        self._heartbeat_thread = threading.Thread(
            target=self._heartbeat_loop, daemon=True, name="heartbeat"
        )
        self._heartbeat_thread.start()

        reconnect_delay = RECONNECT_BASE_DELAY

        while self._running:
            if not self.is_connected:
                logger.info(f"尝试连接... (距上次 {reconnect_delay:.0f}s)")
                if self.connect():
                    reconnect_delay = RECONNECT_BASE_DELAY
                else:
                    time.sleep(reconnect_delay)
                    reconnect_delay = min(
                        reconnect_delay * RECONNECT_BACKOFF, RECONNECT_MAX_DELAY
                    )
                    continue

            # 已连接：检查心跳状态
            if not self.heartbeat.is_alive:
                logger.warning("心跳失联，断开连接准备重连")
                self.disconnect()
                continue

            # 定时打印健康状态
            self._print_status()

            time.sleep(1)

        self._running = False
        if self._heartbeat_thread and self._heartbeat_thread.is_alive():
            self._heartbeat_thread.join(timeout=2)
        self.disconnect()
        logger.info("发送端已退出")

    def stop(self):
        """外部调用，停止运行。"""
        self._running = False


# ============================================================
# 可直接运行，也可作为模块导入
# ============================================================
if __name__ == "__main__":
    import msvcrt

    sender = Sender()

    # 机械臂控制键 → 动作名称（用于回显）
    ARM_CMD_KEYS = {
        # 位移 (XYZ)
        "w":  "X+ 前进",  "s":  "X- 后退",
        "a":  "Y+ 左移",  "d":  "Y- 右移",
        "u":  "Z+ 上升",  "o":  "Z- 下降",
        # 旋转 (RPY)
        "j":  "Yaw+",     "l":  "Yaw-",
        "n":  "Roll+",    "m":  "Roll-",
        "k":  "Pitch+",   "i":  "Pitch-",
        # 特殊
        "g":  "重力补偿",
        "c":  "夹爪闭合", "v":  "夹爪张开",
        "r":  "回零",
    }

    def _read_key() -> str:
        """读取单个按键，返回标准化 key 字符串。方向键映射为 'up'/'down'/'left'/'right'。"""
        ch = msvcrt.getwch()
        if ch in ('\x00', '\xe0'):
            # 方向键：第二字节标识方向
            code = msvcrt.getwch()
            arrow_map = {'H': 'up', 'P': 'down', 'K': 'left', 'M': 'right'}
            return arrow_map.get(code, '')
        return ch

    def cmd_loop():
        """无回车按键控制：按下即发送，q 退出，Tab 查看状态。"""
        print(f"发送端已启动，目标 {SERVER_HOST}:{SERVER_PORT}")
        print("按键即发: w/s/a/d 位移 | u/o 升降 | 方向键 | j/l/n/m/k/i 旋转 | c/v 夹爪 | g 重力补偿 | r 回零")
        print("按 q 退出，按 Tab 查看状态\n")
        while sender._running:
            key = _read_key()

            if key in ('\x03', '\x1b'):  # Ctrl+C 或 Esc
                break
            if key.lower() == 'q':
                break
            if key == '\t':  # Tab → 状态
                state = "已连接" if sender.is_connected else "未连接"
                hb = "正常" if sender.heartbeat.is_alive else "异常"
                xyzrpy_str = f" | 失败 {sender.heartbeat.fail_count} 次"
                print(f"\n连接: {state}  心跳: {hb}{xyzrpy_str}")
                continue

            if key in ARM_CMD_KEYS:
                ok = sender.send_cmd(key)
                if ok:
                    print(f"→ {key} ({ARM_CMD_KEYS[key]})")
            elif key.isprintable():
                # 非控制键的可打印字符，作为普通数据发送
                sender.send_data(key)
                print(f"→ data: {key}")
            # 不可打印字符静默忽略

    sender_thread = threading.Thread(target=sender.run, daemon=True, name="sender-main")
    sender_thread.start()

    try:
        cmd_loop()
    except KeyboardInterrupt:
        pass
    finally:
        sender.stop()
        print("\n已退出")
        sys.exit(0)
