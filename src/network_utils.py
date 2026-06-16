"""
网络通信公共模块 —— 消息帧封装、心跳管理、日志。
发送端和接收端共用此模块。
"""

import json
import struct
import socket
import logging
import time
import threading
from typing import Optional, Tuple

from config import (
    LOG_FILE,
    LOG_TO_CONSOLE,
    HEARTBEAT_INTERVAL,
    HEARTBEAT_TIMEOUT,
    HEARTBEAT_MAX_FAILURES,
)

# recv_message 返回状态
RECV_OK = "ok"
RECV_TIMEOUT = "timeout"
RECV_CLOSED = "closed"


# ============================================================
# 日志
# ============================================================

def setup_logger(name: str) -> logging.Logger:
    logger = logging.getLogger(name)
    logger.setLevel(logging.DEBUG)
    if not logger.handlers:
        fmt = logging.Formatter(
            "%(asctime)s [%(levelname)s] %(message)s", datefmt="%Y-%m-%d %H:%M:%S"
        )
        fh = logging.FileHandler(LOG_FILE, encoding="utf-8")
        fh.setLevel(logging.DEBUG)
        fh.setFormatter(fmt)
        logger.addHandler(fh)

        if LOG_TO_CONSOLE:
            ch = logging.StreamHandler()
            ch.setLevel(logging.INFO)
            ch.setFormatter(fmt)
            logger.addHandler(ch)

    return logger


# ============================================================
# 消息帧 (4 字节大端长度前缀 + JSON 正文)
# ============================================================

def pack_message(data: dict) -> bytes:
    """将 dict 编码为长度前缀的字节串。"""
    body = json.dumps(data, ensure_ascii=False).encode("utf-8")
    return struct.pack(">I", len(body)) + body


def recv_exact(sock: socket.socket, n: int) -> Optional[bytes]:
    """从 socket 中精确读取 n 字节。

    返回 None 表示对端已关闭连接 (recv 返回空字节)。
    抛出 socket.timeout 表示超时。
    抛出 OSError 表示其他网络错误。
    """
    buf = b""
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def recv_message(
    sock: socket.socket, timeout: float = HEARTBEAT_TIMEOUT
) -> Tuple[str, Optional[dict]]:
    """从 socket 读取一条长度前缀 JSON 消息。

    返回 (status, message)：
      - (RECV_OK, dict)        成功收到消息
      - (RECV_TIMEOUT, None)   超时，无数据（连接仍存活）
      - (RECV_CLOSED, None)    对端正常关闭连接
    """
    sock.settimeout(timeout)
    try:
        header = recv_exact(sock, 4)
        if header is None:
            return (RECV_CLOSED, None)
        length = struct.unpack(">I", header)[0]
        if length > 64 * 1024 * 1024:
            return (RECV_CLOSED, None)
        body = recv_exact(sock, length)
        if body is None:
            return (RECV_CLOSED, None)
        return (RECV_OK, json.loads(body.decode("utf-8")))
    except socket.timeout:
        return (RECV_TIMEOUT, None)
    except (ConnectionResetError, ConnectionAbortedError, OSError):
        return (RECV_CLOSED, None)
    finally:
        sock.settimeout(None)


def send_message(sock: socket.socket, data: dict) -> bool:
    """发送一条长度前缀 JSON 消息，失败返回 False。"""
    try:
        sock.sendall(pack_message(data))
        return True
    except (ConnectionResetError, ConnectionAbortedError, BrokenPipeError, OSError):
        return False


# ============================================================
# TCP Keepalive
# ============================================================

def set_keepalive(sock: socket.socket,
                  idle: int = 3,
                  interval: int = 2,
                  count: int = 3) -> None:
    """在 socket 上启用 TCP keepalive，用于内核级断线检测。

    参数仅在 Linux 上生效；Windows/macOS 使用系统默认值。
    """
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
    try:
        # Linux
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPIDLE, idle)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPINTVL, interval)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_KEEPCNT, count)
    except (AttributeError, OSError):
        # Windows / macOS 没有 TCP_KEEPIDLE 等常量，SO_KEEPALIVE 已足够
        pass


# ============================================================
# 心跳管理
# ============================================================

class HeartbeatManager:
    """心跳管理器 —— 发送端用于周期性发送 PING 并校验 PONG。"""

    def __init__(
        self,
        logger: logging.Logger,
        interval: float = HEARTBEAT_INTERVAL,
        timeout: float = HEARTBEAT_TIMEOUT,
        max_failures: int = HEARTBEAT_MAX_FAILURES,
    ):
        self.logger = logger
        self.interval = interval
        self.timeout = timeout
        self.max_failures = max_failures
        self._fail_count = 0
        self._lock = threading.Lock()
        self._last_pong_time = 0.0
        self._limit_violated = False  # 接收端关节超限标志

    def mark_pong(self):
        with self._lock:
            self._fail_count = 0
            self._last_pong_time = time.time()

    def mark_failure(self):
        with self._lock:
            self._fail_count += 1

    @property
    def is_alive(self) -> bool:
        with self._lock:
            return self._fail_count < self.max_failures

    @property
    def fail_count(self) -> int:
        with self._lock:
            return self._fail_count

    def reset(self):
        with self._lock:
            self._fail_count = 0
            self._last_pong_time = 0.0

    def send_ping(self, sock: socket.socket) -> bool:
        """发送 PING，成功返回 True。"""
        msg = {"type": "ping", "timestamp": time.time()}
        ok = send_message(sock, msg)
        if not ok:
            self.mark_failure()
        return ok

    def wait_pong(self, sock: socket.socket) -> bool:
        """阻塞等待 PONG 回复，成功收到则返回 True。

        同时检测接收端上报的 limit_violated 标志。
        """
        status, resp = recv_message(sock, timeout=self.timeout)
        if status == RECV_OK and resp and resp.get("type") == "pong":
            self.mark_pong()
            if resp.get("limit_violated"):
                self._limit_violated = True
                self.logger.warning("接收端报告: 关节超限!")
            return True
        if status == RECV_CLOSED:
            self.mark_failure()
        elif status == RECV_TIMEOUT:
            self.mark_failure()
        return False

    @property
    def limit_violated(self) -> bool:
        """读取并清除关节超限标志（一次性读取）。"""
        with self._lock:
            val = self._limit_violated
            self._limit_violated = False
        return val
