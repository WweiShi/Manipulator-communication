"""
接收端 —— 运行在 Ubuntu 设备上。
监听端口，响应心跳，接收数据，支持发送端断线重连。
"""

import socket
import time
import signal
import sys
from typing import Optional

from config import (
    SERVER_PORT,
    HEARTBEAT_CHECK_INTERVAL,
    CLIENT_IDLE_TIMEOUT,
)
from network_utils import (
    setup_logger,
    send_message,
    recv_message,
    set_keepalive,
    RECV_OK,
    RECV_TIMEOUT,
    RECV_CLOSED,
)

logger = setup_logger("receiver")


class Receiver:
    """接收端：监听、接收数据、响应心跳、支持重连。"""

    def __init__(self, host: str = "", port: int = SERVER_PORT):
        self.host = host  # 空字符串 = 绑定所有网卡
        self.port = port
        self.server_sock: Optional[socket.socket] = None
        self.client_sock: Optional[socket.socket] = None
        self.client_addr: Optional[tuple] = None
        self._running = False
        self._last_status_time = 0.0
        self._last_msg_time = 0.0  # 上次收到消息的时间，用于空闲超时检测
        self._recv_count = 0  # 收到的消息计数

    # -------- 服务端监听 --------

    def start_server(self) -> bool:
        """启动 TCP 监听。"""
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.host, self.port))
            sock.listen(1)
            sock.settimeout(1.0)  # 1 秒超时，便于检查 _running 标志
            self.server_sock = sock
            logger.info(f"接收端已在 {self._bind_display()} 上监听")
            return True
        except OSError as e:
            logger.error(f"监听失败: {e}")
            return False

    def _bind_display(self) -> str:
        display = self.host if self.host else "0.0.0.0"
        return f"{display}:{self.port}"

    # -------- 客户端连接 --------

    def accept_client(self) -> bool:
        """阻塞等待发送端连接。"""
        if self.server_sock is None:
            return False
        self._close_client()
        try:
            conn, addr = self.server_sock.accept()
            conn.settimeout(None)
            set_keepalive(conn)
            self.client_sock = conn
            self.client_addr = addr
            self._recv_count = 0
            self._last_msg_time = time.time()
            logger.info(f"发送端已连接: {addr[0]}:{addr[1]}")
            return True
        except socket.timeout:
            return False
        except OSError as e:
            if self._running:
                logger.error(f"accept 失败: {e}")
            return False

    def _close_client(self):
        if self.client_sock:
            try:
                self.client_sock.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            self.client_sock.close()
            self.client_sock = None
            self.client_addr = None

    @property
    def has_client(self) -> bool:
        return self.client_sock is not None

    # -------- 消息处理 --------

    def handle_message(self, msg: dict) -> Optional[dict]:
        """处理一条消息，返回需要发送的响应（或 None）。"""
        msg_type = msg.get("type", "")

        if msg_type == "ping":
            return {"type": "pong", "timestamp": time.time()}

        elif msg_type == "data":
            payload = msg.get("payload")
            logger.info(f"收到数据: {payload}")
            self._recv_count += 1
            return None

        else:
            logger.debug(f"未知消息类型: {msg_type}")
            return None

    # -------- 健康检测 --------

    def _print_status(self):
        now = time.time()
        if now - self._last_status_time >= HEARTBEAT_CHECK_INTERVAL:
            self._last_status_time = now
            if self.has_client:
                addr = f"{self.client_addr[0]}:{self.client_addr[1]}"
                logger.info(
                    f"[健康检测] 状态: 已连接 | 客户端: {addr} | 累计收信: {self._recv_count}"
                )
            else:
                logger.info("[健康检测] 状态: 等待发送端连接...")

    # -------- 主循环 --------

    def run(self):
        """主循环：监听 → 接受连接 → 处理消息 → 检测断线 → 重新等待连接。"""
        if not self.start_server():
            logger.error("无法启动服务端，退出")
            return

        self._running = True

        while self._running:
            # 没有客户端时，等待连接
            if not self.has_client:
                self._print_status()
                self.accept_client()
                continue

            # 有客户端：读取消息，使用较短的超时以保证响应性
            status, msg = recv_message(self.client_sock, timeout=1.0)

            if status == RECV_CLOSED:
                # 对端正常关闭连接（FIN）或连接异常断开（RST）
                logger.warning("发送端已断开，等待重连...")
                self._close_client()
                continue

            if status == RECV_TIMEOUT:
                # 超时无数据，检查是否空闲过久（发送端可能已断线但 FIN 未到达）
                idle = time.time() - self._last_msg_time
                if idle > CLIENT_IDLE_TIMEOUT:
                    logger.warning(
                        f"客户端空闲 {idle:.0f}s 超过阈值 {CLIENT_IDLE_TIMEOUT}s，判定断线"
                    )
                    self._close_client()
                    continue
                self._print_status()
                continue

            # status == RECV_OK：处理消息
            self._last_msg_time = time.time()
            response = self.handle_message(msg)
            if response:
                if not send_message(self.client_sock, response):
                    logger.warning("回复发送失败，发送端可能已断开")
                    self._close_client()

        self._close_client()
        if self.server_sock:
            self.server_sock.close()
            self.server_sock = None
        logger.info("接收端已退出")

    def stop(self):
        self._running = False


# ============================================================
# 可直接运行，也可作为模块导入
# ============================================================
if __name__ == "__main__":
    receiver = Receiver()

    def on_signal(signum, frame):
        logger.info(f"收到信号 {signum}，正在退出...")
        receiver.stop()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    print(f"接收端启动，监听端口 {SERVER_PORT}")
    print("按 Ctrl+C 退出\n")

    try:
        receiver.run()
    except KeyboardInterrupt:
        pass
    finally:
        receiver.stop()
        print("\n已退出")
        sys.exit(0)
