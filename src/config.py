"""
共享配置 —— 发送端和接收端共用。
"""

# ---- 网络设置 ----
# 接收端 (Ubuntu) 的有线网卡 IP 地址
SERVER_HOST = "192.168.1.100"
SERVER_PORT = 9527

# ---- 心跳检测 ----
HEARTBEAT_INTERVAL = 5       # 每隔 N 秒发送一次 PING
HEARTBEAT_TIMEOUT = 3        # 等待 PONG 的超时秒数
HEARTBEAT_MAX_FAILURES = 3   # 连续失败 N 次后判定断线
HEARTBEAT_CHECK_INTERVAL = 5 # 定时检测间隔（与发送间隔保持一致）

# ---- 断线重连 ----
RECONNECT_BASE_DELAY = 1     # 首次重连等待秒数
RECONNECT_MAX_DELAY = 30     # 重连等待上限秒数
RECONNECT_BACKOFF = 2.0      # 退避倍数

# ---- 接收端空闲超时 ----
# 接收端超过此时长未收到任何消息则判定发送端已断线，主动关闭旧连接并等待重连。
# 应 ≥ HEARTBEAT_INTERVAL * HEARTBEAT_MAX_FAILURES，以保证发送端心跳失败前不会误判。
CLIENT_IDLE_TIMEOUT = HEARTBEAT_INTERVAL * (HEARTBEAT_MAX_FAILURES + 1)

# ---- 日志 ----
LOG_FILE = "communication.log"
LOG_TO_CONSOLE = True
