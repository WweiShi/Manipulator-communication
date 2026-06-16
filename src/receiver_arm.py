"""
接收端 + 机械臂控制 —— 运行在 Ubuntu 设备上。
接收发送端的 cmd 指令，控制机械臂运动，同时保留心跳/重连/数据接收功能。
"""

import socket
import time
import signal
import sys
import os
import threading
import traceback
import numpy as np
from typing import Optional

# ---- 路径设置 ----
# receiver_arm.py 位于 project/src/ 下。
# _script_dir  = project/src
# _project_root = project
_script_dir = os.path.dirname(os.path.abspath(__file__))
_project_root = os.path.dirname(_script_dir)

# 将 project/ 和 project/src/ 都加入 sys.path，
# 保证能同时找到同目录的 config/network_utils 和上层目录的 bimanual
for _p in (_script_dir, _project_root):
    _p = os.path.normpath(_p)
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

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

# ---- 机械臂库 ----
ARM_AVAILABLE = False

try:
    from bimanual import SingleArm
    ARM_AVAILABLE = True
except ImportError:
    _tb = traceback.format_exc()
    # 打印完整 traceback 方便排查（可能是缺少 .so 依赖，不只是路径问题）
    sys.stderr.write(f"[receiver_arm] bimanual 导入失败，完整错误:\n{_tb}\n")
    sys.stderr.write(f"[receiver_arm] sys.path = {sys.path}\n")

logger = setup_logger("receiver_arm")

if not ARM_AVAILABLE:
    logger.warning("bimanual 库导入失败，机械臂控制功能为模拟模式。详情见 stderr 输出。")

# ---- 控制步长 ----
STEP = 0.002
ROTATE_STEP = 0.01

# ---- 命令映射表 ----
# 每个命令: (action_type, axis_or_func, delta)
# action_type: "move" = 位姿增量, "gravity" = 重力补偿, "gripper" = 夹爪, "home" = 回零
CMD_TABLE = {
    # === 位移 (XYZ) ===
    "w":     ("move", 0,  +STEP),       # X+
    "s":     ("move", 0,  -STEP),       # X-
    "a":     ("move", 1,  +STEP),       # Y+
    "left":  ("move", 1,  +STEP),       # Y+ (方向键左→Y+)
    "d":     ("move", 1,  -STEP),       # Y-
    "right": ("move", 1,  -STEP),       # Y- (方向键右→Y-)
    "u":     ("move", 2,  +STEP),       # Z+ (替代方向键上)
    "up":    ("move", 2,  +STEP),       # Z+
    "o":     ("move", 2,  -STEP),       # Z- (替代方向键下)
    "down":  ("move", 2,  -STEP),       # Z-

    # === 旋转 (RPY) ===
    "n":     ("move", 3,  +ROTATE_STEP),  # Roll+
    "m":     ("move", 3,  -ROTATE_STEP),  # Roll-
    "k":     ("move", 4,  +ROTATE_STEP),  # Pitch+
    "i":     ("move", 4,  -ROTATE_STEP),  # Pitch-
    "j":     ("move", 5,  +ROTATE_STEP),  # Yaw+
    "l":     ("move", 5,  -ROTATE_STEP),  # Yaw-

    # === 特殊 ===
    "g":     ("gravity",   None, None),
    "c":     ("gripper",   0,    None),   # 夹爪闭合
    "v":     ("gripper",   -3.14, None),  # 夹爪张开
    "r":     ("home",      None, None),
}


# ---- 运动控制参数 ----
MOTION_TICK_RATE = 100          # Hz, 轨迹生成频率
MOTION_TICK_INTERVAL = 1.0 / MOTION_TICK_RATE
TRANSLATION_ACCEL = 0.1         # m/s², 平移加速度
ROTATION_ACCEL = 0.5            # rad/s², 旋转加速度

# 旋转轴 (axis 3/4/5)
_ROTATION_AXIS = {3, 4, 5}

# ---- 关节限位 (±弧度) ----
# 按需调整，设为 None 表示该关节不检查
JOINT_LIMITS = [
    (-2.97, 2.97),    # 关节1: 底座旋转
    (-2.09, 2.09),    # 关节2: 肩部
    (-2.97, 2.97),    # 关节3: 肘部
    (-2.09, 2.09),    # 关节4: 腕部1
    (-2.97, 2.97),    # 关节5: 腕部2
    (-2.09, 2.09),    # 关节6: 腕部3
]
# 关节限位检查频率: 每 N 个 tick 检查一次 (N=5 → 20Hz)
_JOINT_CHECK_EVERY_N = 5

# 关节名 (用于日志)
_JOINT_NAMES = ["J1_底座", "J2_肩部", "J3_肘部", "J4_腕1", "J5_腕2", "J6_腕3"]


class MotionController:
    """本地平滑轨迹生成器。

    在独立线程中以 MOTION_TICK_RATE Hz 运行，
    实现梯形速度曲线（加速→匀速→减速），
    网络延迟不影响运动平滑度。
    """

    def __init__(self, arm, logger_, xyzrpy: np.ndarray, pose_lock: threading.Lock):
        self._arm = arm
        self._log = logger_
        self._xyzrpy = xyzrpy
        self._lock = pose_lock
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # 当前目标
        self._axis = 0
        self._sign = 1
        self._target_vel = 0.0         # 目标巡航速度 (m/s 或 rad/s)
        self._current_vel = 0.0        # 当前速度
        self._active = False
        self._tick_counter = 0         # 关节检测节流计数
        self._limit_violated = False   # 关节超限标志

    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._tick_loop, daemon=True, name="motion")
        self._thread.start()
        self._log.info("MotionController 已启动 (%d Hz)", MOTION_TICK_RATE)

    def stop(self):
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1)

    def set_target(self, axis: int, sign: int, speed: float):
        """设定移动目标。

        Args:
            axis:  0-5, X/Y/Z/Roll/Pitch/Yaw.
            sign:  +1 或 -1, 方向.
            speed: 速度值 (speed=100 → 0.1 m/s 平移, 0.5 rad/s 旋转).
        """
        # 换算巡航速度
        if axis in _ROTATION_AXIS:
            target = speed / 200.0      # speed=100 → 0.5 rad/s
            accel = ROTATION_ACCEL
        else:
            target = speed / 1000.0     # speed=100 → 0.1 m/s
            accel = TRANSLATION_ACCEL

        self._axis = axis
        self._sign = sign
        self._target_vel = target
        self._accel = accel
        self._active = True
        self._limit_violated = False
        axis_names = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        self._log.info(
            "[Motion] start  |  %s %s  |  巡航速度 %.3f m/s (speed=%d)",
            axis_names[axis], "+" if sign > 0 else "-", target, int(speed)
        )

    def halt(self):
        """触发减速停止（平滑停止，保留减速段）。"""
        self._target_vel = 0.0
        self._log.info("[Motion] halt  |  减速中...")

    def abort(self):
        """立即终止运动（不减速，直接断电式停止）。

        用于 go_home、紧急停止等需要立即切换目标的场景。
        """
        self._target_vel = 0.0
        self._current_vel = 0.0
        self._active = False
        self._log.info("[Motion] abort  |  立即终止")

    def _tick_loop(self):
        """100Hz 主循环：加速/匀速/减速 + 位姿更新。"""
        dt = MOTION_TICK_INTERVAL
        while self._running:
            if self._active:
                self._update_velocity(dt)
                self._apply_step(dt)
            time.sleep(dt)

    def _update_velocity(self, dt: float):
        """向目标速度靠拢（加速或减速）。"""
        target = self._target_vel
        current = self._current_vel
        accel = self._accel * dt

        if current < target:
            self._current_vel = min(current + accel, target)
        elif current > target:
            self._current_vel = max(current - accel, target)

        # 减速到0 → 停止
        if self._target_vel == 0.0 and self._current_vel <= 1e-8:
            self._current_vel = 0.0
            self._active = False
            self._log.info("[Motion] 已停止")

    def _apply_step(self, dt: float):
        """累加位姿并发送给机械臂。"""
        delta = self._current_vel * dt * self._sign
        with self._lock:
            self._xyzrpy[self._axis] += delta
            pose = self._xyzrpy.copy()
        if self._arm is not None:
            try:
                self._arm.set_ee_pose_xyzrpy(xyzrpy=pose)
            except Exception:
                self._log.exception("MotionController: set_ee_pose_xyzrpy 调用失败")
        else:
            self._log.debug("[模拟] set_ee_pose_xyzrpy: %s", pose)
            return

        # 关节限位检测（节流: 每 _JOINT_CHECK_EVERY_N tick 检测一次）
        self._tick_counter += 1
        if self._tick_counter >= _JOINT_CHECK_EVERY_N:
            self._tick_counter = 0
            self._check_joint_limits()

    def _check_joint_limits(self):
        """读取关节位置，任一关节超限则立即终止运动。"""
        try:
            positions = self._arm.get_joint_positions()
        except Exception as e:
            self._log.debug("无法读取关节位置: %s", e)
            return

        if positions is None or len(positions) == 0:
            return

        for i, (pos, limit) in enumerate(zip(positions, JOINT_LIMITS)):
            if limit is None:
                continue
            lo, hi = limit
            if pos < lo or pos > hi:
                joint_name = _JOINT_NAMES[i] if i < len(_JOINT_NAMES) else f"J{i+1}"
                self._log.warning(
                    "[安全] 关节超限! %s = %.3f rad (限位: [%.2f, %.2f]) | 自动终止移动",
                    joint_name, pos, lo, hi
                )
                self._limit_violated = True
                self.abort()
                return


class ArmReceiver:
    """接收端 + 机械臂控制器。

    在标准 Receiver 的基础上增加 cmd 消息处理，实现远程机械臂控制。
    xyzrpy 增量式累积，与 keyboard_control.py 的行为一致。
    """

    def __init__(self, host: str = "", port: int = SERVER_PORT):
        self.host = host
        self.port = port
        self.server_sock: Optional[socket.socket] = None
        self.client_sock: Optional[socket.socket] = None
        self.client_addr: Optional[tuple] = None
        self._running = False
        self._last_status_time = 0.0
        self._last_msg_time = 0.0
        self._recv_count = 0

        # 位姿锁 (MotionController 线程与主线程共享 xyzrpy)
        self._pose_lock = threading.Lock()
        self.xyzrpy = np.zeros(6)

        # 机械臂
        self.arm = None
        self._motion: Optional[MotionController] = None

        if ARM_AVAILABLE:
            arm_config = {"can_port": "can1", "urdf_name": "a5.urdf"}
            self.arm = SingleArm(arm_config)
            logger.info("机械臂已初始化 (can1 / a5.urdf)")
        else:
            self.arm = None
            logger.warning("机械臂未初始化，运行在模拟模式。发送 cmd 指令可验证通信是否正常。")

        self._motion = MotionController(self.arm, logger, self.xyzrpy, self._pose_lock)

    # ================================================================
    # 服务端监听 & 客户端管理
    # ================================================================

    def start_server(self) -> bool:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.host, self.port))
            sock.listen(1)
            sock.settimeout(1.0)
            self.server_sock = sock
            logger.info(f"接收端已在 {self._bind_display()} 上监听")
            return True
        except OSError as e:
            logger.error(f"监听失败: {e}")
            return False

    def _bind_display(self) -> str:
        return f"{self.host or '0.0.0.0'}:{self.port}"

    def accept_client(self) -> bool:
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
        self._motion.abort()  # 客户端断开时立即终止运动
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

    # ================================================================
    # 消息处理
    # ================================================================

    def handle_message(self, msg: dict) -> Optional[dict]:
        """处理一条消息，返回需要发送的响应（或 None）。"""
        msg_type = msg.get("type", "")

        if msg_type == "ping":
            resp = {"type": "pong", "timestamp": time.time()}
            if self._motion._limit_violated:
                resp["limit_violated"] = True
                self._motion._limit_violated = False  # 已上报，清除
            return resp

        elif msg_type == "data":
            payload = msg.get("payload")
            logger.info(f"收到数据: {payload}")
            self._recv_count += 1
            return None

        elif msg_type == "cmd":
            self._handle_cmd(msg)
            return None

        else:
            logger.debug(f"未知消息类型: {msg_type}")
            return None

    # ================================================================
    # 机械臂控制
    # ================================================================

    def _handle_cmd(self, msg: dict):
        """解析 cmd 消息并执行机械臂动作。"""
        raw = msg.get("key")
        if not isinstance(raw, str):
            logger.warning(f"非法 cmd key 类型: {type(raw).__name__}")
            return
        key = raw.strip().lower()
        if not key:
            logger.warning("收到空 cmd key")
            return

        # ---- 平滑运动指令 ----
        if key == "move_start":
            axis = msg.get("axis")
            sign = msg.get("sign")
            speed = msg.get("speed", 100)
            if axis is None or sign is None:
                logger.warning("move_start 缺少 axis 或 sign 参数")
                return
            self._motion.set_target(int(axis), int(sign), float(speed))
            return

        if key == "move_stop":
            self._motion.halt()
            return

        # ---- 传统单键指令 (向后兼容 send_raw) ----
        action = CMD_TABLE.get(key)
        if action is None:
            logger.warning(f"未知控制键: '{key}'")
            return

        action_type, param, delta = action

        # 允许发送端覆盖步长
        custom_step = msg.get("step")
        if custom_step is not None and action_type == "move":
            sign = 1 if delta > 0 else -1
            delta = abs(float(custom_step)) * sign

        if action_type == "move":
            self._move_axis(param, delta, key)
        elif action_type == "gravity":
            self._gravity_compensation()
        elif action_type == "gripper":
            self._set_gripper(param)
        elif action_type == "home":
            self._go_home()
        else:
            logger.warning(f"未知动作类型: '{action_type}' for key '{key}'")

    def _move_axis(self, axis: int, delta: float, key: str):
        """增量式移动指定轴（传统单键模式，与 MotionController 互斥）。"""
        with self._pose_lock:
            self.xyzrpy[axis] += delta
            pose = self.xyzrpy.copy()
        axis_names = ["X", "Y", "Z", "Roll", "Pitch", "Yaw"]
        logger.info(
            f"[CMD] {key} → {axis_names[axis]} {'+' if delta > 0 else '-'}"
            f" | 目标: {pose[axis]:.4f}"
        )
        if self.arm is not None:
            try:
                self.arm.set_ee_pose_xyzrpy(xyzrpy=pose)
            except Exception:
                logger.exception("set_ee_pose_xyzrpy 调用失败")
        else:
            logger.debug(f"[模拟] set_ee_pose_xyzrpy: {pose}")

    def _gravity_compensation(self):
        logger.info("[CMD] g → 重力补偿")
        if self.arm is not None:
            self.arm.gravity_compensation()
        else:
            logger.debug("[模拟] gravity_compensation()")

    def _set_gripper(self, pos: float):
        state = "闭合" if pos == 0 else "张开"
        logger.info(f"[CMD] → 夹爪{state} (pos={pos})")
        if self.arm is not None:
            self.arm.set_gripper_pos(pos)
        else:
            logger.debug(f"[模拟] set_gripper_pos({pos})")

    def _go_home(self):
        logger.info("[CMD] r → 回零")
        self._motion.abort()  # 立即终止运动，防止后续 tick 覆盖 home 位置
        with self._pose_lock:
            self.xyzrpy[:] = 0.0  # 原地清零，保持与 MotionController 共享同一数组
        if self.arm is not None:
            self.arm.go_home()
        else:
            logger.debug("[模拟] go_home()")

    # ================================================================
    # 健康检测
    # ================================================================

    def _print_status(self):
        now = time.time()
        if now - self._last_status_time >= HEARTBEAT_CHECK_INTERVAL:
            self._last_status_time = now
            if self.has_client:
                addr = f"{self.client_addr[0]}:{self.client_addr[1]}"
                with self._pose_lock:
                    pose = self.xyzrpy.copy()
                xyzrpy_str = " ".join([f"{v:.3f}" for v in pose])
                logger.info(
                    f"[健康检测] 状态: 已连接 | 客户端: {addr} | "
                    f"累计收信: {self._recv_count} | 位姿: [{xyzrpy_str}]"
                )
            else:
                logger.info("[健康检测] 状态: 等待发送端连接...")

    # ================================================================
    # 主循环
    # ================================================================

    def run(self):
        if not self.start_server():
            logger.error("无法启动服务端，退出")
            return

        self._motion.start()
        self._running = True

        while self._running:
            if not self.has_client:
                self._print_status()
                self.accept_client()
                continue

            status, msg = recv_message(self.client_sock, timeout=1.0)

            if status == RECV_CLOSED:
                logger.warning("发送端已断开，等待重连...")
                self._close_client()
                continue

            if status == RECV_TIMEOUT:
                idle = time.time() - self._last_msg_time
                if idle > CLIENT_IDLE_TIMEOUT:
                    logger.warning(
                        f"客户端空闲 {idle:.0f}s 超过阈值 {CLIENT_IDLE_TIMEOUT}s，判定断线"
                    )
                    self._close_client()
                    continue
                self._print_status()
                continue

            # RECV_OK
            self._last_msg_time = time.time()
            try:
                response = self.handle_message(msg)
            except Exception:
                logger.exception("消息处理异常: %s", msg)
                response = None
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
        if self._motion:
            self._motion.stop()


# ============================================================
if __name__ == "__main__":
    receiver = ArmReceiver()

    def on_signal(signum, frame):
        logger.info(f"收到信号 {signum}，正在退出...")
        receiver.stop()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    print(f"接收端+机械臂控制启动，监听端口 {SERVER_PORT}")
    print("按 Ctrl+C 退出\n")

    try:
        receiver.run()
    except KeyboardInterrupt:
        pass
    finally:
        receiver.stop()
        print("\n已退出")
        sys.exit(0)
