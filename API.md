# ArmSender API 接口文档

## 概述

`ArmSender` 是运行在 Windows 发送端上的机械臂远程控制库，封装了 TCP 通信、心跳检测、断线重连，对外暴露方向化移动和夹爪控制接口。

## 快速开始

```python
from arm_sender import ArmSender

arm = ArmSender(host="192.168.1.100", port=9527)
arm.connect()                           # 阻塞直到连接成功

arm.move("x+", speed=50, duration=2)    # 前进2秒，5cm/s，自动阻塞等待完成
arm.gripper("open")                     # 张开夹爪
arm.go_home()                           # 回零

arm.disconnect()                        # 断开连接
```

**前提**: 接收端 `receiver_arm.py` 已在 Ubuntu 上启动。

---

## 类: `ArmSender`

### `__init__(host='192.168.1.100', port=9527)`

创建实例，不立即连接。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `host` | `str` | `'192.168.1.100'` | 接收端 IP |
| `port` | `int` | `9527` | 接收端端口 |

```python
arm = ArmSender()                        # 使用默认配置
arm = ArmSender(host="10.0.0.5")         # 自定义 IP
arm = ArmSender(host="10.0.0.5", port=8888)  # 自定义 IP 和端口
```

---

### `connect(timeout=30.0) -> bool`

建立 TCP 连接并启动后台心跳/重连任务。阻塞直到连接成功或超时。

**断线后自动重连**：后台线程持续监控连接状态，断线后自动尝试重连（指数退避，上限 30 秒）。无需手动重连。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `timeout` | `float` | `30.0` | 首次连接最大等待秒数 |

| 返回值 | 说明 |
|--------|------|
| `True` | 连接成功 |
| `False` | 超时未连接 |

---

### `disconnect()`

断开连接并停止所有后台任务（心跳、重连、移动线程）。

---

### `is_connected -> bool` (属性)

只读属性，当前连接是否正常（TCP 已连接且心跳正常）。

```python
if arm.is_connected:
    arm.move("x+")
```

---

## 移动控制

### `move(direction, speed=1.0, duration=0.0, buffer=0.3)`

控制末端沿指定方向定速移动。

**实现原理**: 发送端只发 `move_start`/`move_stop` 两条消息，接收端 `MotionController` 在本地以 100Hz 独立生成平滑梯形速度曲线（加速→匀速→减速），网络延迟不影响运动平滑度。`speed=100` → 巡航速度 0.1 m/s（平移）/ 0.5 rad/s（旋转）。

**阻塞行为**: 当 `duration > 0` 时，方法会阻塞直到 `duration + buffer` 时间过去，确保机械臂执行完毕后再返回，**无需手动 `time.sleep()`**。当 `duration = 0` 时立即返回，机械臂持续移动直到调用 `stop()`。

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `direction` | `str` | (必填) | 移动方向，见下方方向表 |
| `speed` | `float` | `1.0` | 速度值。speed=1 → ~1 mm/s, speed=100 → ~10 cm/s（原默认速度） |
| `duration` | `float` | `0.0` | 持续时间(秒)。`>0` 阻塞等待完成，`=0` 持续移动直到 `stop()` |
| `buffer` | `float` | `0.3` | 运动结束后的缓冲时间(秒)，允许机械臂稳定到位 |

**方向取值**:

#### 平移 (Translation)

| direction | 对应按键 | 运动方向 | 基准速度 |
|-----------|---------|---------|---------|
| `'x+'` | `w` | X 轴正方向 (前进) | 1 mm/s ~ 20 cm/s |
| `'x-'` | `s` | X 轴负方向 (后退) | 1 mm/s ~ 20 cm/s |
| `'y+'` | `a` | Y 轴正方向 (左移) | 1 mm/s ~ 20 cm/s |
| `'y-'` | `d` | Y 轴负方向 (右移) | 1 mm/s ~ 20 cm/s |
| `'z+'` | `u` | Z 轴正方向 (上升) | 1 mm/s ~ 20 cm/s |
| `'z-'` | `o` | Z 轴负方向 (下降) | 1 mm/s ~ 20 cm/s |

#### 旋转 (Rotation)

| direction | 对应按键 | 运动方向 | 基准速度 |
|-----------|---------|---------|---------|
| `'roll+'` | `n` | Roll 正方向 | 0.05 ~ 1.0 rad/s |
| `'roll-'` | `m` | Roll 负方向 | 0.05 ~ 1.0 rad/s |
| `'pitch+'` | `k` | Pitch 正方向 | 0.05 ~ 1.0 rad/s |
| `'pitch-'` | `i` | Pitch 负方向 | 0.05 ~ 1.0 rad/s |
| `'yaw+'` | `j` | Yaw 正方向 | 0.05 ~ 1.0 rad/s |
| `'yaw-'` | `l` | Yaw 负方向 | 0.05 ~ 1.0 rad/s |

**使用示例**:

```python
# 前进 2 秒，默认速度 (10cm/s)，阻塞直到完成
arm.move("x+", speed=100, duration=2.0)

# 左移，半速 (5cm/s)，持续移动（不自动停，立即返回）
arm.move("y+", speed=50)
time.sleep(1.5)
arm.stop()

# 上升，慢速 (2cm/s)，1 秒，阻塞直到完成
arm.move("z+", speed=20, duration=1.0)

# 旋转 yaw 正方向，默认速度 (0.5rad/s)，0.5 秒
arm.move("yaw+", speed=100, duration=0.5)

# 微调: 超低速小幅移动 (阻塞直到完成)
arm.move("x+", speed=1, duration=0.2)
```

**速度换算参考**:

| speed | 平移实际速度 | 旋转实际速度 |
|-------|------------|------------|
| 1 | 1 mm/s | 0.005 rad/s |
| 10 | 1 cm/s | 0.05 rad/s |
| 25 | 2.5 cm/s | 0.125 rad/s |
| 50 | 5 cm/s | 0.25 rad/s |
| 100 | 10 cm/s | 0.5 rad/s |
| 200 | 20 cm/s | 1.0 rad/s |

---

### `stop()`

停止当前正在执行的移动（如有）。无正在进行的移动时调用无效果。

```python
arm.move("y+", speed=50)      # 开始持续移动 (5cm/s)
time.sleep(1.5)
arm.stop()                    # 停止
```

---

## 夹爪控制

### `gripper(action)`

控制夹爪开闭。

| 参数 | 类型 | 说明 |
|------|------|------|
| `action` | `str` | `'open'` 张开, `'close'` 闭合 |

```python
arm.gripper("close")    # 闭合夹爪
time.sleep(0.5)
arm.gripper("open")     # 张开夹爪
```

---

## 特殊指令

### `go_home()`

机械臂复位到原点。等效于 keyboard_control 按 `r` 键。

```python
arm.go_home()
```

### `gravity_compensation()`

启用重力补偿。等效于 keyboard_control 按 `g` 键。

```python
arm.gravity_compensation()
```

### `send_raw(key)`

发送原始键盘指令，直接对应 keyboard_control 的按键。一般情况优先使用 `move()` / `gripper()` / `go_home()`，此方法用于需要精确控制单个步进的场景。

| 参数 | 类型 | 说明 |
|------|------|------|
| `key` | `str` | 按键字符，如 `'w'`, `'a'`, `'c'`, `'v'`, `'r'` 等 |

```python
arm.send_raw("w")   # X+ 移动一个步进 (0.002m)
arm.send_raw("c")   # 夹爪闭合
arm.send_raw("g")   # 重力补偿
```

### `raw_sender` (属性)

获取底层 `Sender` 实例，用于需要直接操作 TCP 连接的高级场景。
`Sender` 类已内嵌于 `arm_sender.py`，无需额外导入。

```python
raw = arm.raw_sender
raw.send_data("custom payload")
raw.send_cmd("w")              # 原始键盘指令
```

---

## 完整示例

```python
import time
from arm_sender import ArmSender

def main():
    arm = ArmSender(host="192.168.1.100", port=9527)

    if not arm.connect(timeout=15):
        print("连接失败")
        return

    print("连接成功，开始控制...")

    # 夹取操作序列
    arm.go_home()                              # 回零（瞬时指令，需短暂等待）
    time.sleep(1)

    arm.move("z+", speed=50, duration=1.0)     # 上升 1 秒 (5cm/s)
    arm.move("x+", speed=50, duration=2.0)     # 前进 2 秒 (5cm/s)
    arm.move("z-", speed=30, duration=1.0)     # 慢速下降 1 秒 (3cm/s)

    arm.gripper("close")                       # 闭合夹爪
    time.sleep(0.5)                            # 夹爪需要等待

    arm.move("z+", speed=50, duration=1.0)     # 抬起
    arm.move("x-", speed=50, duration=2.0)     # 后退

    arm.gripper("open")                       # 张开夹爪

    arm.go_home()
    arm.disconnect()
    print("完成")

if __name__ == "__main__":
    main()
```

---

## 注意事项

1. **先启动接收端**：在调用 `connect()` 前，Ubuntu 上需先运行 `receiver_arm.py`。
2. **持续移动必须 stop**：`move(direction, duration=0)` 会持续移动直到调用 `stop()`，忘记调用会导致机械臂一直运动。
3. **断线自动恢复**：网络中断后后台自动重连，恢复后 `move()` 等调用自动生效，无需手动重连。
4. **关节超限自动保护**：接收端 MotionController 以 20Hz 检测关节位置，任一关节超限立即终止运动并回传警告，发送端 `move()` 提前返回进入下一条指令。限位值在 `receiver_arm.py` 的 `JOINT_LIMITS` 中配置。
5. **同一时刻只能单轴运动**：`move()` 会自动停止上一个方向的移动，不支持同时多轴。需要切换方向直接调用新的 `move()` 即可。
6. **arm_sender.py 自包含**：`Sender` 类已内嵌，无需单独导入 `sender.py`。从外部只需 `from arm_sender import ArmSender`。
