# 双机远程机械臂控制系统

Windows（发送端）←→ Ubuntu（接收端+机械臂）通过有线网线直连通信，支持断线重连、健康检测、关节超限保护。

## 项目结构

```
├── README.md
├── API.md                  # ArmSender 接口文档
└── src/
    ├── config.py           # 共享配置（IP、端口、心跳等）
    ├── network_utils.py    # 公共模块（消息帧、心跳管理、日志）
    ├── sender.py           # 发送端 —— 键盘控制模式（可独立运行）
    ├── arm_sender.py       # 发送端 —— API 模式（自包含，含 Sender 类）
    ├── receiver.py         # 接收端 —— 纯通信测试
    ├── receiver_arm.py     # 接收端 —— 通信 + 机械臂控制（MotionController）
    └── keyboard_control.py # 本地键盘控制参考（Curses 界面）
```

## 依赖

- Python >= 3.7
- numpy（接收端）
- bimanual 机械臂库（接收端，仅核心代码已移植）

## 快速开始
### 前置条件：机械臂配置
**step1:正确连接电源线+数据传输线（type-C数据线连接机械臂--ubuntu主机）+网线连接（ubuntu设备--windows设备）**
**step2:开启机械臂CAN总线**
打开终端
```
ctrl+alt+T
```
在终端中输入下面的指令
```
cd A5/ARX_CAN
./arx_can1
```
看到连接成功字样证明连接成功
**step3:进入A5文件夹执行指定指令**
在终端中输入下面的指令
```
cd ..
source ./setup.sh
cd src
python3 receiver_arm.py # 同方式一的接收端配置
```

### 方式一：API 控制（推荐）

**接收端 (Ubuntu)**:
```bash
cd project/src
python3 receiver_arm.py
```

**发送端 (Windows)**:
```python
from arm_sender import ArmSender

arm = ArmSender(host="192.168.1.100")
arm.connect()

arm.move("x+", speed=100, duration=2.0)   # 前进 2 秒，10cm/s
arm.move("z-", speed=30, duration=1.0)    # 下降 1 秒，3cm/s
arm.gripper("close")                       # 闭合夹爪
arm.go_home()                              # 回零

arm.disconnect()
```

> 详细接口说明见 [API.md](API.md)

### 方式二：键盘控制

**接收端 (Ubuntu)**:
```bash
python3 receiver_arm.py
```

**发送端 (Windows)**:
```powershell
cd src
python sender.py
```

按下按键即发送对应指令（无需回车）：

| 按键 | 动作 | 按键 | 动作 |
|------|------|------|------|
| `w`/`s` | X轴 前进/后退 | `a`/`d` | Y轴 左移/右移 |
| `u`/`o` | Z轴 上升/下降 | 方向键 | 平移 / Y轴 |
| `j`/`l` | Yaw± | `n`/`m` | Roll± |
| `k`/`i` | Pitch± | `c`/`v` | 夹爪 闭合/张开 |
| `g` | 重力补偿 | `r` | 回零 |
| `q` | 退出 | `Tab` | 查看状态 |

---

## 硬件连接与网络配置

### 第一步：硬件连接

用**网线**将两台设备的以太网口直连。

### 第二步：配置静态 IP

#### Ubuntu（接收端）

```bash
# 查看有线网卡名称
ip link show | grep -E "^[0-9]+: (en|eth)" | cut -d: -f2 | xargs

# 设置静态 IP（将 enp3s0 替换为实际网卡名）
sudo nmcli con mod enp3s0 ipv4.addresses 192.168.1.100/24
sudo nmcli con mod enp3s0 ipv4.method manual
sudo nmcli con up enp3s0

# 验证
ip -br addr show | grep 192.168
```

#### Windows（发送端）

管理员 PowerShell：
```powershell
# 查看网卡名称
netsh interface ip show config

# 设置静态 IP（将 "以太网" 替换为实际网卡名）
netsh interface ip set address "以太网" static 192.168.1.200 255.255.255.0
```

#### 验证连通性

```powershell
# Windows → Ubuntu
ping 192.168.1.100
```

```bash
# Ubuntu → Windows（需先开放 Windows 防火墙）
ping 192.168.1.200
```

如果 Ubuntu ping 不通 Windows，在 Windows 管理员 PowerShell 执行：
```powershell
netsh advfirewall firewall add rule name="Allow ICMPv4" protocol=icmpv4:8,any dir=in action=allow
```

### 第三步：配置

编辑 `src/config.py`：
```python
SERVER_HOST = "192.168.1.100"   # 接收端 IP
SERVER_PORT = 9527               # 通信端口
HEARTBEAT_INTERVAL = 5           # 心跳间隔（秒）
HEARTBEAT_MAX_FAILURES = 3       # 连续失败 N 次判定断线
RECONNECT_BASE_DELAY = 1         # 首次重连等待（秒）
RECONNECT_MAX_DELAY = 30         # 重连等待上限（秒）
RECONNECT_BACKOFF = 2.0          # 退避倍数
```

### 第四步：传输代码到 Ubuntu

将整个项目目录拷贝到 Ubuntu（U 盘、scp 等），两端内容一致。

### 第五步：启动

**必须先启动接收端，再启动发送端。**

---

## 断线重连

1. 拔掉网线 → 发送端心跳超时，自动断开并尝试重连（指数退避）
2. 插回网线 → 发送端重连成功，接收端自动接受新连接
3. 接收端空闲超时（默认 20s 无消息）也会释放旧连接等待重连

## 健康检测

- 两端每 5 秒打印连接状态及位姿信息（可在 `config.py` 调整）
- 所有日志写入 `communication.log`

## 关节超限保护

接收端 MotionController 以 20Hz 检测关节位置。任一关节超过 `JOINT_LIMITS` 限位时：
1. 接收端立即终止运动
2. 通过心跳 PONG 回传超限警告
3. 发送端 `move()` 提前返回，进入下一条指令

限位值在 `receiver_arm.py` 的 `JOINT_LIMITS` 中配置（默认 6 关节 ±2~3 rad）。

## 速度参考

| speed | 平移 | 旋转 |
|-------|------|------|
| 1 | 1 mm/s | 0.005 rad/s |
| 50 | 5 cm/s | 0.25 rad/s |
| 100 | 10 cm/s | 0.5 rad/s |
| 200 | 20 cm/s | 1.0 rad/s |

> speed 值越大越快。`arm.move("x+", speed=100)`

## 配置参数说明

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `SERVER_HOST` | `192.168.1.100` | 接收端 IP |
| `SERVER_PORT` | `9527` | 通信端口 |
| `HEARTBEAT_INTERVAL` | `5` | 心跳 PING 间隔（秒） |
| `HEARTBEAT_TIMEOUT` | `3` | 等待 PONG 超时（秒） |
| `HEARTBEAT_MAX_FAILURES` | `3` | 连续失败 N 次判定断线 |
| `HEARTBEAT_CHECK_INTERVAL` | `5` | 健康检测打印间隔（秒） |
| `RECONNECT_BASE_DELAY` | `1` | 首次重连等待（秒） |
| `RECONNECT_MAX_DELAY` | `30` | 重连等待上限（秒） |
| `RECONNECT_BACKOFF` | `2.0` | 退避倍数 |
| `CLIENT_IDLE_TIMEOUT` | `20` | 接收端空闲超时（秒） |
| `MOTION_TICK_RATE` | `100` | 运动轨迹生成频率（Hz） |
| `TRANSLATION_ACCEL` | `0.1` | 平移加速度（m/s²） |
| `ROTATION_ACCEL` | `0.5` | 旋转加速度（rad/s²） |

## 常见问题

**Q: 发送端一直显示"连接失败"？**

A: 检查：
1. 接收端是否已先启动
2. 两端 IP 在同一网段（`192.168.1.x`）
3. Windows ping 通 Ubuntu
4. Ubuntu 防火墙放行：`sudo ufw allow 9527`

**Q: 心跳一直失败？**

A: 增大 `HEARTBEAT_TIMEOUT` / `HEARTBEAT_MAX_FAILURES`，或检查网线接触。

**Q: bimanual 库导入失败？**

A: `receiver_arm.py` 会自动检测，未安装时降级为模拟模式（日志输出动作，网络通信正常）。确认 `bimanual/` 目录在 `receiver_arm.py` 所在目录的父级或同级路径下。

**Q: 如何修改端口？**

A: 编辑 `src/config.py` 中的 `SERVER_PORT`，两端保持一致。

**Q: 机械臂速度太快/太慢？**

A: 调整 `move()` 的 `speed` 参数。`speed=100` 为默认速度（10cm/s），`speed=1` 为极慢（1mm/s）。
