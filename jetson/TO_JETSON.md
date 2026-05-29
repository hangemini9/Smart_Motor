# 致 Jetson 端开发者 (含 AI 协作者) 的对接文档

> **如果你是被叫来帮 Jetson 端写代码的 AI**,这份文档是你需要的**全部**信息.
> 单片机端(STM32)已经写好了,作为一个**黑盒底盘**通过串口接受你的指令.
> 你这边要做的是: **读 LiDAR + 路径规划 + 决策 + 发指令**.
>
> 项目: 电赛智能小车 (国赛级)
> 单片机: STM32F407 + ThreadX RTOS (已开发完, 不需要你管内部实现)
> 上位机: Jetson Nano + 轮趣 N10 LiDAR (网口版)
> 通信: USART 串口, ASCII 行协议
> 版本: v1.0 - 2026-05

---

## 1. 你要做什么 — 任务总览

小车要在一个**矩形场地**内自主从入口走到出口, 并完成 3 个功能:

| 功能 | 任务 | 你的算法重点 |
|---|---|---|
| **F1** | 场地内**无障碍**, 从入口走到出口 | SLAM 建图 + A*/直线路径跟踪, 基本能跑通就行 |
| **F2** | 场地内有**静态立方体障碍**(随机摆放) | SLAM + 全局路径规划 (A*/RRT) 绕开静态障碍 |
| **F3** | 场地内有**移动立方体障碍**(5~20 cm/s, 仅水平或竖直运动) | DWA / TEB / VFH 动态避障 + 障碍速度估计 |

**人机交互流程**(每个功能独立, 用户按按钮触发):

```
1. 用户把车放在入口外, 朝向场地内
2. 用户按 key1 / key2 / key3 选择要执行的功能
3. 你的代码从 串口 收到 "BTN 1" / "BTN 2" / "BTN 3" 事件
4. 你的代码启动对应算法, 持续发速度指令操控小车
5. 你的代码用 LiDAR 判断到达出口, 发 "FN_DONE\n"
6. 单片机自动停车 + 蜂鸣 3 秒 + 回到 IDLE
7. 用户拿车放回入口, 按下一个按键, 循环
```

### 场地参数

```
   ┌───────────────────────┐
   │                       │
   │   ← exit (随机位置, 30cm 宽)
   │                       │
   │       180 cm          │  210 cm
   │                       │
   │                       │
   └─────────┬─────────────┘
             │
           entrance (30cm 宽)
```

- 场地: **180 cm × 210 cm** 矩形, 周围墙 ~20 cm 高 (LiDAR 看得到)
- 入口: 30 cm 宽豁口, **位置固定**, 在长边 (180cm 边) 下方
- 出口: 30 cm 宽豁口, **位置随机**, 在长边 (180cm 边) 上方
- 障碍 (F2/F3): 立方体, 具体尺寸约 15-20 cm
- F3 障碍移动速度: 5~20 cm/s, 仅水平或竖直方向 (单方向, 不会拐弯)

### 车体参数

- 尺寸: ~15 cm 宽 × 25 cm 长 (差速两轮 + 万向轮)
- 轮直径: 65 mm
- 轮距: 115 mm
- 最大线速度: 500 mm/s (硬件限速), 推荐巡航 ~200 mm/s
- 最大角速度: 3 rad/s (硬件限速), 推荐巡航 ~1 rad/s

---

## 2. 硬件连接

### Jetson Nano ↔ STM32

| Jetson Nano | STM32 | 说明 |
|---|---|---|
| UART TX | PB10 (STM32 USART3_RX) | 你发命令给单片机 |
| UART RX | PB11 (STM32 USART3_TX) | 单片机发状态给你 |
| GND     | GND                    | 必须共地 |

⚠️ **3.3V TTL 直连**, 不需要电平转换器. Jetson 的 UART 引脚电平就是 3.3V.

### 串口设备名 (Jetson 侧)

- **`/dev/ttyTHS1`** — Jetson Nano 40-pin GPIO 上的硬件 UART (第 8/10 脚)
- 或 `/dev/ttyUSB0` — 如果你用 USB-TTL 转换器接

### 串口参数

```
波特率: 460800
数据位: 8
校验:   None
停止位: 1
流控:   None
```

Python 配置:
```python
serial.Serial('/dev/ttyTHS1', 460800, timeout=0.1)
```

### LiDAR (轮趣 N10 网口版)

- 通过**以太网**连接 Jetson, 与 STM32 完全无关
- 你自己处理 LiDAR 数据,单片机不参与
- **默认 IP 通常是 192.168.x.x**, 用厂商 SDK 收点云
- ~10 Hz 扫描频率, 360° 视野

---

## 3. 协议格式

### 编码

- **纯 ASCII**, 行式协议
- 一条消息 / 一条命令 = 一行
- **结束符: `\n` (0x0A)** — 你必须发, 单片机也会发
- 字段分隔: **空格** (一个或多个)
- 单行最大: 128 字节
- 大小写: 命令大小写不敏感, 建议大写

### 数值约定 — **全部用整数**

为了避免 atof 麻烦, 全部用整数表示:

| 量 | 单位 | 例 |
|---|---|---|
| 线速度 | **mm/s** | 200 = 0.2 m/s |
| 角速度 | **mrad/s** (毫弧度/秒) | 1571 = π/2 rad/s ≈ 90°/s |
| 距离 | **mm** | 500 = 0.5 m |
| 角度 | **mrad** | 1571 = 90° |
| 时间 | **ms** | 3000 = 3 秒 |
| 超声波距离 | **cm** (整数) | 25 = 25 cm |

**速查:**
- 90° = **1571 mrad**, 180° = **3142 mrad**, 360° = **6283 mrad**
- 1 rad/s = 1000 mrad/s
- 1 cm/s = 10 mm/s

### 坐标系 (ROS 标准) 

- **+X = 车头前方**
- **+Y = 车头左方**
- **+Z = 上**
- 角速度 +ω = 顶视图**逆时针**旋转 = 车头向**左**偏

发 `V 200 1000`:车前进 0.2 m/s 同时左转 1 rad/s → 走一条向左弯的弧.

### 响应

你每发一条命令, 单片机**必回一行**:

- 成功: `OK\n` 或 `OK <data>\n`
- 失败: `ERR <code> <message>\n`

---

## 4. 你能发的指令 (Jetson → MCU)

### 4.1 `V <v_mm_s> <w_mrad_s>` ⭐ 最常用

**连续速度控制**. 这是你 99% 时间在发的指令.

```
> V 200 0           # 前进 0.2 m/s
> V 0 1571          # 原地左转 90°/s
> V 100 500         # 前进 0.1 m/s 同时左偏
> V -150 0          # 后退 0.15 m/s
< OK
```

- **仅 `AUTO_FN` 模式有效** (IDLE 时发会回 `ERR 3 WRONG_MODE`)
- 范围: |v| ≤ 500, |w| ≤ 3000 (超出自动钳位, 不报错)
- 后发覆盖先发, 立即生效
- **会重置看门狗计时**

**建议发送频率: 20 Hz** (每 50 ms 一条). 太慢车会一顿一顿, 太快没意义.

### 4.2 `MOVE <distance_mm>` 走指定距离

**阻塞式**: 单片机用编码器闭环走完才返回 OK.

```
> MOVE 500          # 前进 500 mm
< (等几秒)
< OK 500            # 实际走了多少 mm (可能略有偏差)

> MOVE -200         # 后退 200 mm
< OK -200
```

- 仅 AUTO_FN 有效
- 内部固定 100 mm/s 速度
- 如果你期间发 V / STOP / 另一个 MOVE / ROT, 当前 MOVE **立即终止**, 返回 `OK <已走距离>`
- 超时返回 `ERR 5 TIMEOUT`

**适用场景:** 进入豁口后"再走 5 cm 确认出场地"这种**短距离精确移动**.
**不适用:** 走 1 米这种长距离, 改用 V 连续控制更灵活.

### 4.3 `ROT <angle_mrad>` 原地旋转

**阻塞式**, 编码器闭环.

```
> ROT 1571          # 左转 90° (CCW)
< OK 1571

> ROT -3142         # 右转 180° (CW)
< OK -3142
```

- 仅 AUTO_FN 有效
- 内部用左右轮反向等速跑, 编码器累计弧长换算角度
- **精度 ±5°** (纯里程, 无 IMU 修正)
- 推荐用法: **发 ROT → 用 LiDAR 看墙的角度验证 → 必要时补一次小角度 ROT**
- 单次别超过 ±π (3142 mrad), 太大误差累积

### 4.4 `STOP` 立即停车

```
> STOP
< OK
```

- 任何模式都可发
- 立即把左右轮 RPM 设为 0
- **不改变模式状态** (AUTO_FN 还是 AUTO_FN, 只是停了)
- 用于你的算法主动暂停 (例如重新规划路径前)

### 4.5 `FN_DONE` ⭐ 功能完成

**重要!** 你判断"到达出口"后**必须**发这个.

```
> FN_DONE
< OK
```

单片机收到后:
1. 立即停车
2. 启动**蜂鸣 3 秒** (非阻塞)
3. 回到 IDLE 模式 (等下一个按键)

如果你不发 FN_DONE, 即使车已经到出口外, 单片机也会**继续等你发指令**.

### 4.6 `PING` 心跳

```
> PING
< OK
```

- 任何模式可发
- 不影响电机, 只**喂看门狗**
- 用于: 你的算法在思考(SLAM/规划), 一时没有新速度指令时, 发 PING 防止看门狗触发

### 4.7 `Q` 立即查状态

```
> Q
< S 12345 1500 1480 100 99 25 80 15 1 0
```

立即触发一次 S 行 (格式见 §5.1). 正常 50 Hz 周期推送已经够用, 这个一般只在调试时用.

### 4.8 `BUZZ <ms>` 蜂鸣 (附加功能)

```
> BUZZ 500
< OK
```

让单片机蜂鸣指定毫秒数. 用途:**音频提示**, 比如检测到障碍时叫一下, 或者每次重新规划路径时提示一下.

非阻塞, 立即返回 OK, 蜂鸣由后台线程处理.

### 4.9 `RESET_ODOM` 清零编码器

```
> RESET_ODOM
< OK
```

把 enc_l, enc_r 清零. **进入 AUTO_FN 时单片机已经自动清零**, 你不需要主动调.除非你想在算法中段重新建立里程基准.

---

## 5. 你会收到的消息 (MCU → Jetson)

### 5.1 周期状态 `S` ⭐ (50 Hz, 每 20 ms)

```
S <ts_ms> <enc_l> <enc_r> <rpm_l> <rpm_r> <us_r> <us_f> <us_l> <mode> <estop>
```

| 字段 | 范围 | 含义 |
|---|---|---|
| `ts_ms` | uint32 | MCU 启动后毫秒 |
| `enc_l` | int32 | **物理左轮**累计编码器脉冲, **728 脉冲 = 1 圈** |
| `enc_r` | int32 | **物理右轮**累计编码器脉冲 |
| `rpm_l` | int16 | 当前左轮转速 |
| `rpm_r` | int16 | 当前右轮转速 |
| `us_r`  | int16 | 右侧超声波 (cm), **-1 = 无效** |
| `us_f`  | int16 | 前方超声波 (cm), -1 = 无效 |
| `us_l`  | int16 | 左侧超声波 (cm), -1 = 无效 |
| `mode`  | 0/1/2/3 | 0=IDLE, 1=AUTO_F1, 2=AUTO_F2, 3=AUTO_F3 |
| `estop` | 0/1 | 1 = 刚触发紧急停车 (一次性) |

所有超声波模块均已经放弃，通讯格式需要改正

**你用这个做什么:**

- `enc_l`/`enc_r` → 算**轮式里程**, 作为 SLAM 滤波器的 odom 输入
- `rpm_l`/`rpm_r` → 验证你发的速度指令是否被跟踪 (调试用)
- `us_*` → **辅助避障**(主要还是看 LiDAR), 可作为短距离防撞冗余
- `mode` → 状态机判断 (例如确认进入了 AUTO_F1)
- `estop` → 检测异常事件

**编码器换算公式:**

```python
# 单轮走过距离
PULSE_TO_MM = 3.14159 * 65 / 728     # ≈ 0.2804 mm/pulse
distance_left_mm  = enc_l * PULSE_TO_MM
distance_right_mm = enc_r * PULSE_TO_MM

# 车体前进距离 (mm)
forward_mm = (enc_l + enc_r) * PULSE_TO_MM / 2

# 车体累计偏航角 (rad)
# (右轮多走的部分 / 轮距 = 旋转角)
WHEELBASE_MM = 115
yaw_rad = (enc_r - enc_l) * PULSE_TO_MM / WHEELBASE_MM
```

这就是你算 odom 的全部数学.

### 5.2 异步事件

#### `READY`

```
READY
```

- 单片机启动完成, 所有线程跑起来了
- 你**收到这个之前不要发任何指令**
- 启动后 ~200ms 出现一次

#### `BTN <n>` ⭐ 触发功能

```
BTN 1
BTN 2
BTN 3
```

- **用户按下了 key1/2/3** → 单片机进入 AUTO_FN
- 你收到这个**立即启动对应功能的算法**, 开始发速度指令

#### `ESTOP`

```
ESTOP
```

- 用户按了 key4 紧急停车
- 单片机已停车 + 回到 IDLE
- 你**应该停止发指令**, 回到 idle 等待 BTN

#### `WDT_TIMEOUT`

```
WDT_TIMEOUT
```

- AUTO_FN 期间, 500ms 没收到你任何指令
- 单片机**自动停了电机**, 但模式没变 (还在 AUTO_FN)
- 你恢复发指令立即继续工作
- 一次性事件, 不会重复发

### 5.3 命令响应

```
OK
OK 500
ERR 1 BAD_CMD
ERR 3 WRONG_MODE
```

每条命令都对应一行响应 (除了 V 这种快指令也回 OK, 不要漏读).

---

## 6. 错误码

| 码 | 名 | 何时出现 |
|:---:|:---:|---|
| 1 | BAD_CMD | 命令拼错 |
| 2 | BAD_ARG | 参数数量/格式错 |
| 3 | WRONG_MODE | IDLE 状态发了 V/MOVE/ROT/RESET_ODOM 这种"要在 AUTO_FN 才能用"的 |
| 4 | OUT_OF_RANGE | (大多数自动钳位, 不报这个) |
| 5 | TIMEOUT | MOVE / ROT 超时未完成 |

---

## 7. 你的代码生命周期 (状态机)

```
┌─────────────────────────────────────────┐
│ IDLE  (等待用户按键)                     │
│  - 不发任何指令, 或只发 PING 保持连接    │
│  - 监听 BTN N 事件                       │
└────────────┬────────────────────────────┘
             │ 收到 BTN N
             ▼
┌─────────────────────────────────────────┐
│ AUTO_FN  (Jetson 主导)                   │
│  - 持续读 LiDAR, 跑算法                  │
│  - 20 Hz 发 V 指令                       │
│  - 必要时插 MOVE / ROT 做精确移动        │
│  - 用 S 行做里程估计                     │
│  - 必须 500ms 内有指令 (V 或 PING)       │
└────────────┬────────────────────────────┘
             │ 检测到达出口
             ▼
┌─────────────────────────────────────────┐
│ 发 FN_DONE                              │
│  - 单片机停车 + 蜂鸣 3s + 回 IDLE        │
│  - 你也回 IDLE 等下一次 BTN              │
└─────────────────────────────────────────┘
```

**关键纪律:**
1. 在 IDLE 阶段**绝对不要发 V** — 会回 ERR 3
2. 在 AUTO_FN 阶段**每 500ms 内必须有指令** — 否则看门狗触发
3. 你判断完成就发 FN_DONE, **不要忘记发**, 否则单片机不知道你完成了

---

## 8. ⚠️ 看门狗 (必读)

AUTO_FN 期间, 单片机内部有一个 **500 ms 看门狗**:
- 任何 Jetson → MCU 命令(包括 PING)都会重置它
- 500 ms 没指令 → 单片机**自动把电机停了** + 发 `WDT_TIMEOUT` 给你
- **模式不变**, 你重新发 V 立即恢复

为什么有这个: 防止 Jetson 程序卡死 / 重启时, 车失控乱跑.

**你的应对:**
- 如果算法在思考 (SLAM 处理一帧 LiDAR, 规划路径, 等等), 思考期间也要**定期发 PING** (例如每 100 ms 一次)
- 如果思考可能超过 500 ms, 先发 STOP 让车停, 然后再思考

---

## 9. 推荐 Jetson 端架构

### 9.1 线程模型

```
┌─────────────────────────────────────────┐
│ Thread 1: 串口管理 (后台)               │
│  - 持续从 UART 收行                     │
│  - 解析 S / BTN / ESTOP / OK / ERR      │
│  - 更新共享 state 字典                  │
│  - 触发回调 (on_button, on_estop)       │
└─────────────────────────────────────────┘
┌─────────────────────────────────────────┐
│ Thread 2: LiDAR 接收 (后台)             │
│  - 从 N10 网口收点云                    │
│  - 写入共享 latest_scan 变量             │
└─────────────────────────────────────────┘
┌─────────────────────────────────────────┐
│ Thread 3: 主控制循环 (20 Hz)            │
│  - 读 state + scan                      │
│  - 跑 SLAM / 规划 / DWA                 │
│  - 发 V <v> <w>                         │
└─────────────────────────────────────────┘
```

### 9.2 算法栈建议

| 层 | 选择 |
|---|---|
| **SLAM** | BreezySLAM (轻量, 容易上手) / hector_slam (ROS) / Cartographer (重) |
| **占用栅格** | 自己维护 cell-based 50×50 cm 分辨率 1cm 的栅格也够 |
| **全局路径规划** (F1/F2) | A* / Theta* |
| **局部避障** (F3) | **DWA (Dynamic Window Approach)** ⭐ 强烈推荐 |
| **路径跟踪** | Pure Pursuit / PID 横向 |

**DWA 关键参数 (适配你的小车):**

- v_max = 250 mm/s (留余量, 别用 500)
- v_min = -100 mm/s (允许小幅倒退)
- w_max = 1500 mrad/s
- 加速度限制: 自己 ramp, 单片机不限
- 预测时间: 1~2 秒
- 障碍代价 / 速度代价 / 朝向代价权重: 实测调

**F3 移动障碍特殊处理:**
- 障碍速度 5~20 cm/s, 仅水平/竖直运动
- 在每帧 LiDAR 里检测障碍位置, 比较相邻帧 → 估算速度向量
- 在 DWA 里把障碍预测到未来 1-2 秒的位置, 当作"扫过区"避开

---

## 10. Python 代码模板 (可直接用作起点)

```python
"""
Jetson Nano 端小车控制框架
依赖: pyserial
用法:
    python main.py
"""
import serial
import threading
import time
import re
from collections import deque

# ============== 1. 串口管理类 ==============

class ChassisLink:
    """与 STM32 单片机的串口通信封装."""

    STATE_RE = re.compile(
        r'^S (\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+) '
        r'(-?\d+) (-?\d+) (-?\d+) (\d+) (\d+)$'
    )

    def __init__(self, port='/dev/ttyTHS1', baud=460800):
        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.state = {
            'ts_ms': 0, 'enc_l': 0, 'enc_r': 0,
            'rpm_l': 0, 'rpm_r': 0,
            'us_r': -1, 'us_f': -1, 'us_l': -1,
            'mode': 0, 'estop': 0,
        }
        self.ready = False
        self.last_response = deque(maxlen=10)

        # 用户回调
        self.on_button = None      # signature: (fn: int) -> None
        self.on_estop = None       # signature: () -> None
        self.on_wdt_timeout = None # signature: () -> None

        self._running = True
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx_thread.start()

    # --- RX 线程 ---
    def _rx_loop(self):
        buf = b''
        while self._running:
            data = self.ser.read(256)
            if data:
                buf += data
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    self._handle(line.decode('ascii', errors='ignore').strip())

    def _handle(self, line):
        if not line:
            return
        m = self.STATE_RE.match(line)
        if m:
            keys = ['ts_ms','enc_l','enc_r','rpm_l','rpm_r',
                    'us_r','us_f','us_l','mode','estop']
            self.state = {k: int(m.group(i+1)) for i, k in enumerate(keys)}
            return
        if line == 'READY':
            self.ready = True
            print('[MCU] READY')
        elif line.startswith('BTN '):
            fn = int(line.split()[1])
            print(f'[MCU] BTN {fn}')
            if self.on_button:
                self.on_button(fn)
        elif line == 'ESTOP':
            print('[MCU] ESTOP')
            if self.on_estop:
                self.on_estop()
        elif line == 'WDT_TIMEOUT':
            print('[MCU] WDT_TIMEOUT — 你掉线了!')
            if self.on_wdt_timeout:
                self.on_wdt_timeout()
        elif line.startswith('OK') or line.startswith('ERR'):
            self.last_response.append(line)
        else:
            print(f'[MCU] unhandled: {line}')

    # --- 发指令 ---
    def _send(self, cmd):
        if not cmd.endswith('\n'):
            cmd += '\n'
        self.ser.write(cmd.encode('ascii'))

    def set_velocity(self, v_mm_s, w_mrad_s):
        """主用. 推荐 20 Hz 发."""
        v = max(-500, min(500, int(v_mm_s)))
        w = max(-3000, min(3000, int(w_mrad_s)))
        self._send(f'V {v} {w}')

    def move(self, dist_mm):
        """阻塞式. 走完才有 OK 返回, 你需要等 last_response."""
        self._send(f'MOVE {int(dist_mm)}')

    def rotate(self, angle_mrad):
        """阻塞式."""
        self._send(f'ROT {int(angle_mrad)}')

    def stop(self):
        self._send('STOP')

    def function_done(self):
        """到出口了, 通知车子鸣笛并结束."""
        self._send('FN_DONE')

    def ping(self):
        """喂看门狗. 思考期间也要定期发."""
        self._send('PING')

    def buzz(self, ms):
        self._send(f'BUZZ {int(ms)}')

    def reset_odom(self):
        self._send('RESET_ODOM')

    # --- 便捷计算 ---
    PULSE_TO_MM = 3.14159 * 65.0 / 728.0
    WHEELBASE_MM = 115.0

    def get_odom_mm(self):
        """累计前进 (mm)"""
        s = self.state
        return (s['enc_l'] + s['enc_r']) * self.PULSE_TO_MM / 2

    def get_yaw_rad(self):
        """累计偏航 (rad), CCW 为正"""
        s = self.state
        return (s['enc_r'] - s['enc_l']) * self.PULSE_TO_MM / self.WHEELBASE_MM


# ============== 2. 你的功能算法 (3 个占位) ==============

def run_function_1(link: ChassisLink):
    """F1: 无障碍, 入口走到出口."""
    print('Running F1: navigate to exit')
    # 你的代码:
    # while not 到达出口:
    #     scan = get_latest_lidar_scan()
    #     v, w = simple_planner(scan, get_pose())
    #     link.set_velocity(v, w)
    #     time.sleep(0.05)
    # link.function_done()
    raise NotImplementedError

def run_function_2(link: ChassisLink):
    """F2: 静态立方体避障."""
    print('Running F2: avoid static cubes')
    # 你的代码: SLAM + A* + Pure Pursuit
    raise NotImplementedError

def run_function_3(link: ChassisLink):
    """F3: 移动立方体避障 (用 DWA)."""
    print('Running F3: avoid moving cubes')
    # 你的代码: SLAM + DWA + 速度估计
    raise NotImplementedError


# ============== 3. 主入口 ==============

def main():
    link = ChassisLink('/dev/ttyTHS1', 460800)

    # 等单片机准备好
    print('Waiting for MCU READY...')
    while not link.ready:
        time.sleep(0.05)
    print('Connected.')

    # 测试连接
    link.ping()

    # 按键回调: 启动对应功能
    def on_btn(fn):
        try:
            if   fn == 1: run_function_1(link)
            elif fn == 2: run_function_2(link)
            elif fn == 3: run_function_3(link)
        except Exception as e:
            print(f'Function {fn} crashed: {e}')
            link.stop()

    def on_estop():
        # 紧急停车后用户可能要重启, 不做特殊处理
        pass

    link.on_button = on_btn
    link.on_estop = on_estop

    # 闲置时定期发 PING 保持连接 (虽然 IDLE 不需要看门狗, 但保留连接 健康检查)
    while True:
        time.sleep(2.0)
        link.ping()


if __name__ == '__main__':
    main()
```

---

## 11. 调试技巧 (新手必看)

### 11.1 在不开车的情况下测试串口

直接用 Linux 串口工具:

```bash
# 终端 1: 看单片机发什么
cat /dev/ttyTHS1 -

# 终端 2: 手动发命令 (注意要发 \n)
echo -ne 'PING\n' > /dev/ttyTHS1
```

或者用 Python:
```python
import serial
s = serial.Serial('/dev/ttyTHS1', 460800, timeout=1)
s.write(b'PING\n')
print(s.readline())   # 应该返回 'OK\n'
```

如果连 PING/OK 都通不了, 检查:
- 串口设备名对不对
- 波特率对不对
- TX/RX 是否接反了 (常见错误)
- GND 是否共地

### 11.2 验证按键事件

不需要算法, 写个最小循环:
```python
link = ChassisLink()
link.on_button = lambda fn: print(f'Got BTN {fn}')
while True: time.sleep(1)
```
然后按 key1/2/3, 看终端是否打印 "Got BTN 1" 之类.

### 11.3 验证速度指令

```python
# 进 AUTO_F1
input('按 key1 然后回车')
# 你应该看到 [MCU] BTN 1

# 试着让车前进 2 秒然后停
link.set_velocity(150, 0)
time.sleep(2)
link.set_velocity(0, 0)

# 看 odom
print('走了 mm:', link.get_odom_mm())
# 应该接近 300 mm
```

如果车不动:
- 看 `link.state['mode']`, 应该是 1 (AUTO_F1)
- 看 `link.last_response`, 应该是 'OK'

### 11.4 模拟 LiDAR 缺失时的开发

如果 LiDAR 还没接好, 你的 F1/F2/F3 函数可以用**编码器 + 超声波**先实现一个简化版:
- 用 us_f (前方超声) 判断"撞墙了, 该转弯"
- 用 odom 估计走了多远
- 这能跑通基本流程, 再接 LiDAR 替换 us_* 部分

---

## 12. 常见坑 (踩过的雷)

| 现象 | 原因 | 解决 |
|---|---|---|
| 发 V 收到 `ERR 3 WRONG_MODE` | 还在 IDLE 没进 AUTO_FN | 等 BTN 事件再发 V |
| 突然收到 `WDT_TIMEOUT` | 你算法卡了 500+ ms 没发指令 | 在长算法里穿插 `link.ping()` |
| `OK` 收不到 | 没读 `\n`, 或者你 read 太快没等到 | 增加 timeout 或异步收 |
| 车走得方向反 | mode 字段没看, 在 IDLE 发了 V 然后又进 AUTO_FN | 严格按状态机做 |
| 编码器读出来一直涨, 反向走也涨 | enc_l/r 是有符号的, 后退会减少, 检查你的解析是 int 不是 uint | 用 `int(...)` 而不是 `abs(...)` |
| ROT 90° 实际转了 80° | 编码器漂移, 没 IMU 矫正 | 转完用 LiDAR 看墙角度补一次 |
| MOVE 500 实际走了 530 | 减速段编码器还在惯性走 | 你的算法别依赖 MOVE 精度, 用 V + 自己判断到达 |

---

## 13. 速查 / 常量表

```
# 单片机参数
WHEEL_DIA_MM     = 65
WHEELBASE_MM     = 115
ENCODER_PPR      = 728            # 输出轴一圈
PULSE_TO_MM      = π × 65 / 728   ≈ 0.2804 mm

# 协议
BAUD             = 460800
LINE_END         = '\n'
MAX_LINE_LEN     = 128

# 速度上限 (单片机硬限)
V_MAX            = 500   mm/s
W_MAX            = 3000  mrad/s

# 看门狗
WATCHDOG_MS      = 500

# 遥测频率
TELEMETRY_HZ     = 50    (每 20ms)

# 角度换算
90°  = 1571 mrad
180° = 3142 mrad
360° = 6283 mrad

# 距离换算
1 个编码器脉冲 ≈ 0.28 mm
100 mm 行进 ≈ 357 脉冲
1 圈输出轴 = 728 脉冲 = π × 65 mm ≈ 204 mm
```

---

## 14. 终极清单 — 你交付时必须能做到的事

- [ ] 串口收到 `READY` 后正常运行
- [ ] 收到 `BTN 1/2/3` 后立刻启动对应功能算法
- [ ] AUTO_FN 期间 20 Hz 发 V 指令 (或 PING 保活)
- [ ] 用 S 行的 enc_l / enc_r 算 odom, 配合 LiDAR 估计位姿
- [ ] 检测到达出口后发 `FN_DONE`
- [ ] 收到 `ESTOP` 后立刻停止你的算法, 回 idle 等下一个 BTN
- [ ] 收到 `WDT_TIMEOUT` 后**不要慌**, 立即恢复发指令即可
- [ ] 处理 `OK` / `ERR` 响应 (至少不要崩)
- [ ] 算法异常 / crash 时, **保证 link.stop() 被调用** (try/finally)

---

**祝顺利!** 单片机端**绝不会主动修改**这个接口, 所以你可以放心按本文开发. 如果发现接口有不合理之处或想加新指令, 联系单片机端组员讨论.

###### — 单片机端
