# 单片机 ↔ Jetson Nano 通信协议规范

> 项目: 电赛小车 (STM32F407 + ThreadX) ↔ Jetson Nano + 轮趣 N10 LiDAR
> 用途: Jetson 跑 LiDAR SLAM + 路径规划, 通过 UART 串口指挥 STM32 底盘运动,
>       实现功能 1 (走出场地)、功能 2 (避开静态障碍)、功能 3 (避开移动障碍).
> 版本: v1.1 - 2026-05 (S 帧移除超声波字段)

---

## 1. 系统总览

```
+--------------------------+         UART3              +-------------------+
|  Jetson Nano             |   PB10 (TX) → Jetson RX    |  STM32F407        |
|                          |   PB11 (RX) ← Jetson TX    |                   |
|  - 轮趣 N10 LiDAR (网口) |   460800 baud, 8N1         |  - 双轮差速底盘   |
|  - 路径规划 (SLAM/DWA)   |◄─────── ASCII 行 ────────► |  - PID 速度环     |
|  - 决策大脑              |                            |  - 编码器里程     |
+--------------------------+                            |  (超声波已停用)   |
                                                        +-------------------+
                                                        | key1/2/3 (启动) |
                                                        | key4   (急停)   |
                                                        | 蜂鸣器 (完成提示)|
                                                        +-------------------+
```

**职责分工:**

| 模块 | 单片机 (MCU) | Jetson |
|---|---|---|
| 电机闭环速度控制 | ✓ | — |
| 编码器里程 | ✓ (上报) | — (消费) |
| 超声波 | (硬件已停用, 不上报) | — (全用 LiDAR) |
| LiDAR | — | ✓ |
| SLAM / 建图 | — | ✓ |
| 路径规划 | — | ✓ |
| 避障算法 | — | ✓ |
| 按键检测 | ✓ | — |
| 状态机 / 模式管理 | ✓ | — (协助) |
| 蜂鸣器 | ✓ | (Jetson 可触发) |

---

## 2. 硬件连接

### UART3 接线

| STM32 引脚 | 信号 | 接到 Jetson |
|:---:|:---:|:---:|
| PB10 | UART3_TX (MCU 发) | Jetson RX |
| PB11 | UART3_RX (MCU 收) | Jetson TX |
| GND  | 地  | Jetson GND (共地必须!) |

⚠️ Jetson Nano 的 UART 是 **3.3V TTL**, 直连 STM32 即可, 不需要电平转换.

### 参数

- Baud rate: **460800**
- Data: 8 bit
- Parity: None
- Stop: 1 bit
- Flow control: None

### Jetson 侧设备名

Jetson Nano 的串口通常在:
- `/dev/ttyTHS1`  (40-pin GPIO 上的 UART)
- 或 `/dev/ttyUSB0` 如果走 USB 转 TTL

---

## 3. 模式状态机

### 状态定义

```
┌──────┐  key1   ┌──────────┐
│ IDLE ├────────►│ AUTO_F1  │
│      │  key2   ├──────────┤
│      ├────────►│ AUTO_F2  │
│      │  key3   ├──────────┤
│      ├────────►│ AUTO_F3  │
└───┬──┘         └─────┬────┘
    ▲                  │ FN_DONE
    │                  │ (Jetson 发)
    └──────────────────┘
    +
    ▲ key4 (任何状态)  → 紧急停车 + 回 IDLE
```

| 模式 ID | 名字 | 含义 |
|:---:|:---:|---|
| 0 | IDLE | 默认空闲. motor_test 可调试. 监听 key1/2/3. |
| 1 | AUTO_F1 | 功能 1 运行中. Jetson 控制底盘. |
| 2 | AUTO_F2 | 功能 2 运行中. |
| 3 | AUTO_F3 | 功能 3 运行中. |

### 转换规则

| 来源状态 | 触发 | 目标状态 | MCU 副作用 |
|---|---|---|---|
| 上电 | — | IDLE | 发 `READY` |
| IDLE | key1 按下 | AUTO_F1 | 编码器清零, 发 `BTN 1` |
| IDLE | key2 按下 | AUTO_F2 | 编码器清零, 发 `BTN 2` |
| IDLE | key3 按下 | AUTO_F3 | 编码器清零, 发 `BTN 3` |
| AUTO_FN | 收到 `FN_DONE` | IDLE | 停车, 蜂鸣 3 秒, 发 `OK` |
| AUTO_FN | key4 按下 | IDLE | **立即停车**, 发 `ESTOP` |
| AUTO_FN | 500ms 没收到指令 | (保持 AUTO_FN) | 停电机, 发 `WDT_TIMEOUT` (单次) |
| AUTO_FN | 收到任何指令 | (保持 AUTO_FN) | 重置看门狗计时 |
| AUTO_FN | key1/2/3 按下 | **忽略** | (无副作用) |
| IDLE | key4 按下 | (保持 IDLE) | (无副作用,安全冗余) |

### motor_test 调试模式 (g_test.mode)

- **只在 IDLE 模式下生效**
- AUTO_FN 期间, 即使 Live Watch 修改 g_test.mode 也被忽略
- 用于 dev 阶段单独验证电机/蜂鸣器硬件, 不影响生产逻辑

---

## 4. 按键交互

| 按键 | 引脚 | 功能 | 生效条件 |
|:---:|:---:|---|---|
| key1 | PE13 | 启动功能 1 | 仅 IDLE |
| key2 | PE11 | 启动功能 2 | 仅 IDLE |
| key3 | PE7  | 启动功能 3 | 仅 IDLE |
| key4 | PB0  | 紧急停车 + 回 IDLE | **任何模式** |

- 防抖: ~20ms (软件)
- 触发边沿: 按下 (active low, 上拉)
- 长按: 不区分, 按下即触发一次

---

## 5. 协议格式

### 编码

- **纯 ASCII**, 行式协议
- 一条命令 / 一条消息 = 一行
- 结束符: `\n` (0x0A). 也接受 `\r\n`
- 字段分隔: 空格 (一个或多个)
- 单行最大长度: 128 字节
- 大小写: 命令大小写不敏感, 但建议大写

### 数值约定

- **不用浮点**, 全部整数 (避免 atof 解析麻烦 + 跨平台问题)
- 速度: mm/s (整数)
- 角速度: mrad/s (毫弧度/秒)
- 距离: mm (整数)
- 角度: mrad (毫弧度)
- 时间: ms (整数)

**单位换算速查:**
- 90° = π/2 rad = **1571 mrad**
- 180° = π rad = **3142 mrad**
- 360° = 2π rad = **6283 mrad**
- 1 rad/s = 1000 mrad/s

### 坐标系约定 (ROS 风格)

- **+X = 车头前方**
- +Y = 车头左方
- +Z = 上 (车体上方)
- 角速度 +ω = 从上往下看**逆时针** = 车头向左偏

### 响应

每条 Jetson → MCU 命令, MCU 必回一行响应:

- 成功: `OK\n` 或 `OK <data>\n`
- 失败: `ERR <code> [<message>]\n`

阻塞式命令 (MOVE/ROT) 在动作完成后才返回 OK.

---

## 6. Jetson → MCU 指令清单

### 6.1 `PING` — 心跳

```
> PING
< OK
```

- 用途: 喂看门狗, 测试连接
- 任何模式可发
- 不影响电机状态

### 6.2 `V <v_mm_s> <w_mrad_s>` — 连续速度控制 ⭐ (最常用)

```
> V 200 0           # 前进 200mm/s, 不转
> V 0 1571          # 原地左转 90°/s
> V 100 500         # 前进 100mm/s 同时左偏
> V -150 0          # 后退 150mm/s
< OK
```

- **仅 AUTO_FN 有效** (IDLE 返回 ERR 3 WRONG_MODE)
- v_mm_s: 线速度 (mm/s), 范围 ±500 (超出自动钳位)
- w_mrad_s: 角速度 (mrad/s), 范围 ±3000 (≈ ±3 rad/s ≈ ±172°/s)
- 后发覆盖先发, 立即生效
- 喂看门狗
- 推荐 Jetson 发送频率: 20Hz (每 50ms)

**底盘内部转换** (用于参考, 别在 Jetson 端重复算):
```
v_left_mps  = v - w × WHEELBASE/2
v_right_mps = v + w × WHEELBASE/2
WHEELBASE = 115 mm, WHEEL_DIA = 65 mm
v_left_rpm = v_left_mps × 60 / (π × WHEEL_DIA)
```

### 6.3 `MOVE <distance_mm>` — 走指定距离

```
> MOVE 500          # 前进 500mm, 完成后才返回 OK
> MOVE -200         # 后退 200mm
< OK 500            # (几秒后, 实际走了的距离)
```

- 仅 AUTO_FN 有效
- 阻塞式: 用编码器闭环跟踪行进距离, 走完才返回
- 内部固定 100 mm/s 速度
- 若期间收到 STOP 或新指令, 立即中断, 返回 `OK <actual_traveled>` 或 `ERR 5 TIMEOUT`
- 看门狗在 MOVE 期间持续被 MCU 内部刷新

### 6.4 `ROT <angle_mrad>` — 原地旋转

```
> ROT 1571          # 左转 90° (CCW)
> ROT -3142         # 右转 180° (CW)
< OK 1571
```

- 仅 AUTO_FN 有效
- 阻塞式
- 内部用左右轮等速反向跑, 编码器算累计弧长 → 推出旋转角
- 精度: 大约 ±5° (因为是纯里程,无 LiDAR/IMU 反馈)
- Jetson 推荐用法: 发 ROT → 用 LiDAR scan 验证实际角度 → 必要时补一次 ROT
- 注意: 因为没有 IMU, 高速旋转下编码器误差累积, 单次别超过 ±π/2 (1571 mrad)

### 6.5 `STOP` — 立即停车

```
> STOP
< OK
```

- 任何模式都可发
- 立即把左右轮目标 RPM 设为 0
- **不改变模式状态** (AUTO_FN → AUTO_FN, 但电机停)
- 用于 Jetson 算法主动暂停

### 6.6 `FN_DONE` — 功能完成 ⭐

```
> FN_DONE
< OK
```

- Jetson 检测到"到达出口"后发
- MCU 收到后:
  1. 停车
  2. 蜂鸣 3 秒 (异步, 不阻塞)
  3. 回到 IDLE
  4. 发 `OK`
- 用户拿车放回入口, 按下一个按键开始下一个功能

### 6.7 `BUZZ <ms>` — 蜂鸣指定毫秒

```
> BUZZ 500
< OK
```

- 任何模式可发
- 非阻塞 (后台蜂鸣器线程处理)
- 用途: Jetson 用音频提示用户 (比如检测到障碍、转角、特殊事件)

### 6.8 `Q` — 立即查询一次状态

```
> Q
< S 12345 1500 1480 100 99 1 0
```

- 立即触发一次 S 行 (格式见 7.1)
- 用于调试. 正常用 50Hz 周期推送即可.

### 6.9 `RESET_ODOM` — 清零编码器累计

```
> RESET_ODOM
< OK
```

- 把 `enc_l` 和 `enc_r` 清零
- 仅 AUTO_FN 有效 (IDLE 进入 AUTO_FN 时 MCU 已自动清零, 不需要 Jetson 再调)

---

## 7. MCU → Jetson 消息清单

### 7.1 周期状态 S (50Hz, 每 20ms)

```
S <ts_ms> <enc_l> <enc_r> <rpm_l> <rpm_r> <mode> <estop>
```

⚠️ **v1.1 改动**: 超声波三个字段已移除 (全功能改用 LiDAR 实现).

| 字段 | 类型 | 单位 | 说明 |
|---|---|---|---|
| ts_ms | uint32 | ms | MCU 启动后毫秒数 |
| enc_l | int32 | pulses | **物理左轮**累计编码器脉冲 (728/转) |
| enc_r | int32 | pulses | **物理右轮**累计编码器脉冲 |
| rpm_l | int16 | RPM | 当前左轮转速 |
| rpm_r | int16 | RPM | 当前右轮转速 |
| mode  | uint8 | — | 0=IDLE, 1=AUTO_F1, 2=AUTO_F2, 3=AUTO_F3 |
| estop | uint8 | — | 0=正常, 1=刚触发紧急停车 |

**Jetson 用这个做什么:**
- enc_l/enc_r → 计算瞬时里程 (deg/wheel) → 累积位姿估计 (作为 LiDAR SLAM 的 odom 输入)
- rpm_l/rpm_r → 检查指令是否被跟踪
- mode → 知道 MCU 处于什么状态
- estop → 检测异常事件

**编码器换算到距离:**
```
distance_mm = enc × π × WHEEL_DIA / PPR
            = enc × π × 65 / 728
            = enc × 0.2804 mm
```

### 7.2 事件消息 (异步)

#### READY

```
READY
```

- MCU 启动完成, 所有线程跑起来
- Jetson 收到这个之前不要发指令

#### BTN <n>

```
BTN 1
BTN 2
BTN 3
```

- 用户按 key1/2/3 → MCU 进入 AUTO_FN → 立即发这条
- Jetson 收到后启动对应功能的算法

#### ESTOP

```
ESTOP
```

- 用户按 key4 → MCU 紧急停车 + 回 IDLE
- Jetson 收到后停止发指令, 回到等待 BTN 的状态

#### WDT_TIMEOUT

```
WDT_TIMEOUT
```

- AUTO_FN 期间 500ms 没收到任何指令
- MCU 已停电机, 但**保持模式**
- 一次性事件, 不重复发
- Jetson 收到说明自己掉线了, 应该尽快恢复发 V

### 7.3 命令响应

```
OK
OK <data>
ERR <code> <message>
```

成功响应可以带数据 (例如 `MOVE` 完成后返回实际走了多少 mm).

---

## 8. 错误码

| 码 | 名字 | 含义 |
|:---:|:---:|---|
| 1 | BAD_CMD | 不认识的指令 |
| 2 | BAD_ARG | 参数数量/格式错 |
| 3 | WRONG_MODE | 当前模式不允许 (例: V 在 IDLE) |
| 4 | OUT_OF_RANGE | 参数越界 (大多数会自动钳位, 这个码留作硬件相关) |
| 5 | TIMEOUT | 阻塞式命令 (MOVE/ROT) 超时 |
| 6 | BUSY | MCU 正在执行阻塞命令, 拒绝新的阻塞命令 |

---

## 9. 典型时序

### 9.1 完整功能 2 (避静态障碍) 执行流程

```
[上电]
MCU → READY

[用户放车到入口, 按 key2]
MCU → BTN 2
       (内部: 编码器清零, 模式 IDLE→AUTO_F2)

[Jetson 收到 BTN 2, 启动 F2 算法]
Jetson → V 100 0          (开始直走)
MCU    → OK
Jetson → V 100 0
MCU    → S 1020 36 36 100 100 -1 250 80 2 0    (50Hz 持续)
MCU    → S 1040 71 71 100 100 -1 245 78 2 0
...

[Jetson 看到前方障碍, 决定绕]
Jetson → V 100 800         (前进同时左偏)
MCU    → OK
...

[Jetson 通过 LiDAR 看到出口墙的豁口, 准备转出]
Jetson → V 80 -1200        (减速 + 右转)
...

[过了豁口, Jetson 判断已经在场外]
Jetson → FN_DONE
MCU    → OK
       (内部: 停车, 蜂鸣 3 秒, 模式 AUTO_F2 → IDLE)
       (后台 3 秒蜂鸣运行)

[3 秒后, 用户来拿车, 再放入口]
[按 key1 → 重复上面流程]
```

### 9.2 Watchdog 超时恢复

```
[Jetson 正常运行]
Jetson → V 100 0    每 50ms
MCU    → OK

[Jetson 程序卡了 / Wi-Fi 断了 / SLAM 卡顿]
(无指令)
...

[500ms 后]
MCU    → WDT_TIMEOUT
       (内部: 左右轮 RPM 设 0, 车停, 模式不变)

[Jetson 恢复]
Jetson → V 100 0
MCU    → OK              (看门狗复位, 继续正常)
```

### 9.3 紧急停车

```
[AUTO_F1 运行中, 用户发现车要撞东西, 按 key4]

MCU    → ESTOP
       (内部: 立即停车, 模式 AUTO_F1 → IDLE)

[Jetson 收到]
       (Jetson 停止发指令, 回到 idle 状态)

[用户处理完, 按 key1 重新开始]
MCU    → BTN 1
[流程继续]
```

---

## 10. Python 示例代码 (Jetson 侧)

```python
"""
Jetson Nano 端简易底盘驱动
用法:
    drv = ChassisDriver()
    # 在另一个线程跑你的导航算法, 设置 drv.target_v / drv.target_w
"""
import serial
import threading
import time
import re

class ChassisDriver:
    STATE_PATTERN = re.compile(
        r'^S (\d+) (-?\d+) (-?\d+) (-?\d+) (-?\d+) (\d+) (\d+)$'
    )

    def __init__(self, port='/dev/ttyTHS1', baud=460800):
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.state = {
            't_ms': 0, 'enc_l': 0, 'enc_r': 0,
            'rpm_l': 0, 'rpm_r': 0,
            'mode': 0, 'estop': 0,
        }
        self.ready = False
        self.on_button = None     # callback: on_button(fn_num)
        self.on_estop  = None     # callback: on_estop()
        self.running = True

        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b''
        while self.running:
            data = self.ser.read(256)
            if data:
                buf += data
                while b'\n' in buf:
                    line, buf = buf.split(b'\n', 1)
                    self._handle(line.decode('ascii', errors='ignore').strip())

    def _handle(self, line):
        if not line:
            return
        m = self.STATE_PATTERN.match(line)
        if m:
            keys = ['t_ms','enc_l','enc_r','rpm_l','rpm_r','mode','estop']
            self.state = {k: int(m.group(i+1)) for i, k in enumerate(keys)}
            return
        if line == 'READY':
            self.ready = True
            print('[MCU] ready')
        elif line.startswith('BTN'):
            fn = int(line.split()[1])
            print(f'[MCU] button {fn} pressed')
            if self.on_button: self.on_button(fn)
        elif line == 'ESTOP':
            print('[MCU] estop!')
            if self.on_estop: self.on_estop()
        elif line == 'WDT_TIMEOUT':
            print('[MCU] watchdog! reconnect now')
        elif line.startswith('OK') or line.startswith('ERR'):
            pass    # response, optionally route to a future/callback
        else:
            print(f'[MCU] unknown: {line}')

    # ---- 常用 API ----
    def set_velocity(self, v_mm_s, w_mrad_s):
        """连续控制, 主要用这个 (20Hz 调)"""
        v = max(-500, min(500, int(v_mm_s)))
        w = max(-3000, min(3000, int(w_mrad_s)))
        self.ser.write(f'V {v} {w}\n'.encode())

    def move_distance(self, mm):
        self.ser.write(f'MOVE {int(mm)}\n'.encode())

    def rotate(self, mrad):
        self.ser.write(f'ROT {int(mrad)}\n'.encode())

    def stop(self):
        self.ser.write(b'STOP\n')

    def function_done(self):
        """到出口了, 通知 MCU 鸣笛并结束"""
        self.ser.write(b'FN_DONE\n')

    def ping(self):
        self.ser.write(b'PING\n')

# ---- 用法 ----
if __name__ == '__main__':
    drv = ChassisDriver()
    while not drv.ready:
        time.sleep(0.05)

    def on_btn(fn):
        # 这里启动对应功能的算法
        if fn == 1:
            run_function_1(drv)
        elif fn == 2:
            run_function_2(drv)
        elif fn == 3:
            run_function_3(drv)

    drv.on_button = on_btn
    while True:
        time.sleep(1)
```

---

## 11. 安全 & 约束

### 11.1 速度限制 (MCU 端强制)

- |v| ≤ 500 mm/s
- |w| ≤ 3000 mrad/s (≈ 3 rad/s ≈ 172°/s)
- 超出钳位到上限, **不返回错误**

### 11.2 加速度

- MCU 端**不限制加速度**
- Jetson 端建议自己做 ramp (突变速度可能造成轮子打滑)

### 11.3 Watchdog

- AUTO_FN 期间, MCU 内部 500ms 计时器
- 任何 Jetson → MCU 指令 (包括 PING) 都会重置
- 计时器到期: 停电机 + 发 `WDT_TIMEOUT` (单次), 模式保留
- Jetson 重新发指令立即恢复

### 11.4 紧急停车 (key4)

- 硬件按键, 始终优先
- 任何模式, 包括 MCU 软件 bug 时都生效
- 触发后: 立即停电机 + 模式回 IDLE + 发 `ESTOP`

### 11.5 编码器累计溢出

- int32, ~21 亿脉冲
- 0.28mm/脉冲 → ~600 km 才溢出
- 单次比赛绝不会超过, 可忽略

---

## 12. 当前 MCU 实现状态

### 已实现 (本规范前已完成)

- ✓ 电机 PID 闭环 (`bsp/motor.c`)
  - 双轮 PID, 已调参 kp=0.7, ki=0.2
  - 编码器 728 pulses/rev (已校准)
  - REVERSE 标志已设对
- ⚠️ 超声波 (`bsp/ultrasonic.c`)
  - **驱动代码保留**, 但**已从 S 遥测帧移除**, 全功能改用 LiDAR
  - Ultrasonic_Thread 仍然在跑 (10Hz), 不影响主逻辑, 后续可考虑彻底移除
- ✓ 蜂鸣器 (`bsp/buzzer.c`)
  - 软件 2kHz 方波驱动无源蜂鸣器
- ✓ motor_test 调试框架 (`user.app/motor_test.c`)
  - mode 0-11, 用于硬件验证
  - 启动后将受新增的"仅 IDLE 时生效"约束
- ✓ 按键引脚配置 (`Core/Inc/main.h`)
  - key1=PE13, key2=PE11, key3=PE7, key4=PB0

### 待实现 

1. **修 chassis.c LEFT/RIGHT 标签反转**
   - 现状: 代码 MOTOR_LEFT enum = 物理右轮 (历史遗留)
   - 修法: 在 chassis.c 加 `WHEEL_PHYS_LEFT = MOTOR_RIGHT` 别名
   - 文件: `bsp/chassis.{c,h}`
   - 同时改 WHEELBASE 从 0.12 → 0.115 m

2. **新建 chassis 模式仲裁层**
   - 全局 `g_chassis_mode` 变量 (IDLE / AUTO_F1/F2/F3)
   - motor_test 检查它, 非 IDLE 时跳过
   - 文件: `bsp/chassis_mode.{c,h}` (新建)

3. **新建按键管理 (`bsp/button.{c,h}`)**
   - 20ms 防抖, 检测下降沿
   - key1/2/3 触发 IDLE → AUTO_FN 转换 + 发 BTN 事件
   - key4 触发任何模式 → IDLE + 发 ESTOP

4. **新建 UART3 ASCII 协议层 (`bsp/jetson_uart.{c,h}`)**
   - HAL_UART_Receive_IT 中断接收 + 行缓冲
   - 解析 V / MOVE / ROT / STOP / PING / FN_DONE / Q / BUZZ / RESET_ODOM
   - 调用 chassis API 执行
   - 喂看门狗
   - 应答 OK / ERR

5. **遥测发送线程 (50Hz)**
   - 在 `user.app/jetson_telemetry.c` 或合并到 jetson_uart
   - 每 20ms 拼一行 S 发出去

6. **Watchdog 实现**
   - 在 jetson_uart 里, 计时器 + 状态
   - 触发时设置电机为 0

7. **MOVE / ROT 实现**
   - 用编码器累计判定完成
   - 阻塞当前 UART 解析线程直到完成
   - 期间能被 STOP / 新指令打断

8. **CubeMX**: USART3 引脚 PB10/PB11 配置 460800 (你确认: 现在还没配!)
   - 如果你之前没配, 我们在新对话里配
   - 或者你自己用 CubeMX 加一下, 我们直接用

### 文件结构展望

```
bsp/
├── motor.c, motor.h            ✓ 已有
├── chassis.c, chassis.h        ✓ 已有, 待修 swap + WHEELBASE
├── chassis_mode.c, .h          ★ 新建
├── ultrasonic.c, ultrasonic.h  ✓ 已有
├── buzzer.c, buzzer.h          ✓ 已有
├── button.c, button.h          ★ 新建
├── jetson_uart.c, .h           ★ 新建 (含协议解析 + 看门狗 + 遥测)
└── ...

user.app/
├── debug_print.c, .h           ✓ 已有 (USART2 CSV 调试, 可选保留)
├── motor_test.c, .h            ✓ 已有, 调整为仅 IDLE 时生效
└── ...
```

---

## 13. 设计决策 (FAQ)

**Q: 为什么用 ASCII 不用二进制?**
A: 调试时直接接串口看就行, Python 解析也简单. 460800 baud 带宽够, 性能不是瓶颈.

**Q: 为什么用整数 mm/s 不用 float?**
A: float 在串口传输需要 sprintf/atof, 跨平台浮点表示偶有差异. 整数零歧义.

**Q: 为什么没有 IMU?**
A: 车速只 30cm/s, LiDAR 10Hz + 编码器里程 + scan matching 足够定位. 加 IMU 收益不大.

**Q: 为什么是 50Hz 遥测 / 20Hz 控制?**
A: 50Hz 给 Jetson 足够时间做里程估计 (即使丢一两帧也无所谓). 20Hz 控制对差速车足够(典型 ROS 跑 10Hz 都行).

**Q: Jetson 怎么知道车的"实际朝向"?**
A: 编码器算累计里程 + LiDAR scan matching 修正. MCU 不上报朝向, Jetson 自己算.

**Q: 蜂鸣 3 秒能改吗?**
A: 写在 MCU 的 FN_DONE 处理里, 改一个常量即可. 或者 Jetson 发 `BUZZ 3000` 自己控也行 (但 FN_DONE 内置 3 秒蜂鸣是规范, 别去掉).

**Q: 如果 Jetson 想中途取消功能怎么办?**
A: 发 STOP (停电机但保留 AUTO_FN 模式), 或者请用户按 key4 (回 IDLE). 协议没设计 "ABORT" 命令, 因为用户介入更安全.

**Q: 超声波数据现在在哪?**
A: v1.1 起 S 帧不再带超声波字段. 全功能改用 LiDAR 实现, 单片机不再上报超声波.

---

## 14. 修改记录

- v1.0 (2026-05): 初版, 含全部 9 条指令 + 4 类事件 + 状态机 + Python 示例.
- v1.1 (2026-05): **S 帧移除 us_r / us_f / us_l 三个超声波字段**. 超声波硬件停用, 全功能改用 LiDAR. 其他指令和事件不变.

---

*本规范是单片机和 Jetson 双方都必须遵守的契约. 修改请同时更新两端代码 + 此文档.*
