# Smart Motor

全国大学生电子设计竞赛小车项目代码仓库。仓库同时包含 STM32F407 底盘控制工程和 Jetson Nano 上位机工程，用于激光雷达感知、路径规划和差速底盘控制。

## 项目结构

```text
Smart_Motor/
  mcu_chassis/   # STM32F407 + ThreadX 底盘固件
  jetson/        # Jetson Nano 上位机代码
```

## 系统分工

- `mcu_chassis/` 负责电机 PWM/方向输出、编码器测速、速度闭环 PID、按键状态机、蜂鸣器、急停，以及和 Jetson 的 UART 协议。
- `jetson/` 负责轮趣 N10 网口激光雷达数据处理、环境感知、DWA/路径规划、功能 1/2/3 的决策，以及通过串口发送底盘速度指令。

## 当前硬件接口

### 底盘电机驱动

当前按 L298N/H 桥驱动方式接线，PWM 接使能脚，GPIO 接方向脚。

| 物理轮 | 驱动通道 | STM32 引脚 | 功能 |
|---|---|---|---|
| 右轮 | ENA | PC6 / TIM8_CH1 | 右轮 PWM |
| 右轮 | IN1 | PD14 | 右轮方向 1 |
| 右轮 | IN2 | PA4 | 右轮方向 2 |
| 左轮 | ENB | PC7 / TIM8_CH2 | 左轮 PWM |
| 左轮 | IN3 | PD15 | 左轮方向 1 |
| 左轮 | IN4 | PC4 | 左轮方向 2 |

### 编码器

| 物理轮 | 编码器 | STM32 定时器/引脚 |
|---|---|---|
| 右轮 | Encoder 1 | TIM3, PA6 / PA7 |
| 左轮 | Encoder 2 | TIM2, PA1 / PA5 |

### Jetson 串口

| 信号 | STM32 | Jetson |
|---|---|---|
| MCU TX | PB10 / USART3_TX | Jetson RX |
| MCU RX | PB11 / USART3_RX | Jetson TX |
| GND | STM32 GND | Jetson GND |

串口参数：`460800 8N1`，ASCII 行协议。详细协议见 [mcu_chassis/JETSON_PROTOCOL.md](mcu_chassis/JETSON_PROTOCOL.md)。

## MCU 工程

位置：[mcu_chassis](mcu_chassis)

常用文件：

- [mcu_chassis/bsp/motor.c](mcu_chassis/bsp/motor.c)：电机驱动、编码器测速、PID 速度环
- [mcu_chassis/bsp/chassis.c](mcu_chassis/bsp/chassis.c)：差速底盘速度解算
- [mcu_chassis/bsp/jetson_uart.c](mcu_chassis/bsp/jetson_uart.c)：Jetson 串口协议解析、遥测、看门狗
- [mcu_chassis/user.app/motor_test.c](mcu_chassis/user.app/motor_test.c)：底盘调试模式
- [mcu_chassis/BUILD.md](mcu_chassis/BUILD.md)：编译和调试说明

编译示例：

```powershell
cd mcu_chassis
cmake --preset Debug
cmake --build build/Debug
```

## Jetson 工程

位置：[jetson](jetson)

常用文件：

- [jetson/main.py](jetson/main.py)：上位机主入口
- [jetson/chassis_link.py](jetson/chassis_link.py)：底盘串口通信封装
- [jetson/dwa_planner.py](jetson/dwa_planner.py)：DWA 规划
- [jetson/planner_f1.py](jetson/planner_f1.py)：功能 1
- [jetson/planner_f2.py](jetson/planner_f2.py)：功能 2
- [jetson/planner_f3.py](jetson/planner_f3.py)：功能 3
- [jetson/TO_JETSON.md](jetson/TO_JETSON.md)：Jetson 侧开发说明
- [jetson/CODE_GUIDE.md](jetson/CODE_GUIDE.md)：代码结构说明

运行前请根据实际串口设备名修改 Jetson 配置，例如 `/dev/ttyTHS1` 或 `/dev/ttyUSB0`。

## 安全约束

- 电机驱动、STM32、Jetson 串口必须共地。
- 12V 电机不要直接接 22.2V 航模电池。
- 首次测试必须让轮子悬空。
- `KEY4 / PB0` 是紧急停车按键，任何 AUTO 模式下都应立即停车并回到 IDLE。
- AUTO 模式下 500ms 收不到 Jetson 指令，MCU 会停车并保持当前 AUTO 模式，等待 Jetson 恢复。

## 协议摘要

Jetson 常用控制命令：

```text
V <v_mm_s> <w_mrad_s>   # 连续速度控制
STOP                    # 停车，保持 AUTO 模式
FN_DONE                 # 功能完成，停车、蜂鸣、回 IDLE
PING                    # 心跳
Q                       # 查询一次状态
RESET_ODOM              # 清零编码器累计
```

MCU 周期遥测：

```text
S <ts_ms> <enc_l> <enc_r> <rpm_l> <rpm_r> <mode> <estop>
```

完整协议以 [mcu_chassis/JETSON_PROTOCOL.md](mcu_chassis/JETSON_PROTOCOL.md) 为准。
