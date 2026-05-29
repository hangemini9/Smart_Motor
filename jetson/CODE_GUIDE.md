# Jetson 端代码指南

> 这份文档是给**接手代码的人**看的,讲清楚每个文件干什么、它们之间怎么协作.
> 对应的硬件协议看 [TO_JETSON.md](TO_JETSON.md);
> 对应的调试用法看 [DEBUG.md](DEBUG.md).

---

## 一、整体架构

```
                       ┌─────────────────────────────────────┐
                       │            硬件层 (黑盒)             │
                       │                                     │
   N10 LiDAR ←─USB──→  │   /dev/ttyACM0  (230400 8N1)         │
                       │                                     │
   STM32     ←UART──→  │   /dev/ttyTHS1  (460800 8N1)         │
                       │                                     │
                       └──────────────┬──────────────────────┘
                                      │
                       ┌──────────────▼──────────────────────┐
                       │            I/O 层                    │
                       │                                     │
                       │   lidar_serial.py     chassis_link.py│
                       │   (PointCloudBuffer)   (ChassisLink) │
                       │                                     │
                       └──────────────┬──────────────────────┘
                                      │
                       ┌──────────────▼──────────────────────┐
                       │            感知 / 定位               │
                       │                                     │
                       │   perception.py      localization.py │
                       │   (滤波/聚类/墙/缺口)   (编码器里程)    │
                       │                                     │
                       └──────────────┬──────────────────────┘
                                      │
                       ┌──────────────▼──────────────────────┐
                       │            决策层                    │
                       │                                     │
                       │   planner_f1 / _f2 / _f3.py          │
                       │     ↓ 调用                          │
                       │   dwa_planner.py (SimpleDWA / FullDWA)│
                       │                                     │
                       └──────────────┬──────────────────────┘
                                      │
                       ┌──────────────▼──────────────────────┐
                       │            协调 / 调试               │
                       │                                     │
                       │   main.py            debug_console.py│
                       │   (状态机)            (REPL)          │
                       │                                     │
                       │   debug_controller.py  (共享调试态)   │
                       │                                     │
                       │   visualizer.py     web_dashboard.py │
                       │   (matplotlib)       (HTTP+HTML)     │
                       │                                     │
                       └─────────────────────────────────────┘
```

---

## 二、文件清单 (按角色)

### I/O 层

| 文件 | 类/函数 | 干什么 |
|---|---|---|
| `lidar_serial.py` | `PointCloudBuffer` | 360° 角度 bin 索引的点云缓冲;线程安全 |
| | `LidarReceiver` | 后台串口 (`/dev/ttyACM0`) 读 N10 包,找 `0xA5 0x5A 0x3A` 头解 58 字节,塞进 buffer |
| `chassis_link.py` | `ChassisLink` | 跟 STM32 收发一切:发 `V/STOP/FN_DONE/PING/MOVE/ROT/BUZZ`,收 `S/READY/BTN/ESTOP/WDT_TIMEOUT/OK/ERR` |
| | `ChassisState` | S 帧镜像 (ts/enc/rpm/mode/estop) |

### 感知 / 定位

| 文件 | 函数 | 干什么 |
|---|---|---|
| `perception.py` | `filter_cloud` | 距离窗内 |
| | `radius_outlier_removal` | KDTree 离群点剔除 |
| | `cluster_obstacles` | DBSCAN 聚类找障碍块 |
| | `detect_walls` | RANSAC 找直墙 |
| | `detect_gap_in_front` | 在前方扇区找"缺口"(出口) |
| | `find_front_min_dist` | 车前最近障碍距离 |
| | `transform_to_field` | 车体帧坐标 → 场地帧 |
| `localization.py` | `OdomTracker` | 编码器中点积分累积位姿 (x_mm, y_mm, yaw_rad) |
| | `WallAnchor` | 用 LiDAR 检测到的墙体校正航向漂移 |

### 决策层

| 文件 | 类 | 用于 | 算法 |
|---|---|---|---|
| `dwa_planner.py` | `SimpleDWA` | F1 用 | 反应式: 前方距离 + 目标朝向 P 控制 |
| | `FullDWA` | F2/F3 用 | 完整 DWA: 速度采样 + 轨迹预测 + 多代价 |
| | `ObstacleVelocityEstimator` | F3 用 | 跨帧匹配差分估速 |
| `planner_f1.py` | `PlannerF1` | F1 | 直行 + 找缺口 + 到达判定 |
| `planner_f2.py` | `PlannerF2` | F2 | F1 + DWA 避障 + 障碍坐标累积 + CSV 落盘 |
| | `ObstacleMap` | F2 | 场地帧障碍合并去重 |
| `planner_f3.py` | `PlannerF3` | F3 | F1 + 动态障碍速度估计 + DWA 预测外推 |

### 协调 / 调试

| 文件 | 干什么 |
|---|---|
| `main.py` | 全部线程的启动 + 状态机 (IDLE → BTN → AUTO_FN → FN_DONE) |
| `debug_controller.py` | **核心**: 全局可变状态 (速度上限、dry-run、manual_mode、trace、live_state) |
| `debug_console.py` | 终端 REPL: f1/cap/manual/wasd/...(见 DEBUG.md) |
| `web_dashboard.py` | HTTP 服务器, 浏览器看实时状态 + 发命令 |
| `visualizer.py` | matplotlib 2D 实时图 (Jetson 桌面环境用) |
| `logger.py` | 控制台 + 滚动文件日志 |
| `config.py` | 全部参数, 单一来源 |

### 调试小工具

| 文件 | 干什么 |
|---|---|
| `debug_tools/manual_drive.py` | 独立的 WASD 遥控 (不跑 main, 只调串口) |
| `debug_tools/lidar_only.py` | 只跑雷达 + 可视化, 不连单片机 |

### 已废弃 (保留只为旧导入不炸)

`lidar_parser.py` / `lidar_net.py` (→ `lidar_serial.py`), `serial_comm.py` (→ `chassis_link.py`)

---

## 三、数据流 — 一次 F2 任务的全过程

```
1. 用户按 key1 (key2)
       │
       ▼
2. STM32 USART3 发出 "BTN 2\n"
       │
       ▼
3. chassis_link._rx_loop 收到 → 触发 on_button(2)
       │
       ▼
4. main.Robot._on_button 在新线程启动 PlannerF2.run()
       │
       ▼
5. PlannerF2 主循环 (20Hz):
   a. lidar_buf.snapshot()          ← lidar_net 后台已塞好
   b. perception.filter / cluster   → 障碍 Cluster 列表
   c. transform_to_field            → 累积到 ObstacleMap
   d. FullDWA.compute()             → (v_mm_s, w_mrad_s)
   e. link.set_velocity(v, w)       ← chassis_link 内部:
                                       i.  controller.clamp_velocity (cap+dry)
                                       ii. 发 "V {v} {w}\n"
   f. controller.trace_row()        → logs/trace_*.csv
   g. controller.update_live(...)   → web dashboard 自动看到
       │
       ▼
6. 到达判定 (front_min > 1500mm 连 8 帧):
   a. ObsMap.dump_csv("logs/f2_obstacles.csv")
   b. link.function_done()          → "FN_DONE\n"
       │
       ▼
7. STM32 收 FN_DONE → 停车 + 蜂鸣 3s + 回 IDLE
```

---

## 四、坐标系约定 (反复确认)

| 帧 | 描述 | 适用 |
|---|---|---|
| **LiDAR 原始** | N10 输出, 起始角随机, 通常顺时针扫 | 只在 `lidar_net._to_ros_frame` 出现 |
| **车体帧 (ROS)** | 0°/+X = 车头前, +90°/+Y = 车头左, +ω = CCW | `perception.*`, `dwa_planner.*`, planner 内部 |
| **场地帧** | 原点 = 车启动位置, +X = 启动朝向, +Y = 启动时左 | `localization.Pose`, F2 `ObstacleMap`, web dashboard |

转换公式见 `perception.transform_to_field()`.

---

## 五、关键参数一览 (在 `config.py`)

| 类别 | 参数 | 含义 |
|---|---|---|
| 调试 | `DEBUG_MODE` | 总开关 |
| | `DEBUG_SPEED_CAP_MM_S` | 调试时速度上限 (默认 80) |
| | `ENABLE_REPL` / `ENABLE_WEB_DASH` | 是否启用 REPL / 网页 |
| LiDAR | `LIDAR_SERIAL_PORT` / `LIDAR_SERIAL_BAUDRATE` | USB CDC 设备 (默认 `/dev/ttyACM0` @ 230400) |
| | `LIDAR_NEGATE_ANGLE` | N10 顺时针扫则保持 True |
| STM32 | `STM32_PORT` / `STM32_BAUDRATE` | 串口配置 (默认 `/dev/ttyTHS1` @ 460800) |
| 车体 | `WHEEL_DIA_MM` / `WHEELBASE_MM` | 物理参数 |
| 场地 | `FIELD_WIDTH_MM` / `FIELD_LENGTH_MM` | 1800 × 2100 |
| DWA | `DWA_V_MAX` / `DWA_W_MAX` / `DWA_W_GOAL/OBS/SPEED` | 速度限和代价权重 |
| 任务 | `EXIT_CLEAR_DIST_MM` / `EXIT_CONFIRM_TICKS` | 到达出口判定 |

---

## 六、运行入口

```bash
# 正常 (含 REPL + Web + 可视化)
python main.py

# 只调底盘 (无算法)
python -m debug_tools.manual_drive

# 只调 LiDAR (无单片机)
python -m debug_tools.lidar_only
```

---

## 七、常见修改点

| 你想做的事 | 改哪儿 |
|---|---|
| 雷达串口名变了 | `config.py` 顶部 `LIDAR_SERIAL_PORT` |
| 比赛模式 (关调试) | `config.py` `DEBUG_MODE = False` |
| 速度上限调高 | `config.py` `DEBUG_SPEED_CAP_MM_S = 200`, 或运行时 REPL 输 `cap 200` |
| DWA 太保守 / 太激进 | `config.py` 的 `DWA_W_GOAL/OBS/SPEED` 三个权重 |
| F1 找不到出口 | `config.py` `GAP_DEPTH_RATIO` / `GAP_MIN_ANGLE_SPAN_DEG` |
| F2 漏检/误检障碍 | `config.py` `DBSCAN_EPS_MM` / `DBSCAN_MIN_SAMPLES` / `OBSTACLE_SIZE_MM` |
| 加新规划器 (例如 F4) | 仿 `planner_f2.py` 写一个,然后在 `main.Robot._run_function` 加一个分支 |
| 加新 REPL 命令 | 编辑 `debug_console.DebugConsole._handle` |
| 加新 Web 接口 | 编辑 `web_dashboard._Handler.do_GET` |

---

## 八、依赖

| 库 | 必须? | 用途 |
|---|---|---|
| `pyserial` | ✅ | 串口 |
| `numpy` | ✅ | 数组运算 |
| `scipy` | ⚠ 推荐 | KDTree 离群滤波 |
| `scikit-learn` | ⚠ 推荐 | DBSCAN 聚类;没装时退到粗糙网格 |
| `matplotlib` | ❌ 可选 | 桌面 2D 可视化;没装时自动禁用 |

```bash
pip install pyserial numpy scipy scikit-learn matplotlib
```

Web dashboard 不需要任何额外库 (只用 stdlib).
