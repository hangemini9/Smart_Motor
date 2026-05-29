# 调试系统使用手册

> 本文档列出**所有**调试入口、命令、用法.
> 代码结构看 [CODE_GUIDE.md](CODE_GUIDE.md), 单片机协议看 [TO_JETSON.md](TO_JETSON.md).

---

## 一、三种调试入口

### 入口 1: 主程序 (`python main.py`)

**这是最常用的调试方式**. `DEBUG_MODE = True` (默认) 时自动开启:
- ✅ 终端 REPL (输 `help` 看命令清单)
- ✅ Web Dashboard (浏览器开 `http://<jetson_ip>:8080`)
- ✅ matplotlib 2D 可视化窗口
- ✅ 速度上限 cap = 80 mm/s (默认安全值)
- ✅ 日志写到 `logs/robot.log` (滚动 5MB×5 份)

进入 REPL 模式后, 既可以让算法自动跑 (`f1`/`f2`/`f3`), 也可以**手动驱动底盘**测试 (`manual` 模式).

### 入口 2: 单测底盘 (`python -m debug_tools.manual_drive`)

只跑串口, 不跑雷达, 不跑算法. 单字符键盘控制 (WASD/space/p/q). **适合**:
- 第一次连单片机, 验证串口协议是否通
- 验证 `V`/`MOVE`/`ROT`/`FN_DONE` 各指令的实际效果
- 测电机有没有反向、轮子有没有打滑

### 入口 3: 单测雷达 (`python -m debug_tools.lidar_only`)

只跑雷达, 不连单片机. **适合**:
- 第一次接 LiDAR, 验证网口收包
- 看 0° 是不是真的对准车头
- 看 `LIDAR_NEGATE_ANGLE` 这个参数对不对 (左右镜像)

---

## 二、REPL 命令大全 (主程序)

启动 `python main.py` 后, **终端输入这些命令并回车**.

### 2.1 功能控制

| 命令 | 等同 | 说明 |
|---|---|---|
| `f1` / `f2` / `f3` | 按 key1/2/3 | 软触发对应功能 |
| `stop` | — | 中止当前规划器, **保持** AUTO_FN 模式 (可以接 `manual` 接管) |
| `fn_done` | — | 主动发 `FN_DONE`, 单片机蜂鸣 3s + 回 IDLE |
| `estop` | 按 key4 | 立即停车 + 中止规划器 |

### 2.2 安全 / 限速

| 命令 | 默认 | 说明 |
|---|---|---|
| `cap 80` | ✓ | 速度上限改为 80 mm/s |
| `cap 200` | | 调宽到 200 mm/s |
| `cap off` | | 取消限速 (比赛/全速) |
| `dry on` | off | **空跑模式**: 算法照跑、日志照打, 但 `V` 指令永远变 `0 0`. 调算法时车不动看决策很爽 |
| `dry off` | ✓ | 退出空跑 |

> ⚠ 重要: 限速只作用于 `V` 指令的线速度. **角速度不限**(因为掉头需要)、**MOVE/ROT 不限**(单片机闭环).

### 2.3 手动驱动 (`manual` 模式) ⭐

这是"单测整车控制"的核心. 流程:

```
1. (单片机端) 按 key1   ─┐  让 MCU 进 AUTO_F1, 此后可以发 V 指令
   或 (REPL)  输 f1    ─┘
2. (REPL) 输 manual           算法暂停 (PlannerF1 退出, 改为 ManualPlanner 占位)
3. (REPL) 输 w / a / s / d    增/减速度
4. (REPL) 输 x                立即停
5. (REPL) 输 auto             退出手动 (车会停)
   (REPL) 输 fn_done          → 单片机回 IDLE, 蜂鸣
```

| 命令 | 含义 | 默认步进 |
|---|---|---|
| `w` | 线速度 +50 mm/s (前进) | 50 |
| `s` | 线速度 -50 mm/s (后退) | 50 |
| `a` | 角速度 +200 mrad/s (左转) | 200 |
| `d` | 角速度 -200 mrad/s (右转) | 200 |
| `x` | 立即停 (v=0, w=0) | |
| `w 100` | 直接加 100 mm/s 而不是默认 50 | 自定义 |
| `move 500` | 单片机阻塞闭环走 500 mm | |
| `rot 90` | 单片机阻塞闭环转 90° (CCW 正) | |
| `manual` | 进入手动 | |
| `auto` | 退出手动, 车停 | |

> 🔒 **死开关**: 手动模式下, 如果你超过 **2 秒**没敲任何按键, 车会自动停 (`v=0, w=0`). 这样你跑到地上 demo, 车跑飞了你只要不按键就会停, 不会撞到墙.

### 2.4 查询

| 命令 | 输出 |
|---|---|
| `pose` | 当前里程位姿 `x_mm  y_mm  θ°` |
| `lidar` | 雷达包数 / 当前点数 / 新鲜状态 |
| `state` | 单片机最新 S 帧原值 |
| `status` | 一行综合 (mode / planner / cap / dry / pose / v / w / pkts) |
| `help` | 显示完整命令清单 |

### 2.5 数据记录

| 命令 | 说明 |
|---|---|
| `trace on` | 启动决策 trace, 每 tick 写一行到 `logs/trace_<时间戳>.csv` |
| `trace off` | 停止 |

CSV 列: `ts, planner, pose_x, pose_y, yaw_deg, front_min, n_obs, goal_heading, v_raw, w_raw, v_cmd, w_cmd, tag`

事后用 Excel / pandas 看哪一帧决策出问题. 比如发现 `v_raw=200` 但 `v_cmd=80` 就知道是限速钳的;发现 `goal_heading` 跳来跳去就知道缺口检测不稳.

### 2.6 退出

| 命令 | 说明 |
|---|---|
| `q` / `quit` / `exit` | 关闭程序 |

---

## 三、Web Dashboard

启动 main.py 后, 在**同一 Wi-Fi**下的手机或笔电浏览器打开:

```
http://<jetson_ip>:8080
```

页面内容:
- **顶部**: 实时位姿 / 速度指令 / 状态卡片
- **中部左**: 实时 2D 扫描图 (车体帧, 自动刷)
- **中部右**: F2 累积障碍坐标表 + 下载 CSV 按钮
- **底部左**: 快捷按钮 (f1/f2/f3/stop/manual/auto/cap/dry/trace)
- **底部右**: 自定义命令输入框 (可输任何 REPL 命令)

> **手机控制**: 调试时把 Jetson 放车上跑, 手机点屏幕就能改 cap、停车、看障碍累积情况, 不用蹲在地上看终端.

> **F2 障碍同步**: F2 跑起来后, 障碍每检测一次就推送到 web, 表格自动更新.

REST 接口 (给二次开发用):
- `GET /status.json` — 实时状态
- `GET /cloud.json` — 抽稀点云
- `GET /obstacles.json` — F2 障碍 JSON
- `GET /obstacles.csv` — F2 障碍 CSV 下载
- `GET /cmd?c=<urlencoded_cmd>` — 执行 REPL 命令

---

## 四、日志

启动后日志同时写到两处:
- **终端 stdout**: 实时看
- **`logs/robot.log`**: 落盘, 5MB 滚动, 保留 5 份历史 (`robot.log.1` ... `robot.log.5`)

`DEBUG_MODE=True` 时级别为 DEBUG (啥都打), 比赛模式为 INFO.

如果你想关闭文件日志, `config.py` 设 `LOG_TO_FILE = False`.

---

## 五、常见调试流程

### 流程 A — 第一次接车 (没接雷达, 没跑算法)

```
1. python -m debug_tools.manual_drive
2. (单片机端) 按 key1                   ← MCU 进 AUTO_F1
3. w 几下让车前进                       ← 看车是否动, 方向对不对
4. p 查状态                            ← 看 enc 是否在涨, mode=1
5. q 退出 + 单片机端按 key4 急停
```

### 流程 B — 接好雷达, 看点云对不对

```
1. ls -l /dev/ttyACM*                  ← 设备应该是 /dev/ttyACM0 (USB CDC)
   ⚠ 没权限就 sudo usermod -a -G dialout $USER 再重登
2. python -m debug_tools.lidar_only
3. 看终端打印的"包率"是否 ~250-500 Hz (每秒包数, 不是扫描频率)
4. 看可视化窗口里点云: 把一个箱子放车头前 30cm
   - 箱子点应出现在画布"上方"(车头方向)
   - 如果出现在下方/侧方, 改 config.LIDAR_NEGATE_ANGLE 或 LIDAR_ANGLE_OFFSET
```

### 流程 C — 联调整车控制, 跑算法

```
1. python main.py                       ← 默认 cap=80, REPL 开
2. 浏览器开 http://<jetson_ip>:8080     ← 看实时状态
3. 把车放场地入口外, 朝里
4. (REPL) trace on                       ← 开始记决策
5. (单片机端) 按 key1 / 或 REPL 输 f1
   - 车开始动, cap=80 安全速度
   - 浏览器看到 v_cmd 跳起来, pose 在涨
6. 如果车有问题 (撞墙/原地打转/不动):
   - REPL 输 stop                       ← 立即停
   - REPL 输 manual                     ← 手动救场
   - REPL 输 s / s / s ...              ← 倒退脱困
   - REPL 输 auto                       ← 放开
7. 跑完 → trace off, 在 logs/trace_*.csv 看每帧决策
```

### 流程 D — 调 F2 避障 (车在地上跑)

```
1. python main.py                       ← cap=80
2. 在车前方 50cm 放一个箱子
3. (REPL) f2
4. 看车应该看到障碍 → 慢慢绕开
5. 浏览器右栏看障碍表:
   - 如果一直加新行 → 漏匹配, 调 F2_OBS_MERGE_DIST_MM 大一点
   - 如果一个箱子只有 1 hit → 检测不稳, 调 DBSCAN_MIN_SAMPLES 小一点
6. F2 跑完 → logs/f2_obstacles.csv 是落盘的完整列表
```

### 流程 E — 调算法不上车 (dry-run)

```
1. python main.py
2. (REPL) dry on
3. (REPL) f2                            ← 算法照跑, 车不动
4. 看可视化 + 浏览器 dashboard, 观察:
   - 障碍是不是被认出来了
   - DWA 输出的 v_raw / w_raw 合理不
   - 缺口检测 (goal_heading) 跳不跳
5. 调完 → dry off → 真车测
```

---

## 六、安全清单 (上车前)

1. ✅ `cap` 设了合适的值 (8cm/s 是默认, 测稳了再放开)
2. ✅ 手边能按 `key4` 急停 / 手边能输 `estop`
3. ✅ `manual` 模式下不要离 2 秒以上 (死开关会停, 但别赌)
4. ✅ 大面积场地测试时, 把笔电或手机带在身上, 可以远程发 `stop`
5. ✅ 比赛时 `config.DEBUG_MODE = False`, 关掉 REPL/web/可视化, 节省 CPU

---

## 七、故障排查

| 现象 | 大概原因 | 怎么查 |
|---|---|---|
| 输 `f1` 没反应 | MCU 还在 IDLE, 没收到 BTN | REPL 输 `state` 看 mode 字段 |
| `V` 指令回 `ERR 3 WRONG_MODE` | 还在 IDLE 就发了 V | 先按 key1 进 AUTO_F1, 或 REPL 输 f1 |
| 雷达没数据 (`lidar` 显示 packets=0) | USB 没接好 / 设备名错 / 权限 | `ls -l /dev/ttyACM*` 看设备在不在; 看自己有没有 `dialout` 组 (`groups`); 否则 `sudo usermod -a -G dialout $USER` 再重登; 检查 `config.LIDAR_SERIAL_PORT` |
| S 帧不来 (`state` 显示 ts_ms 不涨) | 串口接反 / 波特率不对 | 检查 TX↔RX 交叉, 波特率 460800 |
| 车原地转圈 | 缺口检测被墙拐角误判 | `trace on` 跑一次, 看 `goal_heading` 怎么变;调 `GAP_MIN_ANGLE_SPAN_DEG` |
| 车撞墙 | DWA 障碍权重太低 / 限速太低反应慢 | 提高 `DWA_W_OBS`, 或拉大 `DWA_SAFE_DIST_M` |
| F2 漏障碍 | DBSCAN 参数 / 离群滤波太狠 | 调小 `DBSCAN_MIN_SAMPLES` 或 `OUTLIER_MIN_NEIGHBORS` |
| `[MCU] WDT_TIMEOUT` | Jetson 上算法卡了 500ms | 优化算法 / 在长循环里加 `link.ping()` |

---

## 八、命令速查卡 (打印贴墙)

```
功能:  f1 f2 f3 stop fn_done estop
安全:  cap N | cap off | dry on/off
手动:  manual | auto | w | s | a | d | x
       w 100  s 100  a 500  d 500  move 500  rot 90
查询:  pose | lidar | state | status | help
记录:  trace on | trace off
退出:  q

Web:  http://<jetson_ip>:8080
```
