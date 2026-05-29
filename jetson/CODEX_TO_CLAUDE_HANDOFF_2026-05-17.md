# Codex -> Claude 交接记忆包

生成时间: 2026-05-17
工程目录: `C:\Users\Han\Desktop\dIANSAI\Jetson`
单片机工程: `C:\Users\Han\Desktop\dIANSAI\diansai(1)`

> Claude 接手时请先完整阅读本文件，再读 `TO_JETSON.md`、`DEBUG.md`、`CODE_GUIDE.md` 和相关源码。当前任务以“能稳定完成 F1/F2/F3 实车”为第一优先级，不要先做大规模重构。

## 1. 当前硬件事实

- 上位机: NVIDIA Jetson Orin/Nano Super 系列开发板。
- 激光雷达: 轮趣 N10，当前确认使用串口，不是网口。
- LiDAR 串口: `/dev/ttyACM0`, 波特率 `230400`。
- STM32 通信: Jetson 40-pin UART，当前端口 `/dev/ttyTHS1`, 波特率 `460800`。
- Jetson 与 STM32 串口方向已经排过: 后来调通了，`BUZZ 500`、按键、手动控制都已经基本 OK。
- 底盘电机驱动: TB6612FNG。
- 电机减速比: `1:28`。
- 场地: 约 `1800mm x 2100mm`。
- 出口宽度: `300mm`。
- 车宽: 约 `180mm`，理论每边余量只有约 `60mm`，所以出口穿越对底盘直行、雷达安装角、控制偏置都很敏感。
- 雷达安装: 用户确认雷达居中，0 度朝车头正前方。
- 雷达视野: 后半部分被电池遮挡，主要有效视野约前方 240 度左右。后方遮挡不要当作核心障碍判断依据。
- 供电: 曾经稳压模块冒烟，后来改为 Jetson 单独供电，其他一路给底盘/MCU。当前供电恢复正常。

## 2. 当前代码结构

主要目录: `C:\Users\Han\Desktop\dIANSAI\Jetson`

- `config.py`: 全局参数，串口、速度、安全阈值、F1 出口穿门参数都在这里。
- `lidar_serial.py`: N10 串口雷达读取。
- `perception.py`: 点云过滤、聚类、找缺口、前方最小距离等。
- `dwa_planner.py`: F1 用 `SimpleDWA`，F2/F3 用 `FullDWA`。
- `planner_f1.py`: 功能 1，从入口到出口。
- `planner_f2.py`: 功能 2，静态障碍记录/绕行。
- `planner_f3.py`: 功能 3，动态障碍。
- `chassis_link.py`: Jetson 和 STM32 通信。
- `debug_console.py`: REPL 调试命令。
- `debug_controller.py`: 速度 cap、dry-run、trace。
- `visualizer.py`: 2D 点云可视化。
- `web_dashboard.py`: Web 调试面板。
- `main.py`: 启动线程和功能选择。
- `DEBUG.md`: 调试命令说明。
- `CODE_GUIDE.md`: 代码说明。
- `TO_JETSON.md`: 硬件/协议说明。

## 3. 当前关键配置

见 `config.py`。

当前与实车最相关的值:

```python
DEBUG_MODE = True
ENABLE_VISUALIZER = True
ENABLE_REPL = True
ENABLE_WEB_DASH = True
DEBUG_SPEED_CAP_MM_S = 60

LIDAR_SERIAL_PORT = "/dev/ttyACM0"
LIDAR_SERIAL_BAUDRATE = 230400

STM32_PORT = "/dev/ttyTHS1"
STM32_BAUDRATE = 460800

STM32_V_SIGN_INVERT = False
STM32_W_SIGN_INVERT = False

V_CRUISE_MM_S = 120
V_MAX_MM_S = 500
W_MAX_MRAD_S = 3000

FIELD_WIDTH_MM = 1800
FIELD_LENGTH_MM = 2100
GAP_WIDTH_MM = 300
ROBOT_WIDTH_MM = 180
EXIT_MIN_PASSABLE_WIDTH_MM = 260

F1_PASS_GATE_TRAVELED_MM = 1400
F1_PASS_GATE_CENTER_DEG = 18.0
F1_PASS_GATE_FRONT_FLOOR_MM = 900
F1_EXIT_BIAS_START_MM = 800
F1_EXIT_BIAS_DEG = -4.0
F1_HARD_STOP_MM = 180
```

解释:

- `DEBUG_SPEED_CAP_MM_S=60`: 当前调试期限速，正式跑可逐步调大。
- `F1_EXIT_BIAS_DEG=-4.0`: 实测 F1 出口偏左，所以给一个小右偏。这里约定负数是向右。
- 如果继续蹭出口左墙，把 `F1_EXIT_BIAS_DEG` 调到 `-6.0`。
- 如果开始蹭出口右墙，把 `F1_EXIT_BIAS_DEG` 调到 `-2.0` 或 `0.0`。
- `F1_HARD_STOP_MM=180`: 正前方窄锥硬停阈值。不要轻易调得太大，否则出口门框会让车在门前保守停住。

## 4. 已完成的关键修复和结论

### 4.1 串口和通信

- 早期 Jetson 报“超时未收到 READY”，后来确认有接线/串口方向/MCU 状态问题。
- 用户交换 TX/RX 后 Jetson 能收到按键信息，但一度 Jetson -> MCU 不通，后来整体手动控制已经调通。
- `BUZZ 500` 是验证 Jetson -> MCU 的关键命令。
- `verbose on` 可以看 raw RX/TX。
- `state` 查看 `enc/rpm/mode/estop`。
- STM32 端 `mode=0` 不代表 Jetson 没工作；如果按 KEY1 Jetson 看到 `BTN 1` 并启动 F1，则按键链路 OK。

### 4.2 底盘方向和手动控制

经历过多轮接线/固件修正，当前用户反馈“底盘控制基本没问题”。

重要历史结论:

- 人手转左右轮 5 圈，编码器读数约左 `3667`、右 `3661`，编码器精度基本 OK。
- 曾经 `V 30 0` 会倒车/转圈/单轮动，后来通过 STM32 电机方向和控制逻辑修正。
- 当前不要轻易再改 `STM32_V_SIGN_INVERT` 和 `STM32_W_SIGN_INVERT`，除非新的手动测试证明方向反了。
- 手动 REPL 中:
  - `w <speed>` 应该前进。
  - `s <speed>` 应该后退。
  - `a <w>` 应该左转。
  - `d <w>` 应该右转。
  - `x` 应该立即停。

### 4.3 电源和驱动

- 稳压模块曾经冒烟，不应只怀疑代码，供电裕量/接线/短路/电机堵转都要排。
- TB6612FNG 上电就烫手不是正常现象，优先查 VM、电机堵转、A/B 相短路、PWMA/PWMB/STBY、驱动板焊接和电机空载电流。
- 当前已重新接线，用户说车又搞好了。

### 4.4 F1 雷达/避障历史问题

用户曾经看到:

- 雷达只识别前方约 240 度，后面被电池遮挡。
- 散点图里车自身有时被画成圈。
- 正前方撞墙，明明识别到障碍但没提前刹。
- cap 调很低肉眼速度变化不明显，后来定位到底盘/固件控制问题，不完全是上位机问题。

之后做过的上位机改动:

- `perception.py` 加了 `gap_width_mm(gap)`，根据角宽和距离估算缺口物理宽度。
- `planner_f1.py` 改成正前方窄锥硬停、宽锥只减速，避免斜墙/门框让 F1 卡死。
- `dwa_planner.py` 的硬停阈值改为 `config.F1_HARD_STOP_MM`。

## 5. 最新 F1 问题和刚完成的改动

### 5.1 用户最新现象

用户实车 F1 已能从入口沿大概对角线方向向出口走，但:

- 到出口附近有时停住，不太敢走。
- 三次测试中两次偏左，蹭出口左墙出去。
- 一次正好从出口中间出去。
- 场地中段对出口位置偏左，没有对准出口中间。

用户发的日志示例:

```text
gap center=45.2deg dist=3851mm span=23.2deg width=1549mm traveled=27mm
gap center=38.8deg dist=3797mm span=24.8deg width=1631mm traveled=54mm
gap center=-20.8deg dist=3067mm span=8.0deg width=428mm traveled=91mm
...
gap center=0.0deg dist=2259mm span=28.8deg width=1124mm traveled=1714mm
gap center=0.0deg dist=2180mm span=30.4deg width=1143mm traveled=1775mm
...
gap center=0.0deg dist=2006mm span=43.2deg width=1477mm traveled=1965mm
```

分析:

- 后半程 `gap width` 变成 `1000mm+`，这不是实际 300mm 出口，而是雷达把远处开放区域/墙边缘一起算成了缺口。
- 如果算法把斜前方门框或远处墙边缘当作前方障碍，就会太保守。
- 30cm 出口对 18cm 车余量很小，必须更早对中，不能只到门口再修。

### 5.2 最新代码改动

修改文件:

- `config.py`
- `planner_f1.py`
- `dwa_planner.py`

已通过本地语法检查:

```powershell
& 'C:\msys64\mingw64\bin\python.exe' -m py_compile planner_f1.py dwa_planner.py perception.py config.py
```

新增逻辑:

1. `planner_f1.py` 新增 `pass_gate_mode`
   - 当 `traveled > F1_PASS_GATE_TRAVELED_MM` 且出口方向在 `F1_PASS_GATE_CENTER_DEG` 内，进入“穿门模式”。
   - 进入后日志会输出:

```text
F1 pass-gate mode on: traveled=... heading=... width=...
```

2. 穿门模式下:
   - 斜前方门框只把等效前方距离压到 `F1_PASS_GATE_FRONT_FLOOR_MM=900`，不再让宽锥把车压死。
   - 正前方窄锥硬停仍然有效，真正正面要撞时还是会停。

3. 新增渐进式右偏:
   - 从 `F1_EXIT_BIAS_START_MM=800` 开始逐渐给 `F1_EXIT_BIAS_DEG=-4.0` 的右偏。
   - 目的是中段就开始朝出口中心修，不要到门口才修。

4. 新增门框平衡:
   - `planner_f1.py` 中 `_gate_balance_correction(left_diag_min, right_diag_min)`。
   - 穿门时看左前 10-45 度和右前 -45~-10 度哪边更近。
   - 左边门框近就往右修，右边近就往左修。

5. trace tag 变丰富:

```text
gap=...;w=...;stop=...;pass=0/1;eff=...;bias=...;bal=...
```

含义:

- `gap`: 看到的缺口平均距离。
- `w`: 估算缺口宽度，注意可能虚大。
- `stop`: 正前方窄锥最近距离，用于硬停。
- `pass`: 是否进入穿门模式。
- `eff`: 送给 DWA 的等效前方距离。
- `bias`: 渐进出口右偏。
- `bal`: 门框左右平衡修正。

## 6. 当前建议测试流程

在 Jetson 上启动:

```bash
python3 main.py
```

REPL 输入:

```text
trace on
cap 60
```

然后按 KEY1 或输入:

```text
f1
```

预期:

- 中后段 trace 中 `bias` 从 0 慢慢变成约 `-4.0`。
- 接近出口时出现 `F1 pass-gate mode on`。
- trace 中 `pass=1`。
- 车不应再在出口前因为门框保守停住。
- 如果仍蹭左墙，优先把 `F1_EXIT_BIAS_DEG=-4.0` 调成 `-6.0`。
- 如果蹭右墙，改成 `-2.0` 或 `0.0`。
- 如果仍在门前停住，重点看 trace 的 `stop`:
  - 如果 `stop < 180`，说明正前方窄锥确实看到了非常近的东西，可能雷达角度/车身反光/线缆遮挡。
  - 如果 `stop` 很大但还是停，检查 MCU 状态、速度 cap、function_done、estop 或底盘控制。

## 7. 下一个 Claude 接手优先级

优先级从高到低:

1. 让 F1 稳定从入口到出口中间，不蹭墙。
2. 如果 F1 仍偏左，先调 `F1_EXIT_BIAS_DEG`，不要立刻重写算法。
3. 如果 trace 表明 `gap width` 仍虚大，不要直接相信 `gap_width_mm`，要改成更稳的出口中心估计。
4. 如果车在 `pass=1` 后还停，先看 `stop` 和 STM32 raw TX/RX，不要只改感知。
5. 等 F1 稳后，再做 F2 障碍坐标记录和手机/网页展示。
6. 最后再处理 F3 动态障碍。

## 8. 现场常用命令

REPL:

```text
help
state
verbose on
vtx on
buzz 500
manual
w 30
s 30
a 600
d 600
x
cap 60
cap 100
trace on
dry on
dry off
f1
f2
f3
stop
```

解释:

- `buzz 500`: 验证 Jetson -> MCU 是否通。
- `verbose on`: 看原始收发。
- `vtx on`: 看发给 MCU 的 `V ...`。
- `manual`: 暂停算法，手动控制底盘。
- `x`: 停车。
- `cap N`: 运行时速度上限，调试期不要一下拉太高。
- `trace on`: 记录算法决策，F1 调参必须打开。
- `dry on`: 算法照跑但不真正驱动车，适合观察雷达/决策。

## 9. 对 Claude 的工作方式要求

请 Claude 接手时遵守:

- 用户希望尽量直接改代码，少让他手改。
- 但涉及实车安全、供电、电机方向时，要给明确测试步骤和预期结果。
- 不要带着不确定直接乱改底盘方向。先用 `manual` + `vtx on` + `state` 验证。
- 对 F1 出口问题，优先调 `config.py` 参数和 `planner_f1.py` 小逻辑，不要马上推翻整个项目。
- 回答用户要简洁明确，最好给“运行什么命令、应该看到什么、不符合则说明什么”。
- 如果需要用户补充信息，明确列出最少测试项。

## 10. Claude 接手开场提示词

把下面这段粘给 Claude:

```text
你现在接手这个 Jetson 小车项目。请先阅读我上传/指定的 `CODEX_TO_CLAUDE_HANDOFF_2026-05-17.md`，再阅读 `TO_JETSON.md`、`DEBUG.md`、`CODE_GUIDE.md`、`config.py`、`planner_f1.py`、`dwa_planner.py`、`perception.py`。

当前重点是实车 F1: 30cm 出口、车宽约18cm，之前能跑到出口但偏左并偶尔保守停住。Codex 刚加入 pass-gate mode、渐进右偏、门框平衡和 trace 字段。请不要先大规模重构，先根据现场 trace 调参/小修。

请用中文回答。优先给我可直接执行的命令、预期现象、如果不符合该怎么判断。能直接改代码就直接改，少让我手动改。
```

