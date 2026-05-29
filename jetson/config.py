"""
全局参数配置 — 所有模块从此处取值,避免散落硬编码.

约定:
- 距离: mm,  速度: mm/s,  角速度: mrad/s (与单片机协议一致)
- 内部计算可用 SI 单位 (m, m/s, rad, rad/s),但与硬件/协议交互时一律转整数 mm 系
- 角度: ROS 标准, 0° = 车头前 (+X), +90° = 车头左 (+Y), CCW 为正
"""
# ====================================================================
# 调试模式
# ====================================================================
DEBUG_MODE          = True       # True: 详细日志 + 启用可视化 + REPL
ENABLE_VISUALIZER   = True       # 调试时打开 2D 扫描图;比赛时建议 False
ENABLE_REPL         = True       # DEBUG_MODE 时是否开命令行调试控制台
ENABLE_WEB_DASH     = True       # 是否启动 HTTP 调试面板 (手机/笔电访问)
WEB_DASH_PORT       = 8080
LOG_TO_FILE         = True       # 是否同时写到文件 (logs/robot.log)
LOG_DIR             = "logs"
SNAPSHOT_INTERVAL_S = 1.0        # DEBUG_MODE 下每 N 秒落盘一次状态快照

# ====================================================================
# 调试-安全
# ====================================================================
DEBUG_SPEED_CAP_MM_S    = 60     # 调试时强制速度上限(6cm/s, 调试期慢一点更稳)
                                 # 设为 None 表示不限速 (比赛模式)
DEBUG_W_CAP_MRAD_S      = 1400   # 调试时角速度上限, 防止原地猛转导致电机电流突增
DEBUG_DRY_RUN_DEFAULT   = False  # True: V 指令永远变成 0 0, 算法照跑可观察决策

# 最终发给 STM32 前的全局斜坡限制: 防止电机指令突然跃升, 保护 TB6612FNG.
# 只限制"功率上升/方向突变"的速度; 算法要求停车时仍然立即发 0 0.
COMMAND_SLEW_ENABLE      = True
COMMAND_V_SLEW_UP_MM_S2  = 220    # 线速度上升斜率, 60mm/s 约 0.27s 爬到
COMMAND_V_SLEW_DOWN_MM_S2 = 700    # 非急停减速斜率
COMMAND_W_SLEW_UP_MRAD_S2 = 3000   # 角速度上升斜率
COMMAND_W_SLEW_DOWN_MRAD_S2 = 6000 # 非急停角速度回落斜率

# ====================================================================
# LiDAR — 轮趣 N10 串口版 (USB CDC)
# ====================================================================
LIDAR_SERIAL_PORT     = "/dev/ttyACM0"  # Jetson 上的 USB CDC 设备
LIDAR_SERIAL_BAUDRATE = 230400
LIDAR_RECV_TIMEOUT    = 0.2             # serial read 超时 (秒)

# 协议常量 (帧格式: 0xA5 0x5A 0x3A + 55 字节 payload)
LIDAR_FRAME_HEADER    = b'\xA5\x5A\x3A'
LIDAR_PAYLOAD_SIZE    = 55
LIDAR_FRAME_SIZE      = 3 + LIDAR_PAYLOAD_SIZE  # 58

# 雷达坐标系到车体坐标系的修正
LIDAR_NEGATE_ANGLE  = True   # N10 顺时针扫,ROS 要 CCW 为正,所以取反
LIDAR_ANGLE_OFFSET  = 0.0    # 安装方向修正 (度).0° 已对准车头,默认 0
LIDAR_RANGE_MIN_MM  = 250    # 太近(车体/天线/线缆反射)直接丢. 250mm = 25cm.
                             # 车半身约 12cm + 余量, 任何 <25cm 的点几乎都是自身.
                             # 真障碍来了, 在 25cm 内已经撞了, 留这层也救不了.
LIDAR_RANGE_MAX_MM  = 4000   # 超过这个距离无意义 (场地最长对角约 2770mm)

# 点云缓冲
LIDAR_POINTS_PER_REV = 450   # N10 ~10Hz, 0.8°/点 → 360/0.8 = 450
LIDAR_FRAME_STALE_MS = 300   # 超过这个时间没新点视为雷达掉线

# ====================================================================
# STM32 串口
# ====================================================================
STM32_PORT          = "/dev/ttyTHS1"   # Jetson Nano 40-pin UART
STM32_BAUDRATE      = 460800
STM32_RX_TIMEOUT_S  = 0.05
STM32_READY_TIMEOUT = 5.0              # 启动时等 READY 的超时
STM32_WATCHDOG_MS   = 500              # 与单片机一致 (注意必须留余量)

# 硬件标定: 2026-05-17 STM32 motor.h 的 PWM_REVERSE 已经修正,
# 现在 V +X (正) 就是物理前进, w +X 就是 ROS CCW (左转), 不需要再取反.
# 如果以后再次重新接线导致方向错, 先改 motor.h, 实在不行再把这俩设回 True.
STM32_V_SIGN_INVERT = False
STM32_W_SIGN_INVERT = False

# 控制循环
CONTROL_LOOP_HZ     = 20               # 主控制循环频率
PING_INTERVAL_S     = 0.1              # 思考期间最长不发指令的间隔

# ====================================================================
# 车体物理参数 (与 TO_JETSON.md §13 一致)
# ====================================================================
WHEEL_DIA_MM        = 65.0
WHEELBASE_MM        = 115.0
ENCODER_PPR         = 728
PULSE_TO_MM         = 3.141592653589793 * WHEEL_DIA_MM / ENCODER_PPR  # ≈ 0.2804

# 硬限速 (单片机自动钳位,这里保守一点)
V_MAX_MM_S          = 500      # 单片机硬限,实际尽量别用满
W_MAX_MRAD_S        = 3000

# 推荐巡航速度 (规划器目标)
# 注: 这是算法 "想要的速度", 还会被 DEBUG_SPEED_CAP_MM_S 进一步钳.
# 调试期: 100-120 比较安全, 撞了不疼也好观察决策.
# 比赛: 调到 200-300 提速.
V_CRUISE_MM_S       = 120
W_CRUISE_MRAD_S     = 800

# ====================================================================
# 场地参数 (从 TO_JETSON.md §1 抄)
# ====================================================================
FIELD_WIDTH_MM      = 1800     # 东西向,即车进场后左右两侧墙的间距
FIELD_LENGTH_MM     = 2100     # 南北向,从入口墙到出口墙
GAP_WIDTH_MM        = 300      # 入/出口豁口宽度
ROBOT_WIDTH_MM      = 180      # 车体实际宽度, 用于判断 30cm 出口是否可通过
EXIT_MIN_PASSABLE_WIDTH_MM = 260  # LiDAR 噪声下的可通过缺口下限, 低于此值不追
F1_PASS_GATE_TRAVELED_MM = 1400   # 走到此距离后, 若看到居中出口, 进入穿门模式
F1_PASS_GATE_CENTER_DEG = 18.0    # 出口中心在此角度内才进入穿门模式
F1_PASS_GATE_FRONT_FLOOR_MM = 900 # 穿门模式下, 斜前方门框只减速到这个等效距离
F1_EXIT_BIAS_START_MM = 800        # 从此距离开始逐渐给出口对中补偿
F1_EXIT_BIAS_DEG = -4.0           # 实测偏左, 给一个小右偏补偿(负数=向右)
F1_HARD_STOP_MM = 180             # 正前方窄锥硬停阈值

# F1 出口到达判定 — 必须三条全部满足才宣布退出 (防止门前提前停)
# 几何前提: 场地 1800×2100, 入口/出口在两条短边上随机错位
#   最短直线: 入出口对齐, ≈ 2100mm
#   最长直线: 入出口对角, ≈ √(2100²+1800²) ≈ 2766mm
#   DWA 实际路径 (避障+对中绕弧) 可能再多 10-30% → 3000-3500mm 都正常
F1_EXIT_TRAVELED_MM       = 1900   # 最早可以考虑退出的里程下限 (略小于最短直线)
F1_EXIT_SIDE_CLEAR_MM     = 1100   # 两侧最近距离都 >此值才算"出门后开阔"
                                   # 场地半宽 900: 出门前两侧最多 ~900 (≤1100, 不通过)
                                   # 通过门洞瞬间: 门柱 <200 (<<1100, 不通过)
                                   # 出门后: 两侧远 ≫1100 (通过) ✓
F1_EXIT_FAILSAFE_MM       = 3500   # 兜底里程 (必须 > 对角线 2766mm + DWA 绕路余量)
                                   # 此值前主条件不满足: 让算法继续找出口, 不强退
OBSTACLE_SIZE_MM    = 200      # 立方体障碍约 15-20cm,取上限做避障半径
F3_OBS_SPEED_MAX_MM_S = 200    # 移动障碍最快 20cm/s
F3_MOVING_SPEED_MIN_MM_S = 25   # 低于此速度先按普通障碍处理, 避免噪声触发让行
F3_TRACK_MATCH_MM       = 350   # 动态障碍跨帧匹配距离
F3_TRACK_MAX_AGE_S      = 0.8   # 超过此时间未看到则删除轨迹
F3_TRACK_VEL_ALPHA      = 0.45  # 速度低通滤波系数
F3_CROSSING_LOOK_MM     = 1600  # 只预测前方此距离内的横向移动障碍
F3_CROSSING_HORIZON_S   = 2.6   # 预测未来多久内是否会横穿车道
F3_CROSSING_MARGIN_MM   = 120   # 车半宽+障碍半径外再留的横向余量
F3_DYNAMIC_BIAS_GAIN_DEG = 22.0  # 动态障碍绕行偏置强度
F3_DYNAMIC_BIAS_MAX_DEG  = 34.0  # 动态障碍偏置上限

# ====================================================================
# 感知层
# ====================================================================
# 离群滤波
OUTLIER_RADIUS_MM       = 200
OUTLIER_MIN_NEIGHBORS   = 3

# 角度聚合分辨率 (度)
ANGLE_BIN_DEG           = 2.0

# DBSCAN 聚类 (用于检测障碍块)
DBSCAN_EPS_MM           = 120     # 同一物体内点距阈值
DBSCAN_MIN_SAMPLES      = 3

# 墙体检测 — RANSAC 风格
WALL_INLIER_TOL_MM      = 80      # 离拟合线的距离阈值
WALL_MIN_INLIERS        = 15      # 至少多少点才算一面墙
WALL_HEADING_LOCK_DEG   = 25      # 检测到墙后允许的航向误差

# 缺口检测 (出口)
GAP_DEPTH_RATIO         = 1.5     # 距离比相邻墙点远 X 倍 → 缺口
GAP_MIN_ANGLE_SPAN_DEG  = 6.0     # 缺口至少跨这么多度 (30cm@2m 约 8.6°)

# ====================================================================
# 路径规划 — DWA
# ====================================================================
# 都用 SI 单位,在与硬件通信时再转 mm/mrad
DWA_V_MAX               = 0.25    # m/s,留余量不用 0.5
DWA_V_MIN               = -0.05   # m/s,允许小幅倒退
DWA_W_MAX               = 1.5     # rad/s
DWA_A_V_MAX             = 0.5     # m/s^2 (Jetson 自己 ramp)
DWA_A_W_MAX             = 3.0     # rad/s^2
DWA_V_RES               = 0.03    # 采样分辨率
DWA_W_RES               = 0.15
DWA_DT                  = 0.1     # 预测步长
DWA_PREDICT_TIME        = 1.2     # 预测时长 (秒)
DWA_SAFE_DIST_M         = 0.12    # 离障碍最少留 12cm (车半宽 ~7.5cm)

# DWA 代价权重
DWA_W_GOAL              = 1.0     # 朝向目标
DWA_W_OBS               = 1.5     # 远离障碍
DWA_W_SPEED             = 0.3     # 偏好高速

# F3 专用:把障碍按估速外推
F3_OBSTACLE_LOOKAHEAD_S = 1.0

# ====================================================================
# 任务终止条件
# ====================================================================
# 检测到"已经穿出场地"的条件:车前方一定距离内没有任何点 (车出门后看不到墙)
EXIT_CLEAR_DIST_MM      = 1500
EXIT_CONFIRM_TICKS      = 8       # 连续 N 帧满足才算到达

# ====================================================================
# F2 障碍记录 + 立方体避障
# ====================================================================
F2_OBSTACLE_LOG_PATH    = "logs/f2_obstacles.csv"
# 障碍间最小距离 ~350mm, 合并阈值 250mm 既能消重又不会误合两个不同 cube
F2_OBS_MERGE_DIST_MM    = 250
# 必须看到 N 次才"置信" (CSV 仍然保留所有, 但置信标 0/1)
F2_OBS_MIN_HITS         = 3
# DBSCAN 后过滤: 只保留这范围半径的 cluster (排除噪声 + 墙体)
F2_CUBE_MIN_RADIUS_MM   = 50      # 小于此值 = 噪声点
F2_CUBE_MAX_RADIUS_MM   = 200     # 大于此值 = 墙体或多块连一起
# APF 风格立方体反推: 让车在 SimpleDWA 之外自动绕开 cube
F2_CUBE_AVOID_LOOK_MM   = 1500    # 只考虑前方此距离内的 cube
F2_CUBE_AVOID_MAX_Y_MM  = 420     # cube 横向偏离 > 此值就不需要躲 (本来就不挡路)
F2_CUBE_AVOID_GAIN_DEG  = 20.0    # 单个 cube 最强贡献角度
F2_CUBE_AVOID_MAX_DEG   = 34.0    # 所有 cube 反推 bias 合力上限
F2_F3_PASS_GATE_HEADING_LIMIT_DEG = 14.0  # 避障功能穿门阶段允许稍大转向
LEFT_SCRAPE_RIGHT_BIAS_SCALE = 1.25       # 前方/左前障碍略加强向右避让
