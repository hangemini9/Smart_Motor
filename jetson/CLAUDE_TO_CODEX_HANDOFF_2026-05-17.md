# Claude -> Codex 交接 (F2 更新)

时间: 2026-05-17  接续上份 `CODEX_TO_CLAUDE_HANDOFF_2026-05-17.md`

## 本轮做的事

1. **F1 出口判定收紧** (`config.py`)
   - `F1_EXIT_FAILSAFE_MM`: 2400 → **3500**(覆盖最坏对角 √(2100²+1800²)≈2766 + DWA 绕路余量)
   - 退出条件保持 `(traveled>1900 AND front_clear AND sides_open) OR fail_safe`

2. **F2 完整重写** (`planner_f2.py`)
   - 导航主框架**完全照搬 F1 最新版**: pass-gate / exit_bias / sides_open 退出 / hard_stop / gate_balance / fail_safe
   - 中段新增立方体处理:
     - DBSCAN 聚类 → 过滤 `F2_CUBE_MIN/MAX_RADIUS_MM (50/200)`
     - 车体帧→场地帧累积到 `ObstacleMap`,合并阈值 250mm
     - 置信门槛 `F2_OBS_MIN_HITS=3`
     - APF 风格"反推 bias" 加到 `goal_heading`,自动绕开 cube
     - 穿门模式下 cube_bias *= 0.3,避免远 cube 拽偏对中
   - 实时推 `controller.update_live(obstacles_field_mm=...)` 给 Web Dashboard
   - 退出时 + 中途停止 都 dump `logs/f2_obstacles.csv`

3. **config.py 新增 F2 参数块**
   ```
   F2_OBS_MERGE_DIST_MM = 250
   F2_OBS_MIN_HITS = 3
   F2_CUBE_MIN/MAX_RADIUS_MM = 50/200
   F2_CUBE_AVOID_LOOK_MM = 1500
   F2_CUBE_AVOID_MAX_Y_MM = 300
   F2_CUBE_AVOID_GAIN_DEG = 15.0
   F2_CUBE_AVOID_MAX_DEG = 25.0
   ```

## 用户场地事实(F2 调参依据)

- 3 个立方体,1 个 ~15cm + 2 个 ~20cm
- 障碍间最小间距 35cm
- 离出口最近的 cube ~40cm,**不堵死出口**,但某些角度会遮 LiDAR 看出口
- 入口→出口保证有可行路径

## F2 trace tag 格式

```
gap=;w=;stop=;pass=;eff=;bias=;bal=;cubes=;cube_bias=;map=;conf=
```

## 测试状态

- **未实车测试**。建议先 dry-run 验证障碍记录精度,再真车跑。
- 用户当前 F1 已跑通,正准备开始 F2 测试。

## 已知待办

1. 实车 F2 测试,可能需要调:
   - APF 增益 `F2_CUBE_AVOID_GAIN_DEG` (撞了就升,绕太远就降)
   - cube 半径过滤范围 (漏检/误检时调)
   - 置信门槛(看车速 + LiDAR 看一个 cube 大概几帧)
2. F2 障碍坐标精度受 LiDAR 只见正面影响,中心估计误差 ~100mm(几何限制,无解)
3. F3 (动态障碍) 还没动,等 F2 稳了再做

## 给 Codex 的提醒

- 不要先重构 F1/F2 共享代码(避免破坏 F1 已调好的状态)
- F2 改 APF 算法之前,先看 trace `cube_bias` 字段是不是太激进/太弱
- web dashboard 的 `/obstacles.json` 端点已经有,F2 推送已对接,前端无需改