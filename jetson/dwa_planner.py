"""
DWA (Dynamic Window Approach) 路径规划核心.

两套接口:
- SimpleDWA: 反应式简版. 不预测轨迹, 直接用前方扇区距离决定 (v, w).
             速度快, 调参简单, 适合 F1 单纯前进+缺口对准.
- FullDWA:   完整 DWA. 速度采样 + 轨迹预测 + 多代价加权.
             支持移动障碍 (障碍带速度向量, 预测时外推).

约定:
- 输入障碍: list of (x_m, y_m) 在车体帧 (米, 0=车中心, +X=前)
            FullDWA 可选传入 (x_m, y_m, vx_m_s, vy_m_s) 处理动态障碍
- 输入目标: goal_heading_deg = 期望朝向 (车体帧, 度, 0=前进, +=左转)
- 输出: (v_mm_s, w_mrad_s) — 直接喂给 ChassisLink.set_velocity
"""
import math
from dataclasses import dataclass
from typing import List, Tuple, Optional, Union

import numpy as np

import config as cfg
from logger import get_logger

logger = get_logger(__name__)


# ----------------------------------------------------------------------
# 简单反应式版本 — 用于 F1
# ----------------------------------------------------------------------
class SimpleDWA:
    """根据前方扇区最近障碍距离 + 目标朝向, P 控制输出."""

    def __init__(self):
        self.last_v = 0.0
        self.last_w = 0.0

    def compute(self, front_min_dist_mm: float, goal_heading_deg: float,
                left_min_dist_mm: float = float('inf'),
                right_min_dist_mm: float = float('inf'),
                hard_stop_dist_mm: float = None
                ) -> Tuple[float, float]:
        """
        front_min_dist_mm: 车前方扇区最近障碍 (没有 → inf)
        goal_heading_deg:  目标朝向 (0=前, 正=左转)
        left/right_min_dist_mm: 两侧最近距离, 用于贴墙保护
        """
        # 1) 速度: 距离越近越慢. 阈值留够刹车 + LiDAR 100ms 延迟余量.
        hard_stop_threshold = getattr(cfg, "F1_HARD_STOP_MM", 220)
        if (hard_stop_dist_mm if hard_stop_dist_mm is not None else front_min_dist_mm) < hard_stop_threshold:
            # 急停 — 同时 w=0, 让 MCU 走 Motor_Stop 硬刹车路径.
            # 否则 V 0 w(!=0) 会被 MCU 当成"原地旋转", PID 慢慢收, 车带惯性继续撞.
            self.last_v = 0.0
            self.last_w = 0.0
            return 0.0, 0.0
        elif front_min_dist_mm < 350:
            v = cfg.V_CRUISE_MM_S * 0.25         # 蠕动接近
        elif front_min_dist_mm < 650:
            v = cfg.V_CRUISE_MM_S * 0.5          # 慢速
        else:
            v = cfg.V_CRUISE_MM_S                # 全速巡航

        # 2) 角速度: P 控制对准目标 (Kp 调小, 防止冲向墙的急转)
        Kp = 15.0  # mrad/s per deg
        w = Kp * goal_heading_deg

        # 3) 障碍近时压制转向 — 优先减速, 别瞎拐
        if front_min_dist_mm < 600:
            w *= 0.3

        # 4) 两侧太近 → 往中间偏一点
        side_safe = 120
        if right_min_dist_mm < side_safe:
            w += 300   # 向左偏
        if left_min_dist_mm < side_safe:
            w -= 300

        # 5) 限幅: 角速度最大 1500 mrad/s
        v = max(-cfg.V_MAX_MM_S * 0.5, min(cfg.V_MAX_MM_S, v))
        w = max(-1500, min(1500, w))

        self.last_v = v
        self.last_w = w
        return v, w


# ----------------------------------------------------------------------
# 完整 DWA — 用于 F2 / F3
# ----------------------------------------------------------------------
@dataclass
class DynamicObstacle:
    x_m: float
    y_m: float
    vx_m_s: float = 0.0
    vy_m_s: float = 0.0
    radius_m: float = 0.1


class FullDWA:
    def __init__(self):
        self.last_v_m_s = 0.0    # 内部用 SI 单位
        self.last_w_rad_s = 0.0

    def compute(self,
                obstacles: List[Union[Tuple[float, float], DynamicObstacle]],
                goal_heading_deg: float,
                allow_reverse: bool = False
                ) -> Tuple[float, float]:
        """
        obstacles: 车体帧障碍, (x_m, y_m) 静态 或 DynamicObstacle 带速度
        goal_heading_deg: 期望朝向 (车体帧 度, 0=前)
        Returns (v_mm_s, w_mrad_s)
        """
        # 归一化障碍输入
        dyn_obs: List[DynamicObstacle] = []
        for o in obstacles:
            if isinstance(o, DynamicObstacle):
                dyn_obs.append(o)
            else:
                dyn_obs.append(DynamicObstacle(o[0], o[1], 0.0, 0.0))

        # 动态窗口
        v_min, v_max, w_min, w_max = self._dynamic_window(allow_reverse)

        best_u = (0.0, 0.0)
        best_cost = float('inf')

        v_samples = np.arange(v_min, v_max + 1e-6, cfg.DWA_V_RES)
        w_samples = np.arange(w_min, w_max + 1e-6, cfg.DWA_W_RES)
        if len(v_samples) == 0: v_samples = np.array([0.0])
        if len(w_samples) == 0: w_samples = np.array([0.0])

        goal_rad = math.radians(goal_heading_deg)

        for v in v_samples:
            for w in w_samples:
                cost = self._evaluate(v, w, dyn_obs, goal_rad)
                if cost is None:
                    continue
                if cost < best_cost:
                    best_cost = cost
                    best_u = (v, w)

        # 兜底: 全部不可行 → 停车并慢慢左转脱困
        if best_cost == float('inf'):
            best_u = (0.0, cfg.DWA_W_MAX * 0.5)
            logger.warning("DWA 无可行解 — 原地左转脱困")

        v_m_s, w_rad_s = best_u
        self.last_v_m_s = v_m_s
        self.last_w_rad_s = w_rad_s
        return v_m_s * 1000.0, w_rad_s * 1000.0   # m→mm, rad→mrad

    def _dynamic_window(self, allow_reverse):
        v_lo_hard = cfg.DWA_V_MIN if allow_reverse else 0.0
        v_min = max(v_lo_hard, self.last_v_m_s - cfg.DWA_A_V_MAX * cfg.DWA_DT)
        v_max = min(cfg.DWA_V_MAX, self.last_v_m_s + cfg.DWA_A_V_MAX * cfg.DWA_DT)
        w_min = max(-cfg.DWA_W_MAX, self.last_w_rad_s - cfg.DWA_A_W_MAX * cfg.DWA_DT)
        w_max = min(cfg.DWA_W_MAX,  self.last_w_rad_s + cfg.DWA_A_W_MAX * cfg.DWA_DT)
        return v_min, v_max, w_min, w_max

    def _evaluate(self, v, w, dyn_obs, goal_rad) -> Optional[float]:
        """返回总代价 (越小越好), 不可行返回 None."""
        x, y, theta = 0.0, 0.0, 0.0
        steps = int(cfg.DWA_PREDICT_TIME / cfg.DWA_DT)
        min_clearance = float('inf')

        for k in range(steps):
            x += v * math.cos(theta) * cfg.DWA_DT
            y += v * math.sin(theta) * cfg.DWA_DT
            theta += w * cfg.DWA_DT
            t_future = (k + 1) * cfg.DWA_DT

            for o in dyn_obs:
                ox = o.x_m + o.vx_m_s * t_future
                oy = o.y_m + o.vy_m_s * t_future
                d = math.hypot(x - ox, y - oy) - o.radius_m
                if d < cfg.DWA_SAFE_DIST_M:
                    return None
                if d < min_clearance:
                    min_clearance = d

        # 朝向代价: 最终朝向与目标的偏差
        heading_err = abs(math.atan2(math.sin(goal_rad - theta),
                                     math.cos(goal_rad - theta)))
        cost_goal = heading_err

        # 障碍代价: 1/clearance (越近代价越大)
        cost_obs = 1.0 / max(min_clearance, 1e-3)

        # 速度代价: 偏好快速
        cost_speed = (cfg.DWA_V_MAX - v)

        return (cfg.DWA_W_GOAL * cost_goal
                + cfg.DWA_W_OBS * cost_obs
                + cfg.DWA_W_SPEED * cost_speed)


# ----------------------------------------------------------------------
# 移动障碍速度估计
# ----------------------------------------------------------------------
class ObstacleVelocityEstimator:
    """跨帧匹配 + 差分估计障碍速度."""

    def __init__(self, match_radius_mm=300, history_window_s=0.5):
        self.match_radius = match_radius_mm
        self.history_window = history_window_s
        self.prev_clusters: list = []   # [(t, [Cluster, ...])]

    def estimate(self, clusters, now_ts) -> List[DynamicObstacle]:
        """
        clusters: 当前帧 perception.cluster_obstacles 结果 (车体帧 mm)
        Returns: list[DynamicObstacle] (车体帧, 米)
        """
        result = []
        # 在历史里找最近一帧 (差 0.2-0.5s) 用于差分
        candidate_prev = None
        for t, cs in self.prev_clusters[::-1]:
            if 0.2 < (now_ts - t) < self.history_window:
                candidate_prev = (t, cs)
                break

        for c in clusters:
            vx, vy = 0.0, 0.0
            if candidate_prev:
                t_prev, prev_cs = candidate_prev
                # 最近邻匹配
                best = None
                best_d = float('inf')
                for pc in prev_cs:
                    d = math.hypot(c.cx_mm - pc.cx_mm, c.cy_mm - pc.cy_mm)
                    if d < best_d and d < self.match_radius:
                        best_d = d; best = pc
                if best is not None:
                    dt = now_ts - t_prev
                    if dt > 0:
                        vx = (c.cx_mm - best.cx_mm) / 1000.0 / dt
                        vy = (c.cy_mm - best.cy_mm) / 1000.0 / dt
                        # 限速 (与场景一致)
                        vmag = math.hypot(vx, vy)
                        cap = cfg.F3_OBS_SPEED_MAX_MM_S / 1000.0
                        if vmag > cap:
                            scale = cap / vmag
                            vx *= scale; vy *= scale
            result.append(DynamicObstacle(
                x_m=c.cx_mm / 1000.0,
                y_m=c.cy_mm / 1000.0,
                vx_m_s=vx, vy_m_s=vy,
                radius_m=max(c.radius_mm / 1000.0, cfg.OBSTACLE_SIZE_MM / 2000.0),
            ))

        # 更新历史
        self.prev_clusters.append((now_ts, list(clusters)))
        # 清理过旧
        cutoff = now_ts - self.history_window * 2
        self.prev_clusters = [(t, cs) for t, cs in self.prev_clusters if t > cutoff]
        return result
