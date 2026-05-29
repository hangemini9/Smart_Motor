"""
功能 2: 静态立方体避障 + 障碍坐标记录.

设计:
- 导航主框架完全复用 F1: pass-gate / exit_bias / sides_open 退出 / hard_stop /
  gate_balance / 兜底里程. 因为出口段是同一个物理出口.
- 中段新增:
    * DBSCAN 立方体检测 (过滤墙 + 噪声)
    * 障碍中心 车体帧 → 场地帧 (用 odom 位姿)
    * ObstacleMap 累积去重 + 置信度
    * APF 风格反推: 近距正前方 cube 给 goal_heading 一个偏角, 自然绕开
    * 实时 Web Dashboard 推送 + 退出时 CSV 落盘

不用 FullDWA, 因为 F1 的 SimpleDWA 已经把 wall/hard_stop/gap 处理得很好,
APF 偏置叠到 goal_heading 上既简单又能用 F1 现成的轨迹规划.
"""
import csv
import math
import os
import time
from dataclasses import dataclass
from typing import List

import config as cfg
from debug_controller import controller
from dwa_planner import SimpleDWA
from logger import get_logger
from perception import (
    cluster_obstacles,
    detect_gap_in_front,
    filter_cloud,
    find_front_min_dist,
    gap_width_mm,
    radius_outlier_removal,
    transform_to_field,
)

logger = get_logger(__name__)


# =====================================================================
# 场地帧障碍累积
# =====================================================================
@dataclass
class FieldObstacle:
    x_mm: float
    y_mm: float
    radius_mm: float
    hits: int = 1


class ObstacleMap:
    """场地帧障碍累积. 距离阈值合并; 置信度 = hits."""

    def __init__(self):
        self.obstacles: List[FieldObstacle] = []

    def add(self, x_mm, y_mm, radius_mm):
        for o in self.obstacles:
            if math.hypot(o.x_mm - x_mm, o.y_mm - y_mm) < cfg.F2_OBS_MERGE_DIST_MM:
                # 加权平均位置, 半径取大
                w_new = 1.0
                w_old = float(o.hits)
                o.x_mm = (o.x_mm * w_old + x_mm * w_new) / (w_old + w_new)
                o.y_mm = (o.y_mm * w_old + y_mm * w_new) / (w_old + w_new)
                o.radius_mm = max(o.radius_mm, radius_mm)
                o.hits += 1
                return
        self.obstacles.append(FieldObstacle(x_mm, y_mm, radius_mm))

    def confident(self) -> List[FieldObstacle]:
        return [o for o in self.obstacles if o.hits >= cfg.F2_OBS_MIN_HITS]

    def dump_csv(self, path):
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        with open(path, 'w', newline='', encoding='utf-8') as f:
            w = csv.writer(f)
            w.writerow(['id', 'x_mm', 'y_mm', 'radius_mm', 'hits', 'confident'])
            for i, o in enumerate(self.obstacles):
                w.writerow([
                    i,
                    f'{o.x_mm:.1f}',
                    f'{o.y_mm:.1f}',
                    f'{o.radius_mm:.1f}',
                    o.hits,
                    int(o.hits >= cfg.F2_OBS_MIN_HITS),
                ])
        logger.info("障碍坐标已写入 %s (共 %d 条, 置信 %d 条)",
                    path, len(self.obstacles), len(self.confident()))


# =====================================================================
# APF: 立方体反推 bias
# =====================================================================
def _apf_cube_bias(cube_clusters) -> float:
    """对车前方近处立方体计算反推 bias (度).

    每个 cube 贡献一个偏角:
    - 距离越近 (cx 小)        → 推力越强
    - 横向偏离越小 (|cy| 小)  → 推力越强 (越在车正前方越要躲)
    - cy > 0 (cube 在车左) → bias < 0 (车右偏躲开)
    - cy < 0 (cube 在车右) → bias > 0 (车左偏躲开)
    - cube 在车后 / 距离太远 / 横向太偏 → 不贡献
    """
    total = 0.0
    look = cfg.F2_CUBE_AVOID_LOOK_MM
    max_y = cfg.F2_CUBE_AVOID_MAX_Y_MM
    for c in cube_clusters:
        if c.cx_mm <= 0 or c.cx_mm > look:
            continue
        if abs(c.cy_mm) > max_y:
            continue
        distance_factor = (look - c.cx_mm) / look          # 0~1
        center_factor = (max_y - abs(c.cy_mm)) / max_y     # 0~1
        magnitude = cfg.F2_CUBE_AVOID_GAIN_DEG * distance_factor * center_factor
        if c.cy_mm >= -50:
            # 实车反馈左侧容易轻微剐蹭: 对正前/左前障碍略多给右偏。
            magnitude *= cfg.LEFT_SCRAPE_RIGHT_BIAS_SCALE
        total += -math.copysign(magnitude, c.cy_mm)
    return max(-cfg.F2_CUBE_AVOID_MAX_DEG,
               min(cfg.F2_CUBE_AVOID_MAX_DEG, total))


# =====================================================================
# PlannerF2
# =====================================================================
class PlannerF2:
    def __init__(self, link, lidar_buffer, tracker):
        self.link = link
        self.lidar = lidar_buffer
        self.tracker = tracker
        self.dwa = SimpleDWA()
        self.obs_map = ObstacleMap()
        self.exit_confirm_cnt = 0
        self.start_pose = None
        self._last_gap_log_ts = 0.0
        self._last_obs_log_ts = 0.0
        self.pass_gate_mode = False

    # ----- helpers (照搬 F1) -----
    @staticmethod
    def _side_min_dist(cloud, lo_deg, hi_deg):
        md = float("inf")
        for ang, dist in cloud:
            a = ang
            if a > 180:
                a -= 360
            if lo_deg <= a <= hi_deg and dist < md:
                md = dist
        return md

    def _fallback_heading(self, pose):
        return max(-30.0, min(30.0, math.degrees(-pose.yaw_rad)))

    @staticmethod
    def _gate_balance_correction(left_diag_min, right_diag_min):
        left_seen = math.isfinite(left_diag_min)
        right_seen = math.isfinite(right_diag_min)
        if left_seen and right_seen:
            correction = -0.015 * (right_diag_min - left_diag_min)
            return max(-6.0, min(6.0, correction))
        if left_seen and left_diag_min < 500:
            return -4.0
        if right_seen and right_diag_min < 500:
            return 4.0
        return 0.0

    def _choose_goal_heading(self, cloud, pose, traveled):
        gap = detect_gap_in_front(cloud, sector_half_deg=70)
        gap_width = 0.0

        if gap is None:
            return self._fallback_heading(pose), None, gap_width

        gap_center_deg, gap_dist, gap_span = gap
        gap_width = gap_width_mm(gap)
        if gap_width < cfg.EXIT_MIN_PASSABLE_WIDTH_MM:
            return self._fallback_heading(pose), None, gap_width

        goal_heading = gap_center_deg
        if gap_width < cfg.GAP_WIDTH_MM * 1.25:
            goal_heading = max(-18.0, min(18.0, goal_heading))

        if (time.time() - self._last_gap_log_ts) > 1.0:
            self._last_gap_log_ts = time.time()
            logger.info(
                "gap center=%.1fdeg dist=%.0fmm span=%.1fdeg width=%.0fmm traveled=%.0fmm",
                gap_center_deg,
                gap_dist,
                gap_span,
                gap_width,
                traveled,
            )

        return goal_heading, gap, gap_width

    # ----- F2 专有: 障碍检测 + 累积 + 推送 -----
    def _process_obstacles(self, cloud, pose):
        """DBSCAN → 过滤 → 转场地帧 → 累积 → 推 web. 返回车体帧 cube list."""
        clusters = cluster_obstacles(cloud)
        cube_clusters = [
            c for c in clusters
            if cfg.F2_CUBE_MIN_RADIUS_MM <= c.radius_mm <= cfg.F2_CUBE_MAX_RADIUS_MM
        ]

        for c in cube_clusters:
            fx, fy = transform_to_field(c.cx_mm, c.cy_mm,
                                        pose.x_mm, pose.y_mm, pose.yaw_rad)
            # 只记录场地内的障碍 (粗略边界 + 300mm 余量, 排除门框/外部杂物)
            if (-300 < fx < cfg.FIELD_LENGTH_MM + 300 and
                    -(cfg.FIELD_WIDTH_MM / 2 + 300) < fy < (cfg.FIELD_WIDTH_MM / 2 + 300)):
                # 半径取 cluster 实测和约定值的较大者 (DBSCAN 通常低估)
                self.obs_map.add(fx, fy,
                                 max(c.radius_mm, cfg.OBSTACLE_SIZE_MM / 2))

        # 实时推送 — 只推置信障碍
        controller.update_live(
            obstacles_field_mm=[
                [round(o.x_mm, 1), round(o.y_mm, 1),
                 round(o.radius_mm, 1), o.hits]
                for o in self.obs_map.confident()
            ]
        )
        return cube_clusters

    # ----- 主循环 -----
    def run(self, stop_check):
        logger.info("F2 start")
        self.link.reset_odom()
        time.sleep(0.05)
        self.tracker.reset(self.link.state.enc_l, self.link.state.enc_r)
        self.start_pose = self.tracker.get_pose()
        self.pass_gate_mode = False
        self.obs_map = ObstacleMap()

        dt = 1.0 / cfg.CONTROL_LOOP_HZ
        while not stop_check():
            t0 = time.time()
            cloud = self.lidar.snapshot(max_age_s=0.5)
            if not cloud:
                self.link.ping()
                time.sleep(dt)
                continue

            cloud = filter_cloud(cloud)
            cloud = radius_outlier_removal(cloud)

            # ---- 锥扫 (跟 F1 一致) ----
            front_stop_min = find_front_min_dist(cloud, half_deg=12)
            front_min = find_front_min_dist(cloud, half_deg=40)
            left_min = self._side_min_dist(cloud, 60, 120)
            right_min = self._side_min_dist(cloud, -120, -60)
            left_diag_min = self._side_min_dist(cloud, 10, 45)
            right_diag_min = self._side_min_dist(cloud, -45, -10)

            pose = self.tracker.get_pose()
            traveled = math.hypot(
                pose.x_mm - self.start_pose.x_mm,
                pose.y_mm - self.start_pose.y_mm,
            )

            # ---- F2 专有: 障碍累积 ----
            cube_clusters = self._process_obstacles(cloud, pose)

            # ---- 退出判定 (跟 F1 一致: 前方开阔 + 任意一侧开阔) ----
            exit_clear = front_stop_min > cfg.EXIT_CLEAR_DIST_MM
            sides_open = (left_min > cfg.F1_EXIT_SIDE_CLEAR_MM or
                          right_min > cfg.F1_EXIT_SIDE_CLEAR_MM)
            fail_safe = traveled > cfg.F1_EXIT_FAILSAFE_MM

            if fail_safe or (traveled > cfg.F1_EXIT_TRAVELED_MM
                             and exit_clear and sides_open):
                self.exit_confirm_cnt += 1
                if self.exit_confirm_cnt >= cfg.EXIT_CONFIRM_TICKS:
                    logger.info(
                        "F2 exit reached (traveled=%.0fmm sides=%.0f/%.0f "
                        "front_stop=%.0f failsafe=%d). 累积 %d 障碍, 置信 %d",
                        traveled, left_min, right_min, front_stop_min,
                        int(fail_safe),
                        len(self.obs_map.obstacles),
                        len(self.obs_map.confident()),
                    )
                    self.link.set_velocity(0, 0)
                    time.sleep(0.1)
                    self.obs_map.dump_csv(cfg.F2_OBSTACLE_LOG_PATH)
                    self.link.function_done()
                    return
            else:
                self.exit_confirm_cnt = 0

            # ---- 目标朝向 (跟 F1 一致) ----
            goal_heading, gap, gap_width = self._choose_goal_heading(
                cloud, pose, traveled
            )
            raw_goal_heading = goal_heading
            front_min_for_dwa = front_min

            # 穿门模式判定 (跟 F1 一致)
            if (not self.pass_gate_mode and gap is not None
                    and traveled > cfg.F1_PASS_GATE_TRAVELED_MM
                    and abs(raw_goal_heading) <= cfg.F1_PASS_GATE_CENTER_DEG):
                self.pass_gate_mode = True
                logger.info(
                    "F2 pass-gate mode on: traveled=%.0fmm heading=%.1fdeg width=%.0fmm",
                    traveled, raw_goal_heading, gap_width,
                )

            # 渐进出口 bias (跟 F1 一致)
            bias_deg = 0.0
            if gap is not None and traveled > cfg.F1_EXIT_BIAS_START_MM:
                if self.pass_gate_mode:
                    bias_scale = 1.0
                else:
                    bias_span = max(
                        1.0,
                        cfg.F1_PASS_GATE_TRAVELED_MM - cfg.F1_EXIT_BIAS_START_MM,
                    )
                    bias_scale = min(1.0, max(0.0,
                        (traveled - cfg.F1_EXIT_BIAS_START_MM) / bias_span))
                bias_deg = cfg.F1_EXIT_BIAS_DEG * bias_scale
                goal_heading = max(-30.0, min(30.0, goal_heading + bias_deg))

            # ---- F2 专有: APF 立方体反推 ----
            # 穿门模式下减弱立方体反推 (此时主要任务是对中出口, 不应被远处 cube 拽偏)
            cube_bias_deg = _apf_cube_bias(cube_clusters)
            if self.pass_gate_mode:
                cube_bias_deg *= 0.3
            goal_heading += cube_bias_deg

            # 穿门时的门框平衡 (跟 F1 一致)
            if self.pass_gate_mode:
                gate_balance_deg = self._gate_balance_correction(
                    left_diag_min, right_diag_min,
                )
                goal_heading += gate_balance_deg
                limit = cfg.F2_F3_PASS_GATE_HEADING_LIMIT_DEG
                goal_heading = max(-limit, min(limit, goal_heading))
                front_min_for_dwa = max(front_min, cfg.F1_PASS_GATE_FRONT_FLOOR_MM)
            else:
                gate_balance_deg = 0.0

            # ---- 速度: 沿用 F1 的 SimpleDWA ----
            v, w = self.dwa.compute(
                front_min_for_dwa,
                goal_heading,
                left_min,
                right_min,
                hard_stop_dist_mm=front_stop_min,
            )
            self.link.set_velocity(v, w)

            # ---- Trace ----
            controller.trace_row(
                'F2', pose, front_min, len(cube_clusters), goal_heading,
                tag=(
                    f"gap={int(gap[1]) if gap else -1};w={gap_width:.0f};"
                    f"stop={front_stop_min:.0f};pass={int(self.pass_gate_mode)};"
                    f"eff={front_min_for_dwa:.0f};bias={bias_deg:.1f};"
                    f"bal={gate_balance_deg:.1f};cubes={len(cube_clusters)};"
                    f"cube_bias={cube_bias_deg:.1f};"
                    f"map={len(self.obs_map.obstacles)};"
                    f"conf={len(self.obs_map.confident())}"
                ),
            )

            # ---- 节流日志 (障碍累积情况) ----
            now = time.time()
            if now - self._last_obs_log_ts > 2.0:
                self._last_obs_log_ts = now
                conf_list = self.obs_map.confident()
                logger.info(
                    "F2 traveled=%.0f cubes_now=%d map=%d conf=%d cube_bias=%.1f",
                    traveled, len(cube_clusters),
                    len(self.obs_map.obstacles), len(conf_list),
                    cube_bias_deg,
                )

            sleep = dt - (time.time() - t0)
            if sleep > 0:
                time.sleep(sleep)

        # 中途退出也保存 CSV
        self.link.set_velocity(0, 0)
        self.obs_map.dump_csv(cfg.F2_OBSTACLE_LOG_PATH)
        logger.info("F2 stopped (累积 %d 障碍, 置信 %d)",
                    len(self.obs_map.obstacles), len(self.obs_map.confident()))
