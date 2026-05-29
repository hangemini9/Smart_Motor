"""
功能 3: 横向移动立方体避障 + 出口穿越.

策略:
- 导航主框架复用已经跑通的 F1: 找出口缺口、pass-gate、出口 bias、
  门框平衡、窄锥硬停、严格退出判定。
- 障碍检测复用 F2 的立方体过滤: DBSCAN 后按半径筛 15-20cm 方块。
- F3 专有部分:
    * 把每帧 cube 转到场地帧, 跨帧匹配估计场地帧速度。
    * 再转回当前车体帧, 预测横向移动障碍是否会在未来几秒穿过车道。
    * 若有碰撞时间窗, 先停车让行; 否则给 goal_heading 一个温和避障 bias。

这个版本偏保守: 横向移动障碍靠近车道时宁愿等它过去, 不做激进抢行。
"""
import math
import time
from dataclasses import dataclass
from typing import List, Tuple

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


@dataclass
class MovingTrack:
    tid: int
    x_mm: float
    y_mm: float
    radius_mm: float
    vx_mm_s: float = 0.0
    vy_mm_s: float = 0.0
    hits: int = 1
    last_ts: float = 0.0


@dataclass
class RobotFrameObstacle:
    x_mm: float
    y_mm: float
    radius_mm: float
    vx_mm_s: float
    vy_mm_s: float
    hits: int


class MovingObstacleTracker:
    """场地帧动态障碍跟踪, 避免把车自身运动误算成障碍速度."""

    def __init__(self):
        self.tracks: List[MovingTrack] = []
        self._next_id = 1

    def reset(self):
        self.tracks = []
        self._next_id = 1

    @staticmethod
    def _cap_velocity(vx, vy):
        cap = cfg.F3_OBS_SPEED_MAX_MM_S
        mag = math.hypot(vx, vy)
        if mag > cap and mag > 1e-6:
            scale = cap / mag
            return vx * scale, vy * scale
        return vx, vy

    def update(self, cube_clusters, pose, now_ts):
        detections = []
        for c in cube_clusters:
            fx, fy = transform_to_field(
                c.cx_mm,
                c.cy_mm,
                pose.x_mm,
                pose.y_mm,
                pose.yaw_rad,
            )
            if (-300 < fx < cfg.FIELD_LENGTH_MM + 500 and
                    -(cfg.FIELD_WIDTH_MM / 2 + 500) < fy < (cfg.FIELD_WIDTH_MM / 2 + 500)):
                detections.append((fx, fy, max(c.radius_mm, cfg.OBSTACLE_SIZE_MM / 2)))

        assigned = set()
        for fx, fy, radius in detections:
            best_i = None
            best_d = float("inf")
            for i, tr in enumerate(self.tracks):
                if i in assigned:
                    continue
                d = math.hypot(tr.x_mm - fx, tr.y_mm - fy)
                if d < best_d:
                    best_i = i
                    best_d = d

            if best_i is not None and best_d <= cfg.F3_TRACK_MATCH_MM:
                tr = self.tracks[best_i]
                assigned.add(best_i)
                dt = max(1e-3, now_ts - tr.last_ts)
                raw_vx = (fx - tr.x_mm) / dt
                raw_vy = (fy - tr.y_mm) / dt
                raw_vx, raw_vy = self._cap_velocity(raw_vx, raw_vy)
                alpha = cfg.F3_TRACK_VEL_ALPHA
                if tr.hits <= 1:
                    tr.vx_mm_s, tr.vy_mm_s = raw_vx, raw_vy
                else:
                    tr.vx_mm_s = (1.0 - alpha) * tr.vx_mm_s + alpha * raw_vx
                    tr.vy_mm_s = (1.0 - alpha) * tr.vy_mm_s + alpha * raw_vy
                    tr.vx_mm_s, tr.vy_mm_s = self._cap_velocity(
                        tr.vx_mm_s,
                        tr.vy_mm_s,
                    )
                tr.x_mm = fx
                tr.y_mm = fy
                tr.radius_mm = max(tr.radius_mm, radius)
                tr.hits += 1
                tr.last_ts = now_ts
            else:
                self.tracks.append(MovingTrack(
                    tid=self._next_id,
                    x_mm=fx,
                    y_mm=fy,
                    radius_mm=radius,
                    last_ts=now_ts,
                ))
                self._next_id += 1

        self.tracks = [
            tr for tr in self.tracks
            if now_ts - tr.last_ts <= cfg.F3_TRACK_MAX_AGE_S
        ]

    def as_robot_frame(self, pose) -> List[RobotFrameObstacle]:
        c = math.cos(-pose.yaw_rad)
        s = math.sin(-pose.yaw_rad)
        out = []
        for tr in self.tracks:
            dx = tr.x_mm - pose.x_mm
            dy = tr.y_mm - pose.y_mm
            xb = c * dx - s * dy
            yb = s * dx + c * dy
            vx_b = c * tr.vx_mm_s - s * tr.vy_mm_s
            vy_b = s * tr.vx_mm_s + c * tr.vy_mm_s
            out.append(RobotFrameObstacle(
                x_mm=xb,
                y_mm=yb,
                radius_mm=tr.radius_mm,
                vx_mm_s=vx_b,
                vy_mm_s=vy_b,
                hits=tr.hits,
            ))
        return out

    def web_payload(self):
        return [
            [round(tr.x_mm, 1), round(tr.y_mm, 1), round(tr.radius_mm, 1), tr.hits]
            for tr in self.tracks
            if tr.hits >= 2
        ]


def _moving_speed_mm_s(obs: RobotFrameObstacle) -> float:
    return math.hypot(obs.vx_mm_s, obs.vy_mm_s)


def _expected_robot_speed_mm_s() -> float:
    cap = controller.get_live_snapshot().get("cap")
    if cap is None:
        return max(40.0, float(cfg.V_CRUISE_MM_S))
    return max(40.0, min(float(cfg.V_CRUISE_MM_S), float(cap)))


def _dynamic_avoidance(obstacles: List[RobotFrameObstacle], pass_gate_mode: bool):
    """返回 (should_yield, heading_bias_deg, moving_count, nearest_x, min_ttc)."""
    v_robot = _expected_robot_speed_mm_s()
    lane_half = cfg.ROBOT_WIDTH_MM / 2 + cfg.OBSTACLE_SIZE_MM / 2 + cfg.F3_CROSSING_MARGIN_MM
    bias_total = 0.0
    should_yield = False
    moving_count = 0
    nearest_x = float("inf")
    min_ttc = float("inf")

    for o in obstacles:
        if o.x_mm <= 120 or o.x_mm > cfg.F3_CROSSING_LOOK_MM:
            continue
        if abs(o.y_mm) > (lane_half + 500):
            continue

        nearest_x = min(nearest_x, o.x_mm)
        speed = _moving_speed_mm_s(o)
        is_moving = speed >= cfg.F3_MOVING_SPEED_MIN_MM_S and o.hits >= 2
        if is_moving:
            moving_count += 1

        # 绕行 bias: 越近、越靠近车道中心, 偏置越强。
        lateral_future = o.y_mm + o.vy_mm_s * 0.5
        if abs(lateral_future) < 1.0:
            lateral_future = 1.0
        distance_factor = max(0.0, (cfg.F3_CROSSING_LOOK_MM - o.x_mm) / cfg.F3_CROSSING_LOOK_MM)
        center_factor = max(0.0, (lane_half + 200 - abs(o.y_mm)) / (lane_half + 200))
        bias = cfg.F3_DYNAMIC_BIAS_GAIN_DEG * distance_factor * center_factor
        if lateral_future >= -50:
            # 实车反馈左侧容易轻微剐蹭: 对正前/左前动态障碍略多给右偏。
            bias *= cfg.LEFT_SCRAPE_RIGHT_BIAS_SCALE
        bias_total += -math.copysign(bias, lateral_future)

        # 横穿预测: 车到达障碍 x 位置时, 障碍是否也在车道宽度内。
        t_robot = max(0.0, (o.x_mm - lane_half) / v_robot)
        if t_robot <= cfg.F3_CROSSING_HORIZON_S:
            y_at_cross = o.y_mm + o.vy_mm_s * t_robot
            x_at_cross = o.x_mm + o.vx_mm_s * t_robot
            if 80 < x_at_cross < cfg.F3_CROSSING_LOOK_MM and abs(y_at_cross) < lane_half:
                # 刚看到的障碍还没有可靠速度时, 只在已经压到近前时停车。
                if is_moving or o.x_mm < 650:
                    should_yield = True
                    min_ttc = min(min_ttc, t_robot)

        # 近距离兜底: 方块已经在车道内, 先停。
        if o.x_mm < 520 and abs(o.y_mm) < lane_half:
            should_yield = True
            min_ttc = min(min_ttc, max(0.0, o.x_mm / v_robot))

    if pass_gate_mode:
        bias_total *= 0.3

    bias_total = max(-cfg.F3_DYNAMIC_BIAS_MAX_DEG,
                     min(cfg.F3_DYNAMIC_BIAS_MAX_DEG, bias_total))
    return should_yield, bias_total, moving_count, nearest_x, min_ttc


class PlannerF3:
    def __init__(self, link, lidar_buffer, tracker):
        self.link = link
        self.lidar = lidar_buffer
        self.tracker = tracker
        self.dwa = SimpleDWA()
        self.moving = MovingObstacleTracker()
        self.exit_confirm_cnt = 0
        self.start_pose = None
        self._last_gap_log_ts = 0.0
        self._last_obs_log_ts = 0.0
        self.pass_gate_mode = False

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

    @staticmethod
    def _cube_clusters(cloud):
        clusters = cluster_obstacles(cloud)
        return [
            c for c in clusters
            if c.cx_mm > -150
            and cfg.F2_CUBE_MIN_RADIUS_MM <= c.radius_mm <= cfg.F2_CUBE_MAX_RADIUS_MM
        ]

    def run(self, stop_check):
        logger.info("F3 start")
        self.link.reset_odom()
        time.sleep(0.05)
        self.tracker.reset(self.link.state.enc_l, self.link.state.enc_r)
        self.start_pose = self.tracker.get_pose()
        self.pass_gate_mode = False
        self.moving.reset()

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

            cube_clusters = self._cube_clusters(cloud)
            now_ts = time.time()
            self.moving.update(cube_clusters, pose, now_ts)
            dyn_obs = self.moving.as_robot_frame(pose)
            controller.update_live(obstacles_field_mm=self.moving.web_payload())

            exit_clear = front_stop_min > cfg.EXIT_CLEAR_DIST_MM
            sides_open = (
                left_min > cfg.F1_EXIT_SIDE_CLEAR_MM
                or right_min > cfg.F1_EXIT_SIDE_CLEAR_MM
            )
            fail_safe = traveled > cfg.F1_EXIT_FAILSAFE_MM
            primary_ok = (
                traveled > cfg.F1_EXIT_TRAVELED_MM
                and exit_clear
                and sides_open
            )
            if fail_safe or primary_ok:
                self.exit_confirm_cnt += 1
                if self.exit_confirm_cnt >= cfg.EXIT_CONFIRM_TICKS:
                    logger.info(
                        "F3 exit reached (traveled=%.0fmm sides=L%.0f/R%.0f "
                        "front_stop=%.0f failsafe=%d)",
                        traveled, left_min, right_min, front_stop_min,
                        int(fail_safe),
                    )
                    self.link.set_velocity(0, 0)
                    time.sleep(0.1)
                    self.link.function_done()
                    return
            else:
                self.exit_confirm_cnt = 0

            goal_heading, gap, gap_width = self._choose_goal_heading(
                cloud, pose, traveled
            )
            raw_goal_heading = goal_heading
            front_min_for_dwa = front_min

            if (
                not self.pass_gate_mode
                and gap is not None
                and traveled > cfg.F1_PASS_GATE_TRAVELED_MM
                and abs(raw_goal_heading) <= cfg.F1_PASS_GATE_CENTER_DEG
            ):
                self.pass_gate_mode = True
                logger.info(
                    "F3 pass-gate mode on: traveled=%.0fmm heading=%.1fdeg width=%.0fmm",
                    traveled,
                    raw_goal_heading,
                    gap_width,
                )

            bias_deg = 0.0
            if gap is not None and traveled > cfg.F1_EXIT_BIAS_START_MM:
                if self.pass_gate_mode:
                    bias_scale = 1.0
                else:
                    bias_span = max(
                        1.0,
                        cfg.F1_PASS_GATE_TRAVELED_MM - cfg.F1_EXIT_BIAS_START_MM,
                    )
                    bias_scale = min(
                        1.0,
                        max(0.0, (traveled - cfg.F1_EXIT_BIAS_START_MM) / bias_span),
                    )
                bias_deg = cfg.F1_EXIT_BIAS_DEG * bias_scale
                goal_heading = max(-30.0, min(30.0, goal_heading + bias_deg))

            should_yield, dyn_bias_deg, moving_count, nearest_x, min_ttc = _dynamic_avoidance(
                dyn_obs,
                self.pass_gate_mode,
            )
            goal_heading += dyn_bias_deg

            if self.pass_gate_mode:
                gate_balance_deg = self._gate_balance_correction(
                    left_diag_min,
                    right_diag_min,
                )
                goal_heading += gate_balance_deg
                limit = cfg.F2_F3_PASS_GATE_HEADING_LIMIT_DEG
                goal_heading = max(-limit, min(limit, goal_heading))
                front_min_for_dwa = max(front_min, cfg.F1_PASS_GATE_FRONT_FLOOR_MM)
            else:
                gate_balance_deg = 0.0
                goal_heading = max(-35.0, min(35.0, goal_heading))

            v, w = self.dwa.compute(
                front_min_for_dwa,
                goal_heading,
                left_min,
                right_min,
                hard_stop_dist_mm=front_stop_min,
            )

            if should_yield:
                v, w = 0.0, 0.0

            self.link.set_velocity(v, w)

            controller.trace_row(
                "F3",
                pose,
                front_min,
                len(cube_clusters),
                goal_heading,
                tag=(
                    f"gap={int(gap[1]) if gap else -1};w={gap_width:.0f};"
                    f"stop={front_stop_min:.0f};pass={int(self.pass_gate_mode)};"
                    f"eff={front_min_for_dwa:.0f};bias={bias_deg:.1f};"
                    f"bal={gate_balance_deg:.1f};cubes={len(cube_clusters)};"
                    f"tracks={len(dyn_obs)};mov={moving_count};"
                    f"dyn_bias={dyn_bias_deg:.1f};yield={int(should_yield)};"
                    f"near={nearest_x if math.isfinite(nearest_x) else -1:.0f};"
                    f"ttc={min_ttc if math.isfinite(min_ttc) else -1:.1f}"
                ),
            )

            now = time.time()
            if now - self._last_obs_log_ts > 1.0:
                self._last_obs_log_ts = now
                logger.info(
                    "F3 traveled=%.0f cubes=%d tracks=%d moving=%d "
                    "yield=%d dyn_bias=%.1f near=%.0f ttc=%.1f",
                    traveled,
                    len(cube_clusters),
                    len(dyn_obs),
                    moving_count,
                    int(should_yield),
                    dyn_bias_deg,
                    nearest_x if math.isfinite(nearest_x) else -1,
                    min_ttc if math.isfinite(min_ttc) else -1,
                )

            sleep = dt - (time.time() - t0)
            if sleep > 0:
                time.sleep(sleep)

        self.link.set_velocity(0, 0)
        logger.info("F3 stopped")
