"""
Function 1 planner: drive from the fixed entrance toward the exit gap.

This is intentionally conservative and simple:
- LiDAR is in the robot frame: +X forward, +Y left, CCW positive.
- We look for a passable front gap, reject gaps that are too narrow for the car,
  then steer toward the gap center.
- A narrow front cone is used for hard stop. A wider front cone only slows down,
  so diagonal wall edges near the gate do not freeze the car.
"""
import math
import time

import config as cfg
from debug_controller import controller
from dwa_planner import SimpleDWA
from logger import get_logger
from perception import (
    detect_gap_in_front,
    filter_cloud,
    find_front_min_dist,
    gap_width_mm,
    radius_outlier_removal,
)

logger = get_logger(__name__)


class PlannerF1:
    def __init__(self, link, lidar_buffer, tracker):
        self.link = link
        self.lidar = lidar_buffer
        self.tracker = tracker
        self.dwa = SimpleDWA()
        self.exit_confirm_cnt = 0
        self.start_pose = None
        self._last_gap_log_ts = 0.0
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
        # Keep field-frame heading close to +X if no reliable gate is visible.
        return max(-30.0, min(30.0, math.degrees(-pose.yaw_rad)))

    @staticmethod
    def _gate_balance_correction(left_diag_min, right_diag_min):
        """Small centering correction while passing between two close posts."""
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

        # The real exit is 300 mm and the car is about 180 mm wide.
        # When the detected gap is close to real gate size, do not aim at a
        # steep diagonal. Bias toward a centered pass-through.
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

    def run(self, stop_check):
        logger.info("F1 start")
        self.link.reset_odom()
        time.sleep(0.05)
        self.tracker.reset(self.link.state.enc_l, self.link.state.enc_r)
        self.start_pose = self.tracker.get_pose()
        self.pass_gate_mode = False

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

            # Narrow cone: hard stop only. Wide cone: slow-down only.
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

            # ---- 到达判定 (收紧版, 防止门前提前退出) ----
            # 必须同时满足: 里程足够 + 前方畅通 + 任意一侧"开阔"(确认已穿过门洞)
            # 出门前: 两侧看到场地墙 ~900mm, < SIDE_CLEAR_MM, 不通过
            # 过门时: 两侧看到门柱 <200mm, 远 < SIDE_CLEAR_MM, 不通过
            # 出门后: 出口有一侧可能仍是墙, 只要求另一侧开阔即可通过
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
                        "F1 exit reached (traveled=%.0fmm sides=L%.0f/R%.0f "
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
                    "F1 pass-gate mode on: traveled=%.0fmm heading=%.1fdeg width=%.0fmm",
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

            if self.pass_gate_mode:
                gate_balance_deg = self._gate_balance_correction(
                    left_diag_min,
                    right_diag_min,
                )
                goal_heading += gate_balance_deg
                goal_heading = max(-10.0, min(10.0, goal_heading))
                # Close diagonal door posts should not look like a full stop after
                # we are already lined up with the exit. The narrow cone still
                # handles real head-on collision.
                front_min_for_dwa = max(front_min, cfg.F1_PASS_GATE_FRONT_FLOOR_MM)
            else:
                gate_balance_deg = 0.0

            v, w = self.dwa.compute(
                front_min_for_dwa,
                goal_heading,
                left_min,
                right_min,
                hard_stop_dist_mm=front_stop_min,
            )
            self.link.set_velocity(v, w)

            controller.trace_row(
                "F1",
                pose,
                front_min,
                0,
                goal_heading,
                tag=(
                    f"gap={int(gap[1]) if gap else -1};w={gap_width:.0f};"
                    f"stop={front_stop_min:.0f};pass={int(self.pass_gate_mode)};"
                    f"eff={front_min_for_dwa:.0f};bias={bias_deg:.1f};"
                    f"bal={gate_balance_deg:.1f}"
                ),
            )

            sleep = dt - (time.time() - t0)
            if sleep > 0:
                time.sleep(sleep)

        self.link.set_velocity(0, 0)
        logger.info("F1 stopped")
