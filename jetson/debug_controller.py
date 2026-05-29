"""
调试系统的共享状态. 由 debug_console 写, 由 chassis_link / planner / main 读.

设计:
- 单例 (controller)
- 所有字段读写都加锁
- 任何模块都可以 `from debug_controller import controller` 拿到同一份
"""
import csv
import os
import threading
import time
from typing import Optional

import config as cfg
from logger import get_logger

logger = get_logger(__name__)


class DebugController:
    """全局调试状态."""

    def __init__(self):
        self._lock = threading.RLock()

        # ---- 安全 / 节流 ----
        # 速度限制和 DEBUG_MODE 解耦: cap 永远按 config.DEBUG_SPEED_CAP_MM_S 来.
        # 想真正放开 (比赛全速), 把 config.py 里 DEBUG_SPEED_CAP_MM_S 设为 None.
        # DEBUG_MODE 现在只控制日志级别 + REPL/可视化 启停, 不再影响安全限速.
        self.speed_cap_mm_s: Optional[int] = cfg.DEBUG_SPEED_CAP_MM_S
        self.w_cap_mrad_s: Optional[int] = cfg.DEBUG_W_CAP_MRAD_S
        self.dry_run: bool = cfg.DEBUG_DRY_RUN_DEFAULT
        self._last_v_out: float = 0.0
        self._last_w_out: float = 0.0
        self._last_cmd_ts: Optional[float] = None
        if self.speed_cap_mm_s is None:
            import logging
            logging.getLogger(__name__).warning(
                "⚠ speed_cap = None (无限速)! 调试时强烈建议设个数字, "
                "REPL 输 'cap 40' 或改 config.DEBUG_SPEED_CAP_MM_S")

        # ---- 手动驱动 ----
        # manual_mode=True 时 main 会派 ManualPlanner 而不是 PlannerFn
        self.manual_mode: bool = False
        self.manual_v_mm_s: int = 0
        self.manual_w_mrad_s: int = 0

        # ---- 决策跟踪 (每 tick 一行 CSV) ----
        self._trace_path: Optional[str] = None
        self._trace_writer = None
        self._trace_file = None

        # ---- 录制原始数据 (LiDAR + S + 决策) ----
        self._record_path: Optional[str] = None
        self._record_file = None

        # ---- 状态共享给 web dashboard ----
        # 由 main / planner 写入, 由 webserver 读
        self.live_state = {
            'pose': (0.0, 0.0, 0.0),     # x_mm, y_mm, yaw_deg
            'v_cmd': 0,                  # 最近发出的 v (经 cap/dry)
            'w_cmd': 0,
            'v_raw': 0,                  # 算法请求的 v (未限速)
            'w_raw': 0,
            'front_min_mm': 0.0,
            'mode': 0,
            'planner': 'idle',
            'lidar_packets': 0,
            's_frames': 0,
            'cap': self.speed_cap_mm_s,
            'w_cap': self.w_cap_mrad_s,
            'dry_run': self.dry_run,
            'manual_mode': self.manual_mode,
            'cloud_xy_mm': [],           # 简化点云供 dashboard 画
            'obstacles_field_mm': [],    # F2 累积的障碍场地坐标
            'ts': time.time(),
        }

    # ---------------------- 安全限速 + dry-run ----------------------
    @staticmethod
    def _slew_one(prev, target, dt, up_rate, down_rate):
        if target == 0:
            return 0.0
        # When the absolute command grows, use the gentler "up" limit.
        # When it shrinks, allow a faster reduction.
        growing_power = abs(target) > abs(prev) or (prev * target < 0)
        rate = up_rate if growing_power else down_rate
        max_delta = max(0.0, rate * dt)
        delta = target - prev
        if delta > max_delta:
            return prev + max_delta
        if delta < -max_delta:
            return prev - max_delta
        return target

    def _apply_slew(self, v, w):
        if not getattr(cfg, "COMMAND_SLEW_ENABLE", True):
            self._last_v_out = v
            self._last_w_out = w
            self._last_cmd_ts = time.time()
            return v, w

        now = time.time()
        if self._last_cmd_ts is None:
            dt = 1.0 / max(1, cfg.CONTROL_LOOP_HZ)
        else:
            # Keep the first command after an idle gap from jumping straight to target.
            dt = max(1.0 / max(1, cfg.CONTROL_LOOP_HZ),
                     min(now - self._last_cmd_ts, 0.10))

        v2 = self._slew_one(
            self._last_v_out, v, dt,
            cfg.COMMAND_V_SLEW_UP_MM_S2,
            cfg.COMMAND_V_SLEW_DOWN_MM_S2,
        )
        w2 = self._slew_one(
            self._last_w_out, w, dt,
            cfg.COMMAND_W_SLEW_UP_MRAD_S2,
            cfg.COMMAND_W_SLEW_DOWN_MRAD_S2,
        )
        self._last_v_out = v2
        self._last_w_out = w2
        self._last_cmd_ts = now
        return v2, w2

    def clamp_velocity(self, v: float, w: float):
        """ChassisLink.set_velocity 内部调用."""
        with self._lock:
            cap = self.speed_cap_mm_s
            w_cap = self.w_cap_mrad_s
            dry = self.dry_run
            self.live_state['v_raw'] = int(v)
            self.live_state['w_raw'] = int(w)

        if dry:
            v_out, w_out = 0, 0
        else:
            v_out = v
            if cap is not None:
                if v_out > cap: v_out = cap
                if v_out < -cap: v_out = -cap
            w_out = w
            if w_cap is not None:
                if w_out > w_cap: w_out = w_cap
                if w_out < -w_cap: w_out = -w_cap

        v_out, w_out = self._apply_slew(v_out, w_out)

        with self._lock:
            self.live_state['v_cmd'] = int(v_out)
            self.live_state['w_cmd'] = int(w_out)
        return v_out, w_out

    def set_cap(self, cap_mm_s):
        with self._lock:
            self.speed_cap_mm_s = cap_mm_s
            self.live_state['cap'] = cap_mm_s
        logger.info("调试速度上限 = %s mm/s",
                    'OFF' if cap_mm_s is None else cap_mm_s)

    def set_dry(self, on: bool):
        with self._lock:
            self.dry_run = on
            self.live_state['dry_run'] = on
            if on:
                self._last_v_out = 0.0
                self._last_w_out = 0.0
                self._last_cmd_ts = None
        logger.info("dry_run = %s%s", on,
                    "  (V 指令将变成 0 0)" if on else "")

    # ---------------------- 手动模式 ----------------------
    def enter_manual(self):
        with self._lock:
            self.manual_mode = True
            self.manual_v_mm_s = 0
            self.manual_w_mrad_s = 0
            self.live_state['manual_mode'] = True
            self.live_state['planner'] = 'manual'
        logger.info("=== 进入 manual 模式 (算法暂停, 手动控制) ===")

    def exit_manual(self):
        with self._lock:
            self.manual_mode = False
            self.manual_v_mm_s = 0
            self.manual_w_mrad_s = 0
            self.live_state['manual_mode'] = False
        logger.info("=== 退出 manual 模式 ===")

    def set_manual_velocity(self, v: int, w: int):
        with self._lock:
            self.manual_v_mm_s = int(v)
            self.manual_w_mrad_s = int(w)

    def get_manual_velocity(self):
        with self._lock:
            return self.manual_v_mm_s, self.manual_w_mrad_s

    # ---------------------- 决策 trace CSV ----------------------
    def trace_start(self, path: Optional[str] = None):
        with self._lock:
            if self._trace_writer is not None:
                logger.warning("trace 已在跑: %s", self._trace_path)
                return
            if path is None:
                ts = time.strftime('%Y%m%d_%H%M%S')
                path = os.path.join(cfg.LOG_DIR, f'trace_{ts}.csv')
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            self._trace_file = open(path, 'w', newline='', encoding='utf-8')
            self._trace_writer = csv.writer(self._trace_file)
            self._trace_writer.writerow([
                'ts', 'planner', 'pose_x', 'pose_y', 'yaw_deg',
                'front_min', 'n_obs', 'goal_heading',
                'v_raw', 'w_raw', 'v_cmd', 'w_cmd', 'tag'
            ])
            self._trace_path = path
        logger.info("决策 trace 开始 → %s", path)

    def trace_row(self, planner_name, pose, front_min, n_obs,
                  goal_heading, tag=''):
        with self._lock:
            if self._trace_writer is None:
                return
            s = self.live_state
            try:
                self._trace_writer.writerow([
                    f'{time.time():.3f}', planner_name,
                    f'{pose.x_mm:.1f}', f'{pose.y_mm:.1f}',
                    f'{pose.yaw_rad * 57.2958:.2f}',
                    f'{front_min:.0f}', n_obs,
                    f'{goal_heading:.1f}',
                    s['v_raw'], s['w_raw'], s['v_cmd'], s['w_cmd'], tag
                ])
                self._trace_file.flush()
            except Exception as e:
                logger.warning("trace 写入异常: %s", e)

    def trace_stop(self):
        with self._lock:
            if self._trace_file:
                try: self._trace_file.close()
                except Exception: pass
            self._trace_file = None
            self._trace_writer = None
            path = self._trace_path
            self._trace_path = None
        if path:
            logger.info("决策 trace 已停止: %s", path)

    @property
    def trace_active(self):
        with self._lock:
            return self._trace_writer is not None

    # ---------------------- live_state 更新 (供 web dashboard) ----------------------
    def update_live(self, **kwargs):
        with self._lock:
            self.live_state.update(kwargs)
            self.live_state['ts'] = time.time()

    def get_live_snapshot(self) -> dict:
        with self._lock:
            return dict(self.live_state)


# 全局单例
controller = DebugController()
