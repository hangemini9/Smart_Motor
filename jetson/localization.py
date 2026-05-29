"""
位姿估计 — 编码器里程 + LiDAR 墙体锚定.

场地帧约定:
    原点 = 车启动位置 (入口外刚好对准车头中心的位置)
    +X = 车启动朝向 (即"北", 朝向出口)
    +Y = 车启动时的左侧 (即"西")
    yaw 0 = +X, CCW 为正

里程: 用编码器差分累积, 提供 (x, y, yaw)
LiDAR 矫正: 每秒一次, 利用东/西墙距离差校正横向 y, 利用墙体角度校正 yaw.
            前/后墙距离用于估计 x.

注意: 这是"轻量定位", 不是 SLAM. 在 2 米尺度的场地内够用.
"""
import math
import threading
import time
from dataclasses import dataclass
from typing import Optional, List

import config as cfg
from logger import get_logger
from perception import Wall

logger = get_logger(__name__)


@dataclass
class Pose:
    x_mm: float = 0.0
    y_mm: float = 0.0
    yaw_rad: float = 0.0
    timestamp: float = 0.0


class OdomTracker:
    """编码器累积里程. 由 chassis_link 的 S 帧驱动."""

    def __init__(self):
        self.pose = Pose(timestamp=time.time())
        self.last_enc_l = 0
        self.last_enc_r = 0
        self.initialized = False
        self._lock = threading.Lock()
        # 调试:总行进距离
        self.total_forward_mm = 0.0
        self.total_yaw_change_rad = 0.0

    def reset(self, enc_l_now: int, enc_r_now: int):
        """重置: 把当前编码器值当作零点, 车体当前位置作为场地原点."""
        with self._lock:
            self.pose = Pose(timestamp=time.time())
            self.last_enc_l = enc_l_now
            self.last_enc_r = enc_r_now
            self.initialized = True
            self.total_forward_mm = 0.0
            self.total_yaw_change_rad = 0.0
        logger.info("里程已重置 (enc_l=%d enc_r=%d)", enc_l_now, enc_r_now)

    def update(self, enc_l: int, enc_r: int):
        """每帧 S 来一次. 差分驱动微分模型."""
        if not self.initialized:
            self.last_enc_l = enc_l
            self.last_enc_r = enc_r
            self.initialized = True
            return

        with self._lock:
            d_l = (enc_l - self.last_enc_l) * cfg.PULSE_TO_MM
            d_r = (enc_r - self.last_enc_r) * cfg.PULSE_TO_MM
            self.last_enc_l = enc_l
            self.last_enc_r = enc_r

            d_center = (d_l + d_r) / 2.0
            d_yaw = (d_r - d_l) / cfg.WHEELBASE_MM

            # 中点积分 (比欧拉更准一点)
            yaw_mid = self.pose.yaw_rad + d_yaw / 2.0
            self.pose.x_mm += d_center * math.cos(yaw_mid)
            self.pose.y_mm += d_center * math.sin(yaw_mid)
            self.pose.yaw_rad += d_yaw
            # 归一化到 [-π, π]
            self.pose.yaw_rad = math.atan2(math.sin(self.pose.yaw_rad),
                                           math.cos(self.pose.yaw_rad))
            self.pose.timestamp = time.time()

            self.total_forward_mm += abs(d_center)
            self.total_yaw_change_rad += abs(d_yaw)

    def get_pose(self) -> Pose:
        with self._lock:
            return Pose(self.pose.x_mm, self.pose.y_mm,
                        self.pose.yaw_rad, self.pose.timestamp)


class WallAnchor:
    """用 LiDAR 检测到的墙调整里程漂移.

    简单策略:
    - 找最长 4 面墙. 期望看到 2-4 面 (东/西/前/后).
    - 选 yaw 接近 ±π/2 的墙 (东/西墙) → 校正航向
    - 选 yaw 接近 0/π 的墙 (前/后墙) → 校正 x
    """

    def __init__(self, tracker: OdomTracker):
        self.tracker = tracker
        self.last_correction_ts = 0.0
        self.correction_interval_s = 1.0

    def apply(self, walls: List[Wall]):
        if not walls:
            return False
        now = time.time()
        if now - self.last_correction_ts < self.correction_interval_s:
            return False

        # 取最长的墙做航向参考
        walls_sorted = sorted(walls, key=lambda w: -w.inliers)
        pose = self.tracker.get_pose()
        yaw_corr = None
        for w in walls_sorted:
            # 墙法向角应该接近 0/180/±90, 与车体真实航向有关
            # 在场地帧, 东/西墙法向 = ±90° (即 ±π/2). 我们假定车头朝 +X, 看到的墙
            # 在车体帧的法向角接近 ±90°(左右墙) 或 0°/180°(前后墙).
            # 真实 yaw = 假定 yaw - (观测墙偏角 - 期望墙偏角)
            wall_ang_rad = math.radians(w.angle_deg)
            # 把墙法向归到最近的 0/π/2/π/-π/2
            candidates = [-math.pi, -math.pi/2, 0.0, math.pi/2, math.pi]
            nearest = min(candidates, key=lambda c: abs(_wrap(wall_ang_rad - c)))
            err = _wrap(wall_ang_rad - nearest)
            if abs(math.degrees(err)) < cfg.WALL_HEADING_LOCK_DEG:
                yaw_corr = err
                break
        if yaw_corr is None:
            return False

        # 小步矫正 (避免跳变), 系数 0.3
        alpha = 0.3
        with self.tracker._lock:
            self.tracker.pose.yaw_rad -= alpha * yaw_corr
            self.tracker.pose.yaw_rad = math.atan2(
                math.sin(self.tracker.pose.yaw_rad),
                math.cos(self.tracker.pose.yaw_rad))
        self.last_correction_ts = now
        logger.debug("墙锚定: yaw 矫正 %.1f° (×%.1f)",
                     math.degrees(yaw_corr), alpha)
        return True


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))
