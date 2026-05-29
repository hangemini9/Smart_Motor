"""
2D 实时可视化 (matplotlib). 仅 DEBUG_MODE + ENABLE_VISUALIZER 时启动.

显示:
- LiDAR 点云 (车体帧, 距离染色)
- 车头朝向 (红箭头)
- 障碍块 (绿圈)
- 当前速度指令 (左上文本)
- 当前位姿 (右上文本)
"""
import math
import threading
import time

import numpy as np

import config as cfg
from logger import get_logger

logger = get_logger(__name__)


class LidarVisualizer:
    """主线程友好版: 用 update() 推送数据, 内部用 matplotlib pyplot.

    Matplotlib 在大多数 Linux/Jetson 上需要在主线程操作. 因此本类
    不开独立线程, 调用方在主循环里定期调 update().
    """

    def __init__(self, range_mm=2500):
        if not cfg.ENABLE_VISUALIZER:
            self.enabled = False
            return
        try:
            import matplotlib
            matplotlib.use('TkAgg')   # Jetson 上常用
            import matplotlib.pyplot as plt
            from matplotlib.colors import LinearSegmentedColormap
            from matplotlib.patches import Circle
        except Exception as e:
            logger.warning("可视化禁用 (matplotlib 不可用: %s)", e)
            self.enabled = False
            return

        self.enabled = True
        self._plt = plt
        self._Circle = Circle
        self.range_mm = range_mm

        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(8, 8))
        self.ax.set_title("Robot LiDAR (车体帧, +X 前, +Y 左)")
        self.ax.set_xlabel("X (mm)  →  前")
        self.ax.set_ylabel("Y (mm)  →  左")
        self.ax.set_xlim(-range_mm, range_mm)
        self.ax.set_ylim(-range_mm, range_mm)
        self.ax.grid(True, alpha=0.2, linestyle='--')
        self.ax.set_aspect('equal')

        # 车头箭头
        self.ax.arrow(0, 0, 300, 0, head_width=80, head_length=80,
                      fc='red', ec='red', alpha=0.9, linewidth=1.5)

        cmap = LinearSegmentedColormap.from_list("skyblue_red",
                                                 [(0, 0.8, 1), (1, 0, 0)], N=256)
        self.norm = plt.Normalize(0, range_mm)
        self.scat = self.ax.scatter([], [], s=10, c=[], cmap=cmap,
                                    norm=self.norm, edgecolors='none')

        self.obs_patches = []      # 上一帧加的障碍圆, 下次清掉
        self.text_v = self.ax.text(0.02, 0.97, '', transform=self.ax.transAxes,
                                   fontsize=10, verticalalignment='top',
                                   bbox=dict(boxstyle='round', facecolor='white', alpha=0.7))
        self.text_pose = self.ax.text(0.55, 0.97, '', transform=self.ax.transAxes,
                                      fontsize=10, verticalalignment='top',
                                      bbox=dict(boxstyle='round', facecolor='white', alpha=0.7))

        plt.show(block=False)
        plt.pause(0.05)
        self._last_update = 0.0

    def update(self, point_cloud=None, obstacles=None,
               v_mm_s=0, w_mrad_s=0, pose=None, throttle_s=0.1):
        """point_cloud: [(angle_deg, dist_mm)], obstacles: [Cluster|DynamicObstacle]"""
        if not self.enabled:
            return
        now = time.time()
        if now - self._last_update < throttle_s:
            return
        self._last_update = now

        if point_cloud:
            angles = np.deg2rad(np.array([p[0] for p in point_cloud]))
            dists  = np.array([p[1] for p in point_cloud], dtype=np.float32)
            x = dists * np.cos(angles); y = dists * np.sin(angles)
            self.scat.set_offsets(np.c_[x, y])
            self.scat.set_array(dists)

        # 清旧障碍
        for p in self.obs_patches:
            try: p.remove()
            except Exception: pass
        self.obs_patches.clear()

        if obstacles:
            for o in obstacles:
                # 兼容两种类型 (perception.Cluster / dwa.DynamicObstacle)
                if hasattr(o, 'cx_mm'):
                    cx, cy, r = o.cx_mm, o.cy_mm, o.radius_mm
                else:
                    cx, cy = o.x_m * 1000, o.y_m * 1000
                    r = o.radius_m * 1000
                circ = self._Circle((cx, cy), max(r, 80), fill=False,
                                    edgecolor='lime', linewidth=2)
                self.ax.add_patch(circ)
                self.obs_patches.append(circ)
                # 动态障碍画速度箭头
                if hasattr(o, 'vx_m_s') and (abs(o.vx_m_s) + abs(o.vy_m_s)) > 0.03:
                    arr = self.ax.arrow(cx, cy,
                                        o.vx_m_s * 1000, o.vy_m_s * 1000,
                                        head_width=40, head_length=40,
                                        fc='orange', ec='orange')
                    self.obs_patches.append(arr)

        self.text_v.set_text(f"v={v_mm_s:>4} mm/s  w={w_mrad_s:>5} mrad/s")
        if pose is not None:
            self.text_pose.set_text(
                f"x={pose.x_mm:6.0f}  y={pose.y_mm:6.0f}  "
                f"θ={math.degrees(pose.yaw_rad):+6.1f}°")

        try:
            self.fig.canvas.draw_idle()
            self.fig.canvas.flush_events()
        except Exception:
            pass

    def close(self):
        if self.enabled:
            try:
                self._plt.close(self.fig)
            except Exception:
                pass
