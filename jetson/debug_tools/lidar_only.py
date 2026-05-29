"""
仅 LiDAR 调试 — 验证网口收包 + 解析 + 可视化, 不连单片机.

用法:
    python -m debug_tools.lidar_only

实时打印:
- 包速率 (Hz)
- 当前点云大小
- 前方扇区最近点距离
- 缺口检测结果

DEBUG_MODE 下还会开 2D 可视化窗口.
"""
import os
import sys
import time
import threading

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

import config as cfg
from lidar_serial import PointCloudBuffer, LidarReceiver
from perception import (filter_cloud, radius_outlier_removal,
                        cluster_obstacles, detect_gap_in_front,
                        find_front_min_dist)
from visualizer import LidarVisualizer
from logger import get_logger

logger = get_logger("LidarOnly")


def main():
    stop_event = threading.Event()
    buf = PointCloudBuffer()
    rx = LidarReceiver(buf, stop_event)
    rx.start()

    viz = LidarVisualizer() if cfg.ENABLE_VISUALIZER else None

    last_pkts = 0
    last_ts = time.time()
    try:
        while True:
            cloud = buf.snapshot(max_age_s=0.5)
            if cloud:
                f = filter_cloud(cloud)
                f = radius_outlier_removal(f)
                clusters = cluster_obstacles(f)
                front = find_front_min_dist(f, half_deg=20)
                gap = detect_gap_in_front(f, sector_half_deg=70)

                now = time.time()
                dt = now - last_ts
                if dt >= 1.0:
                    rate = (buf.packets_received - last_pkts) / dt
                    last_pkts = buf.packets_received
                    last_ts = now
                    gap_str = f"{gap}" if gap else "无"
                    logger.info("包率 %.1f Hz | 点 %d | 障碍 %d | 前最近 %.0fmm | 缺口 %s",
                                rate, len(cloud), len(clusters), front, gap_str)
                if viz:
                    viz.update(point_cloud=cloud, obstacles=clusters, throttle_s=0.15)
            else:
                time.sleep(0.05)
            time.sleep(0.02)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        if viz: viz.close()
        logger.info("退出.")


if __name__ == '__main__':
    main()
