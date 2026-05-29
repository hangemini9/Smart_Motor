"""
轮趣 N10 串口版 LiDAR 接收器 (USB CDC, /dev/ttyACM0 @ 230400).

协议 (58 字节一帧):
    [0]    0xA5    包头1
    [1]    0x5A    包头2
    [2]    0x3A    包类型
    --- 以下 55 字节是 payload (offset 从 header 之后算) ---
    [0:2]  speed       雷达转速 (高字节在前)
    [2:4]  start_angle ×100 (°)
    [4:52] 16 个点 × 3 字节: [dist_h, dist_l, intensity]   (48 字节)
    [52:54] end_angle ×100
    [54]    CRC (不校验)

输出: 每包 16 个点的 (角度°, 距离mm), 角度已转换到 ROS 标准
     (0°=前, +90°=左, CCW 为正).

帧同步策略: 读 raw bytes 到 bytearray, 用 buf.find(HEADER) 定位.
            如果 USB 偶尔丢字节, 也能自动重同步, 不会卡死.
"""
import threading
import time

import numpy as np
import serial

import config as cfg
from logger import get_logger

logger = get_logger(__name__)


# ----------------------------------------------------------------------
# 点云缓冲 (与原网口版一致)
# ----------------------------------------------------------------------
class PointCloudBuffer:
    """线程安全的 360° 点云缓冲, 角度 bin 索引."""

    def __init__(self, n_bins=cfg.LIDAR_POINTS_PER_REV):
        self.n_bins = n_bins
        self._bin_deg = 360.0 / n_bins
        self._dists = np.zeros(n_bins, dtype=np.float32)
        self._stamps = np.zeros(n_bins, dtype=np.float64)
        self._lock = threading.Lock()
        self.packets_received = 0
        self.last_packet_ts = 0.0

    def update(self, angle_dist_list, ts):
        with self._lock:
            for ang, dist in angle_dist_list:
                if dist < cfg.LIDAR_RANGE_MIN_MM or dist > cfg.LIDAR_RANGE_MAX_MM:
                    continue
                idx = int(round((ang % 360.0) / self._bin_deg)) % self.n_bins
                self._dists[idx] = dist
                self._stamps[idx] = ts
            self.last_packet_ts = ts
            self.packets_received += 1

    def snapshot(self, max_age_s=None):
        with self._lock:
            dists = self._dists.copy()
            stamps = self._stamps.copy()
        now = time.time()
        out = []
        for i in range(self.n_bins):
            if dists[i] <= 0:
                continue
            if max_age_s is not None and (now - stamps[i]) > max_age_s:
                continue
            out.append((i * self._bin_deg, float(dists[i])))
        return out

    def is_fresh(self):
        return (time.time() - self.last_packet_ts) * 1000.0 < cfg.LIDAR_FRAME_STALE_MS


# ----------------------------------------------------------------------
# 包解析
# ----------------------------------------------------------------------
def _parse_payload(payload: bytes):
    """解析 55 字节 payload (header 之后), 返回 [(raw_angle_deg, dist_mm), ...]."""
    if len(payload) < cfg.LIDAR_PAYLOAD_SIZE:
        return None
    start_angle = ((payload[2] << 8) | payload[3]) / 100.0
    end_angle = ((payload[52] << 8) | payload[53]) / 100.0
    diff = end_angle - start_angle
    if diff < 0:           # 跨过 360 边界
        diff += 360.0
    step = diff / 15.0     # 16 个点 = 15 个间隔

    points = []
    for i in range(16):
        off = 4 + i * 3
        dist = (payload[off] << 8) | payload[off + 1]
        ang = (start_angle + step * i) % 360.0
        points.append((ang, dist))
    return points


def _to_ros_frame(raw_points):
    """LiDAR 原始角度 → ROS 车体帧 (0°=前, +90°=左, CCW 正)."""
    out = []
    for ang, dist in raw_points:
        if cfg.LIDAR_NEGATE_ANGLE:
            ang = -ang
        ang = (ang + cfg.LIDAR_ANGLE_OFFSET) % 360.0
        out.append((ang, dist))
    return out


# ----------------------------------------------------------------------
# 串口接收线程
# ----------------------------------------------------------------------
class LidarReceiver:
    """后台线程, 读 /dev/ttyACM0, 解帧, 写入 PointCloudBuffer."""

    def __init__(self, buffer: PointCloudBuffer, stop_event: threading.Event):
        self.buffer = buffer
        self.stop_event = stop_event
        self.ser = None
        self.thread = None
        self._bad_frames = 0

    def start(self):
        try:
            self.ser = serial.Serial(cfg.LIDAR_SERIAL_PORT,
                                     cfg.LIDAR_SERIAL_BAUDRATE,
                                     timeout=cfg.LIDAR_RECV_TIMEOUT)
        except Exception as e:
            logger.error("打开雷达串口失败 %s: %s",
                         cfg.LIDAR_SERIAL_PORT, e)
            return False

        self.thread = threading.Thread(target=self._loop, name='LidarRx', daemon=True)
        self.thread.start()
        logger.info("LiDAR 串口接收线程已启动 (%s @ %d)",
                    cfg.LIDAR_SERIAL_PORT, cfg.LIDAR_SERIAL_BAUDRATE)
        return True

    def _loop(self):
        buf = bytearray()
        HEADER = cfg.LIDAR_FRAME_HEADER
        FRAME = cfg.LIDAR_FRAME_SIZE
        consec_errors = 0
        last_warn_ts = 0.0

        while not self.stop_event.is_set():
            try:
                data = self.ser.read(256)
            except serial.SerialException as e:
                consec_errors += 1
                logger.exception("LiDAR 串口异常 (#%d): %s", consec_errors, e)
                time.sleep(0.5)
                if consec_errors > 5:
                    logger.error("LiDAR 串口连续故障, 线程退出")
                    break
                continue
            except Exception as e:
                logger.exception("LiDAR 读异常: %s", e)
                time.sleep(0.1)
                continue
            consec_errors = 0

            if not data:
                if self.buffer.packets_received == 0:
                    now = time.time()
                    if now - last_warn_ts > 2.0:
                        last_warn_ts = now
                        logger.warning("LiDAR 还没收到包 (%s)... 检查雷达供电/USB",
                                       cfg.LIDAR_SERIAL_PORT)
                continue

            buf.extend(data)

            # 在缓冲区里反复找帧头并解析
            while True:
                idx = buf.find(HEADER)
                if idx < 0:
                    # 完全没找到. 保留尾部 2 字节防止 header 横跨 read 边界
                    if len(buf) > 2:
                        del buf[:-2]
                    break
                # 丢弃 header 前面的垃圾
                if idx > 0:
                    del buf[:idx]
                # 现在 buf 起始是 header. 等够一整帧
                if len(buf) < FRAME:
                    break
                payload = bytes(buf[3:FRAME])
                del buf[:FRAME]
                try:
                    pts = _parse_payload(payload)
                except Exception:
                    self._bad_frames += 1
                    continue
                if pts:
                    self.buffer.update(_to_ros_frame(pts), time.time())

        try:
            self.ser.close()
        except Exception:
            pass
        logger.info("LiDAR 接收线程已退出 (bad_frames=%d)", self._bad_frames)


# 便捷工具
def angles_dists_to_xy(angle_deg_arr, dist_mm_arr):
    rad = np.deg2rad(angle_deg_arr)
    x = dist_mm_arr * np.cos(rad)
    y = dist_mm_arr * np.sin(rad)
    return x, y
