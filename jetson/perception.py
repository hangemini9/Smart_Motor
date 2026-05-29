"""
感知层 — 全部在 ROS 车体帧:
    0° = +X (车头前), +90° = +Y (车头左), CCW 为正.

提供:
- filter_cloud         距离窗内
- radius_outlier_removal  离群点剔除
- cluster_obstacles    DBSCAN 找障碍块
- detect_walls         RANSAC 找直墙 (用于位姿矫正)
- detect_gap_in_front  在前方扇区找"缺口"(出口)
- find_front_min_dist  最近正前方障碍距离
- transform_to_field   车体帧 → 场地帧
"""
import math
from dataclasses import dataclass
from typing import List, Tuple, Optional

import numpy as np

import config as cfg
from logger import get_logger

logger = get_logger(__name__)


Point = Tuple[float, float]  # (angle_deg, dist_mm)


@dataclass
class Cluster:
    cx_mm: float          # 车体帧 x (前)
    cy_mm: float          # 车体帧 y (左)
    radius_mm: float
    n_points: int


@dataclass
class Wall:
    """直线 ax + by + c = 0, 归一化使 a^2+b^2=1. 距原点距离 = |c|."""
    a: float
    b: float
    c: float
    inliers: int
    angle_deg: float       # 法向角度 (车体帧, 度)


# ----------------------------------------------------------------------
# 基础滤波
# ----------------------------------------------------------------------
def filter_cloud(point_cloud: List[Point]) -> List[Point]:
    return [(a, d) for a, d in point_cloud
            if cfg.LIDAR_RANGE_MIN_MM <= d <= cfg.LIDAR_RANGE_MAX_MM]


def to_xy(point_cloud: List[Point]) -> np.ndarray:
    """返回 N×2 (mm)."""
    if not point_cloud:
        return np.empty((0, 2), dtype=np.float32)
    a = np.array([p[0] for p in point_cloud], dtype=np.float32)
    d = np.array([p[1] for p in point_cloud], dtype=np.float32)
    rad = np.deg2rad(a)
    return np.column_stack((d * np.cos(rad), d * np.sin(rad)))


def radius_outlier_removal(point_cloud: List[Point]) -> List[Point]:
    if len(point_cloud) < 3:
        return point_cloud
    pts = to_xy(point_cloud)
    try:
        from scipy.spatial import cKDTree
    except ImportError:
        logger.warning("scipy 不可用, 跳过离群滤波")
        return point_cloud
    tree = cKDTree(pts)
    idx_lists = tree.query_ball_point(pts, r=cfg.OUTLIER_RADIUS_MM)
    return [point_cloud[i] for i, nb in enumerate(idx_lists)
            if len(nb) >= cfg.OUTLIER_MIN_NEIGHBORS]


# ----------------------------------------------------------------------
# 聚类 (DBSCAN)
# ----------------------------------------------------------------------
def cluster_obstacles(point_cloud: List[Point]) -> List[Cluster]:
    """返回障碍块列表 (车体帧, mm)."""
    if len(point_cloud) < cfg.DBSCAN_MIN_SAMPLES:
        return []
    pts = to_xy(point_cloud)
    try:
        from sklearn.cluster import DBSCAN
    except ImportError:
        logger.warning("sklearn 不可用, 用简单网格聚类回退")
        return _grid_cluster_fallback(pts)
    db = DBSCAN(eps=cfg.DBSCAN_EPS_MM, min_samples=cfg.DBSCAN_MIN_SAMPLES).fit(pts)
    out = []
    for label in set(db.labels_):
        if label == -1:
            continue
        mask = db.labels_ == label
        cluster_pts = pts[mask]
        cx, cy = cluster_pts.mean(axis=0)
        r = float(np.max(np.linalg.norm(cluster_pts - [cx, cy], axis=1)))
        out.append(Cluster(float(cx), float(cy), r, int(mask.sum())))
    return out


def _grid_cluster_fallback(pts: np.ndarray) -> List[Cluster]:
    """没装 sklearn 时的退路: 简单的网格 bin."""
    if len(pts) == 0:
        return []
    cell = cfg.DBSCAN_EPS_MM
    buckets: dict = {}
    for p in pts:
        key = (int(p[0] // cell), int(p[1] // cell))
        buckets.setdefault(key, []).append(p)
    out = []
    for arr in buckets.values():
        if len(arr) < cfg.DBSCAN_MIN_SAMPLES:
            continue
        a = np.asarray(arr)
        cx, cy = a.mean(axis=0)
        r = float(np.max(np.linalg.norm(a - [cx, cy], axis=1)))
        out.append(Cluster(float(cx), float(cy), r, len(arr)))
    return out


# ----------------------------------------------------------------------
# 墙体检测 (简化 RANSAC)
# ----------------------------------------------------------------------
def detect_walls(point_cloud: List[Point], max_walls=4) -> List[Wall]:
    """连续抽取最长直线, 返回最多 max_walls 面墙."""
    if len(point_cloud) < cfg.WALL_MIN_INLIERS:
        return []
    pts = to_xy(point_cloud)
    walls = []
    remaining = pts.copy()
    rng = np.random.default_rng(42)
    for _ in range(max_walls):
        if len(remaining) < cfg.WALL_MIN_INLIERS:
            break
        wall, inlier_mask = _ransac_line(remaining, rng)
        if wall is None or wall.inliers < cfg.WALL_MIN_INLIERS:
            break
        walls.append(wall)
        remaining = remaining[~inlier_mask]
    return walls


def _ransac_line(pts: np.ndarray, rng, iterations=60) -> Tuple[Optional[Wall], np.ndarray]:
    n = len(pts)
    best_inliers = 0
    best_mask = None
    best_line = None
    tol = cfg.WALL_INLIER_TOL_MM
    for _ in range(iterations):
        i, j = rng.choice(n, size=2, replace=False)
        x1, y1 = pts[i]; x2, y2 = pts[j]
        dx, dy = x2 - x1, y2 - y1
        nrm = math.hypot(dx, dy)
        if nrm < 1e-3:
            continue
        # 法向量 (a,b), 直线 ax + by + c = 0
        a, b = -dy / nrm, dx / nrm
        c = -(a * x1 + b * y1)
        d = np.abs(pts[:, 0] * a + pts[:, 1] * b + c)
        mask = d < tol
        cnt = int(mask.sum())
        if cnt > best_inliers:
            best_inliers = cnt
            best_mask = mask
            best_line = (a, b, c)
    if best_line is None:
        return None, np.zeros(n, dtype=bool)
    a, b, c = best_line
    angle_deg = math.degrees(math.atan2(b, a))
    return Wall(a, b, c, best_inliers, angle_deg), best_mask


# ----------------------------------------------------------------------
# 缺口检测 — 在前方扇区找一段距离突然变远的区域
# ----------------------------------------------------------------------
def detect_gap_in_front(point_cloud: List[Point],
                        sector_half_deg=60.0,
                        wall_distance_hint_mm: Optional[float] = None
                        ) -> Optional[Tuple[float, float, float]]:
    """
    在车头前方 ±sector_half_deg 内, 找一段距离明显大于周围的连续角度区间.

    Returns:
        (center_angle_deg, mean_dist_mm, angular_span_deg)  或 None
    """
    if not point_cloud:
        return None

    # 提取前方扇区, 按角度排序 (-180 ~ 180)
    sector = []
    for ang, d in point_cloud:
        a = ang
        if a > 180: a -= 360
        if abs(a) <= sector_half_deg:
            sector.append((a, d))
    if len(sector) < 5:
        return None
    sector.sort(key=lambda p: p[0])
    angles = np.array([p[0] for p in sector])
    dists = np.array([p[1] for p in sector])

    # 估计前方墙体距离 (取中位数)
    wall_dist = wall_distance_hint_mm or float(np.median(dists))
    threshold = wall_dist * cfg.GAP_DEPTH_RATIO

    # 找连续 distance > threshold (或没数据) 的角度块
    is_gap = dists > threshold

    # 也把"没回波"(即附近角度没点)视作缺口
    best = None
    i = 0
    while i < len(angles):
        if not is_gap[i]:
            i += 1
            continue
        j = i
        while j < len(angles) and is_gap[j]:
            j += 1
        span = angles[j - 1] - angles[i]
        if span >= cfg.GAP_MIN_ANGLE_SPAN_DEG:
            center = (angles[i] + angles[j - 1]) / 2.0
            mean_d = float(np.mean(dists[i:j]))
            cand = (center, mean_d, float(span))
            if best is None or span > best[2]:
                best = cand
        i = j
    return best


def gap_width_mm(gap: Tuple[float, float, float]) -> float:
    """Approximate physical opening width from (center_deg, dist_mm, span_deg)."""
    _, dist_mm, span_deg = gap
    return float(2.0 * dist_mm * math.sin(math.radians(span_deg) * 0.5))


def find_front_min_dist(point_cloud: List[Point], half_deg=15.0,
                        min_valid_mm=180.0) -> float:
    """车前方 ±half_deg 扇区内的最近点距离 (mm). 没点返回 inf.

    min_valid_mm: 距离小于这个值 = LiDAR 看到自身/车体反射 (天线/线缆/支架),
                  视为噪声忽略. 默认 180mm (车半身约 12cm + 安全余量).
                  这个值要 < 实际刹车阈值(400mm), 否则真障碍来了也忽略.
    """
    md = float('inf')
    for ang, d in point_cloud:
        if d < min_valid_mm:        # 自身反射, 跳过
            continue
        a = ang
        if a > 180: a -= 360
        if abs(a) <= half_deg and d < md:
            md = d
    return md


# ----------------------------------------------------------------------
# 坐标变换
# ----------------------------------------------------------------------
def transform_to_field(x_robot_mm: float, y_robot_mm: float,
                       robot_x_mm: float, robot_y_mm: float, robot_yaw_rad: float
                       ) -> Tuple[float, float]:
    """车体帧点 → 场地帧."""
    c = math.cos(robot_yaw_rad); s = math.sin(robot_yaw_rad)
    fx = robot_x_mm + c * x_robot_mm - s * y_robot_mm
    fy = robot_y_mm + s * x_robot_mm + c * y_robot_mm
    return fx, fy
