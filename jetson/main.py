"""
主入口: 完整状态机 + 调试集成.

生命周期 (与 TO_JETSON.md §7 一致):
    IDLE  → (BTN N | REPL fN) → AUTO_FN(planner.run) → (FN_DONE) → IDLE

调试 (DEBUG_MODE=True):
- REPL: 终端输 help 看命令
- Web dashboard: 浏览器打开 http://<jetson_ip>:8080
- 可视化窗口: 2D 点云 + 障碍 + 速度
"""
import signal
import sys
import threading
import time

import config as cfg
from chassis_link import ChassisLink
from debug_console import ConsoleHooks, DebugConsole
from debug_controller import controller
from lidar_serial import PointCloudBuffer, LidarReceiver
from localization import OdomTracker
from logger import get_logger
from planner_f1 import PlannerF1
from planner_f2 import PlannerF2
from planner_f3 import PlannerF3
from visualizer import LidarVisualizer

logger = get_logger("Main")


class ManualPlanner:
    """手动模式占位 "planner": MCU 在 AUTO_FN, 但算法不跑.
    debug_console 的 manual 子线程负责发 V, 这里只保证 PING 心跳."""

    def __init__(self, link, *_):
        self.link = link

    def run(self, stop_check):
        logger.info("ManualPlanner 启动 (空跑, 等待 REPL 命令)")
        while not stop_check():
            # debug_console._manual_loop 会发 V, 这里只兜底发 PING
            time.sleep(0.1)
            try: self.link.ping()
            except Exception: pass
        logger.info("ManualPlanner 退出")


class Robot:
    def __init__(self):
        self.stop_event = threading.Event()
        self.lidar_buf = PointCloudBuffer()
        self.lidar_rx = LidarReceiver(self.lidar_buf, self.stop_event)
        self.link = ChassisLink()
        self.tracker = OdomTracker()
        self.viz = LidarVisualizer() if cfg.ENABLE_VISUALIZER else None

        self.current_planner = None
        self.planner_lock = threading.Lock()
        self.abort_current = threading.Event()
        self.planner_thread: threading.Thread = None
        self._quit_called = False           # _quit 幂等保护

        self.link.on_button = self._on_button
        self.link.on_estop = self._on_estop
        self.link.on_wdt_timeout = self._on_wdt

        # 调试控制台 — 由 ENABLE_REPL 独立控制 (不依赖 DEBUG_MODE)
        self.console = None
        if cfg.ENABLE_REPL:
            hooks = ConsoleHooks(
                on_trigger_function=self._on_button,
                on_stop_planner=self._abort_planner,
                on_fn_done=self._send_fn_done,
                on_quit=self._quit,
                get_link=lambda: self.link,
                get_tracker=lambda: self.tracker,
                get_lidar=lambda: self.lidar_buf,
            )
            self.console = DebugConsole(hooks)

        # Web dashboard — 由 ENABLE_WEB_DASH 独立控制
        self.web_server = None
        if cfg.ENABLE_WEB_DASH:
            try:
                from web_dashboard import WebDashboard
                self.web_server = WebDashboard(self, port=cfg.WEB_DASH_PORT)
            except Exception as e:
                logger.warning("Web dashboard 启动失败: %s", e)

    # --------------- 启动/关闭 ---------------
    def start(self):
        self.lidar_rx.start()
        logger.info("等待单片机 READY ...")
        if not self.link.wait_ready():
            logger.warning("超时未收到 READY, 继续启动")

        # S 帧驱动 odom 更新
        threading.Thread(target=self._odom_pump, name='OdomPump',
                         daemon=True).start()
        # live_state 给 web 用的状态推送
        threading.Thread(target=self._live_state_pump, name='LivePump',
                         daemon=True).start()

        if self.console:
            self.console.start()
        if self.web_server:
            self.web_server.start()

        signal.signal(signal.SIGINT, self._sigint)
        logger.info("===== 系统就绪. 等待 BTN 1/2/3 (或 REPL 输 f1/f2/f3) =====")

    def _sigint(self, *_):
        logger.warning("收到 Ctrl-C, 退出中...")
        self._quit()

    def _quit(self):
        if self._quit_called:
            return                            # 幂等: 避免 signal + finally 重复进入
        self._quit_called = True
        try:
            # 1. 通知所有循环退出
            self.abort_current.set()
            self.stop_event.set()
            # 2. 等当前 planner 线程干净退出 (它会自己发最后一次 set_velocity(0,0))
            if self.planner_thread and self.planner_thread.is_alive():
                self.planner_thread.join(timeout=0.5)
            # 3. 最后一次确保停车 (此时各线程已停, 不会再有人调 set_velocity)
            try: self.link.set_velocity(0, 0)
            except Exception: pass
            time.sleep(0.05)
            # 4. 关 UI 和 web
            if self.viz: self.viz.close()
            if self.web_server: self.web_server.stop()
            # 5. 最后才关串口 (此后任何 _send 静默跳过, 无噪音)
            self.link.close()
        finally:
            logger.info("已关闭"); sys.exit(0)

    # --------------- 后台泵 ---------------
    def _odom_pump(self):
        last_ts = 0
        while not self.stop_event.is_set():
            s = self.link.state
            if s.ts_ms != last_ts and s.is_fresh():
                last_ts = s.ts_ms
                self.tracker.update(s.enc_l, s.enc_r)
            time.sleep(0.01)

    def _live_state_pump(self):
        from perception import filter_cloud, find_front_min_dist
        while not self.stop_event.is_set():
            time.sleep(0.1)
            try:
                pose = self.tracker.get_pose()
                cloud = self.lidar_buf.snapshot(max_age_s=0.5)
                front = 0.0
                xy_simplified = []
                if cloud:
                    f = filter_cloud(cloud)
                    front = find_front_min_dist(f, half_deg=20)
                    # 抽稀到最多 120 点供 web 画
                    step = max(1, len(f) // 120)
                    for i in range(0, len(f), step):
                        import math
                        a, d = f[i]
                        r = math.radians(a)
                        xy_simplified.append([round(d*math.cos(r), 1),
                                              round(d*math.sin(r), 1)])
                controller.update_live(
                    pose=(pose.x_mm, pose.y_mm, pose.yaw_rad * 57.2958),
                    front_min_mm=front,
                    mode=self.link.state.mode,
                    lidar_packets=self.lidar_buf.packets_received,
                    s_frames=self.link.s_frames_received,
                    cloud_xy_mm=xy_simplified,
                )
            except Exception:
                pass

    # --------------- 回调 ---------------
    def _on_button(self, fn):
        with self.planner_lock:
            if self.planner_thread is not None and self.planner_thread.is_alive():
                logger.warning("已有功能在跑, 忽略 fn=%d", fn); return
            self.abort_current.clear()
            t = threading.Thread(target=self._run_function, args=(fn,),
                                 name=f'F{fn}', daemon=True)
            self.planner_thread = t
            t.start()

    def _abort_planner(self):
        if self.planner_thread and self.planner_thread.is_alive():
            self.abort_current.set()
            logger.info("中止当前规划器 ...")
        try: self.link.set_velocity(0, 0)
        except Exception: pass

    def _send_fn_done(self):
        try: self.link.function_done()
        except Exception as e: logger.warning("FN_DONE 失败: %s", e)

    def _on_estop(self):
        logger.warning("ESTOP — 中断当前功能")
        self.abort_current.set()

    def _on_wdt(self):
        logger.warning("WDT_TIMEOUT (一次性事件)")

    # --------------- 跑功能 ---------------
    def _run_function(self, fn):
        try:
            stop_check = lambda: (self.abort_current.is_set()
                                  or self.stop_event.is_set())
            if controller.manual_mode:
                planner_name = f'manual(@F{fn})'
                planner = ManualPlanner(self.link)
            elif fn == 1:
                planner_name = 'F1'; planner = PlannerF1(self.link, self.lidar_buf, self.tracker)
            elif fn == 2:
                planner_name = 'F2'; planner = PlannerF2(self.link, self.lidar_buf, self.tracker)
            elif fn == 3:
                planner_name = 'F3'; planner = PlannerF3(self.link, self.lidar_buf, self.tracker)
            else:
                logger.error("未知功能号 %d", fn); return
            controller.update_live(planner=planner_name)
            planner.run(stop_check)
        except Exception:
            logger.exception("功能 %d 异常退出", fn)
            try: self.link.set_velocity(0, 0)
            except Exception: pass
        finally:
            controller.update_live(planner='idle')

    # --------------- 可视化主循环 (主线程) ---------------
    def viz_loop(self):
        if not self.viz or not self.viz.enabled:
            while not self.stop_event.is_set():
                time.sleep(0.2)
            return

        from perception import filter_cloud, cluster_obstacles
        while not self.stop_event.is_set():
            try:
                cloud = self.lidar_buf.snapshot(max_age_s=0.5)
                obs = []
                if cloud:
                    f = filter_cloud(cloud)
                    if len(f) > cfg.DBSCAN_MIN_SAMPLES:
                        obs = [c for c in cluster_obstacles(f) if c.radius_mm < 300]
                pose = self.tracker.get_pose()
                v, w = self.link.last_v_sent
                self.viz.update(point_cloud=cloud, obstacles=obs,
                                v_mm_s=v, w_mrad_s=w, pose=pose,
                                throttle_s=0.15)
            except Exception:
                pass
            time.sleep(0.05)


def main():
    robot = Robot()
    robot.start()
    try:
        robot.viz_loop()
    except KeyboardInterrupt:
        pass
    finally:
        robot._quit()


if __name__ == '__main__':
    main()
