"""
调试控制台 — 在 main 进程内开一个 stdin 读取线程.

支持的命令清单见 DEBUG.md, 或在 REPL 中输入 `help`.

设计: 这个模块不直接访问 ChassisLink / planner. 它只调用回调 (由 main 注入)
和操纵 debug_controller. 这样耦合度低.
"""
import shlex
import sys
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional

from debug_controller import controller
from logger import get_logger

logger = get_logger(__name__)


HELP = """
============================ 调试命令清单 ============================
[ 功能控制 ]
  f1 / f2 / f3       — 软触发对应功能 (等同按 key1/2/3)
  stop               — 中止当前规划器, 但保持在 AUTO_FN
  fn_done            — 发 FN_DONE, 让单片机回 IDLE (蜂鸣 3s)
  estop              — 立即停车 (V 0 0)

[ 安全 / 限速 ]
  cap N              — 速度上限改为 N mm/s (默认 80)
  cap off            — 取消限速 (比赛/全速)
  dry on / dry off   — dry-run 模式 (算法照跑但 V 永远变 0 0)

[ 手动驱动 — 不需要算法, 单测底盘 ]
  manual             — 进入手动模式 (算法暂停, 接受下面的 wasd 类命令)
  auto               — 退出手动, 回到自动状态机
  w / w 100          — 前进 (默认每次 +50 mm/s, 可指定值)
  s / s 100          — 后退
  a / a 500          — 左转 (默认 +200 mrad/s)
  d / d 500          — 右转
  x                  — 停止 (v=0, w=0)
  move N             — 阻塞前进 N mm (单片机闭环)
  rot D              — 阻塞旋转 D 度 (CCW 正)

  ⚠ 手动模式要求 MCU 在 AUTO_FN. 先按 key1 或在 REPL 输 f1, 再 manual.

[ 查询 ]
  pose               — 当前里程位姿
  lidar              — 雷达包率/点数
  state              — 单片机最新 S 帧
  status             — 一行综合状态
  help               — 显示本帮助

[ 诊断 ]
  buzz [ms]          — 让单片机蜂鸣 (默认 500ms). 验证 Jetson→MCU 通不通
  verbose on/off     — 打印每一行 RX 原始内容 + 行数/字节数统计

[ 数据记录 ]
  trace on/off       — 决策 trace CSV (每 tick 一行, 写到 logs/trace_*.csv)

[ 退出 ]
  q / quit / exit    — 关闭程序
=====================================================================
"""


@dataclass
class ConsoleHooks:
    """main 注入的回调."""
    on_trigger_function: Callable[[int], None]   # f1/f2/f3
    on_stop_planner: Callable[[], None]          # stop
    on_fn_done: Callable[[], None]               # fn_done
    on_quit: Callable[[], None]                  # q
    get_link: Callable[[], object]               # 拿 ChassisLink 实例
    get_tracker: Callable[[], object]            # 拿 OdomTracker
    get_lidar: Callable[[], object]              # 拿 PointCloudBuffer


class DebugConsole:
    def __init__(self, hooks: ConsoleHooks):
        self.hooks = hooks
        self._thread = None
        self._running = False
        # 手动模式的"持续速度" — 由 manual 子线程 20Hz 推送给 ChassisLink
        self._manual_thread = None
        # 手动模式上次按键时间 (用于死开关: 1s 没按键自动停)
        self._manual_last_input_ts = 0.0
        self._manual_deadman_s = 2.0

    # ---------------------------- 启停 ----------------------------
    def start(self):
        self._running = True
        self._thread = threading.Thread(target=self._loop, name='REPL', daemon=True)
        self._thread.start()
        self._manual_thread = threading.Thread(target=self._manual_loop,
                                               name='ManualDrv', daemon=True)
        self._manual_thread.start()
        # 打印欢迎
        sys.stdout.write(HELP)
        sys.stdout.flush()
        logger.info("调试 REPL 已启动. 输入 help 查看命令.")

    def stop(self):
        self._running = False

    # ---------------------------- REPL 主循环 ----------------------------
    def _loop(self):
        # 用 print 而不是 logger, 因为这是 UI 提示而不是日志
        print('\n[REPL] >>> 输入命令 (help 看清单) <<<\n', flush=True)
        while self._running:
            try:
                line = sys.stdin.readline()
            except Exception:
                time.sleep(0.1); continue
            if not line:
                time.sleep(0.05); continue
            line = line.strip()
            if not line:
                continue
            try:
                self._handle(line)
            except Exception as e:
                logger.exception("REPL 命令异常: %s", e)

    def _handle(self, line: str):
        try:
            parts = shlex.split(line)
        except ValueError:
            parts = line.split()
        if not parts:
            return
        cmd = parts[0].lower()
        args = parts[1:]

        # --- 功能控制 ---
        if cmd in ('f1', 'f2', 'f3'):
            fn = int(cmd[1])
            self.hooks.on_trigger_function(fn)
        elif cmd in ('stop',):
            self.hooks.on_stop_planner()
        elif cmd in ('fn_done', 'fndone', 'done'):
            self.hooks.on_fn_done()
        elif cmd in ('estop',):
            link = self.hooks.get_link()
            link.set_velocity(0, 0); link.stop()
            self.hooks.on_stop_planner()

        # --- 安全 ---
        elif cmd == 'cap':
            if not args or args[0] == 'off':
                controller.set_cap(None)
            else:
                controller.set_cap(int(args[0]))
        elif cmd == 'dry':
            on = (len(args) == 0 or args[0].lower() in ('on', '1', 'true'))
            if args and args[0].lower() in ('off', '0', 'false'):
                on = False
            controller.set_dry(on)

        # --- 手动驱动 ---
        elif cmd == 'manual':
            self.hooks.on_stop_planner()
            controller.enter_manual()
        elif cmd == 'auto':
            controller.exit_manual()
            link = self.hooks.get_link()
            link.set_velocity(0, 0)
        elif cmd in ('w', 's', 'a', 'd', 'x'):
            self._handle_drive(cmd, args)
        elif cmd == 'move':
            if not args: print('用法: move <distance_mm>'); return
            link = self.hooks.get_link()
            link.move(int(args[0]))
        elif cmd == 'rot':
            if not args: print('用法: rot <degree, +CCW>'); return
            deg = float(args[0])
            mrad = int(deg * 17.4533)   # 1° = π/180 rad = 17.4533 mrad
            link = self.hooks.get_link()
            link.rotate(mrad)

        # --- 查询 ---
        elif cmd == 'pose':
            p = self.hooks.get_tracker().get_pose()
            print(f"  x={p.x_mm:7.1f}mm  y={p.y_mm:7.1f}mm  "
                  f"θ={p.yaw_rad*57.2958:+7.2f}°  (ts={p.timestamp:.2f})")
        elif cmd == 'lidar':
            buf = self.hooks.get_lidar()
            cloud = buf.snapshot(max_age_s=0.5)
            fresh = "新鲜" if buf.is_fresh() else "过期"
            print(f"  包率 packets={buf.packets_received}  "
                  f"当前点数={len(cloud)}  状态={fresh}")
        elif cmd == 'state':
            s = self.hooks.get_link().state
            print(f"  ts_ms={s.ts_ms}  enc=({s.enc_l},{s.enc_r})  "
                  f"rpm=({s.rpm_l},{s.rpm_r})  mode={s.mode}  estop={s.estop}")
        elif cmd == 'status':
            self._print_status()
        elif cmd in ('help', '?', 'h'):
            sys.stdout.write(HELP); sys.stdout.flush()

        # --- 诊断: 让单片机蜂鸣 (验证 Jetson→MCU 链路) ---
        elif cmd == 'buzz':
            ms = int(args[0]) if args else 500
            self.hooks.get_link().buzz(ms)
            print(f"  → 已发 BUZZ {ms}ms. 如果听到蜂鸣 → Jetson→MCU 通; 不响 → TX 线/MCU 接收有问题")

        # --- 诊断: dump 每一行 RX 原始内容 ---
        elif cmd == 'verbose':
            link = self.hooks.get_link()
            on = (not args) or (args[0].lower() in ('on', '1', 'true'))
            if args and args[0].lower() in ('off', '0', 'false'):
                on = False
            link.verbose_rx = on
            print(f"  verbose RX = {on}.  "
                  f"已收 {link.total_lines_received} 行 / {link.total_bytes_received} 字节")

        # --- 诊断: dump 每条 TX (Jetson→MCU) 命令 ---
        elif cmd == 'verbose_tx' or cmd == 'vtx':
            link = self.hooks.get_link()
            on = (not args) or (args[0].lower() in ('on', '1', 'true'))
            if args and args[0].lower() in ('off', '0', 'false'):
                on = False
            link.verbose_tx = on
            print(f"  verbose TX = {on}.  已发 V 命令 {link.total_v_commands_sent} 条")

        # --- 记录 ---
        elif cmd == 'trace':
            if args and args[0].lower() in ('off', 'stop'):
                controller.trace_stop()
            else:
                controller.trace_start()

        # --- 退出 ---
        elif cmd in ('q', 'quit', 'exit'):
            self.hooks.on_quit()

        else:
            print(f"  未知命令: {cmd}.  输入 help 看清单.")

    # ---------------------------- 手动驱动 ----------------------------
    def _handle_drive(self, cmd, args):
        if not controller.manual_mode:
            print("  ⚠ 不在 manual 模式. 先输 `manual`.")
            return
        step_v = 50; step_w = 200
        if args:
            try:
                val = int(args[0])
            except ValueError:
                print("  参数必须是整数 (mm/s 或 mrad/s)"); return
            step_v = val; step_w = val

        v, w = controller.get_manual_velocity()
        if   cmd == 'w': v += step_v
        elif cmd == 's': v -= step_v
        elif cmd == 'a': w += step_w
        elif cmd == 'd': w -= step_w
        elif cmd == 'x': v = 0; w = 0
        controller.set_manual_velocity(v, w)
        self._manual_last_input_ts = time.time()
        print(f"  manual  v={v:+d}mm/s  w={w:+d}mrad/s")

    def _manual_loop(self):
        """手动模式下持续以 20Hz 把目标速度送给 MCU. 含 deadman."""
        while True:
            time.sleep(0.05)
            if not controller.manual_mode:
                continue
            v, w = controller.get_manual_velocity()
            # 死开关: 超过 deadman_s 没动作 → 自动停
            if (time.time() - self._manual_last_input_ts) > self._manual_deadman_s \
                    and (v != 0 or w != 0):
                v = 0; w = 0
                controller.set_manual_velocity(0, 0)
                logger.warning("手动死开关触发 → 停车")
            try:
                self.hooks.get_link().set_velocity(v, w)
            except Exception:
                pass

    # ---------------------------- 一行综合状态 ----------------------------
    def _print_status(self):
        s = controller.get_live_snapshot()
        link = self.hooks.get_link()
        buf = self.hooks.get_lidar()
        print(f"  mode={s['mode']}  planner={s['planner']}  "
              f"manual={s['manual_mode']}  dry={s['dry_run']}  "
              f"cap={s['cap']}")
        print(f"  pose=({s['pose'][0]:.0f},{s['pose'][1]:.0f},{s['pose'][2]:+.1f}°)  "
              f"v_cmd={s['v_cmd']}  w_cmd={s['w_cmd']}  "
              f"v_raw={s['v_raw']}  w_raw={s['w_raw']}")
        print(f"  LiDAR pkts={buf.packets_received} ({buf.is_fresh() and 'fresh' or 'stale'})  "
              f"S frames={link.s_frames_received}  "
              f"trace={'on' if controller.trace_active else 'off'}")
