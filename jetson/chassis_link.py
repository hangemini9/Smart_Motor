"""
与 STM32 单片机的串口通信封装 (依据 TO_JETSON.md §3-§6 协议).

线程模型:
- 后台 RX 线程: 持续读串口, 拆分行, 解析 S/READY/BTN/ESTOP/WDT_TIMEOUT/OK/ERR
- 主线程: 调用 set_velocity()/stop()/function_done()/ping() 等 API 发指令

注意:
- S 帧已删除超声波字段 (us_r us_f us_l), 新格式:
    S <ts_ms> <enc_l> <enc_r> <rpm_l> <rpm_r> <mode> <estop>
- 所有数值用整数 (mm, mrad, ms, ...)
"""
import re
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Callable, Optional

import serial

import config as cfg
from logger import get_logger

logger = get_logger(__name__)


# S 帧正则 (新协议, 7 个数值字段)
STATE_RE = re.compile(
    r'^S\s+(\d+)\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+(-?\d+)\s+(\d+)\s+(\d+)\s*$'
)


@dataclass
class ChassisState:
    """单片机周期推送的状态镜像."""
    ts_ms: int = 0
    enc_l: int = 0
    enc_r: int = 0
    rpm_l: int = 0
    rpm_r: int = 0
    mode: int = 0       # 0=IDLE 1=AUTO_F1 2=AUTO_F2 3=AUTO_F3
    estop: int = 0
    last_update_ts: float = field(default_factory=time.time)

    def is_fresh(self, max_age_s=0.2):
        return (time.time() - self.last_update_ts) < max_age_s


class ChassisLink:
    """主类: 一个实例管所有与 STM32 的交互."""

    def __init__(self, port=cfg.STM32_PORT, baud=cfg.STM32_BAUDRATE):
        self.ser = serial.Serial(port, baud, timeout=cfg.STM32_RX_TIMEOUT_S)
        self.state = ChassisState()
        self.ready = False
        self._running = True
        self._rx_buf = b''
        self._tx_lock = threading.Lock()
        self.last_response: deque = deque(maxlen=16)
        self.response_event = threading.Event()

        # 回调
        self.on_button: Optional[Callable[[int], None]] = None
        self.on_estop: Optional[Callable[[], None]] = None
        self.on_wdt_timeout: Optional[Callable[[], None]] = None

        # 统计
        self.s_frames_received = 0
        self.last_v_sent: tuple = (0, 0)
        self.last_v_send_ts = 0.0

        # 调试: 打开后每个收到的行都 INFO 打印
        self.verbose_rx = False
        self.verbose_tx = False        # 打开后每条 _send 都 INFO 打印
        self.total_lines_received = 0
        self.total_bytes_received = 0
        self.total_v_commands_sent = 0

        self._rx_thread = threading.Thread(target=self._rx_loop, name='UART_RX', daemon=True)
        self._rx_thread.start()
        logger.info("ChassisLink 已启动 (%s @ %d)", port, baud)

    # ------------------------------------------------------------------
    # RX
    # ------------------------------------------------------------------
    def _rx_loop(self):
        while self._running:
            try:
                data = self.ser.read(256)
            except Exception as e:
                logger.exception("串口读异常: %s", e)
                time.sleep(0.1)
                continue
            if not data:
                continue
            self._rx_buf += data
            self.total_bytes_received += len(data)
            while b'\n' in self._rx_buf:
                line, self._rx_buf = self._rx_buf.split(b'\n', 1)
                try:
                    s = line.decode('ascii', errors='ignore').strip()
                except Exception:
                    continue
                if s:
                    self.total_lines_received += 1
                    if self.verbose_rx:
                        logger.info("[RAW RX] %r", s)
                    self._handle_line(s)

    def _handle_line(self, line: str):
        # 高频 S 帧优先匹配
        m = STATE_RE.match(line)
        if m:
            g = m.groups()
            self.state.ts_ms = int(g[0])
            self.state.enc_l = int(g[1])
            self.state.enc_r = int(g[2])
            self.state.rpm_l = int(g[3])
            self.state.rpm_r = int(g[4])
            self.state.mode  = int(g[5])
            self.state.estop = int(g[6])
            self.state.last_update_ts = time.time()
            self.s_frames_received += 1
            return

        # 诊断: 'S ' 开头但不匹配 7 字段格式 → 单片机固件可能是旧版
        if line.startswith('S ') or line.startswith('S\t'):
            # 限频, 不刷屏
            now = time.time()
            if (now - getattr(self, '_bad_s_warn_ts', 0)) > 2.0:
                self._bad_s_warn_ts = now
                n_fields = len(line.split()) - 1
                logger.warning(
                    "收到 S 行但格式不匹配新协议 (有 %d 个字段, 应为 7). "
                    "单片机固件可能是旧版 (10 字段含超声波). 原始行: %r",
                    n_fields, line[:120]
                )
            return

        if line == 'READY':
            self.ready = True
            logger.info("[MCU] READY")
            return
        if line.startswith('BTN '):
            try:
                fn = int(line.split()[1])
            except (IndexError, ValueError):
                logger.warning("[MCU] 无法解析 BTN: %s", line)
                return
            logger.info("[MCU] BTN %d", fn)
            if self.on_button:
                try:
                    self.on_button(fn)
                except Exception as e:
                    logger.exception("on_button 回调异常: %s", e)
            return
        if line == 'ESTOP':
            logger.warning("[MCU] ESTOP")
            if self.on_estop:
                try: self.on_estop()
                except Exception as e: logger.exception("on_estop 回调异常: %s", e)
            return
        if line == 'WDT_TIMEOUT':
            logger.warning("[MCU] WDT_TIMEOUT — Jetson 这边可能卡了")
            if self.on_wdt_timeout:
                try: self.on_wdt_timeout()
                except Exception as e: logger.exception("on_wdt_timeout 回调异常: %s", e)
            return
        if line.startswith('OK') or line.startswith('ERR'):
            self.last_response.append(line)
            self.response_event.set()
            if line.startswith('ERR'):
                logger.warning("[MCU] %s", line)
            else:
                logger.debug("[MCU] %s", line)
            return
        logger.debug("[MCU] 未处理: %s", line)

    # ------------------------------------------------------------------
    # TX
    # ------------------------------------------------------------------
    def _send(self, cmd: str):
        # 串口已关 (shutdown) 时静默跳过, 避免一堆 PortNotOpenError 噪音
        if not self._running:
            return
        if self.ser is None or not getattr(self.ser, 'is_open', False):
            return
        line = cmd if cmd.endswith('\n') else cmd + '\n'
        if self.verbose_tx:
            logger.info("[RAW TX] %r", cmd)
        if cmd.startswith('V '):
            self.total_v_commands_sent += 1
        with self._tx_lock:
            try:
                self.ser.write(line.encode('ascii'))
            except Exception as e:
                logger.debug("串口写异常 (%s): %s", cmd.strip(), e)

    def set_velocity(self, v_mm_s: float, w_mrad_s: float):
        """主用. 推荐 20Hz 节奏发. 输入浮点会取整.
        会被 debug_controller 限速 / dry-run 拦截."""
        # 调试钳位 (cap / dry_run). 算法层不感知.
        from debug_controller import controller
        v_mm_s, w_mrad_s = controller.clamp_velocity(v_mm_s, w_mrad_s)
        v = max(-cfg.V_MAX_MM_S, min(cfg.V_MAX_MM_S, int(round(v_mm_s))))
        w = max(-cfg.W_MAX_MRAD_S, min(cfg.W_MAX_MRAD_S, int(round(w_mrad_s))))
        # 硬件极性修正:
        #   - 这台车 MCU 把 +w 解释成右转 (与 ROS CCW=左 相反)
        #   - 接线后 +v 实际让车后退 (电机/电压极性反了)
        # 在最末端取反, 让算法层 / REPL 都按 ROS 约定写, 不必自己改.
        v_to_mcu = -v if cfg.STM32_V_SIGN_INVERT else v
        w_to_mcu = -w if cfg.STM32_W_SIGN_INVERT else w
        self._send(f'V {v_to_mcu} {w_to_mcu}')
        self.last_v_sent = (v, w)
        self.last_v_send_ts = time.time()

    def stop(self):
        self._send('STOP')

    def function_done(self):
        """到出口了, 让单片机蜂鸣 3s 并回 IDLE."""
        self._send('FN_DONE')
        logger.info(">>> FN_DONE 已发送")

    def ping(self):
        self._send('PING')

    def buzz(self, ms: int):
        self._send(f'BUZZ {int(ms)}')

    def reset_odom(self):
        self._send('RESET_ODOM')

    def move(self, dist_mm: int):
        """阻塞式 (单片机闭环), 调用方需自行等 OK."""
        self._send(f'MOVE {int(dist_mm)}')

    def rotate(self, angle_mrad: int):
        self._send(f'ROT {int(angle_mrad)}')

    # ------------------------------------------------------------------
    # 辅助
    # ------------------------------------------------------------------
    def wait_ready(self, timeout=cfg.STM32_READY_TIMEOUT):
        """等 READY. 如果 STM32 启动早于 Python (常见情况) READY 已经喷过去了,
        我们就主动发 PING 探活: 收到 OK / S 帧任何一种, 视为连上."""
        t0 = time.time()
        while not self.ready and (time.time() - t0) < timeout:
            time.sleep(0.05)
        if self.ready:
            return True
        # 没等到 READY → 主动 PING 探活
        logger.info("没收到 READY, 尝试 PING 探活 ...")
        for _ in range(5):
            self.last_response.clear()
            self._send('PING')
            time.sleep(0.15)
            # 拿到 OK 或者 S 帧 (s_frames_received 涨了) 都算连上
            if self.last_response and self.last_response[-1].startswith('OK'):
                self.ready = True
                logger.info("通过 PING-OK 确认连接 (STM32 之前已启动, READY 丢了)")
                return True
            if self.s_frames_received > 0:
                self.ready = True
                logger.info("通过 S 帧确认连接 (S frames=%d)", self.s_frames_received)
                return True
        return False

    def wait_response(self, timeout=2.0):
        """等下一条 OK/ERR (用于 MOVE/ROT 这种阻塞指令)."""
        self.response_event.clear()
        if self.response_event.wait(timeout):
            return self.last_response[-1] if self.last_response else None
        return None

    # 编码器换算
    def get_forward_mm(self) -> float:
        return (self.state.enc_l + self.state.enc_r) * cfg.PULSE_TO_MM / 2.0

    def get_yaw_rad(self) -> float:
        return (self.state.enc_r - self.state.enc_l) * cfg.PULSE_TO_MM / cfg.WHEELBASE_MM

    def get_wheel_speeds_mm_s(self) -> tuple:
        """从 rpm 算左右轮线速度 (mm/s).
        rpm → mm/s: rpm * 周长 / 60 = rpm * π*D / 60
        """
        c = 3.141592653589793 * cfg.WHEEL_DIA_MM / 60.0
        return (self.state.rpm_l * c, self.state.rpm_r * c)

    def close(self):
        self._running = False
        try:
            self.stop()
        except Exception:
            pass
        try:
            self.ser.close()
        except Exception:
            pass
